//! Mikrofon-Auswertung wie `microphone_analysis.cpp`: ENL (IGC) und Terzpegel aus den Abtastwerten, ein Datensatz je 250 ms.
//! Gleiche Rechnung in gleicher Reihenfolge, alles `f32`, ohne FMA (Rust fasst `a*b+c` nie selbst zusammen).
//! Dazu die Teile aus `microphone_driver.cpp` ohne Hardware: Kanalwahl und Erkennung beim Start.
#![no_std]
#![forbid(unsafe_code)]

use core::f32::consts::PI;
use libm::{atan2f, atanf, cosf, fmaxf, hypotf, log10f, powf, sinf, sqrtf, tanf};

pub const SAMPLE_RATE_HZ: f32 = 8000.0;
pub const RECORD_SAMPLES: u32 = 2000;
pub const SETTLING_SAMPLES: u32 = 4000;
/// so viele gleiche Werte: Leitung haengt, nicht weiter filtern
pub const STUCK_SAMPLES: u32 = 800;
pub const ENL_CENTER_FREQUENCY_HZ: f32 = 150.0;
const ENL_FILTER_Q: f32 = 1.2;
const ENL_WINDOW_RECORDS: usize = 4;
const ENL_BASELINE: f32 = 10.0;
const ENL_MAXIMUM: u32 = 999;
pub const ENL_DEFAULT_GAIN: f32 = 890.0 / 0.03544;

pub const BANDS: usize = 21;
const BAND_1KHZ: usize = 16;
const SECTIONS: usize = 3;
const PER_OCTAVE: usize = 3;
const OCTAVES: usize = BANDS / PER_OCTAVE;
const DECIMATOR_SECTIONS: usize = 4;
const DECIMATOR_CORNER: f32 = 0.205;

pub const STATUS_NO_SIGNAL: u32 = 0x0001;
pub const STATUS_LOST_BLOCKS_SHIFT: u32 = 16;
/// LRSX-Satzart MICROPHONE_DATA (flexible_file_format.h)
pub const MICROPHONE_DATA: u32 = 35;
pub const RECORD_WORDS: usize = 6 + BANDS;

// ---- DMA-Block (microphone_driver.cpp) ----
pub const BLOCK_FRAMES: usize = 128;
/// zwei 32-Bit-Plaetze je Abtastung, als 16-Bit-Haelften gelesen
pub const HALFWORDS_PER_FRAME: usize = 4;

fn sample(frame: &[u16; HALFWORDS_PER_FRAME], channel: usize) -> i32 {
    // die obere Haelfte eines Platzes kommt zuerst
    let (hi, lo) = if channel == 0 { (frame[0], frame[1]) } else { (frame[2], frame[3]) };
    (((hi as u32) << 16) | lo as u32) as i32
}

/// Welchen Platz das Mikrofon benutzt, haengt am SEL-Pin, der andere liest 0: Werte des benutzten Platzes nach `out`
pub fn select_block(block: &[u16; BLOCK_FRAMES * HALFWORDS_PER_FRAME], out: &mut [i32; BLOCK_FRAMES]) {
    let mut activity = [0u32; 2];
    for f in block.chunks_exact(HALFWORDS_PER_FRAME) {
        if let Ok(f) = f.try_into() {
            for (c, a) in activity.iter_mut().enumerate() { *a |= sample(f, c) as u32; }
        }
    }
    let channel = if activity[0] == 0 && activity[1] != 0 { 1 } else { 0 };
    for (o, f) in out.iter_mut().zip(block.chunks_exact(HALFWORDS_PER_FRAME)) {
        if let Ok(f) = f.try_into() { *o = sample(f, channel); }
    }
}

// ---- Datensatz ----
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Record {
    pub record_count: u32,
    pub enl: u32,
    pub status: u32,
    pub enl_band_dbfs: f32,
    pub broadband_dbfs: f32,
    pub peak_dbfs: f32,
    pub band_dbfs: [f32; BANDS],
}
impl Record {
    pub const ZERO: Record = Record { record_count: 0, enl: 0, status: 0, enl_band_dbfs: 0.0, broadband_dbfs: 0.0, peak_dbfs: 0.0, band_dbfs: [0.0; BANDS] };
    /// die 27 Worte von `microphone_record_t`
    pub fn words(&self) -> [u32; RECORD_WORDS] {
        let mut w = [0u32; RECORD_WORDS];
        let head = [self.record_count, self.enl, self.status, self.enl_band_dbfs.to_bits(), self.broadband_dbfs.to_bits(), self.peak_dbfs.to_bits()];
        for (o, v) in w.iter_mut().zip(head.into_iter().chain(self.band_dbfs.iter().map(|v| v.to_bits()))) { *o = v; }
        w
    }
}

// ---- Filter ----
/// Direktform-I-Biquad
#[derive(Clone, Copy)]
struct Biquad { b0: f32, b1: f32, b2: f32, a1: f32, a2: f32, x1: f32, x2: f32, y1: f32, y2: f32 }
impl Biquad {
    const ZERO: Biquad = Biquad { b0: 0.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0, x1: 0.0, x2: 0.0, y1: 0.0, y2: 0.0 };
    /// RBJ, 0 dB in der Spitze
    fn bandpass(f0: f32, q: f32, fs: f32) -> Biquad {
        let w0 = 2.0 * PI * f0 / fs;
        let alpha = sinf(w0) / (2.0 * q);
        let a0 = 1.0 + alpha;
        Biquad { b0: alpha / a0, b1: 0.0, b2: -alpha / a0, a1: -2.0 * cosf(w0) / a0, a2: (1.0 - alpha) / a0, ..Biquad::ZERO }
    }
    /// RBJ
    fn lowpass(fc: f32, q: f32, fs: f32) -> Biquad {
        let w0 = 2.0 * PI * fc / fs;
        let alpha = sinf(w0) / (2.0 * q);
        let a0 = 1.0 + alpha;
        let c = cosf(w0);
        let b0 = (1.0 - c) / 2.0 / a0;
        Biquad { b0, b1: (1.0 - c) / a0, b2: b0, a1: -2.0 * c / a0, a2: (1.0 - alpha) / a0, ..Biquad::ZERO }
    }
    #[inline]
    fn filter(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.b1 * self.x1 + self.b2 * self.x2 - self.a1 * self.y1 - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

#[derive(Clone, Copy)]
struct Cplx { re: f32, im: f32 }
impl Cplx {
    fn add(self, b: Cplx) -> Cplx { Cplx { re: self.re + b.re, im: self.im + b.im } }
    fn sub(self, b: Cplx) -> Cplx { Cplx { re: self.re - b.re, im: self.im - b.im } }
    fn mul(self, b: Cplx) -> Cplx { Cplx { re: self.re * b.re - self.im * b.im, im: self.re * b.im + self.im * b.re } }
    fn div(self, b: Cplx) -> Cplx {
        let d = b.re * b.re + b.im * b.im;
        Cplx { re: (self.re * b.re + self.im * b.im) / d, im: (self.im * b.re - self.re * b.im) / d }
    }
    fn root(self) -> Cplx {
        let r = sqrtf(hypotf(self.re, self.im));
        let phi = atan2f(self.im, self.re) / 2.0;
        Cplx { re: r * cosf(phi), im: r * sinf(phi) }
    }
}

/// Terz-Bandpass (Butterworth 3. Ordnung, bilinear); Verstaerkung nur auf das Quadratmittel
#[derive(Clone, Copy)]
struct ThirdOctave { gain_squared: f32, a1: [f32; SECTIONS], a2: [f32; SECTIONS], state: [[f32; 2]; SECTIONS + 1] }
impl ThirdOctave {
    const ZERO: ThirdOctave = ThirdOctave { gain_squared: 0.0, a1: [0.0; SECTIONS], a2: [0.0; SECTIONS], state: [[0.0; 2]; SECTIONS + 1] };
    fn setup(&mut self, center: f32, fs: f32) {
        // Bandkanten, fuer die Bilineartransformation vorverzerrt
        let w1 = tanf(PI * center / powf(2.0, 1.0 / 6.0) / fs);
        let w2 = tanf(PI * center * powf(2.0, 1.0 / 6.0) / fs);
        let w0 = sqrtf(w1 * w2);
        let bw = w2 - w1;
        let p_complex = Cplx { re: cosf(2.0 * PI / 3.0) * bw / 2.0, im: sinf(2.0 * PI / 3.0) * bw / 2.0 };
        let p_real = Cplx { re: -bw / 2.0, im: 0.0 };
        let w0_squared = Cplx { re: w0 * w0, im: 0.0 };
        let d = p_complex.mul(p_complex).sub(w0_squared).root();
        let poles = [p_complex.add(d), p_complex.sub(d), p_real.add(p_real.mul(p_real).sub(w0_squared).root())];
        // Verstaerkung bei der Mittenfrequenz normieren
        let omega0 = 2.0 * atanf(w0);
        let z_inv = Cplx { re: cosf(omega0), im: -sinf(omega0) };
        let z_inv2 = z_inv.mul(z_inv);
        let mut gain = 1.0f32;
        let one = Cplx { re: 1.0, im: 0.0 };
        for ((a1, a2), mut s) in self.a1.iter_mut().zip(self.a2.iter_mut()).zip(poles) {
            if s.im < 0.0 { s.im = -s.im; }
            let z = one.add(s).div(one.sub(s));
            let c1 = -2.0 * z.re;
            let c2 = z.re * z.re + z.im * z.im;
            *a1 = c1;
            *a2 = c2;
            let denominator = one.add(Cplx { re: c1, im: 0.0 }.mul(z_inv)).add(Cplx { re: c2, im: 0.0 }.mul(z_inv2));
            let response = one.sub(z_inv2).div(denominator);
            gain /= hypotf(response.re, response.im);
        }
        self.gain_squared = gain * gain;
        self.state = [[0.0; 2]; SECTIONS + 1];
    }
    /// unskalierter Ausgang
    #[inline]
    fn filter(&mut self, x: f32) -> f32 {
        let mut v = x;
        for k in 0..SECTIONS {
            let y = v - self.state[k][1] - self.a1[k] * self.state[k + 1][0] - self.a2[k] * self.state[k + 1][1];
            self.state[k][1] = self.state[k][0];
            self.state[k][0] = v;
            v = y;
        }
        self.state[SECTIONS][1] = self.state[SECTIONS][0];
        self.state[SECTIONS][0] = v;
        v
    }
}

fn octave_of_band(band: usize) -> usize { (BANDS - 1 - band) / PER_OCTAVE }
fn octave_sample_rate(octave: usize) -> f32 { SAMPLE_RATE_HZ / (1u32 << octave) as f32 }
fn band_center_frequency(band: usize) -> f32 { 1000.0 * powf(2.0, (band as f32 - BAND_1KHZ as f32) / 3.0) }
/// +3 dB: bezogen auf den Effektivwert eines Sinus mit Vollausschlag
fn dbfs(sum: f32, n: u32) -> f32 { 10.0 * log10f(2.0 * sum / (if n != 0 { n } else { 1 }) as f32 + 1e-20) }

// ---- Auswertung ----
pub struct Analysis {
    enl_stage: [Biquad; 2],
    band: [ThirdOctave; BANDS],
    decimator: [[Biquad; DECIMATOR_SECTIONS]; OCTAVES - 1],
    decimator_phase: [bool; OCTAVES - 1],
    enl_gain: f32,
    record_count: u32,
    settling: u32,
    dc_x1: f32,
    dc_y1: f32,
    previous_raw: i32,
    repeated_samples: u32,
    count: u32,
    octave_count: [u32; OCTAVES],
    raw_min: i32,
    raw_max: i32,
    sum_broadband: f32,
    sum_enl: f32,
    sum_band: [f32; BANDS],
    enl_mean_square: [f32; ENL_WINDOW_RECORDS],
    filled_records: usize,
    next_enl_slot: usize,
    record: Record,
}

impl Analysis {
    /// leer (fuer eine `static`); vor dem ersten `update` muss `setup` laufen
    pub const ZERO: Analysis = Analysis {
        enl_stage: [Biquad::ZERO; 2], band: [ThirdOctave::ZERO; BANDS], decimator: [[Biquad::ZERO; DECIMATOR_SECTIONS]; OCTAVES - 1],
        decimator_phase: [false; OCTAVES - 1], enl_gain: 0.0, record_count: 0, settling: 0, dc_x1: 0.0, dc_y1: 0.0, previous_raw: 0,
        repeated_samples: 0, count: 0, octave_count: [0; OCTAVES], raw_min: 0, raw_max: 0, sum_broadband: 0.0, sum_enl: 0.0,
        sum_band: [0.0; BANDS], enl_mean_square: [0.0; ENL_WINDOW_RECORDS], filled_records: 0, next_enl_slot: 0, record: Record::ZERO,
    };

    /// Konstruktor des Originals (Vorgaben: `ENL_CENTER_FREQUENCY_HZ`, `ENL_DEFAULT_GAIN`)
    pub fn setup(&mut self, enl_center_frequency: f32, enl_gain: f32) {
        self.enl_gain = enl_gain;
        self.record_count = 0;
        for s in &mut self.enl_stage { *s = Biquad::bandpass(enl_center_frequency, ENL_FILTER_Q, SAMPLE_RATE_HZ); }
        for (i, b) in self.band.iter_mut().enumerate() { b.setup(band_center_frequency(i), octave_sample_rate(octave_of_band(i))); }
        // Butterworth 8. Ordnung in vier Abschnitten
        for (octave, sections) in self.decimator.iter_mut().enumerate() {
            for (m, s) in sections.iter_mut().enumerate() {
                let q = 1.0 / (2.0 * cosf((2 * m + 1) as f32 * PI / (4.0 * DECIMATOR_SECTIONS as f32)));
                let fs = octave_sample_rate(octave);
                *s = Biquad::lowpass(DECIMATOR_CORNER * fs, q, fs);
            }
        }
        self.reset();
    }

    /// Neubeginn nach einer Luecke; `record_count` zaehlt weiter, die Filter behalten ihren Zustand (wie im Original)
    pub fn reset(&mut self) {
        self.settling = SETTLING_SAMPLES;
        self.dc_x1 = 0.0;
        self.dc_y1 = 0.0;
        self.previous_raw = 0;
        self.repeated_samples = 0;
        self.decimator_phase = [false; OCTAVES - 1];
        self.clear_accumulators();
        self.filled_records = 0;
        self.next_enl_slot = 0;
        self.record.enl = 0;
        self.record.status = 0;
    }

    fn clear_accumulators(&mut self) {
        self.count = 0;
        self.raw_min = i32::MAX;
        self.raw_max = i32::MIN;
        self.sum_broadband = 0.0;
        self.sum_enl = 0.0;
        self.sum_band = [0.0; BANDS];
        self.octave_count = [0; OCTAVES];
    }

    fn filter_sample(&mut self, raw: i32, accumulate: bool) -> (f32, f32) {
        let x = raw as f32 * (1.0 / 2147483648.0);
        // Gleichanteil entfernen, Ecke ca. 2,5 Hz
        let hp = x - self.dc_x1 + 0.998 * self.dc_y1;
        self.dc_x1 = x;
        self.dc_y1 = hp;
        let first = self.enl_stage[0].filter(hp);
        let enl = self.enl_stage[1].filter(first);
        // Oktav-Filterbank: drei Baender je Oktave, dann Tiefpass und jeder zweite Wert fuer die naechste
        let mut v = hp;
        for octave in 0..OCTAVES {
            let top = BANDS - 1 - octave * PER_OCTAVE;
            for j in 0..PER_OCTAVE {
                let y = self.band[top - j].filter(v);
                if accumulate { self.sum_band[top - j] += y * y; }
            }
            if accumulate { self.octave_count[octave] += 1; }
            if octave == OCTAVES - 1 { break; }
            for s in &mut self.decimator[octave] { v = s.filter(v); }
            self.decimator_phase[octave] = !self.decimator_phase[octave];
            if self.decimator_phase[octave] { break; }
        }
        (hp, enl)
    }

    /// `raw`: linksbuendiger 32-Bit-Wert; Rueckgabe: ein neuer Datensatz ist fertig
    pub fn update(&mut self, raw: i32) -> Option<Record> {
        if raw != self.previous_raw {
            self.previous_raw = raw;
            self.repeated_samples = 0;
        } else if self.repeated_samples < STUCK_SAMPLES {
            self.repeated_samples += 1;
        }
        // haengende Leitung: Filter stehen lassen, Datensaetze kommen weiter
        let accumulate = self.settling == 0;
        let (hp, enl) = if self.repeated_samples < STUCK_SAMPLES { self.filter_sample(raw, accumulate) } else { (0.0, 0.0) };
        if !accumulate {
            self.settling -= 1;
            return None;
        }
        if raw < self.raw_min { self.raw_min = raw; }
        if raw > self.raw_max { self.raw_max = raw; }
        self.sum_broadband += hp * hp;
        self.sum_enl += enl * enl;
        self.count += 1;
        if self.count < RECORD_SAMPLES { return None; }
        self.finish_record();
        Some(self.record)
    }

    fn finish_record(&mut self) {
        if let Some(slot) = self.enl_mean_square.get_mut(self.next_enl_slot) { *slot = self.sum_enl / RECORD_SAMPLES as f32; }
        self.next_enl_slot = (self.next_enl_slot + 1) % ENL_WINDOW_RECORDS;
        if self.filled_records < ENL_WINDOW_RECORDS { self.filled_records += 1; }
        let mut mean_square = 0.0f32;
        for v in self.enl_mean_square.iter().take(self.filled_records) { mean_square += v; }
        mean_square /= self.filled_records as f32;
        // ein arbeitendes Mikrofon rauscht immer
        let no_signal = self.raw_min == self.raw_max;
        let r = &mut self.record;
        r.enl = if no_signal {
            0
        } else {
            let value = ENL_BASELINE + self.enl_gain * sqrtf(mean_square);
            if value >= ENL_MAXIMUM as f32 { ENL_MAXIMUM } else { value as u32 }
        };
        self.record_count = self.record_count.wrapping_add(1);
        r.record_count = self.record_count;
        r.status = if no_signal { STATUS_NO_SIGNAL } else { 0 };
        r.enl_band_dbfs = dbfs(self.sum_enl, RECORD_SAMPLES);
        r.broadband_dbfs = dbfs(self.sum_broadband, RECORD_SAMPLES);
        let peak = fmaxf(-(self.raw_min as f32), self.raw_max as f32) * (1.0 / 2147483648.0);
        r.peak_dbfs = 20.0 * log10f(peak + 1e-10);
        // die unteren Oktaven sehen 1/2, 1/4 ... der Werte
        for (i, (out, (sum, band))) in r.band_dbfs.iter_mut().zip(self.sum_band.iter().zip(self.band.iter())).enumerate() {
            *out = dbfs(sum * band.gain_squared, self.octave_count[octave_of_band(i)]);
        }
        self.clear_accumulators();
    }

    /// Filter-Koeffizienten fuer den Vergleich mit dem Original: ENL, Terzbaender (a1, a2, Verstaerkung), Dezimierer
    pub fn coefficients(&self, out: &mut dyn FnMut(f32)) {
        for s in self.enl_stage.iter().chain(self.decimator.iter().flatten()) {
            for v in [s.b0, s.b1, s.b2, s.a1, s.a2] { out(v); }
        }
        for b in &self.band {
            for v in b.a1.iter().chain(b.a2.iter()) { out(*v); }
            out(b.gain_squared);
        }
    }
}

// ---- Erkennung beim Start (microphone_driver.cpp) ----
/// `microphone_state_t`
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum State { NotBuilt = 0, Detecting = 1, Present = 2, Absent = 3 }
/// ca. 2,75 s nach dem Start
const DETECTION_RECORDS: u32 = 8;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Verdict {
    /// noch nicht erkannt: nichts aufzeichnen
    Skip,
    Publish,
    /// kein Mikrofon: I2S abschalten
    Stop,
}

pub struct Detector { pub state: State, records: u32 }
impl Detector {
    pub const fn new(state: State) -> Detector { Detector { state, records: 0 } }
    /// jeden fertigen Datensatz hier durch; `lost`: verlorene DMA-Bloecke, kommen in die oberen 16 Bit des Status
    pub fn judge(&mut self, record: &mut Record, lost: u32) -> Verdict {
        // einmal erkannt, wird alles aufgezeichnet: ein spaeterer Ausfall erscheint als ENL 000
        if self.state == State::Detecting {
            if record.status & STATUS_NO_SIGNAL == 0 {
                self.state = State::Present;
            } else {
                self.records += 1;
                if self.records < DETECTION_RECORDS { return Verdict::Skip; }
                self.state = State::Absent;
                return Verdict::Stop;
            }
        }
        if self.state != State::Present { return Verdict::Skip; }
        record.status |= lost.min(0xFFFF) << STATUS_LOST_BLOCKS_SHIFT;
        Verdict::Publish
    }
}

#[cfg(test)]
mod tests;
