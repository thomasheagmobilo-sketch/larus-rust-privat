//! NAV_Algorithms, Teil 4: wind_observer, soaring_flight_averager, airborne_detector, gyro_gain_adjust samt der
//! dafuer noetigen Vektor-/double-Instanziierungen aus Generic_Algorithms (pt2<float3vector>, accumulating_averager<float3vector>,
//! linear_least_square_fit<double>). `no_std`, ohne alloc.
//! Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//! Rechenreihenfolge 1:1, OHNE Fusion: NAV_Algorithms ist in der echten Firmware mit -O0 gebaut (siehe ERGEBNIS.md Abschnitt 11).
use core::ops::{Add, Mul, Sub};

use crate::filters::Pt2;
use crate::matrix::Matrix3;
use crate::nav_ahrs::FlightState;
use crate::vector::Float3Vector;

pub const FAST_SAMPLING_TIME: f32 = 0.01;
pub const SLOW_SAMPLING_TIME: f32 = 0.1;
pub const NEGLECTABLE_WIND: f32 = if cfg!(feature = "mutant34") { 0.002 } else { 0.001 };
const ONE_DIV_2PI: f32 = 0.159155;
const PI_TIMES_2: f32 = 6.2832;
const N_SECTORS: usize = 16;
const DOWN: usize = 2;
const FRONT: usize = 0;
const RIGHT: usize = 1;

/// Wertetyp der Filter-Templates (float oder float3vector)
pub trait Val: Copy + Default + Add<Output = Self> + Sub<Output = Self> + Mul<f32, Output = Self> {}
impl Val for f32 {}
impl Val for Float3Vector {}

/// time_constant( id, minimum) aus persistent_data.h
pub fn time_constant(value: f32, minimum: f32) -> f32 {
    if !(value >= minimum) { return minimum; }
    if value > 1000.0 { 1000.0 } else { value }
}

// ---------------------------------------------------------------- pt2<datatype, float>

#[derive(Clone, Copy, Debug)]
pub struct Pt2G<T: Val> {
    coef: Pt2, // nur fuer die Koeffizienten (tune() rechnet float-/double-Mischung wie im Original)
    input: T,
    output: T,
    old: T,
    very_old: T,
}
impl<T: Val> Pt2G<T> {
    pub fn new(fcutoff: f32) -> Self {
        Pt2G { coef: Pt2::new(fcutoff), input: T::default(), output: T::default(), old: T::default(), very_old: T::default() }
    }
    pub fn tune(&mut self, f_cutoff: f32) {
        let (pa1, pa2) = (self.coef.a1(), self.coef.a2());
        self.coef.tune(f_cutoff);
        if !cfg!(feature = "mutant38") && (self.coef.a1() != pa1 || self.coef.a2() != pa2) {
            let v = self.output * (1.0f32 / (1.0f32 + self.coef.a1() + self.coef.a2()));
            self.old = v;
            self.very_old = v;
        }
    }
    pub fn settle(&mut self, present_input: T) {
        let tuning = 1.0f32 / (1.0f32 + self.coef.a1() + self.coef.a2());
        let v = present_input * tuning;
        self.old = v;
        self.very_old = v;
        self.input = present_input;
        self.output = present_input;
    }
    pub fn respond(&mut self, input: T) -> T {
        self.input = input;
        let x = input - self.old * self.coef.a1() - self.very_old * self.coef.a2();
        self.output = x * self.coef.b0() + self.old * self.coef.b1() + self.very_old * self.coef.b2();
        self.very_old = self.old;
        self.old = x;
        self.output
    }
    pub fn get_output(&self) -> T { self.output }
}

// ---------------------------------------------------------------- accumulating_averager<float3vector>

#[derive(Clone, Copy, Debug, Default)]
pub struct AccumulatingAveragerV3 {
    sum: Float3Vector,
    samples: u32,
}
impl AccumulatingAveragerV3 {
    pub fn new() -> Self { Self::default() }
    pub fn update(&mut self, input: Float3Vector) { self.sum = self.sum + input; self.samples += 1; }
    pub fn get_average(&self) -> Float3Vector {
        if self.samples == 0 { return Float3Vector::default(); }
        let tmp = 1.0f32 / self.samples as f32;
        self.sum * tmp
    }
    pub fn reset(&mut self, value: Float3Vector, count: u32) { self.sum = value * (count as f32); self.samples = count; }
}

// ---------------------------------------------------------------- soaring_flight_averager

#[derive(Clone, Copy, Debug)]
pub struct SoaringAverager<T: Val, const SOFT_TRANSITIONS: bool> {
    active_state: FlightState,
    averager: Pt2G<T>,
    present_output: T,
    sector_averages: [T; N_SECTORS],
    sector_sample_count: [u32; N_SECTORS],
    old_sector: u32,
}
impl<T: Val, const SOFT_TRANSITIONS: bool> SoaringAverager<T, SOFT_TRANSITIONS> {
    pub fn new(normalized_stop_frequency: f32) -> Self {
        SoaringAverager {
            active_state: FlightState::StraightFlight,
            averager: Pt2G::new(normalized_stop_frequency),
            present_output: T::default(),
            sector_averages: [T::default(); N_SECTORS],
            sector_sample_count: [0; N_SECTORS],
            old_sector: 0,
        }
    }
    pub fn tune(&mut self, f: f32) { self.averager.tune(f); }
    pub fn get_output(&self) -> T { self.present_output }
    pub fn update(&mut self, current_value: T, mut heading: f32, new_state: FlightState) {
        if heading < 0.0 { heading += PI_TIMES_2; }
        self.averager.respond(current_value);
        match self.active_state {
            FlightState::StraightFlight => {
                if new_state == FlightState::Circling {
                    self.active_state = FlightState::Circling;
                    if SOFT_TRANSITIONS { let o = self.averager.get_output(); self.fill_recordings_with_value(o); } else { self.reset(current_value); }
                    self.record_input(current_value, heading);
                    self.present_output = self.get_boxcar_average();
                } else {
                    self.present_output = self.averager.get_output();
                }
            }
            _ => {
                // CIRCLING (TRANSITION ist unmoeglich und laeuft im Original in assert(0))
                if new_state == FlightState::StraightFlight {
                    self.active_state = FlightState::StraightFlight;
                    if SOFT_TRANSITIONS { let o = self.present_output; self.reset(o); } else { self.reset(current_value); }
                }
                self.record_input(current_value, heading);
                if SOFT_TRANSITIONS {
                    if self.circle_completed() { self.present_output = self.get_boxcar_average(); }
                } else {
                    self.present_output = self.get_boxcar_average();
                }
            }
        }
    }
    fn record_input(&mut self, current_value: T, heading: f32) {
        let index = Self::find_sector_index(heading);
        if self.old_sector != index as u32 {
            self.old_sector = index as u32;
            if self.sector_sample_count[index] > if cfg!(feature = "mutant35") { 0 } else { 1 } {
                self.sector_sample_count[index] = 0;
                self.sector_averages[index] = T::default();
            }
        }
        self.sector_averages[index] = self.sector_averages[index] + current_value;
        self.sector_sample_count[index] += 1;
    }
    pub fn reset(&mut self, value: T) {
        self.averager.settle(value);
        for i in 0..N_SECTORS { self.sector_averages[i] = T::default(); self.sector_sample_count[i] = 0; }
        self.present_output = value;
    }
    pub fn circle_completed(&self) -> bool {
        for i in 0..N_SECTORS { if self.sector_sample_count[i] == 0 { return false; } }
        true
    }
    pub fn relax(&mut self) { self.averager.settle(T::default()); }
    fn get_boxcar_average(&self) -> T {
        let mut average = T::default();
        let mut used = 0u32;
        for index in 0..N_SECTORS {
            if self.sector_sample_count[index] > 0 {
                average = average + self.sector_averages[index] * (1.0f32 / self.sector_sample_count[index] as f32);
                used += 1;
            }
        }
        if used == 0 { T::default() } else { average * (1.0f32 / used as f32) }
    }
    fn find_sector_index(heading: f32) -> usize {
        let mut retv = (heading * ONE_DIV_2PI * N_SECTORS as f32) as u32 as usize;
        if retv >= N_SECTORS { retv = N_SECTORS - 1; }
        retv
    }
    fn fill_recordings_with_value(&mut self, value: T) {
        for i in 0..N_SECTORS { self.sector_averages[i] = value; self.sector_sample_count[i] = 1; }
    }
}

// ---------------------------------------------------------------- wind_observer

/// Was `wind_oberserver_t` vom AHRS braucht
#[derive(Clone, Copy, Debug)]
pub struct AhrsView {
    pub circling_state: FlightState,
    pub yaw: f32,
    pub body2nav: Matrix3,
}

#[derive(Clone, Copy, Debug)]
pub struct WindObserver {
    wind_resampler_100_10hz: Pt2G<Float3Vector>,
    instant_wind_averager: Pt2G<Float3Vector>,
    wind_average_observer: SoaringAverager<Float3Vector, true>,
    relative_wind_observer: SoaringAverager<Float3Vector, true>,
    corrected_wind_averager: Pt2G<Float3Vector>,
    circling_wind_averager: AccumulatingAveragerV3,
    circling_state: FlightState,
    old_circling_state: FlightState,
    wind_correction_nav: Float3Vector,
}
fn slow_arg(mean_wind_tc: f32, times10: bool) -> f32 {
    let t = time_constant(mean_wind_tc, 0.0);
    if t < 0.25 { if times10 { t * 10.0 } else { t } } else { SLOW_SAMPLING_TIME / t }
}
impl WindObserver {
    /// `wind_tc` / `mean_wind_tc`: Konfigurationswerte WIND_TC und MEAN_WIND_TC (Rohwerte)
    pub fn new(wind_average_tc: f32, wind_tc: f32, mean_wind_tc: f32) -> Self {
        let mut m = core::mem::MaybeUninit::<Self>::uninit();
        // SAFETY: init_at schreibt alle Felder
        unsafe { Self::init_at(m.as_mut_ptr(), wind_average_tc, wind_tc, mean_wind_tc); m.assume_init() }
    }
    /// Wie `new`, aber feldweise direkt im Zielspeicher (kleinere Stack-Rahmen auf dem Chip).
    /// # Safety
    /// `p` muss auf beschreibbaren, ausgerichteten Speicher fuer ein `WindObserver` zeigen.
    pub unsafe fn init_at(p: *mut Self, wind_average_tc: f32, wind_tc: f32, mean_wind_tc: f32) {
        use core::ptr::addr_of_mut as f;
        let tw = time_constant(wind_tc, 0.0);
        let slow = slow_arg(mean_wind_tc, true);
        #[inline(never)] unsafe fn w<T>(d: *mut T, g: impl FnOnce() -> T) { d.write(g()) }
        w(f!((*p).wind_resampler_100_10hz), || Pt2G::new(0.04));
        w(f!((*p).instant_wind_averager), || Pt2G::new(if tw < 0.25 { tw } else { FAST_SAMPLING_TIME / tw }));
        w(f!((*p).wind_average_observer), || SoaringAverager::new(wind_average_tc));
        w(f!((*p).relative_wind_observer), || SoaringAverager::new(slow));
        w(f!((*p).corrected_wind_averager), || Pt2G::new(slow));
        w(f!((*p).circling_wind_averager), || AccumulatingAveragerV3::new());
        f!((*p).circling_state).write(FlightState::StraightFlight);
        f!((*p).old_circling_state).write(FlightState::StraightFlight);
        f!((*p).wind_correction_nav).write(Float3Vector::default());
    }
    pub fn tune(&mut self, wind_tc: f32, mean_wind_tc: f32) {
        let tw = time_constant(wind_tc, 0.0);
        self.instant_wind_averager.tune(if tw < 0.25 { tw } else { FAST_SAMPLING_TIME / tw });
        self.wind_average_observer.tune(slow_arg(mean_wind_tc, false));
        self.relative_wind_observer.tune(slow_arg(mean_wind_tc, true));
        self.corrected_wind_averager.tune(slow_arg(mean_wind_tc, true));
    }
    pub fn get_instant_value(&self) -> Float3Vector {
        if self.circling_state != FlightState::StraightFlight { self.wind_average_observer.get_output() } else { self.instant_wind_averager.get_output() }
    }
    pub fn get_average_value(&self) -> Float3Vector {
        if self.circling_state == FlightState::Circling { self.circling_wind_averager.get_average() } else { self.wind_average_observer.get_output() }
    }
    pub fn process_at_100hz(&mut self, instant_wind: Float3Vector) {
        let calm = instant_wind.abs() < NEGLECTABLE_WIND;
        if calm && self.wind_resampler_100_10hz.get_output().abs() < NEGLECTABLE_WIND {
            self.wind_resampler_100_10hz.settle(Float3Vector::default());
        } else {
            self.wind_resampler_100_10hz.respond(instant_wind);
        }
        if calm && self.instant_wind_averager.get_output().abs() < NEGLECTABLE_WIND {
            self.instant_wind_averager.settle(Float3Vector::default());
        } else {
            self.instant_wind_averager.respond(instant_wind);
        }
    }
    pub fn process_at_10hz(&mut self, ahrs: &AhrsView) {
        self.circling_state = ahrs.circling_state;
        let instant_wind = self.wind_resampler_100_10hz.get_output();
        if self.wind_average_observer.get_output().abs() < NEGLECTABLE_WIND && instant_wind.abs() < NEGLECTABLE_WIND {
            self.wind_average_observer.relax();
        } else {
            self.wind_average_observer.update(instant_wind, ahrs.yaw, self.circling_state);
        }
        let relative_wind_nav = self.wind_resampler_100_10hz.get_output() - self.wind_average_observer.get_output();
        let relative_wind_body = ahrs.body2nav.reverse_map(&relative_wind_nav);
        if !cfg!(feature = "mutant39") && self.circling_state == FlightState::StraightFlight && self.old_circling_state == FlightState::Transition {
            self.relative_wind_observer.reset(Float3Vector::default());
        }
        if self.circling_state == FlightState::Circling {
            if self.old_circling_state != FlightState::Circling {
                self.circling_wind_averager.reset(self.wind_average_observer.get_output(), 100);
                self.corrected_wind_averager.settle(self.wind_average_observer.get_output());
                self.relative_wind_observer.reset(Float3Vector::default());
            } else {
                self.relative_wind_observer.update(relative_wind_body, ahrs.yaw, ahrs.circling_state);
                self.wind_correction_nav = ahrs.body2nav.mul_vec(&self.relative_wind_observer.get_output());
                self.wind_correction_nav[DOWN] = 0.0;
                self.corrected_wind_averager.respond(self.wind_resampler_100_10hz.get_output() - self.wind_correction_nav);
                self.circling_wind_averager.update(self.wind_resampler_100_10hz.get_output() - self.wind_correction_nav);
            }
        }
        self.old_circling_state = self.circling_state;
    }
    pub fn get_measurement(&self) -> Float3Vector { self.wind_resampler_100_10hz.get_output() }
    pub fn get_crosswind(&self) -> f32 { self.relative_wind_observer.get_output()[RIGHT] }
    pub fn get_headwind(&self) -> f32 { self.relative_wind_observer.get_output()[FRONT] }
    pub fn get_corrected_wind(&self) -> Float3Vector { self.corrected_wind_averager.get_output() }
    pub fn get_speed_compensator_wind(&self) -> Float3Vector { self.wind_average_observer.get_output() }
}

// ---------------------------------------------------------------- airborne_detector

#[derive(Clone, Copy, Debug, Default)]
pub struct AirborneDetector {
    just_landed: bool,
    airborne_counter: u32,
}
impl AirborneDetector {
    const LEVEL: u32 = if cfg!(feature = "mutant36") { 199 } else { 200 }; // 20 s @ 10 Hz
    pub fn new() -> Self { Self::default() }
    pub fn report_to_be_airborne(&mut self, criteria_fulfilled: u32) {
        if criteria_fulfilled >= 3 {
            if self.airborne_counter < Self::LEVEL { self.airborne_counter += 1; }
        } else if criteria_fulfilled == 0 {
            if self.airborne_counter > 0 {
                self.airborne_counter -= 1;
                if self.airborne_counter == 0 { self.just_landed = true; }
            }
        }
    }
    pub fn is_airborne(&self) -> bool { self.airborne_counter > 0 }
    pub fn airborne_counter(&self) -> u32 { self.airborne_counter }
    pub fn detect_just_landed(&mut self) -> bool {
        if self.just_landed { self.just_landed = false; self.airborne_counter = 0; return true; }
        false
    }
}

// ---------------------------------------------------------------- linear_least_square_fit<double> und gyro_gain_adjust

#[derive(Clone, Copy, Debug, Default)]
pub struct LinearLeastSquareFitF64 {
    sum_x: f64,
    sum_y: f64,
    sum_xx: f64,
    sum_yy: f64,
    sum_xy: f64,
    n: f64,
}
pub struct LlsfResult { pub y_offset: f64, pub slope: f64, pub variance_offset: f64, pub variance_slope: f64 }
impl LinearLeastSquareFitF64 {
    pub fn add_value(&mut self, x: f64, y: f64) {
        self.sum_x += x;
        self.sum_xx += x * x;
        self.sum_y += y;
        self.sum_yy += y * y;
        self.sum_xy += x * y;
        self.n += 1.0;
    }
    pub fn reset(&mut self) { *self = Self::default(); }
    pub fn evaluate(&self) -> Option<LlsfResult> {
        if self.n < 3.0 { return None; }
        let inv_n = 1.0f64 / self.n;
        let x_mean = self.sum_x * inv_n;
        let qx = self.sum_xx - inv_n * self.sum_x * self.sum_x;
        if qx < 1.0 { return None; } // LEAST_SQUARE_FIT_MIN_X_AC_POWER
        let inv_qx = 1.0f64 / qx;
        let qy = self.sum_yy - inv_n * self.sum_y * self.sum_y;
        let qxy = self.sum_xy - inv_n * self.sum_x * self.sum_y;
        let vyx = (qy - qxy * qxy / qx) / (self.n - 2.0);
        let b = qxy * inv_qx;
        let a = self.sum_y * inv_n - b * x_mean;
        Some(LlsfResult { y_offset: a, slope: b, variance_offset: vyx * (inv_n + (x_mean * x_mean) * inv_qx), variance_slope: vyx * inv_qx })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GyroGainAdjust {
    samples_right: u32,
    samples_left: u32,
    llsf: LinearLeastSquareFitF64,
    fine_tuned_gain: f64,
    fine_tuned_gain_valid: bool,
}
impl GyroGainAdjust {
    pub const MIN_SAMPLES: u32 = if cfg!(feature = "mutant37") { 5999 } else { 6000 };
    pub fn new() -> Self {
        GyroGainAdjust { samples_right: 0, samples_left: 0, llsf: LinearLeastSquareFitF64::default(), fine_tuned_gain: 1.0, fine_tuned_gain_valid: false }
    }
    pub fn learn(&mut self, value: f64, correction: f64) {
        if value > 0.0 { self.samples_right += 1; } else { self.samples_left += 1; }
        self.llsf.add_value(value, correction);
    }
    pub fn calculate(&mut self) -> bool {
        if self.samples_right < Self::MIN_SAMPLES || self.samples_left < Self::MIN_SAMPLES { return false; }
        let result = match self.llsf.evaluate() { Some(r) => r, None => return false };
        self.samples_right = 0;
        self.samples_left = 0;
        self.llsf.reset();
        self.fine_tuned_gain = result.slope + 1.0f32 as f64;
        self.fine_tuned_gain_valid = true;
        true
    }
    pub fn samples_right(&self) -> u32 { self.samples_right }
    pub fn samples_left(&self) -> u32 { self.samples_left }
    pub fn update_gain(&self, gain: &mut f64) -> bool {
        if self.fine_tuned_gain_valid { *gain = self.fine_tuned_gain; }
        self.fine_tuned_gain_valid
    }
}
