//! Portierung der restlichen `Generic_Algorithms` (float-Fassungen): pt2, HP_LP_fusion, RingBuffer,
//! boxcar_averager, delay_line, differentiator, integrator, slope_limiter, accumulating_averager,
//! trigger, mean_and_variance_finder, RMS_rectifier, linear_least_square_fit.
//! Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung ebenfalls GPL-3.0-or-later, nur lokal.
//! Rechenreihenfolge 1:1 wie im C++ (inkl. double-Zwischenrechnung in pt2::tune). `fm` = a*b+c, mit
//! Feature `fma` einfach gerundet (so wie GCC beim Geraet kontrahiert, siehe cmsis.rs).
//! Nicht portiert: microphone_analysis.cpp/.h (Audio-Pfad, eigene Einheit), scoped_lock.h (Mutex, gehoert zur Plattform),
//! sowie die Instanziierungen mit Vektortyp (pt2<float3vector>, integrator<..., float3vector>, delay_line<float3vector>,
//! accumulating_averager<float3vector>) - nur float-Fassungen sind gegen C++ geprueft.

use crate::cmsis::fm;
use crate::fmath;

const M_PI: f64 = 3.14159265358979323846;
const B0: f64 = 0.292893218813452;
const B1: f64 = 0.585786437626905;
const B2: f64 = 0.292893218813452;
const A1: f32 = 0.0; // ZERO ist float
const A2: f64 = 0.171572875253810;
const DESIGN_FREQUENCY: f64 = 0.25;

#[derive(Clone, Copy, Debug)]
pub struct Pt2 {
    input: f32,
    output: f32,
    old: f32,
    very_old: f32,
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
}

impl Pt2 {
    pub fn new(fcutoff: f32) -> Self {
        let mut p = Pt2 { input: 0.0, output: 0.0, old: 0.0, very_old: 0.0, b0: 0.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0 };
        p.tune(fcutoff);
        p
    }

    pub fn tune(&mut self, mut f_cutoff: f32) {
        // Grenzen wie im Original (Konstanten als float: (basetype) 0.0001, 0.49)
        if !(f_cutoff >= 0.0001f64 as f32) {
            f_cutoff = 0.0001f64 as f32;
        } else if f_cutoff > 0.49f64 as f32 {
            f_cutoff = 0.49f64 as f32;
        }
        let previous_a1 = self.a1;
        let previous_a2 = self.a2;
        // SIN( M_PI * (DESIGN_FREQUENCY - f_cutoff)): double-Argument wird zu float
        let s1 = fmath::sin((M_PI * (DESIGN_FREQUENCY - f_cutoff as f64)) as f32);
        let s2 = fmath::sin((M_PI * (f_cutoff as f64 + DESIGN_FREQUENCY)) as f32);
        let mut delta: f32 = s1 / s2;
        let sq = delta * delta;
        let d = delta as f64;
        let a0x = ((A2 * sq as f64) - A1 as f64 + 1.0f32 as f64) as f32;
        let a1x = (-2.0f64 * d * A2 + ((sq + 1.0f32) * A1) as f64 - 2.0f64 * d) as f32;
        let a2x = ((A2 - (delta * A1) as f64) + sq as f64) as f32;
        let b0x = ((B2 * sq as f64) - B1 * d + B0) as f32;
        let b1x = ((-2.0f64 * d * B2 + (sq + 1.0f32) as f64 * B1) - 2.0f64 * d * B0) as f32;
        let b2x = ((B2 - d * B1) + sq as f64 * B0) as f32;
        self.a1 = a1x / a0x;
        self.a2 = a2x / a0x;
        self.b0 = b0x / a0x;
        self.b1 = b1x / a0x;
        self.b2 = b2x / a0x;
        delta = (1.0 + self.a1 + self.a2) / (self.b0 + self.b1 + self.b2);
        self.b0 *= delta;
        self.b1 *= delta;
        self.b2 *= delta;
        if self.a1 != previous_a1 || self.a2 != previous_a2 {
            let v = self.output * (1.0 / (1.0 + self.a1 + self.a2));
            self.old = v;
            self.very_old = v;
        }
    }

    pub fn settle(&mut self, present_input: f32) {
        let tuning = 1.0 / (1.0 + self.a1 + self.a2);
        let v = present_input * tuning;
        self.old = v;
        self.very_old = v;
        self.input = present_input;
        self.output = present_input;
    }

    pub fn respond(&mut self, input: f32) -> f32 {
        self.input = input;
        let x = fm(-self.very_old, self.a2, fm(-self.old, self.a1, input));
        self.output = fm(self.very_old, if cfg!(feature = "mutant8") { self.b1 } else { self.b2 }, fm(x, self.b0, self.old * self.b1));
        self.very_old = self.old;
        self.old = x;
        self.output
    }
    pub fn get_output(&self) -> f32 { self.output }
    pub fn get_last_input(&self) -> f32 { self.input }
    pub fn a1(&self) -> f32 { self.a1 }
    pub fn a2(&self) -> f32 { self.a2 }
    pub fn b0(&self) -> f32 { self.b0 }
    pub fn b1(&self) -> f32 { self.b1 }
    pub fn b2(&self) -> f32 { self.b2 }
}

#[derive(Clone, Copy, Debug)]
pub struct HpLpFusion {
    a1: f32,
    old_output: f32,
    old_hp_input: f32,
}
impl HpLpFusion {
    pub fn new(feedback_tap: f32) -> Self { HpLpFusion { a1: -feedback_tap, old_output: 0.0, old_hp_input: 0.0 } }
    pub fn respond(&mut self, hp: f32, lp: f32) {
        let a1 = self.a1;
        let new_output = fm(-self.old_output, a1, fm(self.old_hp_input, a1, fm(lp, 1.0 + a1, -(hp * a1))));
        self.old_hp_input = hp;
        self.old_output = new_output;
    }
    pub fn reset(&mut self) { self.old_output = 0.0; self.old_hp_input = 0.0; }
    pub fn get_value(&self) -> f32 { self.old_output }
}

#[derive(Clone, Copy, Debug)]
pub struct RingBuffer<const SIZE: usize> {
    pointer: u32,
    values: [f32; SIZE],
}
impl<const SIZE: usize> RingBuffer<SIZE> {
    pub fn new(initial: f32) -> Self { RingBuffer { pointer: 0, values: [initial; SIZE] } }
    fn map(&self, pos: u32) -> usize { (pos.wrapping_add(self.pointer) % SIZE as u32) as usize }
    fn mapback(&self, position: u32) -> usize {
        let mut index = self.pointer.wrapping_sub(position).wrapping_sub(1) as i32;
        if index < 0 { index += SIZE as i32; }
        index as u32 as usize
    }
    pub fn get_value_at(&self, p: u32) -> f32 { self.values[self.map(p)] }
    pub fn get_previous_at(&self, p: u32) -> f32 { self.values[self.mapback(p)] }
    pub fn push_value(&mut self, v: f32) {
        let i = self.map(0);
        self.values[i] = v;
        self.pointer += 1;
        if self.pointer >= SIZE as u32 { self.pointer = 0; }
    }
    pub fn set_all_values(&mut self, v: f32) {
        for i in 0..SIZE as u32 { let k = self.map(i); self.values[k] = v; }
    }
    pub fn get_size(&self) -> u32 { SIZE as u32 }
}

#[derive(Clone, Copy, Debug)]
pub struct BoxcarAverager<const LENGTH: usize> {
    storage: [f32; LENGTH],
    ptr: usize,
}
impl<const LENGTH: usize> BoxcarAverager<LENGTH> {
    pub fn new() -> Self { BoxcarAverager { storage: [0.0; LENGTH], ptr: 0 } }
    pub fn respond(&mut self, right: f32) -> f32 {
        self.storage[self.ptr] = right;
        self.ptr += 1;
        if self.ptr >= LENGTH { self.ptr = 0; }
        let mut average = 0.0f32;
        for i in 0..LENGTH { average += self.storage[i]; }
        average / LENGTH as f32
    }
}
impl<const LENGTH: usize> Default for BoxcarAverager<LENGTH> { fn default() -> Self { Self::new() } }

#[derive(Clone, Copy, Debug)]
pub struct DelayLine<const LENGTH: usize> {
    storage: [f32; LENGTH],
    ptr: usize,
    used_length: usize,
}
impl<const LENGTH: usize> DelayLine<LENGTH> {
    pub fn new() -> Self { DelayLine { storage: [0.0; LENGTH], ptr: 0, used_length: LENGTH } }
    pub fn respond(&mut self, right: f32) -> f32 {
        let retv = self.storage[self.ptr];
        self.storage[self.ptr] = right;
        self.ptr += 1;
        if self.ptr >= self.used_length { self.ptr = 0; }
        retv
    }
    pub fn set_used_length(&mut self, value: u32) { if value as usize <= LENGTH { self.used_length = value as usize; } }
    pub fn initialize(&mut self, value: f32) { for i in 0..self.used_length { self.storage[i] = value; } }
}
impl<const LENGTH: usize> Default for DelayLine<LENGTH> { fn default() -> Self { Self::new() } }

#[derive(Clone, Copy, Debug)]
pub struct Differentiator {
    time_constant: f32,
    old_value: f32,
    output: f32,
}
impl Differentiator {
    pub fn new(t_diff: f32, t_sampling: f32, init: f32) -> Self { Differentiator { time_constant: t_diff / t_sampling, old_value: init, output: 0.0 } }
    pub fn respond(&mut self, right: f32) -> f32 {
        self.output = (right - self.old_value) * self.time_constant;
        self.old_value = right;
        self.output
    }
    pub fn initialize(&mut self, right: f32) { self.old_value = right; }
    pub fn get_value(&self) -> f32 { self.output }
}

#[derive(Clone, Copy, Debug)]
pub struct Integrator {
    time_constant: f32,
    value: f32,
}
impl Integrator {
    pub fn new(t_integrator: f32, t_sampling: f32, init: f32) -> Self { Integrator { time_constant: t_sampling / t_integrator, value: init } }
    pub fn new_sampling_only(t_sampling: f32) -> Self { Integrator { time_constant: t_sampling, value: 0.0 } }
    pub fn response(&mut self, right: f32) -> f32 {
        self.value = fm(right, self.time_constant, self.value);
        self.value
    }
    pub fn get_value(&self) -> f32 { self.value }
    pub fn set_value(&mut self, v: f32) { self.value = v; }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SlopeLimiter {
    last_output: f32,
}
impl SlopeLimiter {
    pub fn new() -> Self { SlopeLimiter { last_output: 0.0 } }
    pub fn respond(&mut self, input: f32, max_step: f32) -> f32 {
        let retv = if input > self.last_output + max_step {
            self.last_output + max_step
        } else if input < self.last_output - max_step {
            self.last_output - max_step
        } else {
            input
        };
        self.last_output = retv;
        retv
    }
    pub fn set(&mut self, input: f32) { self.last_output = input; }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AccumulatingAverager {
    sum: f32,
    samples: u32,
}
impl AccumulatingAverager {
    pub fn new() -> Self { AccumulatingAverager { sum: 0.0, samples: 0 } }
    pub fn update(&mut self, input: f32) { self.sum += input; self.samples += 1; }
    pub fn get_average(&self) -> f32 {
        if self.samples == 0 { return 0.0; }
        let tmp = 1.0f32 / self.samples as f32;
        self.sum * tmp
    }
    pub fn reset(&mut self, value: f32, count: u32) { self.sum = value * count as f32; self.samples = count; }
}

#[derive(Clone, Copy, Debug)]
pub struct Trigger {
    hysteresis: f32,
    minimax: f32,
    going_up: bool,
}
impl Trigger {
    pub fn new(hysteresis: f32) -> Self { Trigger { hysteresis, minimax: 0.0, going_up: true } }
    pub fn initialize(&mut self, value: f32, going_up: bool) -> bool { self.minimax = value; self.going_up = going_up; true }
    pub fn process(&mut self, value: f32) -> bool {
        if self.going_up {
            if value > self.minimax {
                self.minimax = value;
            } else if (if cfg!(feature = "mutant9") { value <= self.minimax - self.hysteresis } else { value < self.minimax - self.hysteresis }) {
                self.minimax = value;
                self.going_up = false;
                return true;
            }
            false
        } else {
            if value < self.minimax {
                self.minimax = value;
            } else if value > self.minimax + self.hysteresis {
                self.minimax = value;
                self.going_up = true;
                return true;
            }
            false
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MeanAndVarianceFinder {
    sum: f32,
    square_sum: f32,
    samples: u32,
}
impl MeanAndVarianceFinder {
    pub fn new() -> Self { Self::default() }
    pub fn reset(&mut self) { *self = Self::default(); }
    pub fn feed(&mut self, value: f32) {
        self.sum += value;
        self.square_sum = fm(value, value, self.square_sum);
        self.samples += 1;
    }
    pub fn get_samples(&self) -> u32 { self.samples }
    pub fn get_mean(&self) -> f32 { self.sum / self.samples as f32 }
    pub fn get_variance(&self) -> f32 {
        let mean = self.sum / self.samples as f32;
        fm(-mean, mean, self.square_sum / self.samples as f32)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RmsRectifier {
    feed_forward: f32,
    accu: f32,
}
impl RmsRectifier {
    pub fn new(feed_forward: f32) -> Self { RmsRectifier { feed_forward, accu: 0.0 } }
    pub fn feed(&mut self, input: f32) {
        // Geraet: accu*(1-ff) + (in*in)*ff -> erstes Produkt in die Addition fusioniert
        self.accu = fm(self.accu, 1.0 - self.feed_forward, (input * input) * self.feed_forward);
    }
    pub fn get_output(&self) -> f32 { fmath::sqrt(self.accu) }
}

/// LEAST_SQUARE_FIT_MIN_X_AC_POWER (lib/NAV_Algorithms/NAV_tuning_parameters.h)
pub const LEAST_SQUARE_FIT_MIN_X_AC_POWER: f32 = 1.0;

#[derive(Clone, Copy, Debug, Default)]
pub struct LinearLeastSquareFit {
    sum_x: f32,
    sum_y: f32,
    sum_xx: f32,
    sum_yy: f32,
    sum_xy: f32,
    n: f32,
}
impl LinearLeastSquareFit {
    pub fn new() -> Self { Self::default() }
    pub fn add_value(&mut self, x: f32, y: f32) {
        self.sum_x += x;
        self.sum_xx = fm(x, x, self.sum_xx);
        self.sum_y += y;
        self.sum_yy = fm(y, y, self.sum_yy);
        self.sum_xy = fm(x, y, self.sum_xy);
        self.n += 1.0;
    }
    pub fn reset(&mut self) { *self = Self::default(); }
    pub fn forget_older_data(&mut self) {
        let factor = 0.5f32;
        self.sum_x *= factor;
        self.sum_xx *= factor;
        self.sum_y *= factor;
        self.sum_yy *= factor;
        self.sum_xy *= factor;
        self.n *= factor;
    }
    /// Rueckgabe (a, b, variance_a, variance_b) oder None (zu wenig Daten / x ohne Streuung)
    pub fn evaluate(&self) -> Option<(f32, f32, f32, f32)> {
        if self.n < if cfg!(feature = "mutant10") { 4.0 } else { 3.0 } { return None; }
        let inv_n = 1.0f32 / self.n;
        let _ = cfg!(feature = "mutant10");
        let x_mean = self.sum_x * inv_n;
        let inv_n_sx = inv_n * self.sum_x;
        let qx = fm(-inv_n_sx, self.sum_x, self.sum_xx);
        if qx < LEAST_SQUARE_FIT_MIN_X_AC_POWER { return None; }
        let inv_qx = 1.0f32 / qx;
        let inv_n_sy = inv_n * self.sum_y; // = sum_y*inv_n in `a` (gemeinsames Produkt, deshalb dort nicht fusioniert)
        let qy = fm(-inv_n_sy, self.sum_y, self.sum_yy);
        let qxy = fm(-inv_n_sx, self.sum_y, self.sum_xy);
        let vyx = (qy - qxy * qxy / qx) / (self.n - 2.0);
        let b = qxy * inv_qx;
        let a = fm(-b, x_mean, inv_n_sy);
        let variance_a = vyx * fm(x_mean * x_mean, inv_qx, inv_n);
        let variance_b = vyx * inv_qx;
        Some((a, b, variance_a, variance_b))
    }
    pub fn get_count(&self) -> u32 { self.n as u32 }
    pub fn get_mean_y(&self) -> f32 { self.sum_y / self.n }
    pub fn get_mean_x(&self) -> f32 { self.sum_x / self.n }
}
