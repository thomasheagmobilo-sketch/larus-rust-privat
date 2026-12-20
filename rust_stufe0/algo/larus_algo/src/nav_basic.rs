//! NAV_Algorithms, Teil 1: atmosphere, air_density_observer, KalmanVario, KalmanVario_PVA,
//! Kalman_V_A_observer, Kalman_V_A_Aoff_observer, variometer. `no_std`, ohne alloc.
//! Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//! Rechenreihenfolge 1:1 wie im C++-Original; `fm` = a*b+c (Feature `fma`: einfach gerundet wie GCC auf dem Cortex-M4F).

use crate::cmsis::fm;
use crate::filters::{Differentiator, HpLpFusion, LinearLeastSquareFit, Pt2, Trigger};
use crate::fmath;
use crate::vector::Float3Vector;

pub const GRAVITY: f32 = 9.81;
pub const ONE_DIV_BY_GRAVITY_TIMES_2: f32 = 0.0509684;
pub const RECIP_GRAVITY: f32 = 0.1019368;
pub const FAST_SAMPLING_TIME: f32 = 0.01;
pub const SPEED_COMPENSATION_FUSIONER_FEEDBACK: f32 = 0.9995;
pub const GNSS_FIX_EVALUATION_DELAY: u32 = 200;
pub const GNSS_FIX_USAGE_DELAY: u32 = 1000;
pub const NORTH: usize = 0;
pub const EAST: usize = 1;
pub const DOWN: usize = 2;

// ---------------------------------------------------------------- Kalman-Filter

const TA: f32 = 0.01;
const TA_S_2: f32 = TA * TA / 2.0;

#[derive(Clone, Copy, Debug)]
pub struct KalmanVario {
    pub x: [f32; 4],
}
impl KalmanVario {
    const GAIN: [[f32; 2]; 4] = [
        [0.022706480781195, 0.000238300640696],
        [0.026080120255934, if cfg!(feature = "mutant16") { 0.0085572 } else { 0.008557096024865 }],
        [0.012200483136450, 0.282217429952530],
        [-0.011857330213848, 0.000264240373951],
    ];
    pub fn new(x: f32, v: f32, a: f32, a_offset: f32) -> Self { KalmanVario { x: [x, v, a, a_offset] } }
    pub fn reset(&mut self, altitude: f32, acceleration_offset: f32) { self.x = [altitude, 0.0, 0.0, acceleration_offset]; }
    pub fn update(&mut self, altitude: f32, acceleration: f32) -> f32 {
        let x = &mut self.x;
        let x_est_0 = fm(TA_S_2, x[2], fm(TA, x[1], x[0]));
        let x_est_1 = fm(TA, x[2], x[1]);
        let x_est_2 = x[2];
        let x_est_3 = x[3];
        let innovation_x = altitude - x_est_0;
        let innovation_a = acceleration - x_est_2 - x_est_3;
        let g = &Self::GAIN;
        x[0] = fm(g[0][1], innovation_a, fm(g[0][0], innovation_x, x_est_0));
        x[1] = fm(g[1][1], innovation_a, fm(g[1][0], innovation_x, x_est_1));
        x[2] = fm(g[2][1], innovation_a, fm(g[2][0], innovation_x, x_est_2));
        x[3] = fm(g[3][1], innovation_a, fm(g[3][0], innovation_x, x_est_3));
        x[1]
    }
    /// index 0..=3 = Zustand, sonst Beschleunigung minus Offset
    pub fn get_x(&self, index: usize) -> f32 { if index <= 3 { self.x[index] } else { self.x[2] + self.x[3] } }
}

#[derive(Clone, Copy, Debug)]
pub struct KalmanVarioPva {
    pub x: [f32; 4],
}
impl KalmanVarioPva {
    pub const ALTITUDE: usize = 0;
    pub const VARIO: usize = 1;
    pub const ACCELERATION_OBSERVED: usize = 2;
    pub const ACCELERATION_OFFSET: usize = 3;
    const GAIN: [[f32; 3]; 4] = [
        [0.014624427147059, 0.008213518721222, -0.000020792258296],
        [0.018480417122749, 0.033924391681735, 0.006461499931904],
        [0.014990634309386, 0.067156008467552, 0.612880095929483],
        [-0.015011426567682, -0.064284230720039, 0.006830749781626],
    ];
    pub fn new(x: f32, v: f32, a: f32, a_offset: f32) -> Self { KalmanVarioPva { x: [x, v, a, a_offset] } }
    pub fn reset(&mut self, altitude: f32, acceleration_offset: f32) { self.x = [altitude, 0.0, 0.0, acceleration_offset]; }
    pub fn update(&mut self, altitude: f32, velocity: f32, acceleration: f32) -> f32 {
        let x = &mut self.x;
        let x_est_0 = fm(TA_S_2, x[2], fm(TA, x[1], x[0]));
        let x_est_1 = fm(TA, x[2], x[1]);
        let x_est_2 = x[2];
        let x_est_3 = x[3];
        let ix = altitude - x_est_0;
        let iv = velocity - x_est_1;
        let ia = acceleration - x_est_2 - x_est_3;
        let g = &Self::GAIN;
        x[0] = fm(g[0][2], ia, fm(g[0][1], iv, fm(g[0][0], ix, x_est_0)));
        x[1] = fm(g[1][2], ia, fm(g[1][1], iv, fm(g[1][0], ix, x_est_1)));
        x[2] = if cfg!(feature = "mutant20") { g[2][2] * ia + fm(g[2][1], iv, fm(g[2][0], ix, x_est_2)) } else { fm(g[2][2], ia, fm(g[2][1], iv, fm(g[2][0], ix, x_est_2))) };
        x[3] = fm(g[3][2], ia, fm(g[3][1], iv, fm(g[3][0], ix, x_est_3)));
        x[1]
    }
    pub fn get_x(&self, index: usize) -> f32 { if index <= 3 { self.x[index] } else { self.x[2] + self.x[3] } }
}

#[derive(Clone, Copy, Debug)]
pub struct KalmanVAObserver {
    pub x: [f32; 2],
}
impl KalmanVAObserver {
    const GAIN: [[f32; 2]; 2] = [[0.002460426151335, 0.008147862943514], [0.000527203519767, 0.011290372131367]];
    pub fn new(v: f32, a: f32) -> Self { KalmanVAObserver { x: [v, a] } }
    pub fn update(&mut self, velocity: f32, acceleration: f32) -> f32 {
        let x = &mut self.x;
        let x_est_0 = fm(TA, x[1], x[0]);
        let x_est_1 = x[1];
        let iv = velocity - x_est_0;
        let ia = acceleration - x_est_1;
        let g = &Self::GAIN;
        x[0] = fm(g[0][1], ia, fm(g[0][0], iv, x_est_0));
        x[1] = fm(g[1][1], ia, fm(g[1][0], iv, x_est_1));
        x[1]
    }
    pub fn get_x(&self, index: usize) -> f32 { self.x[index] }
}

#[derive(Clone, Copy, Debug)]
pub struct KalmanVAAoffObserver {
    pub x: [f32; 3],
}
impl KalmanVAAoffObserver {
    pub const VELOCITY: usize = 0;
    pub const ACCELERATION: usize = 1;
    pub const ACCELERATION_OFFSET: usize = 2;
    const GAIN: [[f32; 2]; 3] = [[0.045525746461218, 0.005179336297606], [0.102816402740272, 0.906791781469036], [-0.097637066442666, 0.001591461803718]];
    pub fn new(v: f32, a: f32) -> Self { KalmanVAAoffObserver { x: [v, a, 0.0] } }
    pub fn reset(&mut self, velocity: f32) { self.x[0] = velocity; self.x[1] = 0.0; }
    pub fn update(&mut self, velocity: f32, acceleration: f32) {
        let x = &mut self.x;
        let x_est_0 = fm(TA, x[1], x[0]);
        let x_est_1 = x[1];
        let x_est_2 = x[2];
        let iv = velocity - x_est_0;
        let ia = acceleration - x_est_1 - x_est_2;
        let g = &Self::GAIN;
        x[0] = fm(g[0][1], ia, fm(g[0][0], iv, x_est_0));
        x[1] = fm(g[1][1], ia, fm(g[1][0], iv, x_est_1));
        x[2] = fm(g[2][1], ia, fm(g[2][0], iv, x_est_2));
    }
    pub fn get_x(&self, index: usize) -> f32 { self.x[index] }
}

// ---------------------------------------------------------------- Atmosphaere

/// time_constant() aus persistent_data.h
pub fn time_constant(value: f32, minimum: f32) -> f32 {
    if !(value >= minimum) { return minimum; }
    if value > 1000.0 { 1000.0 } else { value }
}

/// linear_least_square_fit<int64_t, double>: Summen in int64 (wie im Original, mit Ueberlauf-Umlauf), Auswertung in double
#[derive(Clone, Copy, Debug, Default)]
pub struct LsqI64 {
    pub sum_x: i64,
    sum_y: i64,
    sum_xx: i64,
    sum_yy: i64,
    sum_xy: i64,
    pub n: i64,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct LsqResult {
    pub y_offset: f64,
    pub slope: f64,
    pub variance_offset: f64,
    pub variance_slope: f64,
}
impl LsqI64 {
    pub fn add_value(&mut self, x: f32, y: f32) {
        // float -> int64_t (Abschneiden); Rust `as` saturiert, C++ waere ausserhalb des Bereichs undefiniert
        let (x, y) = (x as i64, y as i64);
        self.sum_x = self.sum_x.wrapping_add(x);
        self.sum_xx = self.sum_xx.wrapping_add(x.wrapping_mul(x));
        self.sum_y = self.sum_y.wrapping_add(y);
        self.sum_yy = self.sum_yy.wrapping_add(y.wrapping_mul(y));
        self.sum_xy = self.sum_xy.wrapping_add(x.wrapping_mul(y));
        self.n = self.n.wrapping_add(1);
    }
    pub fn reset(&mut self) { *self = Self::default(); }
    pub fn get_count(&self) -> u32 { self.n as u32 }
    /// sum_x / n ganzzahlig (wie `sum_x / n` mit sample_type int64_t)
    pub fn get_mean_x(&self) -> i64 { self.sum_x / self.n }
    pub fn evaluate(&self) -> Option<LsqResult> {
        if self.n < 3 { return None; }
        let n = self.n as f64;
        let inv_n: f64 = 1.0 / n;
        let x_mean = self.sum_x as f64 * inv_n;
        let qx = self.sum_xx as f64 - inv_n * self.sum_x as f64 * self.sum_x as f64;
        if qx < 1.0 { return None; }
        let inv_qx = 1.0 / qx;
        let qy = self.sum_yy as f64 - inv_n * self.sum_y as f64 * self.sum_y as f64;
        let qxy = self.sum_xy as f64 - inv_n * self.sum_x as f64 * self.sum_y as f64;
        // (n - TWO): int64_t - float rechnet in float
        let denom = (self.n as f32 - 2.0f32) as f64;
        let vyx = (qy - qxy * qxy / qx) / denom;
        let b = qxy * inv_qx;
        let a = self.sum_y as f64 * inv_n - b * x_mean;
        let variance_a = vyx * (inv_n + (x_mean * x_mean) * inv_qx);
        let variance_b = vyx * inv_qx;
        Some(LsqResult { y_offset: a, slope: b, variance_offset: variance_a, variance_slope: variance_b })
    }
}

const ALTITUDE_TRIGGER_HYSTERESIS: f32 = 50.0;
const MINIMUM_ALTITUDE_RANGE: f32 = 250.0;
const MAXIMUM_ALTITUDE_RANGE: f32 = 500.0;
const AIR_DENSITY_DECIMATION: u32 = 20;
const GROUND_WINDOW: u32 = 100;
const GROUND_ALTITUDE_BAND: f32 = 50.0;
const MIN_DENSITY_CORRECTION: f32 = 0.8;
const MAX_DENSITY_CORRECTION: f32 = 1.2;
const MAX_ALLOWED_SLOPE_VARIANCE: f64 = 1e-8;

#[derive(Clone, Copy, Debug)]
pub struct AirDataResult {
    pub density_correction: f32,
    pub density_slope: f32,
    pub density_offset: f32,
    pub qff: f32,
    pub valid: bool,
}
impl Default for AirDataResult {
    fn default() -> Self { AirDataResult { density_correction: 1.0, density_slope: 0.0, density_offset: 0.0, qff: 101325.0, valid: false } }
}

#[derive(Clone, Copy, Debug)]
pub struct AirDensityObserver {
    density_qff_calculator: LsqI64,
    recent_data: LsqI64,
    density_over_altitude_fit: LinearLeastSquareFit,
    min_altitude: f32,
    max_altitude: f32,
    altitude_trigger: Trigger,
    decimation_counter: u32,
    altitude_decimation_filter: Pt2,
    pressure_decimation_filter: Pt2,
    window_min: f32,
    window_max: f32,
}
impl AirDensityObserver {
    pub fn new() -> Self {
        AirDensityObserver {
            density_qff_calculator: LsqI64::default(),
            recent_data: LsqI64::default(),
            density_over_altitude_fit: LinearLeastSquareFit::new(),
            min_altitude: 10000.0,
            max_altitude: 0.0,
            altitude_trigger: Trigger::new(ALTITUDE_TRIGGER_HYSTERESIS),
            decimation_counter: 20,
            altitude_decimation_filter: Pt2::new(1.0 / AIR_DENSITY_DECIMATION as f32 * 0.25),
            pressure_decimation_filter: Pt2::new(1.0 / AIR_DENSITY_DECIMATION as f32 * 0.25),
            window_min: 0.0,
            window_max: 0.0,
        }
    }
    /// Innenzustand fuer den Pruefstand: min/max-Hoehe, Fenster, Dezimierungszaehler
    pub fn debug_state(&self) -> [f32; 5] {
        [self.min_altitude, self.max_altitude, self.window_min, self.window_max, self.decimation_counter as f32]
    }
    pub fn initialize(&mut self, altitude: f32) {
        self.altitude_trigger.initialize(altitude, true);
        self.min_altitude = altitude;
        self.max_altitude = altitude;
        self.density_qff_calculator.reset();
        self.recent_data.reset();
    }
    pub fn refresh_on_ground(&mut self, altitude: f32) {
        if self.recent_data.get_count() < GROUND_WINDOW { return; }
        if self.window_max - self.window_min < GROUND_ALTITUDE_BAND {
            self.density_qff_calculator = self.recent_data;
            self.min_altitude = self.window_min;
            self.max_altitude = self.window_max;
            self.altitude_trigger.initialize(altitude, true);
        }
        self.recent_data.reset();
    }
    pub fn feed_metering(&mut self, pressure: f32, gnss_altitude: f32) -> AirDataResult {
        let mut air_data = AirDataResult::default();
        self.pressure_decimation_filter.respond(pressure);
        self.altitude_decimation_filter.respond(gnss_altitude);
        self.decimation_counter = self.decimation_counter.wrapping_sub(1);
        if self.decimation_counter > 0 { return air_data; }
        self.decimation_counter = AIR_DENSITY_DECIMATION;

        self.density_qff_calculator.add_value(gnss_altitude * 100.0, pressure);
        if self.recent_data.get_count() == 0 {
            self.window_min = gnss_altitude;
            self.window_max = gnss_altitude;
        } else if gnss_altitude > self.window_max {
            self.window_max = gnss_altitude;
        } else if gnss_altitude < self.window_min {
            self.window_min = gnss_altitude;
        }
        self.recent_data.add_value(gnss_altitude * 100.0, pressure);
        if self.recent_data.get_count() >= 2 * GROUND_WINDOW { self.recent_data.reset(); }

        if self.min_altitude == 0.0 {
            self.min_altitude = gnss_altitude;
            self.max_altitude = gnss_altitude;
        }
        if gnss_altitude > self.max_altitude { self.max_altitude = gnss_altitude; }
        if gnss_altitude < self.min_altitude { self.min_altitude = gnss_altitude; }

        if (self.max_altitude - self.min_altitude) < MINIMUM_ALTITUDE_RANGE { return air_data; }

        if !self.altitude_trigger.process(gnss_altitude) && (self.max_altitude - self.min_altitude < MAXIMUM_ALTITUDE_RANGE) {
            return air_data;
        }
        if self.density_qff_calculator.get_count() < 100 { return air_data; }

        let result = match self.density_qff_calculator.evaluate() {
            Some(r) => r,
            None => { self.density_qff_calculator.reset(); return air_data; }
        };

        let measured_density = 100.0f32 * (result.slope as f32) * -RECIP_GRAVITY;
        if !((measured_density > 0.3) && (measured_density < 1.5)) {
            self.max_altitude = gnss_altitude;
            self.min_altitude = gnss_altitude;
            self.density_qff_calculator.reset();
            return air_data;
        }

        air_data.qff = result.y_offset as f32;
        let density = 100.0f32 * (result.slope as f32) * -RECIP_GRAVITY;

        let reference_altitude = if cfg!(feature = "mutant18") { (self.density_qff_calculator.sum_x as f64 / self.density_qff_calculator.n as f64) as f32 * 0.01f32 } else { self.density_qff_calculator.get_mean_x() as f32 * 0.01f32 };
        let std_density = fm(reference_altitude * reference_altitude, 0.000000003547494f32, -(0.000115412739613f32 * reference_altitude)) + 1.224096628212817f32;
        air_data.density_correction = density / std_density;

        if !((air_data.density_correction > MIN_DENSITY_CORRECTION) && (air_data.density_correction < MAX_DENSITY_CORRECTION)) {
            self.max_altitude = gnss_altitude;
            self.min_altitude = gnss_altitude;
            self.density_qff_calculator.reset();
            return air_data;
        }

        air_data.valid = true;

        let correction = air_data.density_correction;
        self.density_over_altitude_fit.add_value(reference_altitude, correction);
        if result.variance_slope < MAX_ALLOWED_SLOPE_VARIANCE * (0.333f32 as f64) {
            self.density_over_altitude_fit.add_value(reference_altitude, correction);
        }
        if self.density_over_altitude_fit.get_count() > 6 { self.density_over_altitude_fit.forget_older_data(); }
        if self.density_over_altitude_fit.get_count() > 2 {
            air_data.density_correction = self.density_over_altitude_fit.get_mean_y();
        }
        self.max_altitude = gnss_altitude;
        self.min_altitude = gnss_altitude;
        self.density_qff_calculator.reset();
        air_data
    }
}

/// atmosphere.h: 3.547494e-9*h*h - 1.15412739613e-4*h + 1.224096628212817, Reihenfolge ((c1*h)*h - c2*h) + c3
fn std_density_poly(h: f32) -> f32 {
    fm(0.000000003547494f32 * h, h, -(0.000115412739613f32 * h)) + 1.224096628212817f32
}

pub const RECIP_STD_DENSITY_TIMES_2: f32 = 1.632;
pub const GAS_CONST_DRY_AIR: f32 = 287.058;
pub const ONE_MINUS_RATIO_GAS_CONSTANTS: f32 = 0.378;
pub const CELSIUS_TO_KELVIN_OFFSET: f32 = 273.15;

#[derive(Clone, Copy, Debug)]
pub struct Atmosphere {
    pressure: f32,
    pub density_correction_factor: f32,
    pub density_offset: f32,
    pub density_slope: f32,
    extrapolated_sea_level_pressure: f32,
    pub air_density_observer: AirDensityObserver,
    gnss_altitude_based_density_available: bool,
    gnss_altitude_based_density: f32,
}
impl Atmosphere {
    pub fn new(p_abs: f32) -> Self {
        Atmosphere {
            pressure: p_abs,
            density_correction_factor: 1.0,
            density_offset: 0.0,
            density_slope: 0.0,
            extrapolated_sea_level_pressure: 101325.0,
            air_density_observer: AirDensityObserver::new(),
            gnss_altitude_based_density_available: false,
            gnss_altitude_based_density: 1.2255,
        }
    }
    pub fn update_density(&mut self, gnss_altitude: f32, valid: bool) {
        if valid {
            if self.density_offset != 0.0 {
                self.gnss_altitude_based_density = fm(self.density_slope, gnss_altitude, self.density_offset);
            } else {
                self.gnss_altitude_based_density = self.get_std_density(gnss_altitude) * self.density_correction_factor;
            }
            if !(self.gnss_altitude_based_density > 0.3) {
                self.gnss_altitude_based_density = 0.3;
            } else if self.gnss_altitude_based_density > 1.5 {
                self.gnss_altitude_based_density = if cfg!(feature = "mutant22") { 1.51 } else { 1.5 };
            }
            self.gnss_altitude_based_density_available = true;
        } else {
            self.gnss_altitude_based_density_available = false;
        }
    }
    pub fn initialize(&mut self, altitude: f32) { self.air_density_observer.initialize(altitude); }
    pub fn refresh_density_metering_on_ground(&mut self, altitude: f32) { self.air_density_observer.refresh_on_ground(altitude); }
    pub fn set_pressure(&mut self, p: f32) { self.pressure = p; }
    pub fn get_pressure(&self) -> f32 { self.pressure }
    pub fn get_std_density(&self, gnss_altitude: f32) -> f32 { std_density_poly(gnss_altitude) }
    pub fn get_pressure_density(&self, static_pressure: f32) -> f32 { fm(1.0496346613e-5f32, static_pressure, 0.1671546011f32) }
    pub fn get_tas_from_ias_by_pressure(&self, ias: f32) -> f32 { ias * fmath::sqrt(1.225f32 / self.get_pressure_density(self.pressure)) }
    pub fn get_density(&self) -> f32 {
        if self.gnss_altitude_based_density_available {
            self.gnss_altitude_based_density
        } else {
            fm(1.0496346613e-5f32, self.pressure, 0.1671546011f32) * self.density_correction_factor
        }
    }
    pub fn get_negative_pressure_altitude(&self) -> f32 {
        let p = if self.pressure > 1000.0 { self.pressure } else { 1000.0 };
        44330.77f32 * (fmath::pow(p / 101325.0f32, if cfg!(feature = "mutant19") { 0.1902633f32 } else { 0.1902632f32 }) - 1.0f32)
    }
    pub fn get_tas_from_dynamic_pressure(&self, dynamic_pressure: f32) -> f32 { fmath::sqrt(2.0f32 * dynamic_pressure / self.get_density()) }
    pub fn get_ias_from_dynamic_pressure(&self, dynamic_pressure: f32) -> f32 { fmath::sqrt(dynamic_pressure * RECIP_STD_DENSITY_TIMES_2) }
    pub fn get_qff(&self) -> f32 { self.extrapolated_sea_level_pressure }
    /// liefert true, wenn `signal_logger_event` im Original gerufen wuerde (0x200 bzw. 0x100)
    pub fn air_density_metering(&mut self, pressure: f32, msl_altitude: f32) -> u32 {
        let result = self.air_density_observer.feed_metering(pressure, msl_altitude);
        if result.valid {
            if result.density_slope != 0.0 {
                self.density_offset = result.density_offset;
                self.density_slope = result.density_slope;
                return 0x200;
            } else {
                self.density_offset = 0.0;
                self.density_correction_factor = result.density_correction;
                return 0x100;
            }
        }
        0
    }

    // ---- private Funktionen (Feuchte-Dichte), im Original ungenutzt, hier mitgeprueft
    pub fn calculate_saturation_vapor_pressure(temp: f32) -> f32 {
        const R1: f32 = 223.15;
        const R2: f32 = 273.16;
        const RE: f32 = 333.15;
        const S: [[f32; 6]; 2] = [
            [24.8925, 2.6766, 0.1327, 0.0040, 8.1294e-5, 1.1624e-6],
            [3.3640e3, 198.8920, 5.1247, 0.0741, 6.364e-4, 3.0197e-6],
        ];
        const A: [f32; 2] = [239.15, 299.15];
        let poly = |k: usize| -> f32 {
            let d = temp - A[k];
            let s = &S[k];
            // s0 + s1*d + s2*d^2 + s3*d^3 + s4*d^4 + s5*d^5 mit POT_n(x) als ausgeschriebene Produkte
            let d2 = d * d;
            let d3 = d * d * d;
            let d4 = d * d * d * d;
            let d5 = d * d * d * d * d;
            fm(s[5], d5, fm(s[4], d4, fm(s[3], d3, fm(s[2], d2, fm(s[1], d, s[0])))))
        };
        if R1 <= temp && temp < R2 { return poly(0); }
        else if R2 <= temp && temp <= RE { return poly(1); }
        0.0
    }
    pub fn calculate_gas_constant_hum_air(humidity: f32, pressure: f32, temperature: f32) -> f32 {
        let sat = Self::calculate_saturation_vapor_pressure(temperature);
        let q = humidity * sat / pressure;
        // 1 - q*0.378: GCC fusiert die Multiplikation in die Subtraktion (vfms), `var1` bleibt nicht einzeln gerundet
        GAS_CONST_DRY_AIR / fm(-q, ONE_MINUS_RATIO_GAS_CONSTANTS, 1.0f32)
    }
    pub fn calculate_air_density(humidity: f32, pressure: f32, temperature: f32) -> f32 {
        let abs_temp = fm(temperature, 100.0f32, CELSIUS_TO_KELVIN_OFFSET);
        let gas = Self::calculate_gas_constant_hum_air(humidity * 1000.0f32, pressure, abs_temp);
        pressure / gas / temperature
    }
}

// ---------------------------------------------------------------- Variometer

#[derive(Clone, Copy, Debug)]
pub struct Variometer {
    pub vario_averager_pressure: Pt2,
    pub vario_averager_gnss: Pt2,
    pub kinetic_energy_differentiator: Differentiator,
    pub previous_tas: f32,
    pub kalman_vario_gnss: KalmanVarioPva,
    pub specific_energy_differentiator: Differentiator,
    pub pressure_vario_differentiator: Differentiator,
    pub kalman_v_a_observer_n: KalmanVAAoffObserver,
    pub kalman_v_a_observer_e: KalmanVAAoffObserver,
    pub gnss_ins_speedcomp_fusioner: HpLpFusion,
    pub gnss_availability_counter: u32,
    pub speed_compensation_ins_gnss_1: f32,
    pub speed_compensation_kalman_2: f32,
    pub speed_compensation_energy_3: f32,
    pub speed_compensation_projected_4: f32,
}
impl Variometer {
    /// `vario_p_tc`/`vario_tc`: Werte aus `configuration(VARIO_P_TC)` bzw. `(VARIO_TC)`
    pub fn new(vario_p_tc: f32, vario_tc: f32) -> Self {
        Variometer {
            vario_averager_pressure: Pt2::new(FAST_SAMPLING_TIME / time_constant(vario_p_tc, 0.1)),
            vario_averager_gnss: Pt2::new(FAST_SAMPLING_TIME / time_constant(vario_tc, 0.1)),
            kinetic_energy_differentiator: Differentiator::new(1.0, FAST_SAMPLING_TIME, 0.0),
            previous_tas: 0.0,
            kalman_vario_gnss: KalmanVarioPva::new(0.0, 0.0, 0.0, -GRAVITY),
            specific_energy_differentiator: Differentiator::new(1.0, FAST_SAMPLING_TIME, 0.0),
            pressure_vario_differentiator: Differentiator::new(1.0, FAST_SAMPLING_TIME, 0.0),
            kalman_v_a_observer_n: KalmanVAAoffObserver::new(0.0, 0.0),
            kalman_v_a_observer_e: KalmanVAAoffObserver::new(0.0, 0.0),
            gnss_ins_speedcomp_fusioner: HpLpFusion::new(SPEED_COMPENSATION_FUSIONER_FEEDBACK),
            gnss_availability_counter: 0,
            speed_compensation_ins_gnss_1: 0.0,
            speed_compensation_kalman_2: 0.0,
            speed_compensation_energy_3: 0.0,
            speed_compensation_projected_4: 0.0,
        }
    }
    pub fn tune(&mut self, vario_p_tc: f32, vario_tc: f32) {
        self.vario_averager_pressure.tune(FAST_SAMPLING_TIME / time_constant(vario_p_tc, 0.1));
        self.vario_averager_gnss.tune(FAST_SAMPLING_TIME / time_constant(vario_tc, 0.1));
    }
    #[allow(clippy::too_many_arguments)]
    pub fn update_at_100hz(
        &mut self,
        gnss_velocity: &Float3Vector,
        ahrs_acceleration: &Float3Vector,
        heading_vector: &Float3Vector,
        gnss_negative_altitude: f32,
        negative_pressure_altitude: f32,
        tas: f32,
        wind: &Float3Vector,
        gnss_fix_available: bool,
    ) {
        if gnss_fix_available {
            if self.gnss_availability_counter < GNSS_FIX_USAGE_DELAY { self.gnss_availability_counter += 1; }
        } else {
            self.gnss_availability_counter = 0;
        }
        let vario_uncompensated_pressure = self.pressure_vario_differentiator.respond(negative_pressure_altitude);
        let kinetic_energy = tas * tas * ONE_DIV_BY_GRAVITY_TIMES_2;
        if (tas - self.previous_tas).abs() > if cfg!(feature = "mutant21") { 12.0 } else { 10.0 } { self.kinetic_energy_differentiator.initialize(kinetic_energy); }
        self.previous_tas = tas;
        let speed_compensation_ias = self.kinetic_energy_differentiator.respond(kinetic_energy);
        self.vario_averager_pressure.respond(speed_compensation_ias - vario_uncompensated_pressure);

        if self.gnss_availability_counter == GNSS_FIX_EVALUATION_DELAY {
            let off = self.kalman_vario_gnss.get_x(KalmanVarioPva::ACCELERATION_OFFSET);
            self.kalman_vario_gnss.reset(gnss_negative_altitude, off);
            let air_north = gnss_velocity[NORTH] - wind[NORTH];
            let air_east = gnss_velocity[EAST] - wind[EAST];
            self.kalman_v_a_observer_n.reset(air_north);
            self.kalman_v_a_observer_e.reset(air_east);
            let e = fm(gnss_velocity[DOWN], gnss_velocity[DOWN], fm(air_north, air_north, air_east * air_east));
            self.specific_energy_differentiator.initialize(e * ONE_DIV_BY_GRAVITY_TIMES_2);
            self.gnss_ins_speedcomp_fusioner.reset();
        }
        if (if cfg!(feature = "mutant17") { self.gnss_availability_counter >= GNSS_FIX_EVALUATION_DELAY } else { self.gnss_availability_counter > GNSS_FIX_EVALUATION_DELAY }) {
            self.kalman_vario_gnss.update(gnss_negative_altitude, gnss_velocity[DOWN], ahrs_acceleration[DOWN]);
            let mut acceleration = *ahrs_acceleration;
            acceleration[DOWN] = self.kalman_vario_gnss.get_x(KalmanVarioPva::ACCELERATION_OBSERVED);
            self.kalman_v_a_observer_n.update(gnss_velocity[NORTH] - wind[NORTH], ahrs_acceleration[NORTH]);
            self.kalman_v_a_observer_e.update(gnss_velocity[EAST] - wind[EAST], ahrs_acceleration[EAST]);
            let dn = gnss_velocity[NORTH] - wind[NORTH];
            let de = gnss_velocity[EAST] - wind[EAST];
            let specific_energy = fm(gnss_velocity[DOWN], gnss_velocity[DOWN], fm(dn, dn, de * de)) * ONE_DIV_BY_GRAVITY_TIMES_2;
            self.speed_compensation_ins_gnss_1 = (*gnss_velocity - *wind).scalar_multiply(&acceleration) * RECIP_GRAVITY;
            let (vn, an) = (self.kalman_v_a_observer_n.get_x(0), self.kalman_v_a_observer_n.get_x(1));
            let (ve, ae) = (self.kalman_v_a_observer_e.get_x(0), self.kalman_v_a_observer_e.get_x(1));
            let (vd, ad) = (self.kalman_vario_gnss.get_x(KalmanVarioPva::VARIO), self.kalman_vario_gnss.get_x(KalmanVarioPva::ACCELERATION_OBSERVED));
            self.speed_compensation_kalman_2 = fm(vd, ad, fm(vn, an, ve * ae)) * RECIP_GRAVITY;
            self.speed_compensation_energy_3 = self.specific_energy_differentiator.respond(specific_energy);
            let kalman_air_velocity = Float3Vector::new([vn, ve, vd]);
            let air_velocity_projected = kalman_air_velocity.scalar_multiply(heading_vector);
            acceleration[NORTH] = an;
            acceleration[EAST] = ae;
            acceleration[DOWN] = ad;
            let acceleration_projected = acceleration.scalar_multiply(heading_vector);
            self.speed_compensation_projected_4 = air_velocity_projected * acceleration_projected * RECIP_GRAVITY;
            self.gnss_ins_speedcomp_fusioner.respond(
                0.3333333f32 * (self.speed_compensation_ins_gnss_1 + self.speed_compensation_kalman_2 + self.speed_compensation_projected_4),
                self.speed_compensation_energy_3,
            );
            let v = self.kalman_vario_gnss.get_x(KalmanVarioPva::VARIO);
            self.vario_averager_gnss.respond(self.gnss_ins_speedcomp_fusioner.get_value() - v);
        }
    }
    pub fn reset(&mut self, pressure_negative_altitude: f32, gnss_negative_altitude: f32) {
        self.kalman_vario_gnss.reset(gnss_negative_altitude, -GRAVITY);
        self.pressure_vario_differentiator.initialize(pressure_negative_altitude);
    }
    pub fn get_speed_compensation(&self, index: u32) -> f32 {
        match index {
            0 => self.speed_compensation_ins_gnss_1,
            1 => self.speed_compensation_kalman_2,
            2 => self.speed_compensation_energy_3,
            _ => self.speed_compensation_projected_4,
        }
    }
    pub fn get_speed_compensation_ias(&self) -> f32 { self.pressure_vario_differentiator.get_value() }
    pub fn get_speed_compensation_gnss(&self) -> f32 { self.gnss_ins_speedcomp_fusioner.get_value() }
    pub fn get_vario_uncompensated_gnss(&self) -> f32 { -self.kalman_vario_gnss.get_x(KalmanVarioPva::VARIO) }
    pub fn get_vario_pressure(&self) -> f32 { self.vario_averager_pressure.get_output() }
    pub fn get_vario_gnss(&self) -> f32 { self.vario_averager_gnss.get_output() }
    pub fn gnss_altitude_is_current(&self) -> bool { self.gnss_availability_counter > GNSS_FIX_EVALUATION_DELAY }
    pub fn get_filtered_gnss_altitude(&self) -> f32 { -self.kalman_vario_gnss.get_x(KalmanVarioPva::ALTITUDE) }
    pub fn get_effective_vertical_acceleration(&self) -> f32 { self.kalman_vario_gnss.get_x(KalmanVarioPva::ACCELERATION_OBSERVED) }
    pub fn get_active_vario(&self) -> f32 {
        if self.gnss_availability_counter < GNSS_FIX_USAGE_DELAY { self.vario_averager_pressure.get_output() } else { self.vario_averager_gnss.get_output() }
    }
}
