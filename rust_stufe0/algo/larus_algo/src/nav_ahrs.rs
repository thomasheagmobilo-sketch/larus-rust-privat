//! NAV_Algorithms, Teil 2: AHRS (AHRS_type) und compass_calibrator_3D (calibrate/learn/Parameter; `calculate()` ist NICHT portiert).
//! `no_std`, ohne alloc. Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//! Rechenreihenfolge 1:1; `fm` = a*b+c (Feature `fma`: einfach gerundet wie GCC auf dem Cortex-M4F).

use crate::cmsis::fm;
use crate::euler::EulerAngle;
use crate::filters::{Differentiator, Pt2, RmsRectifier, SlopeLimiter};
use crate::fmath;
use crate::matrix::Matrix3;
use crate::nav_basic::{GRAVITY, RECIP_GRAVITY};
use crate::quaternion::Quaternion;
use crate::vector::Float3Vector;

pub const ROLL: usize = 0;
pub const PITCH: usize = 1;
pub const HEADING: usize = 2;
pub const FRONT: usize = 0;
pub const RIGHT: usize = 1;
pub const BOTTOM: usize = 2;
pub const NORTH: usize = 0;
pub const EAST: usize = 1;
pub const DOWN: usize = 2;

const M_PI_F: f32 = 3.14159265358979323846;
const P_GAIN: f32 = 0.03;
const BLIND_GAIN: f32 = 0.06;
const I_GAIN: f32 = 0.00006;
const H_GAIN: f32 = 38.0;
const M_H_GAIN: f32 = 6.0;
const CROSS_GAIN: f32 = 0.05;
const HIGH_TURN_RATE: f32 = 4.0 * M_PI_F / 180.0;
const LOW_TURN_RATE: f32 = 0.5 * M_PI_F / 180.0;
const CIRCLE_LIMIT: u32 = 10 * 100;
const ANGLE_F_BY_FS: f32 = 1.0 / 0.5 / 100.0;
const G_LOAD_F_BY_FS: f32 = 1.0 / 0.25 / 100.0;
const OMEGA_EARTH: f32 = 7.2921150e-5;
const MINIMUM_HORIZONTAL_ACCELERATION_AHRS: f32 = 1.5;
const MAX_EXPECTED_INDUCTION_SLOPE: f32 = 1.1;
const MAX_GNSS_DELAY: usize = 30;
const D_GNSS_GNSS_DELAY: u32 = 8;
const D_GNSS_HEADING_DELAY: u32 = 8;
const SINGLE_GNSS_DELAY: u32 = 30;

// ---------------------------------------------------------------- Verzoegerungsleitung fuer Vektoren

#[derive(Clone, Copy, Debug)]
pub struct DelayLineV3<const LENGTH: usize> {
    storage: [Float3Vector; LENGTH],
    ptr: usize,
    used_length: usize,
}
impl<const LENGTH: usize> DelayLineV3<LENGTH> {
    pub fn new() -> Self { DelayLineV3 { storage: [Float3Vector::default(); LENGTH], ptr: 0, used_length: LENGTH } }
    pub fn respond(&mut self, right: &Float3Vector) -> Float3Vector {
        let retv = self.storage[self.ptr];
        self.storage[self.ptr] = *right;
        self.ptr += 1;
        if self.ptr >= self.used_length { self.ptr = 0; }
        retv
    }
    pub fn set_used_length(&mut self, value: u32) { if value as usize <= LENGTH { self.used_length = value as usize; } }
}

// ---------------------------------------------------------------- compass_calibrator_3D

pub const AXES: usize = 3;
pub const PARAMETERS: usize = 4;
pub const OBSERVATIONS: usize = 40;
const INVALID: i32 = -1;
const RECIP_SECTOR_SIZE: f32 = OBSERVATIONS as f32 / M_PI_F / 2.0 / 2.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationStatus { Invalid, UsingOrientationDefaults, Initial, Regular }

#[derive(Clone, Copy, Debug)]
pub struct CompassCalibrator3D {
    pub buffer_used_for_calibration: i32,
    pub populated_sectors: u32,
    pub last_sector_collected: i32,
    pub calibration_status: CalibrationStatus,
    pub mag_disturbance_sum: f32,
    pub c: [[[f32; PARAMETERS]; AXES]; 2],
    pub observation_matrix: [[[f32; PARAMETERS]; OBSERVATIONS]; AXES],
    pub target_vector: [[f32; OBSERVATIONS]; AXES],
    pub heading_sector_error: [f32; OBSERVATIONS],
    /// true fuer external_compass_calibrator_3D (Feldeinheit 48 uT)
    pub is_external: bool,
}
impl CompassCalibrator3D {
    pub const EXTERNAL_FIELD_UNIT: u32 = 48;
    pub fn new_external() -> Self { let mut s = Self::new(); s.is_external = true; s }
    pub fn get_current_parameters(&self) -> Option<&[f32; 12]> {
        if self.buffer_used_for_calibration == INVALID { return None; }
        let b = self.buffer_used_for_calibration as usize;
        // SAFETY: [[f32;4];3] ist zusammenhaengend wie [f32;12]
        Some(unsafe { &*(self.c[b].as_ptr() as *const [f32; 12]) })
    }
    pub fn new() -> Self {
        let mut s = CompassCalibrator3D {
            buffer_used_for_calibration: INVALID,
            populated_sectors: 0,
            last_sector_collected: INVALID,
            calibration_status: CalibrationStatus::Invalid,
            mag_disturbance_sum: 0.0,
            c: [[[0.0; PARAMETERS]; AXES]; 2],
            observation_matrix: [[[0.0; PARAMETERS]; OBSERVATIONS]; AXES],
            target_vector: [[0.0; OBSERVATIONS]; AXES],
            heading_sector_error: [0.0; OBSERVATIONS],
            is_external: false,
        };
        s.start_learning();
        s
    }
    /// Initialisierung ohne grosses Temporaer (Aufruf aus statischen Konstruktoren mit kleinem Stack)
    pub fn init_in_place(&mut self, external: bool) {
        self.buffer_used_for_calibration = INVALID;
        self.calibration_status = CalibrationStatus::Invalid;
        for a in self.c.iter_mut() { for b in a.iter_mut() { for x in b.iter_mut() { *x = 0.0; } } }
        for a in self.observation_matrix.iter_mut() { for b in a.iter_mut() { for x in b.iter_mut() { *x = 0.0; } } }
        for a in self.target_vector.iter_mut() { for x in a.iter_mut() { *x = 0.0; } }
        self.is_external = external;
        self.start_learning();
    }
    pub fn start_learning(&mut self) {
        self.populated_sectors = 0;
        self.last_sector_collected = INVALID;
        self.mag_disturbance_sum = 0.0;
        for i in 0..OBSERVATIONS { self.heading_sector_error[i] = 1e20; }
    }
    pub fn is_measured(&self) -> bool { matches!(self.calibration_status, CalibrationStatus::Initial | CalibrationStatus::Regular) }
    pub fn available(&self) -> bool { self.buffer_used_for_calibration != INVALID }
    pub fn set_current_parameters(&mut self, source: &[f32; 12], using_orientation_defaults: bool) {
        self.calibration_status = if using_orientation_defaults { CalibrationStatus::UsingOrientationDefaults } else { CalibrationStatus::Initial };
        let next_buffer = if self.buffer_used_for_calibration != 0 { 0 } else { 1 };
        for i in 0..AXES * PARAMETERS { self.c[next_buffer][i / PARAMETERS][i % PARAMETERS] = source[i]; }
        self.buffer_used_for_calibration = next_buffer as i32;
    }
    pub fn learn(&mut self, observed: &Float3Vector, expected: &Float3Vector, mut present_heading: f32, turning_right: bool, error_margin: f32, mag_disturbance: f32) -> bool {
        if present_heading < 0.0 { present_heading += M_PI_F * 2.0; }
        let mut sector_index: i32 = if self.calibration_status == CalibrationStatus::UsingOrientationDefaults {
            (present_heading * RECIP_SECTOR_SIZE * 2.0) as u32 as i32
        } else {
            (if turning_right { OBSERVATIONS as i32 / 2 } else { 0 }) + (present_heading * RECIP_SECTOR_SIZE) as u32 as i32
        };
        sector_index = sector_index.clamp(0, OBSERVATIONS as i32 - 1);
        if self.last_sector_collected != INVALID && sector_index != self.last_sector_collected { return true; }
        let si = sector_index as usize;
        if self.heading_sector_error[si] < error_margin { return false; }
        if self.heading_sector_error[si] > 1e19 {
            self.populated_sectors += 1;
            self.mag_disturbance_sum += mag_disturbance;
        }
        self.heading_sector_error[si] = error_margin;
        for axis in 0..AXES {
            self.target_vector[axis][si] = expected[axis];
            self.observation_matrix[axis][si][0] = 1.0;
            self.observation_matrix[axis][si][1] = observed[0];
            self.observation_matrix[axis][si][2] = observed[1];
            self.observation_matrix[axis][si][3] = observed[2];
        }
        if self.last_sector_collected == INVALID && self.populated_sectors >= OBSERVATIONS as u32 { self.last_sector_collected = sector_index; }
        false
    }
    pub fn calibrate(&self, induction: &Float3Vector) -> Float3Vector {
        if self.calibration_status == CalibrationStatus::Invalid { return *induction; }
        let b = self.buffer_used_for_calibration as u32 as usize & 1; // wie unsigned b: gueltig ist nur 0 oder 1
        let mut retv = Float3Vector::default();
        for i in 0..AXES {
            let c = &self.c[b][i];
            retv[i] = fm(c[3], induction[2], fm(c[2], induction[1], fm(c[1], induction[0], c[0])));
        }
        retv
    }
}

// ---------------------------------------------------------------- AHRS

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightState { StraightFlight = 0, Transition = 1, Circling = 2, OnGround = 3 }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum HeadingType { Magnetic, DGnss }

/// Konfigurationswerte, die `AHRS_type` aus `configuration()` liest (Rohwerte)
#[derive(Clone, Copy, Debug)]
pub struct AhrsConfig {
    pub ant_slave_down: f32,
    pub ant_slave_right: f32,
    pub ant_baselength: f32,
    pub gnss_configuration: f32,
}

fn plausible_configuration(value: f32, minimum: f32, maximum: f32, replacement: f32) -> f32 {
    if value >= minimum && value <= maximum { value } else { replacement }
}
fn antenna_baselength(cfg: &AhrsConfig) -> f32 { if cfg.ant_baselength >= 0.5 { cfg.ant_baselength } else { 1.0 } }

fn sq3(a: f32, b: f32, c: f32) -> f32 { if cfg!(feature = "mutant28") { fm(c, c, fm(b, b, a * a)) } else { fm(c, c, fm(a, a, b * b)) } } // SQR(a)+SQR(b)+SQR(c)

/// Kalibrierer im Ahrs: normal als Wert; mit Feature `extcal` als Zeiger auf ein externes Objekt (Firmware: mag_calc-Region,
/// gemeinsam mit dem Rechen-Task), dadurch 5,4 kB weniger Navigator-Zustand
#[cfg(not(feature = "extcal"))] pub type CalField = CompassCalibrator3D;
#[cfg(not(feature = "extcal"))] fn cal_field(external: bool) -> CalField { if external { CompassCalibrator3D::new_external() } else { CompassCalibrator3D::new() } }
#[cfg(feature = "extcal")]
#[derive(Clone, Copy, Debug)]
pub struct CalField(pub *mut CompassCalibrator3D);
#[cfg(feature = "extcal")] fn cal_field(_external: bool) -> CalField { CalField(core::ptr::null_mut()) }
#[cfg(feature = "extcal")]
impl core::ops::Deref for CalField { type Target = CompassCalibrator3D; fn deref(&self) -> &CompassCalibrator3D { unsafe { &*self.0 } } }
#[cfg(feature = "extcal")]
impl core::ops::DerefMut for CalField { fn deref_mut(&mut self) -> &mut CompassCalibrator3D { unsafe { &mut *self.0 } } }

#[derive(Clone, Copy, Debug)]
pub struct Ahrs {
    ts: f32,
    ts_div_2: f32,
    pub attitude: Quaternion,
    pub gyro_integrator: Float3Vector,
    circling_counter: u32,
    pub circling_state: FlightState,
    heading_source: HeadingType,
    heading_source_changed: bool,
    gnss_acceleration_valid: bool,
    reference_acceleration_valid: bool,
    pub nav_correction: Float3Vector,
    pub gyro_correction: Float3Vector,
    earth_rotation: Float3Vector,
    pub acceleration_nav_frame_ins: Float3Vector,
    pub induction_nav_frame: Float3Vector,
    pub expected_nav_induction: Float3Vector,
    expected_body_induction: Float3Vector,
    pub body2nav: Matrix3,
    pub euler: EulerAngle,
    pub slip_angle_averager: Pt2,
    pub pitch_angle_averager: Pt2,
    pub turn_rate_averager: Pt2,
    pub g_load_averager: Pt2,
    pub magnetic_disturbance_averager: RmsRectifier,
    antenna_down_correction: f32,
    antenna_right_correction: f32,
    pub heading_difference_ahrs_dgnss: f32,
    pub cross_acc_correction: f32,
    magnetic_control_gain: f32,
    pub magnetic_calibration_updated: bool,
    pub external_magnetic_calibration_updated: bool,
    mag_calibration_complete: bool,
    external_mag_calibration_complete: bool,
    pub body_induction: Float3Vector,
    pub body_induction_error: Float3Vector,
    pub gyro_correction_power: f32,
    mag_filter: [SlopeLimiter; 3],
    gnss_delay_compensation: DelayLineV3<MAX_GNSS_DELAY>,
    gnss_heading_delay_compensation: crate::filters::DelayLine<MAX_GNSS_DELAY>,
    tas_diff: Differentiator,
    pub compass_calibrator: CalField,
    pub external_compass_calibrator: CalField,
    /// Zaehler der Aufrufe von trigger_compass_calibrator_3D_calculation(false / true)
    pub trigger_calls: [u32; 2],
    cfg: AhrsConfig,
}

impl Ahrs {
    pub fn new(sampling_time: f32, cfg: AhrsConfig) -> Self {
        let mut m = core::mem::MaybeUninit::<Self>::uninit();
        // SAFETY: init_at schreibt das ganze Objekt
        unsafe { Self::init_at(m.as_mut_ptr(), sampling_time, cfg); m.assume_init() }
    }

    /// Wie `new`, aber direkt im Zielspeicher (spart die Stack-Kopie des grossen Objekts).
    /// # Safety
    /// `p` muss auf beschreibbaren, ausgerichteten Speicher fuer ein `Ahrs` zeigen.
    pub unsafe fn init_at(p: *mut Self, sampling_time: f32, cfg: AhrsConfig) {
        p.write(Ahrs {
            ts: sampling_time,
            ts_div_2: sampling_time / 2.0,
            attitude: Quaternion::default(),
            gyro_integrator: Float3Vector::default(),
            circling_counter: 0,
            circling_state: FlightState::StraightFlight,
            heading_source: HeadingType::Magnetic,
            heading_source_changed: false,
            gnss_acceleration_valid: true,
            reference_acceleration_valid: true,
            nav_correction: Float3Vector::default(),
            gyro_correction: Float3Vector::default(),
            earth_rotation: Float3Vector::default(),
            acceleration_nav_frame_ins: Float3Vector::default(),
            induction_nav_frame: Float3Vector::default(),
            expected_nav_induction: Float3Vector::default(),
            expected_body_induction: Float3Vector::default(),
            body2nav: Matrix3::default(),
            euler: EulerAngle::default(),
            slip_angle_averager: Pt2::new(ANGLE_F_BY_FS),
            pitch_angle_averager: Pt2::new(ANGLE_F_BY_FS),
            turn_rate_averager: Pt2::new(ANGLE_F_BY_FS),
            g_load_averager: Pt2::new(G_LOAD_F_BY_FS),
            magnetic_disturbance_averager: RmsRectifier::new(0.001),
            antenna_down_correction: plausible_configuration(cfg.ant_slave_down, -100.0, 100.0, 0.0) / antenna_baselength(&cfg),
            antenna_right_correction: plausible_configuration(cfg.ant_slave_right, -100.0, 100.0, 0.0) / antenna_baselength(&cfg),
            heading_difference_ahrs_dgnss: 0.0,
            cross_acc_correction: 0.0,
            magnetic_control_gain: 1.0,
            magnetic_calibration_updated: false,
            external_magnetic_calibration_updated: false,
            mag_calibration_complete: false,
            external_mag_calibration_complete: false,
            body_induction: Float3Vector::default(),
            body_induction_error: Float3Vector::default(),
            gyro_correction_power: 0.0,
            mag_filter: [SlopeLimiter::new(); 3],
            gnss_delay_compensation: DelayLineV3::new(),
            gnss_heading_delay_compensation: crate::filters::DelayLine::new(),
            tas_diff: Differentiator::new(1.0, 0.01, 0.0),
            compass_calibrator: cal_field(false),
            external_compass_calibrator: cal_field(true),
            trigger_calls: [0, 0],
            cfg,
        });
        let a = &mut *p;
        a.update_magnetic_loop_gain();
        a.gnss_delay_compensation.set_used_length(if cfg.gnss_configuration > 1.0 { D_GNSS_GNSS_DELAY + cfg!(feature = "mutant27") as u32 } else { SINGLE_GNSS_DELAY });
        a.gnss_heading_delay_compensation.set_used_length(D_GNSS_HEADING_DELAY);
    }

    pub fn circling_counter(&self) -> u32 { self.circling_counter }

    /// AHRS_type::write_calibration_into_EEPROM: liefert die Parameter, die gespeichert werden muessen (intern, extern)
    pub fn calibration_to_store(&mut self) -> (Option<[f32; 12]>, Option<[f32; 12]>) {
        let mut r = (None, None);
        if self.magnetic_calibration_updated {
            if let Some(p) = self.compass_calibrator.get_current_parameters() {
                if self.compass_calibrator.is_measured() {
                    let mut a = [0.0f32; 12]; a.copy_from_slice(p); r.0 = Some(a);
                    self.magnetic_calibration_updated = false;
                }
            }
        }
        if self.external_magnetic_calibration_updated {
            if let Some(p) = self.external_compass_calibrator.get_current_parameters() {
                let mut a = [0.0f32; 12]; a.copy_from_slice(p); r.1 = Some(a);
                self.external_magnetic_calibration_updated = false;
            }
        }
        r
    }
    /// Mischbetrieb: Konfigurationswerte neu setzen (C++: configuration() wird bei tune() erneut gelesen)
    pub fn set_config(&mut self, cfg: AhrsConfig) { self.cfg = cfg; }
    pub fn tune(&mut self) {
        self.antenna_down_correction = plausible_configuration(self.cfg.ant_slave_down, -100.0, 100.0, 0.0) / antenna_baselength(&self.cfg);
        self.antenna_right_correction = plausible_configuration(self.cfg.ant_slave_right, -100.0, 100.0, 0.0) / antenna_baselength(&self.cfg);
    }

    fn update_magnetic_loop_gain(&mut self) {
        let e = &self.expected_nav_induction;
        let expected_horizontal_induction = fmath::sqrt(fm(e[EAST], e[EAST], e[NORTH] * e[NORTH]));
        self.magnetic_control_gain = if expected_horizontal_induction < 0.001 { M_H_GAIN } else { M_H_GAIN / expected_horizontal_induction };
    }

    pub fn update_magnetic_induction_data(&mut self, declination: f32, inclination: f32) {
        let declination = declination * (M_PI_F / 180.0);
        let inclination = inclination * (M_PI_F / 180.0);
        self.expected_nav_induction[NORTH] = fmath::cos(inclination) * fmath::cos(declination);
        self.expected_nav_induction[EAST] = fmath::cos(inclination) * fmath::sin(declination);
        self.expected_nav_induction[DOWN] = fmath::sin(inclination);
        self.update_magnetic_loop_gain();
    }

    pub fn set_earth_rotation(&mut self, latitude: f32) {
        self.earth_rotation[NORTH] = fmath::cos(latitude) * OMEGA_EARTH;
        self.earth_rotation[EAST] = 0.0;
        self.earth_rotation[DOWN] = -fmath::sin(latitude) * OMEGA_EARTH;
    }

    pub fn set_from_euler(&mut self, roll: f32, pitch: f32, heading: f32) {
        self.attitude.from_euler(roll, pitch, heading);
        self.rotation_matrix_standalone();
        self.euler = self.attitude.to_euler();
    }
    pub fn get_euler(&self) -> EulerAngle { self.euler }
    pub fn set_gnss_acceleration_valid(&mut self, v: bool) { self.gnss_acceleration_valid = v; }
    pub fn set_reference_acceleration_valid(&mut self, v: bool) { self.reference_acceleration_valid = v; }
    pub fn get_slip_angle(&self) -> f32 { self.slip_angle_averager.get_output() }
    pub fn get_pitch_angle(&self) -> f32 { self.pitch_angle_averager.get_output() }
    pub fn get_turn_rate(&self) -> f32 { self.turn_rate_averager.get_output() }
    pub fn get_g_load(&self) -> f32 { self.g_load_averager.get_output() }
    pub fn get_magnetic_disturbance(&self) -> f32 { self.magnetic_disturbance_averager.get_output() }

    pub fn attitude_setup(&mut self, acceleration: &Float3Vector, induction: &Float3Vector) {
        let calibrated_induction = self.compass_calibrator.calibrate(induction);
        for i in 0..3 { self.mag_filter[i].set(calibrated_induction[i]); }
        let mut down = *acceleration;
        down.negate();
        down.normalize();
        let mut north = calibrated_induction;
        north.normalize();
        let mut east = down.vector_multiply(&north);
        east.normalize();
        north = east.vector_multiply(&down);
        north.normalize();
        let mut coordinates = Matrix3::default();
        for k in 0..3 {
            coordinates.e[0][k] = north[k];
            coordinates.e[1][k] = east[k];
            coordinates.e[2][k] = down[k];
        }
        self.attitude.from_rotation_matrix(&coordinates);
        let mut decl_comp = Quaternion::default();
        decl_comp.from_euler(0.0, 0.0, fmath::atan2(self.expected_nav_induction[EAST], self.expected_nav_induction[NORTH]));
        self.attitude = self.attitude * decl_comp;
        self.rotation_matrix_standalone();
        self.euler = self.attitude.to_euler();
    }

    fn update_circling_state(&mut self) -> FlightState {
        let turn_rate_abs = self.turn_rate_averager.get_output().abs();
        if self.circling_counter < CIRCLE_LIMIT && turn_rate_abs > HIGH_TURN_RATE { self.circling_counter += 1; }
        if self.circling_counter > 0 && turn_rate_abs < LOW_TURN_RATE { self.circling_counter -= 1; }
        self.circling_state = if self.circling_counter == 0 { FlightState::StraightFlight } else if self.circling_counter == CIRCLE_LIMIT { FlightState::Circling } else { FlightState::Transition };
        self.circling_state
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update(&mut self, gyro: &Float3Vector, acc: &Float3Vector, mag: &Float3Vector, external_mag: &Float3Vector, external_mag_valid: bool,
                  gnss_acceleration: &Float3Vector, gnss_heading: f32, gnss_heading_valid: bool, tas: f32) {
        if tas <= 0.0 {
            self.handle_magnetic_induction(mag, external_mag, external_mag_valid, gyro, true);
            if gnss_heading_valid {
                if self.heading_source == HeadingType::Magnetic { self.heading_source = HeadingType::DGnss; self.heading_source_changed = true; }
                self.update_diff_gnss(gyro, acc, gnss_acceleration, gnss_heading);
            } else {
                if self.heading_source == HeadingType::DGnss { self.heading_source = HeadingType::Magnetic; self.heading_source_changed = true; }
                self.update_compass(gyro, acc, gnss_acceleration);
            }
        } else {
            self.handle_magnetic_induction(mag, external_mag, external_mag_valid, gyro, false);
            self.update_blind(gyro, acc, mag, tas);
        }
    }

    fn update_attitude(&mut self, acc: &Float3Vector, gyro: &Float3Vector, mag: &Float3Vector) {
        let gyro_wo_earth_rotation = *gyro - self.body2nav.reverse_map(&self.earth_rotation);
        let g = &gyro_wo_earth_rotation;
        self.attitude.rotate(g[ROLL] * self.ts_div_2, g[PITCH] * self.ts_div_2, g[HEADING] * self.ts_div_2);
        self.attitude.normalize();
        Self::rotation_matrix_inlined(&self.attitude, &mut self.body2nav);
        self.acceleration_nav_frame_ins = self.body2nav.mul_vec(acc);
        self.induction_nav_frame = self.body2nav.mul_vec(mag);
        self.euler = Self::to_euler_inlined(&self.attitude);
        let nav_rotation = self.body2nav.mul_vec(&gyro_wo_earth_rotation);
        self.turn_rate_averager.respond(nav_rotation[DOWN]);
        self.slip_angle_averager.respond(fmath::atan2(-acc[RIGHT], -acc[DOWN]));
        self.pitch_angle_averager.respond(fmath::atan2(acc[FRONT], -acc[DOWN]));
        self.g_load_averager.respond(-acc[DOWN]);
        self.magnetic_disturbance_averager.feed((self.induction_nav_frame - self.expected_nav_induction).abs());
    }

    /// get_rotation_matrix() in einer eigenstaendigen Funktion (set_from_euler / attitude_setup): Quadratsummen fusioniert,
    /// aber m02/m20 ungefused, weil e1*e3 und e0*e2 gemeinsame Teilausdruecke mit der Euler-Rechnung sind
    fn rotation_matrix_standalone(&mut self) {
        self.attitude.get_rotation_matrix(&mut self.body2nav);
        let [e0, e1, e2, e3] = self.attitude.e;
        self.body2nav.e[0][2] = 2.0 * ((e1 * e3) + (e0 * e2));
        self.body2nav.e[2][0] = 2.0 * ((e1 * e3) - (e0 * e2));
    }

    /// get_rotation_matrix() so, wie GCC es in update_attitude() uebersetzt: die vier Quadrate sind gemeinsame Teilausdruecke
    /// (einzeln gerundet, ungefused), die Paare (e1e3, e0e2) ebenfalls ungefused; bei (e1e2,e0e3) und (e2e3,e0e1) wird je ein Produkt fusioniert
    fn rotation_matrix_inlined(q: &Quaternion, m: &mut Matrix3) {
        let [e0, e1, e2, e3] = q.e;
        let (s0, s1, s2, s3) = (e0 * e0, e1 * e1, e2 * e2, e3 * e3);
        m.e[0][0] = 2.0 * (s0 + s1) - 1.0;
        m.e[1][1] = 2.0 * (s0 + s2) - 1.0;
        m.e[2][2] = 2.0 * (s0 + s3) - 1.0;
        m.e[0][1] = 2.0 * fm(e1, e2, -(e0 * e3));
        m.e[1][0] = 2.0 * fm(e1, e2, e0 * e3);
        m.e[1][2] = 2.0 * fm(e2, e3, -(e0 * e1));
        m.e[2][1] = 2.0 * fm(e2, e3, e0 * e1);
        let (p13, p02) = (e1 * e3, e0 * e2);
        m.e[0][2] = if cfg!(feature = "mutant26") { 2.0 * fm(e1, e3, p02) } else { 2.0 * (p13 + p02) };
        m.e[2][0] = 2.0 * (p13 - p02);
    }

    /// to_euler() so, wie GCC es in update_attitude() uebersetzt: nutzt die schon fuer die Drehmatrix gebildeten Produkte (CSE)
    fn to_euler_inlined(q: &Quaternion) -> EulerAngle {
        let [e0, e1, e2, e3] = q.e;
        let (s0, s1, s2, s3) = (e0 * e0, e1 * e1, e2 * e2, e3 * e3);
        let roll = fmath::atan2(2.0 * fm(e2, e3, e0 * e1), ((s0 - s1) - s2) + s3);
        let mut sine = 2.0 * (e0 * e2 - e1 * e3);
        if sine > 1.0 { sine = 1.0; } else if sine < -1.0 { sine = -1.0; }
        let pitch = fmath::asin(sine);
        let yaw = fmath::atan2(2.0 * fm(e1, e2, e0 * e3), ((s0 + s1) - s2) - s3);
        EulerAngle { roll, pitch, yaw }
    }

    /// `a + b * s` elementweise (GCC kontrahiert die Multiplikation in die Addition)
    fn add_scaled(a: &Float3Vector, b: &Float3Vector, s: f32) -> Float3Vector {
        Float3Vector::new([fm(b[0], s, a[0]), fm(b[1], s, a[1]), fm(b[2], s, a[2])])
    }

    fn update_diff_gnss(&mut self, gyro: &Float3Vector, acc: &Float3Vector, gnss_acceleration: &Float3Vector, gnss_heading: f32) {
        let mut nav_acceleration = self.body2nav.mul_vec(acc);
        let mut heading_gnss_work = fm(-self.antenna_right_correction, fmath::cos(self.euler.roll), fm(self.antenna_down_correction, fmath::sin(self.euler.roll), gnss_heading));
        if self.heading_source_changed {
            self.heading_source_changed = false;
            self.gnss_heading_delay_compensation.initialize(self.euler.yaw);
        }
        heading_gnss_work = heading_gnss_work - self.gnss_heading_delay_compensation.respond(self.euler.yaw);
        if heading_gnss_work > M_PI_F { heading_gnss_work -= 2.0 * M_PI_F; }
        if heading_gnss_work < -M_PI_F { heading_gnss_work += 2.0 * M_PI_F; }
        self.heading_difference_ahrs_dgnss = heading_gnss_work;
        nav_acceleration = self.gnss_delay_compensation.respond(&nav_acceleration);
        self.nav_correction[NORTH] = -nav_acceleration[EAST] + gnss_acceleration[EAST];
        self.nav_correction[EAST] = nav_acceleration[NORTH] - gnss_acceleration[NORTH];
        self.cross_acc_correction = fm(nav_acceleration[NORTH], gnss_acceleration[EAST], -(nav_acceleration[EAST] * gnss_acceleration[NORTH]));
        if self.circling_state == FlightState::Circling && gnss_acceleration.abs() > MINIMUM_HORIZONTAL_ACCELERATION_AHRS {
            self.nav_correction[DOWN] = self.cross_acc_correction * CROSS_GAIN;
        } else {
            self.nav_correction[DOWN] = heading_gnss_work * H_GAIN;
        }
        self.gyro_correction = self.body2nav.reverse_map(&self.nav_correction);
        self.gyro_correction = self.gyro_correction * P_GAIN;
        if self.circling_state == FlightState::StraightFlight { self.gyro_integrator = self.gyro_integrator + self.gyro_correction; }
        self.gyro_correction = Self::add_scaled(&self.gyro_correction, &self.gyro_integrator, I_GAIN);
        self.gyro_correction_power = sq3(self.gyro_correction[0], self.gyro_correction[1], self.gyro_correction[2]);
        let g = *gyro + self.gyro_correction;
        let bi = self.body_induction;
        self.update_attitude(acc, &g, &bi);
    }

    fn update_compass(&mut self, gyro: &Float3Vector, acc: &Float3Vector, gnss_acceleration: &Float3Vector) {
        let mut nav_acceleration = self.body2nav.mul_vec(acc);
        let nav_induction = self.body2nav.mul_vec(&self.body_induction);
        let delayed_nav_acceleration = self.gnss_delay_compensation.respond(&nav_acceleration);
        if self.gnss_acceleration_valid { nav_acceleration = delayed_nav_acceleration; }
        self.nav_correction[NORTH] = -nav_acceleration[EAST] + gnss_acceleration[EAST];
        self.nav_correction[EAST] = nav_acceleration[NORTH] - gnss_acceleration[NORTH];
        if !self.reference_acceleration_valid && self.circling_state != FlightState::StraightFlight {
            self.nav_correction[NORTH] = 0.0;
            self.nav_correction[EAST] = 0.0;
        }
        let e = &self.expected_nav_induction;
        let mag_correction = fm(nav_induction[NORTH], e[EAST], -(nav_induction[EAST] * e[NORTH]));
        if self.heading_source_changed {
            self.heading_source_changed = false;
            self.gnss_heading_delay_compensation.initialize(mag_correction);
        }
        self.cross_acc_correction = if cfg!(feature = "mutant24") { fm(nav_acceleration[NORTH], gnss_acceleration[EAST], -(nav_acceleration[EAST] * gnss_acceleration[NORTH])) } else { fm(-nav_acceleration[EAST], gnss_acceleration[NORTH], nav_acceleration[NORTH] * gnss_acceleration[EAST]) };
        if !self.gnss_acceleration_valid { self.cross_acc_correction = 0.0; }
        match self.circling_state {
            FlightState::Circling => {
                self.nav_correction[DOWN] = self.cross_acc_correction * CROSS_GAIN;
                self.gyro_correction = self.body2nav.reverse_map(&self.nav_correction);
                self.gyro_correction = self.gyro_correction * P_GAIN;
            }
            _ => {
                self.nav_correction[DOWN] = self.magnetic_control_gain * mag_correction;
                self.gyro_correction = self.body2nav.reverse_map(&self.nav_correction);
                self.gyro_correction = self.gyro_correction * P_GAIN;
                if !cfg!(feature = "mutant23") { self.gyro_integrator = self.gyro_integrator + self.gyro_correction; }
            }
        }
        self.gyro_correction = Self::add_scaled(&self.gyro_correction, &self.gyro_integrator, I_GAIN);
        self.gyro_correction_power = sq3(self.gyro_correction[0], self.gyro_correction[1], self.gyro_correction[2]);
        let g = *gyro + self.gyro_correction;
        let bi = self.body_induction;
        self.update_attitude(acc, &g, &bi);
    }

    fn update_blind(&mut self, gyro: &Float3Vector, acc: &Float3Vector, _mag: &Float3Vector, tas: f32) {
        let nav_acceleration = self.body2nav.mul_vec(acc);
        let nav_induction = self.body2nav.mul_vec(&self.body_induction);
        let mut velocity_body = Float3Vector::default();
        velocity_body[FRONT] = tas;
        let mut motion_acceleration_body = gyro.vector_multiply(&velocity_body);
        motion_acceleration_body[FRONT] += self.tas_diff.respond(tas);
        let motion_acceleration_nav = self.body2nav.mul_vec(&motion_acceleration_body);
        self.nav_correction[NORTH] = -nav_acceleration[EAST] + motion_acceleration_nav[EAST];
        self.nav_correction[EAST] = nav_acceleration[NORTH] - motion_acceleration_nav[NORTH];
        let mag_correction_nav = nav_induction.vector_multiply(&self.expected_nav_induction);
        // GCC kontrahiert (mag * 10) in die Addition zu nav_correction
        if cfg!(feature = "mutant25") {
            self.nav_correction[NORTH] = self.nav_correction[NORTH] + mag_correction_nav[NORTH] * 10.0;
            self.nav_correction[EAST] = self.nav_correction[EAST] + mag_correction_nav[EAST] * 10.0;
        } else {
            self.nav_correction[NORTH] = fm(mag_correction_nav[NORTH], 10.0, self.nav_correction[NORTH]);
            self.nav_correction[EAST] = fm(mag_correction_nav[EAST], 10.0, self.nav_correction[EAST]);
        }
        self.nav_correction[DOWN] = mag_correction_nav[DOWN] * 10.0;
        self.gyro_correction = self.body2nav.reverse_map(&self.nav_correction);
        self.gyro_correction = self.gyro_correction * BLIND_GAIN;
        if self.circling_state == FlightState::StraightFlight { self.gyro_integrator = self.gyro_integrator + self.gyro_correction; }
        self.gyro_correction = Self::add_scaled(&self.gyro_correction, &self.gyro_integrator, I_GAIN);
        self.gyro_correction_power = sq3(self.gyro_correction[0], self.gyro_correction[1], self.gyro_correction[2]);
        let g = *gyro + self.gyro_correction;
        let bi = self.body_induction;
        self.update_attitude(acc, &g, &bi);
    }

    pub fn update_experimental(&mut self, gyro: &Float3Vector, acc: &Float3Vector, gnss_acceleration: &Float3Vector) {
        let mut nav_acceleration = self.body2nav.mul_vec(acc);
        let nav_induction = self.body2nav.mul_vec(&self.body_induction);
        nav_acceleration = self.gnss_delay_compensation.respond(&nav_acceleration);
        let mag_difference = self.expected_nav_induction - nav_induction;
        let mut acc_difference = Float3Vector::default();
        acc_difference[NORTH] = gnss_acceleration[NORTH] - nav_acceleration[NORTH];
        acc_difference[EAST] = gnss_acceleration[EAST] - nav_acceleration[EAST];
        let mut gravity = Float3Vector::default();
        gravity[DOWN] = -GRAVITY;
        self.nav_correction = gravity.vector_multiply(&acc_difference);
        self.nav_correction = self.nav_correction * RECIP_GRAVITY;
        self.nav_correction = self.nav_correction + self.expected_nav_induction.vector_multiply(&mag_difference);
        self.cross_acc_correction = fm(nav_acceleration[NORTH], gnss_acceleration[EAST], -(nav_acceleration[EAST] * gnss_acceleration[NORTH]));
        // `nav_correction[DOWN] += cross_acc_correction * 0.005` : 0.005 ist double -> Berechnung in double
        self.nav_correction[DOWN] = (self.nav_correction[DOWN] as f64 + self.cross_acc_correction as f64 * 0.005f64) as f32;
        self.gyro_correction = self.body2nav.reverse_map(&self.nav_correction);
        self.gyro_integrator = self.gyro_integrator + self.gyro_correction;
        self.gyro_correction = Float3Vector::new([
            fm(self.gyro_correction[0], 0.3f32, self.gyro_integrator[0] * 0.00004f32),
            fm(self.gyro_correction[1], 0.3f32, self.gyro_integrator[1] * 0.00004f32),
            fm(self.gyro_correction[2], 0.3f32, self.gyro_integrator[2] * 0.00004f32),
        ]);
        self.gyro_correction_power = sq3(self.gyro_correction[0], self.gyro_correction[1], self.gyro_correction[2]);
        let g = *gyro + self.gyro_correction;
        let bi = self.body_induction;
        self.update_attitude(acc, &g, &bi);
    }

    fn filter_magnetic_induction(&mut self, gyro: &Float3Vector, mag: &Float3Vector) -> Float3Vector {
        let absolute_rotation = gyro.abs();
        let mut retv = Float3Vector::default();
        for i in 0..3 {
            retv[i] = self.mag_filter[i].respond(mag[i], absolute_rotation * self.ts * MAX_EXPECTED_INDUCTION_SLOPE);
        }
        retv
    }

    fn handle_magnetic_induction(&mut self, induction_measurement: &Float3Vector, external_induction_measurement: &Float3Vector,
                                 external_mag_valid: bool, gyro: &Float3Vector, measure_calibration: bool) {
        let old_circling_state = self.circling_state;
        self.update_circling_state();
        let circling_just_terminated = old_circling_state == FlightState::Circling && self.circling_state == FlightState::Transition;
        if external_mag_valid && self.external_compass_calibrator.is_measured() {
            self.body_induction = self.external_compass_calibrator.calibrate(external_induction_measurement);
            let cal = self.compass_calibrator.calibrate(induction_measurement);
            self.filter_magnetic_induction(gyro, &cal);
        } else {
            let mag_calibrated = self.compass_calibrator.calibrate(induction_measurement);
            self.body_induction = self.filter_magnetic_induction(gyro, &mag_calibrated);
        }
        if !measure_calibration { return; }
        self.expected_body_induction = self.body2nav.reverse_map(&self.expected_nav_induction);
        self.body_induction_error = self.body_induction - self.expected_body_induction;
        if self.circling_state == FlightState::Circling && self.gnss_acceleration_valid && self.expected_nav_induction.abs() > 0.5 {
            let turning_right = self.turn_rate_averager.get_output() > 0.0;
            let nav_corr_abs = self.nav_correction.abs();
            let disturbance = self.magnetic_disturbance_averager.get_output();
            let ebi = self.expected_body_induction;
            self.mag_calibration_complete |= self.compass_calibrator.learn(induction_measurement, &ebi, self.euler.yaw, turning_right, nav_corr_abs, disturbance);
            if external_mag_valid {
                self.external_mag_calibration_complete |= self.external_compass_calibrator.learn(external_induction_measurement, &ebi, self.euler.yaw, turning_right, nav_corr_abs, disturbance);
            }
        }
        if self.mag_calibration_complete && circling_just_terminated {
            self.trigger_calls[0] += 1;
            self.mag_calibration_complete = false;
            self.magnetic_calibration_updated = true;
        }
        if self.external_mag_calibration_complete && circling_just_terminated {
            self.trigger_calls[1] += 1;
            self.external_mag_calibration_complete = false;
            self.external_magnetic_calibration_updated = true;
        }
    }
}

// ---------------------------------------------------------------- compass_calibrator_3D: is_plausible, rotate_parameters, calculate

const MAGNETIC_DISTURBANCE_ACCEPTABLE: f32 = 0.04;
const MAG_CALIBRATION_LETHARGY: f32 = if cfg!(feature = "mutant29") { 0.74 } else { 0.75 };

/// Rechenpuffer von calculate (Layout wie C++ magnetic_calculation_data_t: 1408 Byte)
#[repr(C)]
pub struct MagCalcData { pub solution: [f32; PARAMETERS * PARAMETERS], pub transposed: [f32; PARAMETERS * OBSERVATIONS], pub to_invert: [f32; PARAMETERS * PARAMETERS], pub mapping: [f32; PARAMETERS * OBSERVATIONS] }
impl MagCalcData { pub fn new() -> Self { MagCalcData { solution: [0.0; 16], transposed: [0.0; 160], to_invert: [0.0; 16], mapping: [0.0; 160] } } }

impl CompassCalibrator3D {
    /// false fuer Matrizen, die ein haengender oder toter Magnetometer liefert (NaN, riesig, kollabiert)
    pub fn is_plausible(p: &[f32; 12], field_unit: f32) -> bool {
        for axis in 0..AXES {
            let row = &p[axis * PARAMETERS..];
            let gain_square = (field_unit * field_unit) * sq3(row[1], row[2], row[3]);
            if !((row[0].abs() < 10.0) && (gain_square > 0.04) && (gain_square < 100.0)) { return false; }
        }
        let a = fm(p[6], p[11], -(p[7] * p[10]));
        let b = fm(p[5], p[11], -(p[7] * p[9]));
        let c = fm(p[5], p[10], -(p[6] * p[9]));
        let determinant = fm(p[3], c, fm(p[1], a, -(p[2] * b)));
        determinant.abs() * field_unit * field_unit * field_unit > 0.02
    }

    pub fn rotate_parameters(p: &mut [f32; 12], rotation: &Matrix3) {
        for column in 0..PARAMETERS {
            let mut old = [0.0f32; AXES];
            for row in 0..AXES { old[row] = p[row * PARAMETERS + column]; }
            for row in 0..AXES {
                p[row * PARAMETERS + column] = fm(rotation.e[row][2], old[2], fm(rotation.e[row][0], old[0], rotation.e[row][1] * old[1]));
            }
        }
    }

    /// calculate(): Normalengleichung je Achse ueber CMSIS-Matrixfunktionen (armmat), Plausibilitaet, Residuum, IIR-Mittelung
    pub fn calculate(&mut self) -> bool {
        let mut tmp = MagCalcData::new();
        self.calculate_with(&mut tmp)
    }

    /// wie calculate(), aber mit den Rechenpuffern des Aufrufers (C++: magnetic_calculation_data_t in der mag_calc-Region;
    /// der Rechen-Task hat nur 1 KB Stack)
    pub fn calculate_with(&mut self, tmp: &mut MagCalcData) -> bool {
        use crate::armmat::{mat_inverse, mat_mult, mat_trans};
        let next_buffer = if self.buffer_used_for_calibration == 0 { 1usize } else { 0usize };
        for axis in 0..AXES {
            // SAFETY: [[f32;4];40] ist zusammenhaengend wie [f32;160]
            let obs: &[f32; OBSERVATIONS * PARAMETERS] = unsafe { &*(self.observation_matrix[axis].as_ptr() as *const [f32; OBSERVATIONS * PARAMETERS]) };
            mat_trans(obs, OBSERVATIONS, PARAMETERS, &mut tmp.transposed);
            mat_mult(&tmp.transposed, PARAMETERS, OBSERVATIONS, obs, PARAMETERS, &mut tmp.to_invert);
            if !mat_inverse(&mut tmp.to_invert, &mut tmp.solution, PARAMETERS) { self.start_learning(); return false; }
            mat_mult(&tmp.solution, PARAMETERS, PARAMETERS, &tmp.transposed, OBSERVATIONS, &mut tmp.mapping);
            let mut params = [0.0f32; PARAMETERS];
            mat_mult(&tmp.mapping, PARAMETERS, OBSERVATIONS, &self.target_vector[axis], 1, &mut params);
            self.c[next_buffer][axis] = params;
        }
        let field_unit = if self.is_external { Self::EXTERNAL_FIELD_UNIT as f32 } else { 1.0 };
        let mut flat = [0.0f32; 12];
        for a in 0..AXES { for k in 0..PARAMETERS { flat[a * PARAMETERS + k] = self.c[next_buffer][a][k]; } }
        if !Self::is_plausible(&flat, field_unit) { self.start_learning(); return false; }

        let mut residual_square_sum = 0.0f32;
        for axis in 0..AXES {
            for sector in 0..OBSERVATIONS {
                let mut residual = self.target_vector[axis][sector];
                for k in 0..PARAMETERS { residual = fm(-self.observation_matrix[axis][sector][k], self.c[next_buffer][axis][k], residual); }
                residual_square_sum = fm(residual, residual, residual_square_sum);
            }
        }
        if !(residual_square_sum / (OBSERVATIONS as f32) < 0.15f32 * 0.15f32) { self.start_learning(); return false; }

        for axis in 0..AXES {
            if !((self.mag_disturbance_sum / OBSERVATIONS as f32) > MAGNETIC_DISTURBANCE_ACCEPTABLE)
                && (self.calibration_status == CalibrationStatus::Initial || self.calibration_status == CalibrationStatus::Regular)
            {
                let other = if next_buffer == 0 { 1 } else { 0 };
                for k in 0..PARAMETERS {
                    self.c[next_buffer][axis][k] = fm(1.0f32 - MAG_CALIBRATION_LETHARGY, self.c[next_buffer][axis][k], MAG_CALIBRATION_LETHARGY * self.c[other][axis][k]);
                }
            }
        }
        self.buffer_used_for_calibration = next_buffer as i32;
        self.calibration_status = match self.calibration_status {
            CalibrationStatus::Invalid | CalibrationStatus::UsingOrientationDefaults => CalibrationStatus::Initial,
            CalibrationStatus::Initial => CalibrationStatus::Regular,
            s => s,
        };
        self.start_learning();
        true
    }
}
