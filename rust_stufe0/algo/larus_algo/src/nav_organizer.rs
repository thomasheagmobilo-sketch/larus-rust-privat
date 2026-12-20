//! NAV_Algorithms, Teil 6: organizer_t ohne Treiber/EEPROM/CAN. Alles, was die Firmware dort anfasst (configuration(),
//! write_EEPROM_value, permanent_data_file, signal_logger_event, system_state), laeuft ueber das Trait `Host`.
//! `no_std`, ohne alloc. Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//! Rechenreihenfolge 1:1, ohne Fusion (NAV_Algorithms ist in der echten Firmware -O0).
use crate::euler::EulerAngle;
use crate::matrix::Matrix3;
use crate::nav_ahrs::AhrsConfig;
use crate::nav_misc::{get_induction_data_at, rotate_compass_calibration, setup_compass_calibrator_3d, wing_tilt_is_sufficient, ParamStore};
use crate::nav_navigator::{GnssCoordinates, Navigator, NavigatorConfig, StateVector, SAT_FIX, SAT_HEADING};
use crate::quaternion::Quaternion;
use crate::vector::Float3Vector;

const FRONT: usize = 0;
const RIGHT: usize = 1;
const DOWN: usize = 2;
pub const M_PI_F: f32 = 3.14159265358979323846;
pub const GRAVITY: f32 = 9.81;
const MINIMAL_ACC: f32 = if cfg!(feature = "mutant_o1") { 0.41 } else { 0.4 };
pub const MAGNETIC_UPDATE_TIME_TENTH_SECS: u32 = 9000;
pub const SYSTEM_ERROR_DELAY_TENTH_SECS: u32 = 100;
pub const ACCELERATION_CALIBRATION_COUNT: u32 = 100;
pub const ACCELERATION_CALIBRATION_WAIT: u32 = 100;
pub const ACCELERATION_CALIBRATION_TIMEOUT: u32 = 2000;
pub const MAX_ACCELERATION_BIAS: f32 = 0.2;
pub const MIN_ACCELERATION_SENSITIVITY: f32 = 0.9;
pub const MAX_ACCELERATION_SENSITIVITY: f32 = 1.1;
pub const VECTOR_AVERAGE_COUNT_SETUP: u32 = 100;

// availability_bits (system_state.h)
pub const GNSS_AVAILABLE: u32 = 0x1;
pub const GNSS_VELOCITY_ACCURACY_BAD: u32 = 0x4;
pub const MAGNETIC_DISTURBANCE_BAD: u32 = 0x8;
pub const MS5611_STATIC_AVAILABLE: u32 = 0x80;
pub const EXTERNAL_MAGNETOMETER_AVAILABLE: u32 = 0x800;
pub const SYSTEM_ERROR: u32 = 0x20000;
/// signal_flight_event.h: ACCELERATION_CALIBRATION_DONE
pub const ACCELERATION_CALIBRATION_DONE: u32 = 7;
/// signal_flight_event.h: AIR_DENSITY_MODIFIED (Code der Atmosphaere wird dazugeodert)
pub const AIR_DENSITY_MODIFIED: u32 = 3;

/// Konfigurationswerte, die der Organizer liest bzw. schreibt
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Conf {
    PitotOffset, PitotSpan, QnhOffset, SensTiltRoll, SensTiltPitch, SensTiltYaw,
    AntSlaveDown, AntSlaveRight, AntBaselength, GnssConfiguration, VarioPTc, VarioTc, WindTc, MeanWindTc, VarioIntTc,
}

/// Ersatz fuer Plattform-Dienste (EEPROM, Konfiguration, Ereignisprotokoll, Systemzustand)
pub trait Host {
    fn config(&self, id: Conf) -> f32;
    fn write_eeprom_value(&mut self, id: Conf, value: f32) -> bool;
    fn param_store(&mut self) -> &mut ParamStore;
    fn acc_calibration(&self) -> Option<[f32; 6]>;
    fn store_acc_calibration(&mut self, c: &[f32; 6]);
    fn signal_event(&mut self, code: u32);
    fn system_state(&self) -> u32;
    fn set_state(&mut self, mask: u32);
    fn clear_state(&mut self, mask: u32);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    NoCommand = 0, MeasureCalibLeft, MeasureCalibRight, MeasureCalibLevel, SetSensorRotation, FineTuneCalib,
    TimeConstantChanged, TunePressureGauges, GnssConfigChanged, HorizonLockChanged,
}
impl Command {
    pub fn from_index(i: u32) -> Self {
        match i { 1 => Command::MeasureCalibLeft, 2 => Command::MeasureCalibRight, 3 => Command::MeasureCalibLevel, 4 => Command::SetSensorRotation,
                  5 => Command::FineTuneCalib, 6 => Command::TimeConstantChanged, 7 => Command::TunePressureGauges, 8 => Command::GnssConfigChanged,
                  9 => Command::HorizonLockChanged, _ => Command::NoCommand }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccelerationCalibratorState { Waiting, Active, Done }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Attitude { FrontUp = 0, FrontDown, RightUp, RightDown, BottomUp, BottomDown, Invalid }

#[derive(Clone, Copy, Debug, Default)]
pub struct MeasurementData {
    pub acc: Float3Vector,
    pub gyro: Float3Vector,
    pub mag: Float3Vector,
    pub pitot_pressure: f32,
    pub static_pressure: f32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DGnssCoordinates {
    pub c: GnssCoordinates,
    pub latitude: f64,
    pub longitude: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct VectorAverageCollection { pub left: Float3Vector, pub right: Float3Vector, pub level: Float3Vector }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VaDest { None, Left, Right, Level }

pub struct Organizer<H: Host> {
    pub host: H,
    pub navigator: Navigator,
    pub sensor_mapping: Matrix3,
    pub sensor_mapping_valid: bool,
    pub fine_tuning_applied: bool,
    pub pitot_offset: f32,
    pub pitot_span: f32,
    pub accelerometer_offset: Float3Vector,
    pub accelerometer_gain: Float3Vector,
    pub qnh_offset: f32,
    pub magnetic_induction_update_counter: u32,
    pub system_error_counter: u32,
    pub va_dest: VaDest,
    pub va_sum: Float3Vector,
    pub va_counter: u32,
    pub collection: VectorAverageCollection,
    pub fine_tune_sensor_attitude_in_progress: bool,
    pub acceleration_calibration_time_to_go: u32,
    pub attitude_in_progress: Attitude,
    pub acceleration_sums: [f32; 6],
    pub acceleration_measurement_complete: u32,
    pub acceleration_count_down: u32,
    pub samples_outside: u32,
}

fn plausible(value: f32, minimum: f32, maximum: f32, replacement: f32) -> f32 {
    if value >= minimum && value <= maximum { value } else { replacement }
}

fn nav_config<H: Host>(h: &H) -> NavigatorConfig {
    NavigatorConfig {
        ahrs: AhrsConfig {
            ant_slave_down: h.config(Conf::AntSlaveDown), ant_slave_right: h.config(Conf::AntSlaveRight),
            ant_baselength: h.config(Conf::AntBaselength), gnss_configuration: h.config(Conf::GnssConfiguration),
        },
        vario_p_tc: h.config(Conf::VarioPTc), vario_tc: h.config(Conf::VarioTc), wind_tc: h.config(Conf::WindTc),
        mean_wind_tc: h.config(Conf::MeanWindTc), vario_int_tc: h.config(Conf::VarioIntTc),
    }
}

impl<H: Host> Organizer<H> {
    pub fn new(host: H) -> Self {
        let cfg = nav_config(&host);
        Organizer {
            navigator: Navigator::new(cfg),
            host,
            sensor_mapping: Matrix3::default(),
            sensor_mapping_valid: false,
            fine_tuning_applied: false,
            pitot_offset: 0.0, pitot_span: 0.0,
            accelerometer_offset: Float3Vector::default(),
            accelerometer_gain: Float3Vector::new([1.0, 1.0, 1.0]),
            qnh_offset: 0.0,
            magnetic_induction_update_counter: 0,
            system_error_counter: 0,
            va_dest: VaDest::None, va_sum: Float3Vector::default(), va_counter: 0,
            collection: VectorAverageCollection::default(),
            fine_tune_sensor_attitude_in_progress: false,
            acceleration_calibration_time_to_go: ACCELERATION_CALIBRATION_TIMEOUT,
            attitude_in_progress: Attitude::Invalid,
            acceleration_sums: [0.0; 6],
            acceleration_measurement_complete: 0,
            acceleration_count_down: 0,
            samples_outside: 0,
        }
    }

    pub fn tune_pressure_gauges(&mut self) {
        self.pitot_offset = plausible(self.host.config(Conf::PitotOffset), -10000.0, 10000.0, 0.0);
        self.pitot_span = plausible(self.host.config(Conf::PitotSpan), 0.5, 2.0, 1.0);
        self.qnh_offset = plausible(self.host.config(Conf::QnhOffset), -10000.0, 10000.0, 0.0);
    }

    fn tilt(&self) -> (f32, f32, f32) {
        (plausible(self.host.config(Conf::SensTiltRoll), -1000.0, 1000.0, 0.0),
         plausible(self.host.config(Conf::SensTiltPitch), -1000.0, 1000.0, 0.0),
         plausible(self.host.config(Conf::SensTiltYaw), -1000.0, 1000.0, 0.0))
    }

    fn tune_navigator(&mut self) {
        let cfg = nav_config(&self.host);
        self.navigator.set_config(cfg);
        self.navigator.tune();
    }

    /// initialization of the AHRS taking configuration data
    pub fn initialize_before_measurement(&mut self) {
        self.tune_pressure_gauges();
        let mut q = Quaternion::default();
        let (r, p, y) = self.tilt();
        q.from_euler(r, p, y);
        let previous_mapping = self.sensor_mapping;
        q.get_rotation_matrix(&mut self.sensor_mapping);
        if self.sensor_mapping_valid {
            let fta = self.fine_tuning_applied && !cfg!(feature = "mutant_o7");
            let (cc, ecc) = (&mut self.navigator.ahrs.compass_calibrator, &mut self.navigator.ahrs.external_compass_calibrator);
            rotate_compass_calibration(&previous_mapping, &self.sensor_mapping, fta, self.host.param_store(), cc, ecc);
        }
        self.sensor_mapping_valid = true;

        if let Some(c) = self.host.acc_calibration() { self.set_acceleration_calibration(&c); }

        // setup_compass_calibrator_3d: Orientierungswerte stehen im ParamStore (wie permanent_data_file)
        {
            let (cc, ecc) = (&mut self.navigator.ahrs.compass_calibrator, &mut self.navigator.ahrs.external_compass_calibrator);
            let store = *self.host.param_store();
            setup_compass_calibrator_3d(&store, cc, ecc);
        }
        self.tune_navigator();
    }

    pub fn tune_filters(&mut self) { self.tune_navigator(); }

    /// initialize the earth magnetic field data taking the observed location
    pub fn update_magnetic_induction_data(&mut self, latitude: f64, longitude: f64) {
        let d = get_induction_data_at(latitude, longitude);
        if d.valid { self.navigator.update_magnetic_induction_data(d.declination, d.inclination); }
        self.navigator.set_earth_rotation((latitude as f32) * M_PI_F / 180.0);
    }

    pub fn on_new_pressure_data(&mut self, static_pressure: f32, pitot_pressure: f32) {
        self.navigator.update_pressure(static_pressure - self.qnh_offset);
        self.navigator.update_pitot((pitot_pressure - self.pitot_offset) * self.pitot_span);
    }
    pub fn set_attitude(&mut self, roll: f32, pitch: f32, heading: f32) { self.navigator.set_from_euler(roll, pitch, heading); }
    pub fn update_gnss_data(&mut self, c: &DGnssCoordinates) { self.navigator.update_gnss_data(&c.c); }
    pub fn cleanup_after_landing(&mut self) {
        if cfg!(feature = "mutant_o9") { return; }
        let (m, e) = self.navigator.ahrs.calibration_to_store();
        if let Some(a) = m { self.host.param_store().mag = Some(a); }
        if let Some(a) = e { self.host.param_store().ext_mag = Some(a); }
    }
    pub fn report_data(&self) -> StateVector { self.navigator.report_data() }

    fn set_acceleration_calibration(&mut self, calibration: &[f32; 6]) -> bool {
        for i in 0..3 {
            let bias = calibration[2 * i];
            let sensitivity = calibration[2 * i + 1];
            if !((bias > -MAX_ACCELERATION_BIAS) && (bias < MAX_ACCELERATION_BIAS)
                && (sensitivity > MIN_ACCELERATION_SENSITIVITY) && (sensitivity < MAX_ACCELERATION_SENSITIVITY)) {
                return false;
            }
        }
        for i in 0..3 {
            self.accelerometer_offset[i] = calibration[2 * i] * GRAVITY;
            self.accelerometer_gain[i] = 1.0 / calibration[2 * i + 1];
        }
        true
    }

    fn calibrate_acceleration(&self, acc_readings: &Float3Vector) -> Float3Vector {
        let mut acc = *acc_readings;
        acc = acc - self.accelerometer_offset;
        acc.element_wise_multiply(&self.accelerometer_gain)
    }

    fn make_body_acceleration(&self, acc_readings: &Float3Vector) -> Float3Vector {
        let acc = self.calibrate_acceleration(acc_readings);
        self.sensor_mapping.mul_vec(&acc)
    }

    fn update_sensor_orientation_data(&mut self) {
        let v = self.collection;
        let left = self.calibrate_acceleration(&v.left);
        let right = self.calibrate_acceleration(&v.right);
        let level = self.calibrate_acceleration(&v.level);
        let front_down_sensor_helper = right.vector_multiply(&left);
        let mut u_right = front_down_sensor_helper.vector_multiply(&level);
        u_right.normalize();
        let mut u_down = level * -1.0;
        u_down.normalize();
        let mut u_front = u_right.vector_multiply(&u_down);
        u_front.normalize();
        let mut m = Matrix3::default();
        for i in 0..3 { m.e[0][i] = u_front[i]; m.e[1][i] = u_right[i]; m.e[2][i] = u_down[i]; }
        let mut q = Quaternion::default();
        q.from_rotation_matrix(&m);
        let euler: EulerAngle = q.to_euler();
        self.host.write_eeprom_value(Conf::SensTiltRoll, euler.roll);
        self.host.write_eeprom_value(Conf::SensTiltPitch, euler.pitch);
        self.host.write_eeprom_value(Conf::SensTiltYaw, euler.yaw);
    }

    fn fine_tune_sensor_orientation(&mut self) {
        let level = self.calibrate_acceleration(&self.collection.level);
        let mut gravity_measurement_body = self.sensor_mapping.mul_vec(&level);
        gravity_measurement_body.negate();
        let mut down = gravity_measurement_body;
        down.normalize();
        let mut front = Float3Vector::default();
        front[FRONT] = down[DOWN];
        front[DOWN] = -down[FRONT];
        front.normalize();
        let mut right = down.vector_multiply(&front);
        right.normalize();
        front = right.vector_multiply(&down);
        let mut m = Matrix3::default();
        for i in 0..3 { m.e[FRONT][i] = front[i]; m.e[RIGHT][i] = right[i]; m.e[DOWN][i] = down[i]; }
        let mut q_obs = Quaternion::default();
        q_obs.from_rotation_matrix(&m);
        let mut q_present = Quaternion::default();
        let (r, p, y) = self.tilt();
        q_present.from_euler(r, p, y);
        let q_new = q_obs * q_present;
        let e = q_new.to_euler();
        self.host.write_eeprom_value(Conf::SensTiltRoll, e.roll);
        self.host.write_eeprom_value(Conf::SensTiltPitch, e.pitch);
        self.host.write_eeprom_value(Conf::SensTiltYaw, e.yaw);
    }

    /// Collect measurements and compute gain and offset values for the accelerometer
    pub fn manage_acceleration_calibration(&mut self, acceleration: &Float3Vector) -> AccelerationCalibratorState {
        let mut attitude = Attitude::Invalid;
        let mut acceleration_measurement = 0.0f32;
        if acceleration[FRONT].abs() < MINIMAL_ACC {
            if acceleration[RIGHT].abs() < MINIMAL_ACC {
                acceleration_measurement = acceleration[DOWN];
                attitude = if acceleration_measurement > 0.0 { Attitude::BottomUp } else { Attitude::BottomDown };
            } else if acceleration[DOWN].abs() < MINIMAL_ACC {
                acceleration_measurement = acceleration[RIGHT];
                attitude = if acceleration_measurement > 0.0 { Attitude::RightUp } else { Attitude::RightDown };
            }
        } else if acceleration[RIGHT].abs() < MINIMAL_ACC && acceleration[DOWN].abs() < MINIMAL_ACC {
            acceleration_measurement = acceleration[FRONT];
            attitude = if acceleration_measurement > 0.0 { Attitude::FrontUp } else { Attitude::FrontDown };
        }

        if attitude == Attitude::Invalid || (self.acceleration_measurement_complete & (1u32 << (attitude as u32))) != 0 {
            self.samples_outside += 1;
            if self.samples_outside >= 50 { self.attitude_in_progress = Attitude::Invalid; }
            return AccelerationCalibratorState::Waiting;
        }
        self.samples_outside = 0;

        let ai = attitude as usize;
        if attitude != self.attitude_in_progress {
            self.attitude_in_progress = attitude;
            self.acceleration_sums[ai] = 0.0;
            self.acceleration_count_down = ACCELERATION_CALIBRATION_COUNT + ACCELERATION_CALIBRATION_WAIT;
        } else {
            self.acceleration_count_down = self.acceleration_count_down.wrapping_sub(1);
            if self.acceleration_count_down >= ACCELERATION_CALIBRATION_COUNT { return AccelerationCalibratorState::Active; }
            self.acceleration_sums[ai] += acceleration_measurement;
            if self.acceleration_count_down == 0 {
                self.acceleration_measurement_complete |= 1u32 << (self.attitude_in_progress as u32);
            }
        }

        if self.acceleration_measurement_complete == 0b111111 {
            let s = &self.acceleration_sums;
            let n = ACCELERATION_CALIBRATION_COUNT as f32;
            let mut c = [0.0f32; 6];
            c[0] = (s[0] + s[1]) * 0.5 / n / GRAVITY;
            c[1] = (s[0] - s[1]) * 0.5 / n / GRAVITY;
            c[2] = (s[2] + s[3]) * 0.5 / n / GRAVITY;
            c[3] = (s[2] - s[3]) * 0.5 / n / GRAVITY;
            c[4] = (s[4] + s[5]) * 0.5 / n / GRAVITY;
            c[5] = (s[4] - s[5]) * 0.5 / n / GRAVITY;
            if self.set_acceleration_calibration(&c) { self.host.store_acc_calibration(&c); }
            self.acceleration_measurement_complete = 0;
            AccelerationCalibratorState::Done
        } else {
            AccelerationCalibratorState::Active
        }
    }

    /// vector averaging in case of ground or air calibration activity; `obs_acc` ist observations.acc des Aufrufs
    pub fn manage_attitude_setup_in_progress(&mut self, obs_acc: &Float3Vector) -> bool {
        if self.va_counter != 0 {
            self.va_sum = self.va_sum + *obs_acc;
            self.va_counter -= 1;
            if self.va_counter == 0 {
                let inverse_count = 1.0f32 / VECTOR_AVERAGE_COUNT_SETUP as f32;
                let v = self.va_sum * inverse_count;
                match self.va_dest { VaDest::Left => self.collection.left = v, VaDest::Right => self.collection.right = v,
                                     VaDest::Level => self.collection.level = v, VaDest::None => {} }
            }
        }
        false
    }

    fn start_average(&mut self, dest: VaDest) {
        self.va_dest = dest;
        self.va_sum.zero();
        self.va_counter = VECTOR_AVERAGE_COUNT_SETUP;
    }

    /// return true if significant changes in configuration were made
    pub fn on_command(&mut self, command: Command, coordinates: &DGnssCoordinates, observations: &MeasurementData) -> bool {
        match command {
            Command::MeasureCalibLeft => { self.fine_tune_sensor_attitude_in_progress = false; self.start_average(VaDest::Left); }
            Command::MeasureCalibRight => { self.fine_tune_sensor_attitude_in_progress = false; self.start_average(VaDest::Right); }
            Command::MeasureCalibLevel => { self.fine_tune_sensor_attitude_in_progress = false; self.start_average(VaDest::Level); }
            Command::SetSensorRotation => {
                if self.va_counter != 0 { return false; }
                if self.fine_tune_sensor_attitude_in_progress {
                    if self.collection.level.abs() < 0.001 { return false; }
                    self.fine_tune_sensor_orientation();
                    self.collection = VectorAverageCollection::default();
                    self.fine_tuning_applied = true;
                    self.initialize_before_measurement();
                    self.fine_tuning_applied = false;
                    self.initialize_after_first_measurement(coordinates, observations);
                    self.fine_tune_sensor_attitude_in_progress = false;
                    return true;
                } else {
                    if self.collection.left.abs() < 0.001 { return false; }
                    if self.collection.right.abs() < 0.001 { return false; }
                    if self.collection.level.abs() < 0.001 { return false; }
                    if !wing_tilt_is_sufficient(self.collection.left, self.collection.right) { return false; }
                    self.update_sensor_orientation_data();
                    self.collection = VectorAverageCollection::default();
                    self.initialize_before_measurement();
                    self.initialize_after_first_measurement(coordinates, observations);
                    return true;
                }
            }
            Command::FineTuneCalib => { self.start_average(VaDest::Level); self.fine_tune_sensor_attitude_in_progress = true; }
            Command::TimeConstantChanged | Command::GnssConfigChanged => { self.tune_filters(); return true; }
            Command::HorizonLockChanged => return true,
            Command::TunePressureGauges => { self.tune_pressure_gauges(); return true; }
            Command::NoCommand => {}
        }
        false
    }

    /// the "FAST" update of the observed properties; `system_state` ist der uebergebene Wert (nicht die globale Variable)
    pub fn update_at_100_hz(&mut self, m: &MeasurementData, system_state: u32, x_mag: &Float3Vector) {
        let acc = self.make_body_acceleration(&m.acc);
        let gyro = self.sensor_mapping.mul_vec(&m.gyro);
        let external_magnetometer_active = (system_state & EXTERNAL_MAGNETOMETER_AVAILABLE) != 0;
        self.navigator.update_at_100hz(&acc, &m.mag, &gyro, x_mag, external_magnetometer_active);

        if self.acceleration_calibration_time_to_go > 0 {
            match self.manage_acceleration_calibration(&m.acc) {
                AccelerationCalibratorState::Waiting => { self.acceleration_calibration_time_to_go -= 1; }
                AccelerationCalibratorState::Active => { self.acceleration_calibration_time_to_go = ACCELERATION_CALIBRATION_TIMEOUT; }
                AccelerationCalibratorState::Done => {
                    self.acceleration_calibration_time_to_go = 0;
                    self.host.signal_event(ACCELERATION_CALIBRATION_DONE);
                }
            }
        }
    }

    /// the "SLOW" update of the observed properties
    pub fn update_at_10hz(&mut self, c: &DGnssCoordinates, m: &MeasurementData) -> bool {
        let static_pressure_valid = (self.host.system_state() & MS5611_STATIC_AVAILABLE) != 0;
        let landing_detected_here = self.navigator.update_at_10hz(static_pressure_valid);
        let ev = core::mem::take(&mut self.navigator.pending_event);
        if ev != 0 { self.host.signal_event(AIR_DENSITY_MODIFIED | ev); }

        if self.navigator.get_speed_accuracy_bad_status() {
            self.host.set_state(GNSS_VELOCITY_ACCURACY_BAD);
        } else {
            self.host.clear_state(GNSS_VELOCITY_ACCURACY_BAD);
            if static_pressure_valid {
                self.navigator.feed_qff_density_metering(m.static_pressure - self.qnh_offset, c.c.gnss_msl_altitude);
                let ev = core::mem::take(&mut self.navigator.pending_event);
                if ev != 0 { self.host.signal_event(AIR_DENSITY_MODIFIED | ev); }
            }
            self.magnetic_induction_update_counter += 1;
            if self.magnetic_induction_update_counter > MAGNETIC_UPDATE_TIME_TENTH_SECS {
                self.update_magnetic_induction_data(c.latitude, c.longitude);
                self.magnetic_induction_update_counter = 0;
            }
        }

        if self.navigator.get_magnetic_disturbance_bad_status() {
            self.host.set_state(MAGNETIC_DISTURBANCE_BAD);
        } else {
            self.host.clear_state(MAGNETIC_DISTURBANCE_BAD);
        }

        let gnss_available = (self.host.system_state() & GNSS_AVAILABLE) != 0;
        if self.navigator.is_airborne() && self.navigator.get_system_error_condition(gnss_available) {
            if self.system_error_counter < SYSTEM_ERROR_DELAY_TENTH_SECS { self.system_error_counter += 1; }
            else { self.host.set_state(SYSTEM_ERROR); }
        } else {
            self.system_error_counter = 0;
            self.host.clear_state(SYSTEM_ERROR);
        }

        if landing_detected_here { self.cleanup_after_landing(); }
        landing_detected_here
    }

    /// attitude setup after getting the first set of acceleration an magnetic data
    pub fn initialize_after_first_measurement(&mut self, c: &DGnssCoordinates, m: &MeasurementData) {
        self.navigator.update_pressure(m.static_pressure - self.qnh_offset);
        if (c.c.sat_fix_type as u32) & SAT_FIX != 0 {
            self.update_magnetic_induction_data(c.latitude, c.longitude);
            self.navigator.initialize_qff_density_metering(c.c.gnss_msl_altitude);
            self.navigator.reset_altitude(c.c.gnss_msl_altitude);
        } else {
            let a = self.navigator.get_pressure_altitude();
            self.navigator.initialize_qff_density_metering(a);
            let a = self.navigator.get_pressure_altitude();
            self.navigator.reset_altitude(a);
        }
        let acc = self.make_body_acceleration(&m.acc);
        let mag = m.mag;
        if (c.c.sat_fix_type as u32) & SAT_HEADING != 0 {
            self.navigator.set_from_euler(0.0, 0.0, c.c.rel_pos_heading);
        } else {
            self.navigator.set_from_acc_mag(&acc, &mag);
        }
    }
}
