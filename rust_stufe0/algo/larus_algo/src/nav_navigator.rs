//! NAV_Algorithms, Teil 5: navigator_t (Zusammenschaltung von AHRS, Atmosphaere, Variometer, Windbeobachter, Abheb-Erkennung).
//! `no_std`, ohne alloc. Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//! Rechenreihenfolge 1:1, ohne Fusion (NAV_Algorithms ist in der echten Firmware -O0, siehe ERGEBNIS.md Abschnitt 11).
use crate::euler::EulerAngle;
use crate::filters::Pt2;
use crate::fmath;
use crate::nav_ahrs::{Ahrs, AhrsConfig, FlightState};
use crate::nav_basic::{Atmosphere, Variometer};
use crate::nav_wind::{time_constant, AhrsView, AirborneDetector, SoaringAverager, WindObserver, SLOW_SAMPLING_TIME};
use crate::vector::Float3Vector;

const NORTH: usize = 0;
const EAST: usize = 1;
const DOWN: usize = 2;
pub const SAT_FIX_NONE: u32 = 0;
pub const SAT_FIX: u32 = 1;
pub const SAT_HEADING: u32 = 2;
pub const AIRBORNE_TRIGGER_SPEED: f32 = if cfg!(feature = "mutant40") { 16.0 } else { 15.0 };
pub const AIRBORNE_TRIGGER_SPEED_COMP: f32 = 0.5;
pub const MAX_VELOCITY_ERROR_GNSS_M9N: f32 = 0.35;
pub const MAX_VELOCITY_ERROR_GNSS_F9X: f32 = 0.15;
pub const MAGNETIC_DISTURBANCE_LIMIT: f32 = 0.1;
const INVALID: i32 = -100000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GnssType { NotDefined = 0, M9n = 1, F9pF9p = 2, F9pF9h = 3, X20d = 4 }
impl GnssType {
    pub fn from_index(i: u32) -> Self {
        match i { 1 => GnssType::M9n, 2 => GnssType::F9pF9p, 3 => GnssType::F9pF9h, 4 => GnssType::X20d, _ => GnssType::NotDefined }
    }
}

/// Konfigurationswerte (Rohwerte), die die Konstruktoren aus `configuration()` lesen
#[derive(Clone, Copy, Debug)]
pub struct NavigatorConfig {
    pub ahrs: AhrsConfig,
    pub vario_p_tc: f32,
    pub vario_tc: f32,
    pub wind_tc: f32,
    pub mean_wind_tc: f32,
    pub vario_int_tc: f32,
}

/// Eingabe von `D_GNSS_coordinates_t`, soweit der Navigator sie benutzt
#[derive(Clone, Copy, Debug, Default)]
pub struct GnssCoordinates {
    pub gnss_msl_altitude: f32,
    pub velocity: Float3Vector,
    pub speed_acc: f32,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    pub sat_fix_type: u8,
    pub nano: i32,
    pub rel_pos_heading: f32,
}

/// Ausgabe von `report_data` (ohne DEVELOPMENT_ADDITIONS)
#[derive(Clone, Copy, Debug, Default)]
pub struct StateVector {
    pub tas: f32,
    pub ias: f32,
    pub ground_speed: f32,
    pub ground_track: f32,
    pub euler: EulerAngle,
    pub q: [f32; 4],
    pub vario: f32,
    pub vario_average: f32,
    pub user_wind: Float3Vector,
    pub user_wind_average: Float3Vector,
    pub effective_vertical_acceleration: f32,
    pub flight_mode: f32,
    pub turn_rate: f32,
    pub slip_angle: f32,
    pub pitch_angle: f32,
    pub g_load: f32,
    pub pressure_altitude: f32,
    pub magnetic_disturbance: f32,
    pub air_density: f32,
    pub nav_induction: Float3Vector,
}

pub struct Navigator {
    pub ahrs: Ahrs,
    pub atmosphere: Atmosphere,
    pub variometer: Variometer,
    pub internal_wind_observer: WindObserver,
    pub user_wind_observer: WindObserver,
    pub airborne_detector: AirborneDetector,
    pub air_pressure_resampler: Pt2,
    pub pitot_pressure: f32,
    pub tas: f32,
    pub ias: f32,
    pub old_gnss_timestamp_ms: i32,
    pub gnss_velocity_3d: Float3Vector,
    pub gnss_speed: f32,
    pub gnss_track: f32,
    pub gnss_speed_accuracy: f32,
    pub gnss_acceleration: Float3Vector,
    pub gnss_acceleration_available: bool,
    pub previous_tas: f32,
    pub tas_rate: f32,
    pub gnss_heading: f32,
    pub gnss_negative_altitude: f32,
    pub gnss_fix_type: u32,
    pub gnss_type: GnssType,
    pub vario_integrator: SoaringAverager<f32, false>,
    pub tas_averager: Pt2,
    pub ias_averager: Pt2,
    pub cfg: NavigatorConfig,
    /// Mischbetrieb: Ereigniscode von air_density_metering (C++ meldet ihn per signal_logger_event)
    pub pending_event: u32,
}

impl Navigator {
    /// Initialisierung direkt am Zielort, ohne 9-KB-Temporaer auf dem Stack (der Task-Stack der Firmware hat 8 KB)
    ///
    /// # Safety
    /// `p` muss auf Speicher fuer ein `Navigator` zeigen (ausgerichtet, beschreibbar).
    pub unsafe fn init_at(p: *mut Navigator, cfg: NavigatorConfig) {
        use core::ptr::addr_of_mut as f;
        // jede Teilstruktur in einer eigenen noinline-Funktion bauen: die Stack-Rahmen ueberlappen sich dann (Spitze = Maximum statt Summe)
        macro_rules! put { ($d:expr, $e:expr) => {{
            #[inline(never)] unsafe fn w<T>(d: *mut T, g: impl FnOnce() -> T) { d.write(g()) }
            w($d, || $e)
        }}; }
        // jede Teilstruktur in einer eigenen noinline-Funktion bauen: die Stack-Rahmen ueberlappen sich dann (Spitze = Maximum statt Summe)
        macro_rules! put { ($d:expr, $e:expr) => {{
            #[inline(never)] unsafe fn w<T>(d: *mut T, g: impl FnOnce() -> T) { d.write(g()) }
            w($d, || $e)
        }}; }
        { #[inline(never)] unsafe fn a(d: *mut Ahrs, c: AhrsConfig) { Ahrs::init_at(d, 0.01, c) } a(f!((*p).ahrs), cfg.ahrs); }
        put!(f!((*p).atmosphere), Atmosphere::new(101325.0));
        put!(f!((*p).variometer), Variometer::new(cfg.vario_p_tc, cfg.vario_tc));
        WindObserver::init_at(f!((*p).internal_wind_observer), SLOW_SAMPLING_TIME / 30.0, cfg.wind_tc, cfg.mean_wind_tc);
        WindObserver::init_at(f!((*p).user_wind_observer), SLOW_SAMPLING_TIME / time_constant(cfg.mean_wind_tc, 0.25), cfg.wind_tc, cfg.mean_wind_tc);
        put!(f!((*p).airborne_detector), AirborneDetector::new());
        // der Rest ist klein: ueber new() bauen und die uebrigen Felder einzeln uebernehmen waere doppelt, daher direkt
        put!(f!((*p).air_pressure_resampler), Pt2::new(0.025));
        f!((*p).pitot_pressure).write(0.0); f!((*p).tas).write(0.0); f!((*p).ias).write(0.0);
        f!((*p).old_gnss_timestamp_ms).write(0);
        f!((*p).gnss_velocity_3d).write(Float3Vector::default());
        f!((*p).gnss_speed).write(0.0); f!((*p).gnss_track).write(0.0); f!((*p).gnss_speed_accuracy).write(0.0);
        f!((*p).gnss_acceleration).write(Float3Vector::default());
        f!((*p).gnss_acceleration_available).write(false);
        f!((*p).previous_tas).write(0.0); f!((*p).tas_rate).write(0.0); f!((*p).gnss_heading).write(0.0);
        f!((*p).gnss_negative_altitude).write(0.0); f!((*p).gnss_fix_type).write(0);
        f!((*p).gnss_type).write(GnssType::NotDefined);
        put!(f!((*p).vario_integrator), SoaringAverager::new(SLOW_SAMPLING_TIME / time_constant(cfg.vario_int_tc, 1.0)));
        put!(f!((*p).tas_averager), Pt2::new(1.0 / 1.0 / 100.0));
        put!(f!((*p).ias_averager), Pt2::new(1.0 / 1.0 / 100.0));
        f!((*p).cfg).write(cfg);
        f!((*p).pending_event).write(0);
    }

    pub fn new(cfg: NavigatorConfig) -> Self {
        Navigator {
            ahrs: Ahrs::new(0.01, cfg.ahrs),
            atmosphere: Atmosphere::new(101325.0),
            variometer: Variometer::new(cfg.vario_p_tc, cfg.vario_tc),
            internal_wind_observer: WindObserver::new(SLOW_SAMPLING_TIME / 30.0, cfg.wind_tc, cfg.mean_wind_tc),
            user_wind_observer: WindObserver::new(SLOW_SAMPLING_TIME / time_constant(cfg.mean_wind_tc, 0.25), cfg.wind_tc, cfg.mean_wind_tc),
            airborne_detector: AirborneDetector::new(),
            air_pressure_resampler: Pt2::new(0.025),
            pitot_pressure: 0.0,
            tas: 0.0,
            ias: 0.0,
            old_gnss_timestamp_ms: 0,
            gnss_velocity_3d: Float3Vector::default(),
            gnss_speed: 0.0,
            gnss_track: 0.0,
            gnss_speed_accuracy: 0.0,
            gnss_acceleration: Float3Vector::default(),
            gnss_acceleration_available: false,
            previous_tas: 0.0,
            tas_rate: 0.0,
            gnss_heading: 0.0,
            gnss_negative_altitude: 0.0,
            gnss_fix_type: 0,
            gnss_type: GnssType::NotDefined,
            vario_integrator: SoaringAverager::new(SLOW_SAMPLING_TIME / time_constant(cfg.vario_int_tc, 1.0)),
            tas_averager: Pt2::new(1.0 / 1.0 / 100.0),
            ias_averager: Pt2::new(1.0 / 1.0 / 100.0),
            cfg,
            pending_event: 0,
        }
    }

    /// Mischbetrieb: Konfigurationswerte neu setzen, dann tune() (C++ liest configuration() in tune() erneut)
    pub fn set_config(&mut self, cfg: NavigatorConfig) { self.cfg = cfg; self.ahrs.set_config(cfg.ahrs); }
    pub fn tune(&mut self) {
        self.variometer.tune(self.cfg.vario_p_tc, self.cfg.vario_tc);
        self.vario_integrator.tune(SLOW_SAMPLING_TIME / time_constant(self.cfg.vario_int_tc, 1.0));
        self.user_wind_observer.tune(self.cfg.wind_tc, self.cfg.mean_wind_tc);
        self.ahrs.tune();
    }
    pub fn update_magnetic_induction_data(&mut self, declination: f32, inclination: f32) { self.ahrs.update_magnetic_induction_data(declination, inclination); }
    pub fn set_earth_rotation(&mut self, latitude: f32) { self.ahrs.set_earth_rotation(latitude); }
    pub fn set_gnss_type(&mut self, t: GnssType) { self.gnss_type = t; }
    pub fn get_pressure_altitude(&self) -> f32 { -self.atmosphere.get_negative_pressure_altitude() }
    pub fn get_speed_accuracy_bad_status(&self) -> bool {
        match self.gnss_type {
            GnssType::M9n => self.gnss_speed_accuracy > MAX_VELOCITY_ERROR_GNSS_M9N,
            GnssType::F9pF9p | GnssType::F9pF9h | GnssType::X20d => self.gnss_speed_accuracy > MAX_VELOCITY_ERROR_GNSS_F9X && !cfg!(feature = "mutant47"),
            GnssType::NotDefined => false,
        }
    }
    pub fn get_magnetic_disturbance_bad_status(&self) -> bool { self.ahrs.get_magnetic_disturbance() > MAGNETIC_DISTURBANCE_LIMIT }
    pub fn get_system_error_condition(&self, gnss_available: bool) -> bool {
        if !gnss_available { return true; }
        if self.get_speed_accuracy_bad_status() { return true; }
        if self.gnss_type == GnssType::M9n { return self.get_magnetic_disturbance_bad_status(); }
        self.gnss_fix_type != (SAT_FIX | SAT_HEADING)
    }
    pub fn is_airborne(&self) -> bool { self.airborne_detector.is_airborne() }
    pub fn get_gnss_speed(&self) -> f32 { self.gnss_speed }
    pub fn get_gnss_track(&self) -> f32 { self.gnss_track }
    pub fn initialize_qff_density_metering(&mut self, msl_altitude: f32) { self.atmosphere.initialize(msl_altitude); }
    pub fn feed_qff_density_metering(&mut self, pressure: f32, msl_altitude: f32) { let c = self.atmosphere.air_density_metering(pressure, msl_altitude); if c != 0 { self.pending_event = c; } }
    pub fn set_from_acc_mag(&mut self, acc: &Float3Vector, mag: &Float3Vector) { self.ahrs.attitude_setup(acc, mag); }
    pub fn set_from_euler(&mut self, r: f32, n: f32, y: f32) { self.ahrs.set_from_euler(r, n, y); }
    pub fn update_pressure(&mut self, pressure: f32) {
        self.atmosphere.set_pressure(pressure);
        self.air_pressure_resampler.respond(pressure);
    }
    pub fn reset_altitude(&mut self, gnss_altitude: f32) {
        self.variometer.reset(self.atmosphere.get_negative_pressure_altitude(), -gnss_altitude);
    }
    pub fn update_pitot(&mut self, pressure: f32) {
        self.pitot_pressure = if pressure < 0.0 { 0.0 } else { pressure };
        if self.pitot_pressure > 4500.0 { return; }
        self.tas = self.atmosphere.get_tas_from_dynamic_pressure(self.pitot_pressure);
        if self.tas > 5.0 { self.tas_averager.respond(self.tas); } else { self.tas_averager.settle(0.0); }
        self.ias = self.atmosphere.get_ias_from_dynamic_pressure(self.pitot_pressure);
        if self.ias > 5.0 { self.ias_averager.respond(self.ias); } else { self.ias_averager.settle(0.0); }
    }

    fn ahrs_view(&self) -> AhrsView {
        AhrsView { circling_state: self.ahrs.circling_state, yaw: self.ahrs.euler.yaw, body2nav: self.ahrs.body2nav }
    }

    pub fn update_at_100hz(&mut self, acc: &Float3Vector, mag: &Float3Vector, gyro: &Float3Vector, x_mag: &Float3Vector, x_mag_valid: bool) {
        let tas_step = self.tas - self.previous_tas;
        self.previous_tas = self.tas;
        if tas_step.abs() > if cfg!(feature = "mutant41") { 1.1 } else { 1.0 } {
            self.tas_rate = 0.0;
        } else {
            self.tas_rate += (tas_step * 100.0 - self.tas_rate) * if cfg!(feature = "mutant42") { 0.03 } else { 0.02 };
        }

        let mut reference_acceleration = self.gnss_acceleration;
        let mut reference_valid = true;
        if !self.gnss_acceleration_available {
            reference_acceleration = Float3Vector::default();
            if self.ias >= AIRBORNE_TRIGGER_SPEED {
                let mut air_velocity = Float3Vector::default();
                air_velocity[NORTH] = self.ahrs.attitude.get_north() * self.tas;
                air_velocity[EAST] = self.ahrs.attitude.get_east() * self.tas;
                let rotation = self.ahrs.body2nav.mul_vec(gyro);
                reference_acceleration = rotation.vector_multiply(&air_velocity);
                let along = self.tas_rate.clamp(-5.0, if cfg!(feature = "mutant43") { 6.0 } else { 5.0 });
                reference_acceleration[NORTH] += self.ahrs.attitude.get_north() * along;
                reference_acceleration[EAST] += self.ahrs.attitude.get_east() * along;
                reference_acceleration[DOWN] = 0.0;
            } else if self.airborne_detector.is_airborne() {
                reference_valid = false;
            }
        }

        self.ahrs.set_gnss_acceleration_valid(self.gnss_acceleration_available);
        self.ahrs.set_reference_acceleration_valid(reference_valid);
        self.ahrs.update(gyro, acc, mag, x_mag, x_mag_valid, &reference_acceleration, self.gnss_heading,
                         self.gnss_fix_type == (SAT_FIX | SAT_HEADING), -1.0);

        let mut heading_vector = Float3Vector::default();
        heading_vector[NORTH] = self.ahrs.attitude.get_north();
        heading_vector[EAST] = self.ahrs.attitude.get_east();
        heading_vector[DOWN] = self.ahrs.attitude.get_down();

        let airspeed_plausible = !(self.airborne_detector.is_airborne() && (self.ias < if cfg!(feature = "mutant44") { 11.0 } else { 10.0 }));
        if self.gnss_fix_type != 0 && airspeed_plausible {
            let w = self.gnss_velocity_3d - heading_vector * self.tas;
            self.internal_wind_observer.process_at_100hz(w);
            self.user_wind_observer.process_at_100hz(w);
        }

        let tas_p = self.atmosphere.get_tas_from_ias_by_pressure(self.ias);
        let wind = self.internal_wind_observer.get_speed_compensator_wind();
        self.variometer.update_at_100hz(
            &self.gnss_velocity_3d,
            &self.ahrs.acceleration_nav_frame_ins,
            &heading_vector,
            self.gnss_negative_altitude,
            self.atmosphere.get_negative_pressure_altitude(),
            tas_p,
            &wind,
            self.gnss_fix_type != 0,
        );
    }

    pub fn update_gnss_data(&mut self, c: &GnssCoordinates) {
        self.gnss_fix_type = (c.sat_fix_type & 0x03) as u32;
        if (self.gnss_fix_type & SAT_FIX) == 0 { self.gnss_fix_type = SAT_FIX_NONE; }
        if self.gnss_fix_type == SAT_FIX_NONE {
            self.gnss_velocity_3d = Float3Vector::default();
            self.gnss_acceleration = Float3Vector::default();
            self.gnss_heading = 0.0;
            self.gnss_negative_altitude = 0.0;
            self.gnss_speed_accuracy = 1000.0;
            self.gnss_speed = 0.0;
            self.gnss_track = 0.0;
            self.old_gnss_timestamp_ms = INVALID;
            self.gnss_acceleration_available = false;
        } else {
            let day_time_ms: i32 = (c.hour as i32).wrapping_mul(3600000) + (c.minute as i32) * 60000 + (c.second as i32) * 1000 + c.nano / 1000000;
            if self.old_gnss_timestamp_ms != INVALID {
                let delta_t = (day_time_ms - self.old_gnss_timestamp_ms) as f32 * 0.001;
                if delta_t > 0.001 {
                    self.gnss_acceleration[NORTH] = (c.velocity[NORTH] - self.gnss_velocity_3d[NORTH]) / delta_t;
                    self.gnss_acceleration[EAST] = (c.velocity[EAST] - self.gnss_velocity_3d[EAST]) / delta_t;
                    self.gnss_acceleration_available = true;
                }
            }
            self.gnss_velocity_3d = c.velocity;
            self.gnss_speed = fmath::sqrt(c.velocity[NORTH] * c.velocity[NORTH] + c.velocity[EAST] * c.velocity[EAST]);
            self.gnss_track = fmath::atan2(c.velocity[EAST], c.velocity[NORTH]);
            self.gnss_heading = c.rel_pos_heading;
            self.gnss_negative_altitude = -c.gnss_msl_altitude;
            self.gnss_speed_accuracy = c.speed_acc;
            self.old_gnss_timestamp_ms = day_time_ms;
        }
    }

    pub fn update_at_10hz(&mut self, static_pressure_valid: bool) -> bool {
        self.atmosphere.update_density(-self.gnss_negative_altitude, self.gnss_fix_type > 0);
        self.vario_integrator.update(self.variometer.get_active_vario(), self.ahrs.euler.yaw, self.ahrs.circling_state);
        let mut landing_detected_here = false;
        if self.gnss_fix_type > 0 {
            if !(self.airborne_detector.is_airborne() && (self.ias < 10.0)) {
                let v = self.ahrs_view();
                self.internal_wind_observer.process_at_10hz(&v);
                self.user_wind_observer.process_at_10hz(&v);
            }
            let mut criteria = 0u32;
            if self.variometer.get_speed_compensation_gnss().abs() > AIRBORNE_TRIGGER_SPEED_COMP { criteria += 1; }
            if self.gnss_velocity_3d.abs() > AIRBORNE_TRIGGER_SPEED { criteria += 1; }
            if self.ias > AIRBORNE_TRIGGER_SPEED { criteria += if cfg!(feature = "mutant45") { 2 } else { 1 }; }
            self.airborne_detector.report_to_be_airborne(criteria);
            if !self.airborne_detector.is_airborne() && self.variometer.gnss_altitude_is_current() {
                self.atmosphere.refresh_density_metering_on_ground(self.variometer.get_filtered_gnss_altitude());
            }
            if self.airborne_detector.detect_just_landed() { landing_detected_here = true; }
            if (static_pressure_valid || cfg!(feature = "mutant46")) && self.airborne_detector.is_airborne() && self.variometer.gnss_altitude_is_current() {
                let c = self.atmosphere.air_density_metering(self.air_pressure_resampler.get_output(), self.variometer.get_filtered_gnss_altitude());
                if c != 0 { self.pending_event = c; }
            }
        }
        landing_detected_here
    }

    pub fn report_data(&self) -> StateVector {
        let mut d = StateVector::default();
        d.tas = self.tas_averager.get_output();
        d.ias = self.ias_averager.get_output();
        d.ground_speed = self.get_gnss_speed();
        d.ground_track = self.get_gnss_track();
        d.euler = self.ahrs.get_euler();
        d.q = self.ahrs.attitude.e;
        d.vario = self.variometer.get_active_vario();
        d.vario_average = self.vario_integrator.get_output();
        d.user_wind = self.user_wind_observer.get_instant_value();
        d.user_wind_average = self.user_wind_observer.get_average_value();
        d.effective_vertical_acceleration = self.variometer.get_effective_vertical_acceleration();
        d.flight_mode = if self.airborne_detector.is_airborne() { self.ahrs.circling_state as u32 as f32 } else { FlightState::OnGround as u32 as f32 };
        d.turn_rate = self.ahrs.get_turn_rate();
        d.slip_angle = self.ahrs.get_slip_angle();
        d.pitch_angle = self.ahrs.get_pitch_angle();
        d.g_load = self.ahrs.get_g_load();
        d.pressure_altitude = -self.atmosphere.get_negative_pressure_altitude();
        d.magnetic_disturbance = self.ahrs.get_magnetic_disturbance();
        d.air_density = self.atmosphere.get_density();
        d.nav_induction = self.ahrs.induction_nav_frame;
        d
    }
}
