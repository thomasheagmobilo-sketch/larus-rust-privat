//! NAV_Algorithms, Teil 3: earth_induction_model und sensor_orientation_setup (ohne Persistent-Data-Datei:
//! `ParamStore` ersetzt `permanent_data_file`). `no_std`, ohne alloc.
//! Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
use crate::cmsis::fm;
use crate::earth_table::FIELD_DIRECTION;
use crate::fmath;
use crate::matrix::Matrix3;
use crate::nav_ahrs::CompassCalibrator3D;
use crate::quaternion::Quaternion;
use crate::vector::Float3Vector;

pub const INDUCTION_GRID_DEGREES: i32 = 5;
pub const INDUCTION_GRID_LATITUDES: usize = 37;
pub const INDUCTION_GRID_LONGITUDES: usize = 73;

#[derive(Clone, Copy, Debug, Default)]
pub struct InductionValues {
    pub declination: f32,
    pub inclination: f32,
    pub valid: bool,
}

/// earth_induction_model_t::get_induction_data_at
pub fn get_induction_data_at(latitude: f64, longitude: f64) -> InductionValues {
    let mut retv = InductionValues { declination: 0.0, inclination: 0.0, valid: false };
    // so geschrieben, dass auch NaN abgewiesen wird
    if !((latitude >= -90.0) && (latitude <= 90.0) && (longitude >= -180.0) && (longitude <= 180.0)) {
        return retv;
    }
    let y = (latitude + 90.0) as f32 / INDUCTION_GRID_DEGREES as f32;
    let x = (longitude + 180.0) as f32 / INDUCTION_GRID_DEGREES as f32;
    let mut i = y as i32;
    let mut j = x as i32;
    if i > INDUCTION_GRID_LATITUDES as i32 - if cfg!(feature = "mutant31") { 3 } else { 2 } { i = INDUCTION_GRID_LATITUDES as i32 - 2; }
    if j > INDUCTION_GRID_LONGITUDES as i32 - 2 { j = INDUCTION_GRID_LONGITUDES as i32 - 2; }
    let fy = y - i as f32;
    let fx = x - j as f32;
    let (i, j) = (i as usize, j as usize);
    let (omfx, omfy) = (1.0f32 - fx, 1.0f32 - fy);
    let mut v = [0.0f32; 3];
    for k in 0..3 {
        let a = FIELD_DIRECTION[i][j][k] as f32;
        let b = FIELD_DIRECTION[i][j + 1][k] as f32;
        let c = FIELD_DIRECTION[i + 1][j][k] as f32;
        let d = FIELD_DIRECTION[i + 1][j + 1][k] as f32;
        let t1 = fm(a, omfx, b * fx);
        let t2 = fm(c, omfx, d * fx);
        v[k] = fm(t1, omfy, t2 * fy);
    }
    let k180 = (180.0f64 / core::f64::consts::PI) as f32;
    retv.declination = fmath::atan2(v[1], v[0]) * k180;
    retv.inclination = fmath::atan2(v[2], fmath::sqrt(fm(v[0], v[0], v[1] * v[1]))) * k180;
    retv.valid = true;
    retv
}

/// Ersatz fuer `permanent_data_file` (nur die in sensor_orientation_setup benutzten Parameter)
#[derive(Clone, Copy, Debug, Default)]
pub struct ParamStore {
    pub mag: Option<[f32; 12]>,
    pub ext_mag: Option<[f32; 12]>,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

/// wing_tilt_is_sufficient
pub fn wing_tilt_is_sufficient(mut left: Float3Vector, mut right: Float3Vector) -> bool {
    left.normalize();
    right.normalize();
    left.vector_multiply(&right).abs() > if cfg!(feature = "mutant33") { 0.053 } else { 0.052 }
}

fn dot3(a0: f32, b0: f32, a1: f32, b1: f32, a2: f32, b2: f32) -> f32 {
    // a0*b0 + a1*b1 + a2*b2: erstes Produkt fusioniert (zweites bleibt Addend), das dritte fusioniert
    fm(a2, b2, fm(a0, b0, a1 * b1))
}

/// setup_compass_calibrator_3d
pub fn setup_compass_calibrator_3d(store: &ParamStore, cc: &mut CompassCalibrator3D, ecc: &mut CompassCalibrator3D) {
    let mut data = [0.0f32; 12];
    let mut using_orientation_defaults = false;
    let mut parameters_available = false;
    if let Some(p) = store.mag { data = p; parameters_available = true; }
    if parameters_available && !CompassCalibrator3D::is_plausible(&data, 1.0) {
        parameters_available = false;
    }
    if !parameters_available {
        let mut q = Quaternion::default();
        q.from_euler(store.roll, store.pitch, store.yaw);
        let mut m = Matrix3::default();
        q.get_rotation_matrix(&mut m);
        for r in 0..3 {
            data[4 * r] = 0.0;
            data[4 * r + 1] = m.e[r][0];
            data[4 * r + 2] = m.e[r][1];
            data[4 * r + 3] = m.e[r][2];
        }
        using_orientation_defaults = true;
    }
    cc.set_current_parameters(&data, using_orientation_defaults);
    if let Some(p) = store.ext_mag {
        if CompassCalibrator3D::is_plausible(&p, CompassCalibrator3D::EXTERNAL_FIELD_UNIT as f32) {
            ecc.set_current_parameters(&p, false);
        }
    }
}

fn rotation_of(new_mapping: &Matrix3, old_mapping: &Matrix3) -> (Matrix3, bool) {
    let mut rotation = Matrix3::default();
    let mut changed = false;
    for i in 0..3 {
        for j in 0..3 {
            rotation.e[i][j] = dot3(new_mapping.e[i][0], old_mapping.e[j][0], new_mapping.e[i][1], old_mapping.e[j][1], new_mapping.e[i][2], old_mapping.e[j][2]);
            if (rotation.e[i][j] - if i == j { 1.0 } else { 0.0 }).abs() > if cfg!(feature = "mutant32") { 1e-3 } else { 1e-4 } { changed = true; }
        }
    }
    (rotation, changed)
}

/// rotate_compass_calibration
/// Abdeckungszaehler fuer den Pruefstand
pub static ROT_FTA: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub static ROT_FTA_MEASURED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
pub fn rotate_compass_calibration(old_mapping: &Matrix3, new_mapping: &Matrix3, rotate_external: bool,
                                  store: &mut ParamStore, cc: &mut CompassCalibrator3D, ecc: &mut CompassCalibrator3D) {
    let (rotation, changed) = rotation_of(new_mapping, old_mapping);
    if !changed { return; }
    if cc.is_measured() {
        let mut p = [0.0f32; 12];
        p.copy_from_slice(cc.get_current_parameters().unwrap());
        CompassCalibrator3D::rotate_parameters(&mut p, &rotation);
        store.mag = Some(p);
    }
    if rotate_external { ROT_FTA.fetch_add(1, core::sync::atomic::Ordering::Relaxed); }
    if rotate_external && ecc.is_measured() {
        ROT_FTA_MEASURED.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        let mut p = [0.0f32; 12];
        p.copy_from_slice(ecc.get_current_parameters().unwrap());
        CompassCalibrator3D::rotate_parameters(&mut p, &rotation);
        store.ext_mag = Some(p);
    }
    cc.start_learning();
    ecc.start_learning();
}

/// rotate_stored_compass_calibration
pub fn rotate_stored_compass_calibration(old_angles: &[f32; 3], new_angles: &[f32; 3], store: &mut ParamStore) {
    let mut parameters = match store.mag { Some(p) => p, None => return };
    let (mut old_mapping, mut new_mapping) = (Matrix3::default(), Matrix3::default());
    let mut q = Quaternion::default();
    q.from_euler(old_angles[0], old_angles[1], old_angles[2]);
    q.get_rotation_matrix(&mut old_mapping);
    q.from_euler(new_angles[0], new_angles[1], new_angles[2]);
    q.get_rotation_matrix(&mut new_mapping);
    let (rotation, changed) = rotation_of(&new_mapping, &old_mapping);
    if !changed { return; }
    CompassCalibrator3D::rotate_parameters(&mut parameters, &rotation);
    store.mag = Some(parameters);
}
