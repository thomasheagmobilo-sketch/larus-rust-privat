//! Organizer-Pruefstand: Rust-`Organizer` (nav_organizer.rs) gegen die unveraenderte C++-Datei organizer.cpp (Host, g++ -ffp-contract=off).
//! Aufruf: org_check [Seeds=40] [Schritte=1500]   Ausgabe: Zahl der Operationen/Felder, Abweichungen, erste Abweichung.
use larus_algo::nav_misc::ParamStore;
use larus_algo::nav_navigator::GnssCoordinates;
use larus_algo::nav_organizer::*;
use larus_algo::Float3Vector;

extern "C" { fn org_run(rec: *const f32, out: *mut f32); }

struct TestHost { conf: [f32; 15], store: ParamStore, acc: Option<[f32; 6]>, events: Vec<u32>, writes: Vec<(u32, f32)>, state: u32 }
fn id_of(c: Conf) -> u32 { match c { Conf::SensTiltRoll => 1, Conf::SensTiltPitch => 2, Conf::SensTiltYaw => 3, _ => 99 } }
impl Host for TestHost {
    fn config(&self, id: Conf) -> f32 { self.conf[id as usize] }
    fn write_eeprom_value(&mut self, id: Conf, v: f32) -> bool {
        self.writes.push((id_of(id), v));
        self.conf[id as usize] = v;
        match id { Conf::SensTiltRoll => self.store.roll = v, Conf::SensTiltPitch => self.store.pitch = v, Conf::SensTiltYaw => self.store.yaw = v, _ => {} }
        true
    }
    fn param_store(&mut self) -> &mut ParamStore { &mut self.store }
    fn acc_calibration(&self) -> Option<[f32; 6]> { self.acc }
    fn store_acc_calibration(&mut self, c: &[f32; 6]) { self.acc = Some(*c); }
    fn signal_event(&mut self, code: u32) { self.events.push(code); }
    fn system_state(&self) -> u32 { self.state }
    fn set_state(&mut self, m: u32) { self.state |= m; }
    fn clear_state(&mut self, m: u32) { self.state &= !m; }
}

thread_local! { static PRE: std::cell::Cell<u32> = std::cell::Cell::new(0); }
fn pre_set(o: &Organizer<TestHost>) { PRE.with(|p| p.set(o.host.state)); }

struct Rng(u32);
impl Rng {
    fn u(&mut self) -> u32 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 17; self.0 ^= self.0 << 5; self.0 }
    fn f(&mut self) -> f32 { (self.u() >> 8) as f32 / 16777216.0 * 2.0 - 1.0 }
    fn pick<T: Copy>(&mut self, v: &[T]) -> T { v[self.u() as usize % v.len()] }
}

fn snapshot(o: &Organizer<TestHost>, ret: f32) -> [f32; 256] {
    let mut out = [0.0f32; 256];
    out[0] = ret; out[1] = o.host.state as f32; out[2] = o.host.events.len() as f32; out[3] = (o.host.writes.len() * 2) as f32;
    for (i, e) in o.host.events.iter().take(12).enumerate() { out[4 + i] = *e as f32; }
    for (i, w) in o.host.writes.iter().take(6).enumerate() { out[16 + 2 * i] = w.0 as f32; out[17 + 2 * i] = w.1; }
    out[28] = o.host.conf[3]; out[29] = o.host.conf[4]; out[30] = o.host.conf[5];
    let d = o.report_data();
    let mut v: Vec<f32> = vec![d.tas, d.ias, d.ground_speed, d.ground_track, d.euler.roll, d.euler.pitch, d.euler.yaw];
    v.extend_from_slice(&d.q);
    v.extend_from_slice(&[d.vario, d.vario_average]);
    for i in 0..3 { v.push(d.user_wind[i]); }
    for i in 0..3 { v.push(d.user_wind_average[i]); }
    v.extend_from_slice(&[d.effective_vertical_acceleration, d.flight_mode, d.turn_rate, d.slip_angle, d.pitch_angle, d.g_load, d.pressure_altitude, d.magnetic_disturbance, d.air_density]);
    for i in 0..3 { v.push(d.nav_induction[i]); }
    for (i, x) in v.iter().enumerate() { out[40 + i] = *x; }
    let mut w: Vec<f32> = vec![];
    for i in 0..3 { for j in 0..3 { w.push(o.sensor_mapping.e[i][j]); } }
    for i in 0..3 { w.push(o.accelerometer_offset[i]); }
    for i in 0..3 { w.push(o.accelerometer_gain[i]); }
    w.extend_from_slice(&[o.pitot_offset, o.pitot_span, o.qnh_offset, o.acceleration_calibration_time_to_go as f32,
        o.acceleration_measurement_complete as f32, o.acceleration_count_down as f32, o.samples_outside as f32, o.attitude_in_progress as u32 as f32, o.va_counter as f32]);
    for c in [o.collection.left, o.collection.right, o.collection.level] { for i in 0..3 { w.push(c[i]); } }
    w.extend_from_slice(&[o.magnetic_induction_update_counter as f32, o.system_error_counter as f32]);
    for i in 0..6 { w.push(o.acceleration_sums[i]); }
    match o.host.acc { Some(a) => { w.push(1.0); w.extend_from_slice(&a); } None => { w.push(0.0); w.extend_from_slice(&[0.0; 6]); } }
    match o.host.store.mag { Some(a) => { w.push(1.0); w.extend_from_slice(&a); } None => { w.push(0.0); w.extend_from_slice(&[0.0; 12]); } }
    let cc = &o.navigator.ahrs.compass_calibrator;
    match cc.get_current_parameters() { Some(p) => { w.push(1.0); w.extend_from_slice(p); } None => { w.push(0.0); w.extend_from_slice(&[0.0; 12]); } }
    w.push(cc.calibration_status as u32 as f32);
    w.push(o.navigator.ahrs.euler.yaw);
    match o.host.store.ext_mag { Some(a) => { w.push(1.0); w.extend_from_slice(&a); } None => { w.push(0.0); w.extend_from_slice(&[0.0; 12]); } }
    let ec = &o.navigator.ahrs.external_compass_calibrator;
    match ec.get_current_parameters() { Some(p) => { w.push(1.0); w.extend_from_slice(p); } None => { w.push(0.0); w.extend_from_slice(&[0.0; 12]); } }
    w.push(ec.calibration_status as u32 as f32);
    for (i, x) in w.iter().enumerate() { out[80 + i] = *x; }
    out
}

const NAMES: [&str; 12] = ["reset", "init_before", "init_after", "update_100Hz", "update_10Hz", "on_command", "update_gnss", "pressure", "manage_attitude_setup", "set_attitude", "report", "poke_updated"];

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let seeds: u32 = a.get(1).and_then(|s| s.parse().ok()).unwrap_or(40);
    let steps: u32 = a.get(2).and_then(|s| s.parse().ok()).unwrap_or(1500);
    let (mut ops, mut fields, mut bad_ops, mut bad_fields) = (0u64, 0u64, 0u64, 0u64);
    let mut per_op = [[0u64; 2]; 12];
    let mut first: Option<String> = None;
    let mut cmd_counts = [0u32; 10];
    let (mut n_cal_done, mut n_writes, mut n_landings, mut n_sysmask) = (0u32, 0u32, 0u32, 0u32);
    let only: Option<u32> = std::env::var("ORG_SEED").ok().and_then(|v| v.parse().ok());
    for seed in 1..=seeds {
        if let Some(o) = only { if o != seed { continue; } }
        let mut r = Rng(0x9E37_79B9u32.wrapping_mul(seed) | 1);
        let plausible_pitch = r.u() % 4 != 0;
        let conf: [f32; 15] = [
            if plausible_pitch { 30.0 * r.f() } else { 5.0e4 }, // pitot offset (manchmal unplausibel)
            if plausible_pitch { 1.0 + 0.1 * r.f() } else { 3.0 },
            100.0 * r.f(),
            if r.u() % 3 == 0 { 0.0 } else { 3.1 * r.f() }, 0.3 * r.f(), if r.u() % 3 == 0 { 0.0 } else { 3.1 * r.f() },
            r.pick(&[0.0, 0.3, 0.1]), r.pick(&[0.0, 0.2]), r.pick(&[1.44, 1.0, 0.2]), r.pick(&[1.0, 2.0, 3.0]),
            r.pick(&[3.0, 2.0]), r.pick(&[2.0, 1.0]), r.pick(&[5.0, 2.0]), r.pick(&[30.0, 60.0]), r.pick(&[30.0, 20.0]),
        ];
        let mut state0 = MS5611_STATIC_AVAILABLE | GNSS_AVAILABLE;
        if r.u() % 3 == 0 { state0 &= !MS5611_STATIC_AVAILABLE; }
        if r.u() % 3 == 0 { state0 |= EXTERNAL_MAGNETOMETER_AVAILABLE; }
        let has_mag = r.u() % 2 == 0; let has_ext = r.u() % 3 == 0 && std::env::var("ORG_NOEXT").is_err(); let has_acc = r.u() % 2 == 0;
        let mut mag = [0.0f32; 12];
        for rw in 0..3 { for c in 0..3 { mag[4 * rw + 1 + c] = if rw == c { 1.0 + 0.05 * r.f() } else { 0.05 * r.f() }; } mag[4 * rw] = 0.02 * r.f(); }
        let mut ext = mag; for x in ext.iter_mut() { *x *= 48.0 / 48.0; }
        let acc_cal: [f32; 6] = [0.01 * r.f(), 1.0 + 0.02 * r.f(), 0.01 * r.f(), 1.0 + 0.02 * r.f(), 0.01 * r.f(), if r.u() % 5 == 0 { 2.0 } else { 1.0 + 0.02 * r.f() }];

        let mut host = TestHost { conf, store: ParamStore { mag: if has_mag { Some(mag) } else { None }, ext_mag: if has_ext { Some(ext) } else { None }, roll: conf[3], pitch: conf[4], yaw: conf[5] },
            acc: if has_acc { Some(acc_cal) } else { None }, events: vec![], writes: vec![], state: state0 };
        // C++-Seite zuruecksetzen
        let mut rec = [0.0f32; 256];
        rec[0] = 0.0;
        rec[1..16].copy_from_slice(&conf);
        rec[16] = has_mag as u32 as f32; rec[17..29].copy_from_slice(&mag);
        rec[29] = has_ext as u32 as f32; rec[30..42].copy_from_slice(&ext);
        rec[42] = has_acc as u32 as f32; rec[43..49].copy_from_slice(&acc_cal);
        rec[49] = state0 as f32;
        if std::env::var("ORG_DBG").is_ok() { eprintln!("seed {seed}: has_acc {has_acc} {:?} has_mag {has_mag} has_ext {has_ext} conf {:?} state {state0:x}", acc_cal, conf); }
        host.events.clear();
        let mut org = Organizer::new(host);
        let mut ops_seq: Vec<[f32; 256]> = vec![rec];
        let mut results: Vec<[f32; 256]> = vec![snapshot(&org, 0.0)];

        // Hilfen zum Erzeugen der Eingaben
        let fix = r.pick(&[0u8, 1, 3, 3, 1]);
        let lat0 = ((48.0 + r.f() * 10.0) as f32) as f64; let lon0 = ((8.0 + r.f() * 10.0) as f32) as f64;
        let mut t_ms: i32 = 36_000_000;
        let mut alt = 600.0f32 + 300.0 * r.f();
        let speed0 = r.pick(&[0.0f32, 25.0, 30.0]);
        let mut heading = r.f() * 3.0;
        let mut m = MeasurementData::default();
        let mut gps = DGnssCoordinates::default();
        let mut x_mag = Float3Vector::default();
        let mut system_state = state0;
        let sample = |r: &mut Rng, m: &mut MeasurementData, pose: u32, speed: f32, turn: f32, alt: f32| {
            // Lage ueber pose: 0 = Normal (Flug/Boden), 1..6 = Kalibrierstellungen (links/rechts/level, vorne/hinten...)
            let g = 9.81f32;
            let base: [f32; 3] = match pose { 1 => [0.0, g, 0.0], 2 => [0.0, 0.0, g], 3 => [0.0, 0.0, -g], 4 => [g, 0.0, 0.0], 5 => [-g, 0.0, 0.0], 6 => [0.0, -g, 0.0], 7 => [g * 0.3, g * 0.1, -g * 0.95], 8 => [-g * 0.2, -g * 0.7, -g * 0.7], 9 => [0.405, 0.0, g], 10 => [0.0, -0.405, -g], 11 => [0.0, 0.405, g], _ => [0.0, 0.0, -g] };
            for i in 0..3 { m.acc[i] = base[i] + 0.15 * r.f(); }
            m.gyro = Float3Vector::new([0.01 * r.f(), 0.01 * r.f(), turn + 0.01 * r.f()]);
            m.mag = Float3Vector::new([0.4 + 0.02 * r.f(), 0.1 * r.f() + 0.05, 0.8 + 0.02 * r.f()]);
            m.pitot_pressure = 0.6 * speed * speed + 5.0 * r.f();
            m.static_pressure = 95000.0 - 8.0 * (alt - 600.0) + 3.0 * r.f();
        };
        let mut push = |org: &mut Organizer<TestHost>, mut rec: [f32; 256], ret: f32, ops_seq: &mut Vec<[f32; 256]>, results: &mut Vec<[f32; 256]>| {
            rec[255] = PRE.with(|p| p.get()) as f32;
            ops_seq.push(rec); results.push(snapshot(org, ret));
        };
        fn put_m(rec: &mut [f32], m: &MeasurementData) {
            for i in 0..3 { rec[i] = m.acc[i]; rec[3 + i] = m.gyro[i]; rec[6 + i] = m.mag[i]; }
            rec[9] = m.pitot_pressure; rec[10] = m.static_pressure;
        }
        fn put_c(rec: &mut [f32], c: &DGnssCoordinates) {
            rec[0] = c.latitude as f32; rec[1] = c.longitude as f32; rec[2] = c.c.gnss_msl_altitude;
            for i in 0..3 { rec[3 + i] = c.c.velocity[i]; }
            rec[6] = c.c.speed_acc; rec[7] = c.c.hour as f32; rec[8] = c.c.minute as f32; rec[9] = c.c.second as f32;
            rec[10] = c.c.sat_fix_type as f32; rec[11] = c.c.nano as f32; rec[12] = c.c.rel_pos_heading;
        }
        let mut make_gps = |r: &mut Rng, gps: &mut DGnssCoordinates, t_ms: i32, alt: f32, speed: f32, heading: f32, fix: u8| {
            let ms = t_ms.rem_euclid(86_400_000);
            let mut c = GnssCoordinates::default();
            c.gnss_msl_altitude = alt; c.velocity = Float3Vector::new([speed * heading.cos() + 0.1 * r.f(), speed * heading.sin() + 0.1 * r.f(), -0.5 + 0.2 * r.f()]);
            c.speed_acc = r.pick(&[0.05, 0.1, 0.2, 0.5]);
            c.hour = (ms / 3_600_000) as u8; c.minute = ((ms / 60_000) % 60) as u8; c.second = ((ms / 1000) % 60) as u8;
            c.sat_fix_type = fix; c.nano = (ms % 1000) * 1_000_000 - 500_000_000 * ((ms % 1000) / 500); c.rel_pos_heading = heading + 0.02 * r.f();
            gps.c = c; gps.latitude = lat0; gps.longitude = lon0;
        };

        // 1. init_before
        pre_set(&org);
        org.initialize_before_measurement();
        let mut rec = [0.0f32; 256]; rec[0] = 1.0; push(&mut org, rec, 0.0, &mut ops_seq, &mut results);
        // 2. init_after
        sample(&mut r, &mut m, 0, speed0, 0.0, alt); make_gps(&mut r, &mut gps, t_ms, alt, speed0, heading, fix);
        pre_set(&org);
        org.initialize_after_first_measurement(&gps, &m);
        let mut rec = [0.0f32; 256]; rec[0] = 2.0; put_m(&mut rec[1..], &m); put_c(&mut rec[12..], &gps); push(&mut org, rec, 0.0, &mut ops_seq, &mut results);

        let mut pose = 0u32; let mut pose_left = 0u32;
        let mut speed = speed0; let mut turn = 0.0f32;
        let mut va_pending: Option<u32> = None;
        for i in 0..steps {
            // Szenario: Kalibrierstellungen (Beschleunigungsmesser-Kalibrierung) und Flugphasen
            let mode = seed % 3; // 0: Zufall, 1: Beschleunigungs-Kalibrierung (6 Lagen), 2: Sensor-Orientierung (links/rechts/level/setzen, Feinabgleich)
            let scripted: Option<u32> = match mode {
                1 if i < 1600 => Some(1 + i / 260),
                2 => match i { 100..=219 => Some(8), 300..=419 => Some(7), 500..=619 => Some(0), 700..=1220 => Some(0), _ => None },
                _ => None,
            };
            let script_cmd: Option<u32> = if mode == 2 { match i { 100 => Some(1), 300 => Some(2), 500 => Some(3), 700 => Some(4), 900 => Some(5), 1100 => Some(4), _ => None } } else { None };
            if let Some(p) = scripted { pose = p; pose_left = 5; speed = 0.0; turn = 0.0; }
            else if pose_left == 0 {
                let kind = r.u() % 10;
                if kind < 3 { pose = 1 + r.u() % 6; pose_left = 260; }
                else if kind == 3 { pose = 7 + r.u() % 5; pose_left = 150; }
                else { pose = 0; pose_left = 100 + r.u() % 300; speed = r.pick(&[0.0f32, 15.0, 25.0, 33.0, 45.0]); turn = r.pick(&[0.0f32, 0.0, 0.3, -0.3]); }
            }
            pose_left -= 1;
            alt += 0.01 * (r.f() - 0.2) * (speed / 20.0); heading += turn * 0.01; t_ms += 10;
            // Systemzustand wechselt gelegentlich
            if r.u() % 400 == 0 { system_state ^= r.pick(&[MS5611_STATIC_AVAILABLE, GNSS_AVAILABLE, EXTERNAL_MAGNETOMETER_AVAILABLE]); org.host.state = (org.host.state & !(MS5611_STATIC_AVAILABLE | GNSS_AVAILABLE | EXTERNAL_MAGNETOMETER_AVAILABLE)) | (system_state & (MS5611_STATIC_AVAILABLE | GNSS_AVAILABLE | EXTERNAL_MAGNETOMETER_AVAILABLE)); 
                // C++-Seite: Systemzustand per Reset-freier Operation setzen ist nicht vorgesehen -> diese Aenderung wird im Eingabesatz mitgegeben (op 3: Wert, op 4/5: globale Variable)
            }
            sample(&mut r, &mut m, pose, speed, turn, alt);
            x_mag = Float3Vector::new([0.4 * 48.0 * (1.0 + 0.01 * r.f()), 5.0, 38.0]);
            // 100 Hz
            pre_set(&org);
            org.on_new_pressure_data(m.static_pressure, m.pitot_pressure);
            let mut rec = [0.0f32; 256]; rec[0] = 7.0; rec[1] = m.static_pressure; rec[2] = m.pitot_pressure; push(&mut org, rec, 0.0, &mut ops_seq, &mut results);
            let st_in = org.host.state;
            pre_set(&org);
            org.update_at_100_hz(&m, st_in, &x_mag);
            let mut rec = [0.0f32; 256]; rec[0] = 3.0; put_m(&mut rec[1..], &m); rec[12] = st_in as f32; for k in 0..3 { rec[13 + k] = x_mag[k]; }
            push(&mut org, rec, 0.0, &mut ops_seq, &mut results);
            if i % 5 == 0 { // GNSS 20 Hz
                make_gps(&mut r, &mut gps, t_ms, alt, speed, heading, if i % 997 > 900 { 0 } else { fix });
                pre_set(&org);
                org.update_gnss_data(&gps);
                let mut rec = [0.0f32; 256]; rec[0] = 6.0; put_c(&mut rec[1..], &gps); push(&mut org, rec, 0.0, &mut ops_seq, &mut results);
            }
            if r.u() % 120 == 0 { // Test: Kalibrierung als aktualisiert markieren (wie nach calculate() + Ende des Kreisflugs)
                let (fm_, fe_) = (r.u() % 2 == 0, r.u() % 2 == 0);
                org.navigator.ahrs.magnetic_calibration_updated = fm_; org.navigator.ahrs.external_magnetic_calibration_updated = fe_;
                let mut np = [[0.0f32; 12]; 2];
                for k in 0..2 { for rw in 0..3 { for c in 0..3 { np[k][4 * rw + 1 + c] = if rw == c { 1.0 + 0.05 * r.f() } else { 0.05 * r.f() }; } np[k][4 * rw] = 0.02 * r.f(); } }
                if fm_ { org.navigator.ahrs.compass_calibrator.set_current_parameters(&np[0], false); }
                if fe_ { org.navigator.ahrs.external_compass_calibrator.set_current_parameters(&np[1], false); }
                let mut rec = [0.0f32; 256]; rec[0] = 11.0; rec[1] = fm_ as u32 as f32; rec[2] = fe_ as u32 as f32;
                for k in 0..12 { rec[3 + k] = np[0][k]; rec[15 + k] = np[1][k]; }
                push(&mut org, rec, 0.0, &mut ops_seq, &mut results);
            }
            if i % 10 == 9 { // 10 Hz
                pre_set(&org);
                let landed = org.update_at_10hz(&gps, &m);
                if landed { n_landings += 1; }
                let mut rec = [0.0f32; 256]; rec[0] = 4.0; put_c(&mut rec[1..], &gps); put_m(&mut rec[14..], &m);
                push(&mut org, rec, landed as u32 as f32, &mut ops_seq, &mut results);
            }
            if va_pending.is_some() || org.va_counter != 0 {
                pre_set(&org);
                let _ = org.manage_attitude_setup_in_progress(&m.acc);
                let mut rec = [0.0f32; 256]; rec[0] = 8.0; put_m(&mut rec[1..], &m); push(&mut org, rec, 0.0, &mut ops_seq, &mut results);
                va_pending = None;
            }
            // Kommandos
            if script_cmd.is_some() || (scripted.is_none() && i % 53 == 17 && r.u() % 3 == 0) {
                let cmd = match script_cmd { Some(c) => c, None => r.pick(&[1u32, 2, 3, 4, 4, 5, 6, 7, 8, 9, 0]) };
                cmd_counts[cmd as usize] += 1;
                pre_set(&org);
                if std::env::var("ORG_DBG2").is_ok() && cmd == 4 { let cc = &org.navigator.ahrs.compass_calibrator; eprintln!("Rust pre cmd4: measured {} status {} p0 {:?} coll L {} {} {}", cc.is_measured(), cc.calibration_status as u32, cc.get_current_parameters().map(|p| p[0]), org.collection.left[0], org.collection.right[0], org.collection.level[0]); }
                let pm = org.sensor_mapping;
                let ret = org.on_command(Command::from_index(cmd), &gps, &m);
                if std::env::var("ORG_DBG2").is_ok() && cmd == 4 { let mut mx = 0.0f32; for i in 0..3 { for j in 0..3 { let r = org.sensor_mapping.e[i][0]*pm.e[j][0]+org.sensor_mapping.e[i][1]*pm.e[j][1]+org.sensor_mapping.e[i][2]*pm.e[j][2]; let d = (r-(if i==j {1.0} else {0.0})).abs(); if d>mx {mx=d;} } } let cc = &org.navigator.ahrs.compass_calibrator; eprintln!("Rust post cmd4: ret {} maxdev {} measured {} status {}", ret as u32, mx, cc.is_measured(), cc.calibration_status as u32); }
                let mut rec = [0.0f32; 256]; rec[0] = 5.0; rec[1] = cmd as f32; put_c(&mut rec[2..], &gps); put_m(&mut rec[15..], &m);
                push(&mut org, rec, ret as u32 as f32, &mut ops_seq, &mut results);
                if cmd >= 1 && cmd <= 3 || cmd == 5 { va_pending = Some(cmd); }
                // Konfiguration aendern (wie ein CAN-Kommando es tut): beide Seiten bekommen sie ueber einen neuen Kommandosatz nicht - nicht noetig
            }
            if i % 400 == 399 && r.u() % 2 == 0 { // gelegentlich set_attitude
                let (a0, a1, a2) = (0.1 * r.f(), 0.1 * r.f(), 3.0 * r.f());
                pre_set(&org);
                org.set_attitude(a0, a1, a2);
                let mut rec = [0.0f32; 256]; rec[0] = 9.0; rec[1] = a0; rec[2] = a1; rec[3] = a2; push(&mut org, rec, 0.0, &mut ops_seq, &mut results);
            }
        }
        n_cal_done += org.host.events.iter().filter(|e| **e == ACCELERATION_CALIBRATION_DONE).count() as u32;
        n_writes += org.host.writes.len() as u32;
        if org.host.state & SYSTEM_ERROR != 0 { n_sysmask += 1; }

        // C++-Wiederholung: gleiche Operationsfolge; die globale Variable system_state steht vor jeder Operation (rec[255]) auf dem Rust-Wert
        for (k, rec) in ops_seq.iter().enumerate() {
            let mut out = [0.0f32; 256];
            unsafe { org_run(rec.as_ptr(), out.as_mut_ptr()) };
            let res = &results[k];
            let opn = rec[0] as usize;
            ops += 1; per_op[opn][0] += 1;
            let mut op_bad = false;
            for j in 0..256 {
                fields += 1;
                if out[j].to_bits() != res[j].to_bits() && !(out[j].is_nan() && res[j].is_nan()) {
                    bad_fields += 1; op_bad = true;
                    if std::env::var("ORG_DBG").is_ok() && ops < 400000 { eprintln!("op {k} {} (arg {}) feld {j}: C++ {:e} Rust {:e}", NAMES[opn], rec[1], out[j], res[j]); }
                    if first.is_none() { first = Some(format!("Seed {seed} Op {k} ({}) Feld {j}: C++ {:e} Rust {:e}", NAMES[opn], out[j], res[j])); }
                }
            }
            if op_bad { bad_ops += 1; per_op[opn][1] += 1; }
        }
    }
    println!("Organizer-Pruefstand: {seeds} Laeufe a {steps} Schritte");
    println!("  Operationen: {ops}, verglichene Felder: {fields}");
    println!("  Operationen mit Abweichung: {bad_ops}, Felder mit Abweichung: {bad_fields}");
    println!("  Abdeckung: Kommandos {:?} (Index = communicator_command_t), Beschleunigungs-Kalibrierung abgeschlossen: {n_cal_done}, EEPROM-Schreibzugriffe: {n_writes}, Landungen: {n_landings}, SYSTEM_ERROR am Ende: {n_sysmask}", cmd_counts);
    for (i, n) in NAMES.iter().enumerate() { println!("    {:24} {:>8} Operationen, {:>6} abweichend", n, per_op[i][0], per_op[i][1]); }
    println!("  Feinabgleich-Drehung mit externem Kompass: {} Aufrufe, davon mit gemessenem externem Kalibrierer {}", larus_algo::nav_misc::ROT_FTA.load(std::sync::atomic::Ordering::Relaxed), larus_algo::nav_misc::ROT_FTA_MEASURED.load(std::sync::atomic::Ordering::Relaxed));
    if let Some(f) = first { println!("  erste Abweichung: {f}"); }
}

