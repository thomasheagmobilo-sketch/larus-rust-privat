// C++-Referenz Teil 2 (Einheit 5): compass_calibrator_3D::calculate, earth_induction_model, sensor_orientation_setup,
// spaeter wind_observer & Co. Originaldateien unveraendert. Eintrag: 256 Floats [id,p0,p1,p2,252 Werte] -> 256 Floats.
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stddef.h>
#include <new>
#include <stdio.h>
#define private public
#include "AHRS.h"
#include "navigator.h"
#include "wind_observer.h"
#include "soaring_flight_averager.h"
#include "airborne_detector.h"
#include "gyro_gain_adjust.h"
#include "compass_calibrator_3D.h"
#include "earth_induction_model.h"
#include "sensor_orientation_setup.h"
#include "abstract_EEPROM_storage.h"
#undef private

extern compass_calibrator_3D_t compass_calibrator_3D;
extern compass_calibrator_3D_t external_compass_calibrator_3D;
extern float g_conf[256];
static magnetic_calculation_data_t mag2;
static uint32_t flash2[512];

#pragma GCC push_options
#pragma GCC optimize ("fp-contract=off")
static float nz2( uint32_t i, uint32_t ch)
{
  uint32_t h = i * 2654435761u + ch * 40503u + 12345u;
  h ^= h >> 15; h *= 2246822519u; h ^= h >> 13; h *= 3266489917u; h ^= h >> 16;
  return (float)((int)((h >> 8) & 0xFFFF) - 32768) / 32768.0f;
}
static float nm2( float a, float b) { volatile float r = a * b; return r; }
static float na2( float a, float b) { volatile float r = a + b; return r; }
static unsigned crit_of( float r, float p)
{
  float rr = nm2( na2( r, 1.0f), 0.5f);
  float t2 = na2( p, nm2( na2( 1.0f, -p), 0.5f));
  return rr < p ? 3u : (rr < t2 ? 0u : 1u);
}
static float sector_heading( unsigned s, bool defaults, bool &right)
{
  const float R = compass_calibrator_3D_t::OBSERVATIONS / M_PI_F / TWO / TWO; // RECIP_SECTOR_SIZE
  right = false;
  if( defaults)
    return nm2( na2( (float)s, 0.5f) / (R * 2.0f), 1.0f);
  right = s >= 20;
  return nm2( na2( (float)(s % 20), 0.5f) / R, 1.0f);
}
#pragma GCC pop_options

// Neuanlage wie ein statisches Objekt (alles Null): -flifetime-dse wirft sonst das memset vor placement-new weg
static void fresh( compass_calibrator_3D_t & cc)
{
  memset( (void *)&cc, 0, sizeof cc);
  new (&cc) compass_calibrator_3D_t( mag2);
  memset( (void *)cc.c, 0, sizeof cc.c); memset( (void *)cc.observation_matrix, 0, sizeof cc.observation_matrix);
  memset( (void *)cc.target_vector, 0, sizeof cc.target_vector);
}
static void put_params( float * q, const float * p) { for( int i = 0; i < 12; i++) q[i] = p[i]; }

extern "C" void n2_run( const float * rec, float * out)
{
  int id = (int) rec[0]; float p0 = rec[1], p1 = rec[2], p2 = rec[3]; const float * x = rec + 4;
  for( int i = 0; i < 256; i++) out[i] = 0.0f;
  switch( id)
  {
  case 5: { // compass_calibrator_3D::calculate
    bool ext = ((int)p0 & 1) != 0;
    int st = ((int)p0 >> 1) & 3; // 0 Orientierungs-Standard, 1 INITIAL, 2 ungueltig, 3 INITIAL und 2. Parametersatz
    compass_calibrator_3D_t & cc = ext ? external_compass_calibrator_3D : compass_calibrator_3D;
    fresh( cc);
    float params[12]; for( int i = 0; i < 12; i++) params[i] = x[240 + i];
    if( st == 0) cc.set_current_parameters( params, true);
    else if( st == 1 || st == 3) cc.set_current_parameters( params, false);
    if( st == 3) cc.set_current_parameters( params, false);
    float mag_dist = p1, err = p2;
    for( int round = 0; round < 3; round++)
    {
      float * o = out + 80 * 0 + 40 * round;
      float obs[40][3], expd[40][3];
      float amp = round == 0 ? 0.0f : 0.01f;
      for( int s = 0; s < 40; s++)
        for( int k = 0; k < 3; k++)
        {
          obs[s][k] = na2( x[3 * s + k], nm2( amp, nz2( s + 100 * round, k)));
          expd[s][k] = na2( x[120 + 3 * s + k], nm2( amp * 0.1f, nz2( s + 100 * round, 3 + k)));
        }
      bool defaults = cc.calibration_status == compass_calibrator_3D_t::USING_ORIENTATION_DEFAULTS;
      unsigned trues = 0;
      for( int s = 0; s < 40; s++)
      {
        bool right; float h = sector_heading( s, defaults, right);
        float3vector ob, ex; for( int k = 0; k < 3; k++) { ob[k] = obs[s][k]; ex[k] = expd[s][k]; }
        if( cc.learn( ob, ex, h, right, err, mag_dist)) ++trues;
      }
      { bool right; float h = sector_heading( 0, defaults, right);
        float3vector ob, ex; for( int k = 0; k < 3; k++) { ob[k] = obs[0][k]; ex[k] = expd[0][k]; }
        if( cc.learn( ob, ex, h, right, err, mag_dist)) ++trues; }
      o[34] = (float)cc.populated_sectors; o[35] = cc.mag_disturbance_sum; o[36] = (float)cc.last_sector_collected;
      bool r = cc.calculate();
      o[0] = r ? 1.0f : 0.0f; o[1] = (float)cc.calibration_status; o[2] = (float)cc.buffer_used_for_calibration; o[3] = (float)trues;
      for( int i = 0; i < 12; i++) { o[4 + i] = cc.c[0][i / 4][i % 4]; o[16 + i] = cc.c[1][i / 4][i % 4]; }
      float3vector v0, v1; for( int k = 0; k < 3; k++) { v0[k] = obs[0][k]; v1[k] = obs[1][k]; }
      float3vector c0 = cc.calibrate( v0), c1 = cc.calibrate( v1);
      for( int k = 0; k < 3; k++) { o[28 + k] = c0[k]; o[31 + k] = c1[k]; }
      o[37] = (float)cc.populated_sectors;
    }
    break; }
  case 6: { // earth_induction_model: 63 Auswertungen je Eintrag
    for( int e = 0; e < 63; e++)
    {
      double lat = (double)x[4 * e] + (double)x[4 * e + 1] * 1e-5;
      double lon = (double)x[4 * e + 2] + (double)x[4 * e + 3] * 1e-5;
      induction_values v = earth_induction_model.get_induction_data_at( lat, lon);
      out[3 * e] = v.declination; out[3 * e + 1] = v.inclination; out[3 * e + 2] = v.valid ? 1.0f : 0.0f;
    }
    break; }
  case 7: { // sensor_orientation_setup
    int mode = (int)p0;
    if( mode == 0)
    { // setup_compass_calibrator_3d
      memset( flash2, 0xff, sizeof flash2);
      permanent_data_file.initialize_memory_area( flash2, flash2 + 512);
      permanent_data_file.set_memory_virgin( flash2, flash2 + 512);
      int flags = (int)p1;
      permanent_data_file.store_data( SENS_TILT_ROLL, 1, x + 24); permanent_data_file.store_data( SENS_TILT_PITCH, 1, x + 25);
      permanent_data_file.store_data( SENS_TILT_YAW, 1, x + 26);
      if( flags & 1) permanent_data_file.store_data( MAG_SENSOR_XFER_MATRIX, 12, x);
      if( flags & 2) permanent_data_file.store_data( EXT_MAG_SENSOR_XFER_MATRIX, 12, x + 12);
      fresh( compass_calibrator_3D); fresh( external_compass_calibrator_3D);
      setup_compass_calibrator_3d();
      out[0] = (float)compass_calibrator_3D.calibration_status; out[1] = (float)compass_calibrator_3D.buffer_used_for_calibration;
      if( compass_calibrator_3D.available()) put_params( out + 2, compass_calibrator_3D.get_current_parameters());
      out[14] = (float)external_compass_calibrator_3D.calibration_status; out[15] = (float)external_compass_calibrator_3D.buffer_used_for_calibration;
      if( external_compass_calibrator_3D.available()) put_params( out + 16, external_compass_calibrator_3D.get_current_parameters());
      out[28] = compass_calibrator_3D_t::is_plausible( x) ? 1.0f : 0.0f;
      out[29] = compass_calibrator_3D_t::is_plausible( x + 12, compass_calibrator_3D_t::EXTERNAL_FIELD_UNIT) ? 1.0f : 0.0f;
      out[30] = compass_calibrator_3D_t::is_plausible( x + 12) ? 1.0f : 0.0f;
    }
    else if( mode == 1)
    { // rotate_compass_calibration
      memset( flash2, 0xff, sizeof flash2);
      permanent_data_file.initialize_memory_area( flash2, flash2 + 512);
      permanent_data_file.set_memory_virgin( flash2, flash2 + 512);
      int flags = (int)p1; // 1: cc gemessen, 2: ecc gemessen, 4: extern drehen, 8: cc ohne Parameter
      float3matrix om, nm; for( int i = 0; i < 9; i++) { om.e[i / 3][i % 3] = x[i]; nm.e[i / 3][i % 3] = x[9 + i]; }
      fresh( compass_calibrator_3D); fresh( external_compass_calibrator_3D);
      if( !(flags & 8)) compass_calibrator_3D.set_current_parameters( x + 18, !(flags & 1));
      external_compass_calibrator_3D.set_current_parameters( x + 30, !(flags & 2));
      compass_calibrator_3D.populated_sectors = 7; external_compass_calibrator_3D.populated_sectors = 9;
      rotate_compass_calibration( om, nm, (flags & 4) != 0);
      float t[12] = {0};
      out[0] = permanent_data_file.retrieve_data( MAG_SENSOR_XFER_MATRIX, 12, t) ? 1.0f : 0.0f; put_params( out + 1, t);
      for( int i = 0; i < 12; i++) t[i] = 0.0f;
      out[13] = permanent_data_file.retrieve_data( EXT_MAG_SENSOR_XFER_MATRIX, 12, t) ? 1.0f : 0.0f; put_params( out + 14, t);
      out[26] = (float)compass_calibrator_3D.populated_sectors; out[27] = (float)external_compass_calibrator_3D.populated_sectors;
      out[28] = (float)compass_calibrator_3D.calibration_status; out[29] = (float)external_compass_calibrator_3D.calibration_status;
      // direkte Aufrufe
      float pr[12]; for( int i = 0; i < 12; i++) pr[i] = x[18 + i];
      float3matrix rot; for( int i = 0; i < 9; i++) rot.e[i / 3][i % 3] = x[42 + i];
      compass_calibrator_3D_t::rotate_parameters( pr, rot); put_params( out + 30, pr);
      out[42] = compass_calibrator_3D_t::is_plausible( x + 30) ? 1.0f : 0.0f;
    }
    else if( mode == 2)
    { // rotate_stored_compass_calibration
      memset( flash2, 0xff, sizeof flash2);
      permanent_data_file.initialize_memory_area( flash2, flash2 + 512);
      permanent_data_file.set_memory_virgin( flash2, flash2 + 512);
      if( (int)p1 & 1) permanent_data_file.store_data( MAG_SENSOR_XFER_MATRIX, 12, x + 6);
      rotate_stored_compass_calibration( x, x + 3);
      float t[12] = {0};
      out[0] = permanent_data_file.retrieve_data( MAG_SENSOR_XFER_MATRIX, 12, t) ? 1.0f : 0.0f; put_params( out + 1, t);
    }
    else if( mode == 3)
    { // wing_tilt_is_sufficient
      float3vector l, r; for( int k = 0; k < 3; k++) { l[k] = x[k]; r[k] = x[3 + k]; }
      out[0] = wing_tilt_is_sufficient( l, r) ? 1.0f : 0.0f;
    }
    break; }

  case 8: { // wind_observer_t: 100-Hz- und 10-Hz-Aufrufe, AHRS-Zustand wird gesetzt
    g_conf[WIND_TC] = p0; g_conf[MEAN_WIND_TC] = p1;
    static unsigned char wo_buf[sizeof(wind_oberserver_t)] __attribute__((aligned(8)));
    static unsigned char ah_buf[sizeof(AHRS_type)] __attribute__((aligned(8)));
    wind_oberserver_t * w = new (wo_buf) wind_oberserver_t( p2);
    memset( ah_buf, 0, sizeof ah_buf);
    AHRS_type * ah = new (ah_buf) AHRS_type( 0.01f);
    float base[3] = { x[0], x[1], x[2] }; float amp = x[3];
    unsigned n10 = (unsigned)x[4], c0 = (unsigned)x[5], c1 = (unsigned)x[6], tl = (unsigned)x[7];
    float yrate = x[8], yaw0 = x[9]; unsigned tune_step = (unsigned)x[10]; float tune_wind = x[11], tune_mean = x[12];
    unsigned calm_until = (unsigned)x[13], spike = (unsigned)x[14]; float tilt = x[15]; unsigned g0 = (unsigned)x[16], g1 = (unsigned)x[17];
    if( n10 > 400) n10 = 400; if( n10 < 10) n10 = 10;
    unsigned interval = n10 / 10; unsigned snap = 0;
    for( unsigned k = 0; k < n10; k++)
    {
      for( unsigned j = 0; j < 10; j++)
      {
        unsigned i = k * 10 + j;
        float3vector wv;
        for( int c = 0; c < 3; c++) wv[c] = (k < calm_until) ? 0.0f : na2( base[c], nm2( amp, nz2( i, c)));
        if( i == spike) wv[0] = na2( wv[0], 40.0f);
        w->process_at_100_Hz( wv);
      }
      flight_state_t st = STRAIGHT_FLIGHT;
      if( k >= c0 && k < c0 + tl) st = TRANSITION;
      else if( k >= c0 + tl && k < c1) st = CIRCLING;
      else if( k >= c1 && k < c1 + tl) st = TRANSITION;
      if( k >= g0 && k < g1) st = ON_GROUND;
      float yaw = na2( yaw0, nm2( yrate, (float)k));
      ah->circling_state = st; ah->euler.yaw = yaw;
      float sy = SIN( yaw), cy = COS( yaw);
      ah->body2nav.e[0][0] = cy; ah->body2nav.e[0][1] = -sy; ah->body2nav.e[0][2] = tilt;
      ah->body2nav.e[1][0] = sy; ah->body2nav.e[1][1] = cy; ah->body2nav.e[1][2] = 0.0f;
      ah->body2nav.e[2][0] = -tilt; ah->body2nav.e[2][1] = 0.0f; ah->body2nav.e[2][2] = 1.0f;
      if( k == tune_step) { g_conf[WIND_TC] = tune_wind; g_conf[MEAN_WIND_TC] = tune_mean; w->tune(); }
      w->process_at_10_Hz( *ah);
      if( (k % interval) == interval - 1 && snap < 10)
      {
        float * q = out + 17 * snap; int n = 0;
        float3vector a = w->get_instant_value(), b = w->get_average_value(), m = w->get_measurement(), cw = w->get_corrected_wind(), sc = w->get_speed_compensator_wind();
        for( int c = 0; c < 3; c++) q[n++] = a[c];
        for( int c = 0; c < 3; c++) q[n++] = b[c];
        for( int c = 0; c < 3; c++) q[n++] = m[c];
        q[n++] = w->get_crosswind(); q[n++] = w->get_headwind();
        for( int c = 0; c < 3; c++) q[n++] = cw[c];
        for( int c = 0; c < 3; c++) q[n++] = sc[c];
        snap++;
      }
    }
    break; }
  case 12: { // navigator_t: komplette Verschaltung mit synthetischen Sensor-/GNSS-Stroemen (Ein-/Ausgaenge siehe nav2.rs)
    unsigned n = (unsigned)p0; if( n > 4000) n = 4000; if( n < 60) n = 60;
    g_conf[ANT_SLAVE_DOWN] = x[41]; g_conf[ANT_SLAVE_RIGHT] = x[42]; g_conf[ANT_BASELENGTH] = x[43]; g_conf[GNSS_CONFIGURATION] = x[44];
    g_conf[VARIO_P_TC] = x[45]; g_conf[VARIO_TC] = x[46]; g_conf[WIND_TC] = x[47]; g_conf[MEAN_WIND_TC] = x[48]; g_conf[VARIO_INT_TC] = x[49];
    fresh( compass_calibrator_3D); fresh( external_compass_calibrator_3D);
    static unsigned char nv_buf[sizeof(navigator_t)] __attribute__((aligned(8)));
    memset( nv_buf, 0, sizeof nv_buf);
    navigator_t * nv = new (nv_buf) navigator_t();
    nv->update_magnetic_induction_data( x[38], x[39]);
    nv->set_earth_rotation( x[37]);
    nv->set_gnss_type( (GNSS_configration_t)(int)x[40]);
    float3vector acc0, mag0;
    for( int c = 0; c < 3; c++) { acc0[c] = x[60 + c]; mag0[c] = x[31 + c]; }
    if( x[50] < 0.5f) nv->set_from_euler( x[51], x[52], x[53]); else nv->set_from_acc_mag( acc0, mag0);
    nv->initialize_QFF_density_metering( x[55]);
    unsigned i_fix0 = (unsigned)x[8], i_fix1 = (unsigned)x[9], hv0 = (unsigned)x[11], hv1 = (unsigned)x[12];
    unsigned out0 = (unsigned)x[58], out1 = (unsigned)x[59];
    unsigned pit0 = (unsigned)x[4], pit1 = (unsigned)x[5], spike = (unsigned)x[6], negs = (unsigned)x[7];
    unsigned turn0 = (unsigned)x[26], turn1 = (unsigned)x[27], per = (unsigned)x[35], pvalid = (unsigned)x[54];
    int reset_at = (int)x[56], tune_at = (int)x[57]; unsigned land = (unsigned)x[69];
    int t0 = (int)x[20] * 3600000 + (int)x[21] * 60000 + (int)x[22] * 1000;
    unsigned landings = 0, snap = 0;
    for( unsigned i = 0; i < n; i++)
    {
      nv->update_pressure( na2( x[0], nm2( x[1], nz2( i, 0))));
      float dyn = (i >= pit0 && i < pit1) ? na2( x[2], nm2( x[3], nz2( i, 1))) : 0.0f;
      if( i >= pit0 && i < pit1 && x[72] != 0.0f) dyn = na2( dyn, nm2( x[72], (float)(i - pit0)));
      if( i >= (unsigned)x[73]) dyn = x[74];
      if( i >= land) dyn = 0.0f;
      if( i == spike) dyn = 6000.0f;
      if( i == negs) dyn = -50.0f;
      nv->update_pitot( dyn);
      if( (int)i == reset_at) nv->reset_altitude( na2( x[17], nm2( x[18], (float)i)));
      if( (int)i == tune_at) { g_conf[VARIO_TC] = x[67]; g_conf[MEAN_WIND_TC] = x[68]; nv->tune(); }
      if( i % 10 == 9)
      {
        D_GNSS_coordinates_t g; memset( (void *)&g, 0, sizeof g);
        unsigned fix = 0;
        if( i >= i_fix0 && i < i_fix1 && !(i >= out0 && i < out1)) fix = (i >= hv0 && i < hv1) ? 3 : 1;
        else if( x[10] > 0.5f) fix = 2;
        g.sat_fix_type = fix;
        for( int c = 0; c < 3; c++) g.velocity[c] = (i >= land) ? 0.0f : na2( x[13 + c], nm2( x[16], nz2( i, 2 + c)));
        g.GNSS_MSL_altitude = na2( x[17], nm2( x[18], (float)i));
        g.speed_acc = x[19];
        int tot = t0 + (int)i * 10;
        g.hour = (tot / 3600000) % 24; g.minute = (tot / 60000) % 60; g.second = (tot / 1000) % 60;
        g.nano = (tot % 1000) * 1000000 + (int)x[23];
        g.relPosHeading = na2( x[24], nm2( x[25], (float)i));
        nv->update_GNSS_data( g);
      }
      float3vector acc, gyro, mag, xmag;
      for( int c = 0; c < 3; c++)
      {
        acc[c] = na2( x[60 + c], nm2( x[29], nz2( i, 5 + c)));
        gyro[c] = na2( x[63 + c], nm2( x[30], nz2( i, 8 + c)));
        mag[c] = na2( x[31 + c], nm2( x[34], nz2( i, 11 + c)));
        xmag[c] = na2( nm2( x[31 + c], x[36]), nm2( x[34], nz2( i, 14 + c)));
      }
      if( i >= turn0 && i < turn1) gyro[2] = na2( gyro[2], x[28]);
      bool xvalid = per != 0 && (i % per) < per / 2;
      nv->update_at_100Hz( acc, mag, gyro, xmag, xvalid);
      if( i % 10 == 9)
        if( nv->update_at_10Hz( i < pvalid)) landings++;
      bool dbg = x[70] > 0.5f;
      bool take = snap < 6 && (dbg ? (i == (unsigned)x[71 + snap]) : ((i + 1) % (n / 6) == 0));
      if( take && dbg)
      {
        float * q = out + 40 * snap; int k = 0;
        for( int c = 0; c < 3; c++) q[k++] = nv->ahrs.acceleration_nav_frame_INS[c];
        for( int c = 0; c < 3; c++) q[k++] = nv->GNSS_velocity_3d[c];
        q[k++] = nv->GNSS_negative_altitude; q[k++] = nv->TAS; q[k++] = nv->IAS;
        float3vector w = nv->internal_wind_observer.get_speed_compensator_wind();
        for( int c = 0; c < 3; c++) q[k++] = w[c];
        q[k++] = nv->variometer.get_vario_GNSS(); q[k++] = nv->variometer.get_vario_pressure();
        q[k++] = nv->variometer.get_speed_compensation_GNSS();
        for( unsigned c = 0; c < 4; c++) q[k++] = nv->variometer.get_speed_compensation( c);
        q[k++] = nv->variometer.get_filtered_GNSS_altitude(); q[k++] = nv->variometer.get_effective_vertical_acceleration();
        q[k++] = (float)nv->variometer.GNSS_availability_counter;
        q[k++] = nv->atmosphere.get_TAS_from_IAS_by_pressure( nv->IAS); q[k++] = nv->atmosphere.get_negative_pressure_altitude();
        for( int c = 0; c < 4; c++) q[k++] = nv->variometer.KalmanVario_GNSS.x[c];
        for( int c = 0; c < 2; c++) q[k++] = nv->variometer.Kalman_v_a_observer_N.x[c];
        for( int c = 0; c < 2; c++) q[k++] = nv->variometer.Kalman_v_a_observer_E.x[c];
        q[k++] = nv->variometer.get_active_vario();
        snap++;
      }
      else if( take)
      {
        float * q = out + 40 * snap; int k = 0;
        state_vector_t d; memset( (void *)&d, 0, sizeof d);
        nv->report_data( d);
        q[k++] = d.TAS; q[k++] = d.IAS; q[k++] = d.ground_speed; q[k++] = d.ground_track;
        q[k++] = d.euler.roll; q[k++] = d.euler.pitch; q[k++] = d.euler.yaw;
        for( int c = 0; c < 4; c++) q[k++] = d.q.e[c];
        q[k++] = d.vario; q[k++] = d.vario_average;
        for( int c = 0; c < 3; c++) q[k++] = d.user_wind[c];
        for( int c = 0; c < 3; c++) q[k++] = d.user_wind_average[c];
        q[k++] = d.effective_vertical_acceleration; q[k++] = d.flight_mode;
        q[k++] = d.turn_rate; q[k++] = d.slip_angle; q[k++] = d.pitch_angle; q[k++] = d.G_load;
        q[k++] = d.pressure_altitude; q[k++] = d.magnetic_disturbance; q[k++] = d.air_density;
        for( int c = 0; c < 3; c++) q[k++] = d.nav_induction[c];
        q[k++] = nv->get_system_error_condition( true) ? 1.0f : 0.0f;
        q[k++] = nv->get_system_error_condition( false) ? 1.0f : 0.0f;
        q[k++] = nv->is_airborne() ? 1.0f : 0.0f;
        q[k++] = nv->get_speed_accuracy_bad_status() ? 1.0f : 0.0f;
        q[k++] = nv->get_magnetic_disturbance_bad_status() ? 1.0f : 0.0f;
        q[k++] = (float)landings;
        q[k++] = nv->get_pressure_altitude();
        snap++;
      }
    }
    break; }
  case 9: { // soaring_flight_averager: vier Instanziierungen
    int type = (int)p0; float fstop = p1;
    float base[3] = { x[0], x[1], x[2] }; float amp = x[3];
    unsigned n = (unsigned)x[4]; if( n > 2000) n = 2000; if( n < 20) n = 20;
    unsigned c0 = (unsigned)x[5], c1 = (unsigned)x[6]; float h0 = x[7], hrate = x[8];
    unsigned tune_step = (unsigned)x[9]; float tune_f = x[10]; unsigned tr0 = (unsigned)x[11], tr1 = (unsigned)x[12];
    unsigned interval = n / 20; unsigned snap = 0;
    soaring_flight_averager<float, false> a0( fstop); soaring_flight_averager<float3vector, true> a1( fstop);
    soaring_flight_averager<float, true> a2( fstop); soaring_flight_averager<float3vector, false> a3( fstop);
    for( unsigned i = 0; i < n; i++)
    {
      float3vector v; for( int c = 0; c < 3; c++) v[c] = na2( base[c], nm2( amp, nz2( i, c)));
      float sc = v[0];
      float heading = na2( h0, nm2( hrate, (float)i));
      flight_state_t st = (i >= c0 && i < c1) ? CIRCLING : ((i >= tr0 && i < tr1) ? TRANSITION : STRAIGHT_FLIGHT);
      if( i == tune_step) { a0.tune( tune_f); a1.tune( tune_f); a2.tune( tune_f); a3.tune( tune_f); }
      float3vector o3; float o1;
      switch( type)
      {
      case 0: a0.update( sc, heading, st); o1 = a0.get_output(); o3[0] = o1; o3[1] = o3[2] = 0.0f; break;
      case 1: a1.update( v, heading, st); o3 = a1.get_output(); o1 = a1.circle_completed() ? 1.0f : 0.0f; break;
      case 2: a2.update( sc, heading, st); o1 = a2.get_output(); o3[0] = o1; o3[1] = o3[2] = 0.0f; break;
      default: a3.update( v, heading, st); o3 = a3.get_output(); o1 = a3.circle_completed() ? 1.0f : 0.0f; break;
      }
      if( (i % interval) == interval - 1 && snap < 20)
      {
        float * q = out + 5 * snap; q[0] = o3[0]; q[1] = o3[1]; q[2] = o3[2];
        q[3] = (type == 0) ? (a0.circle_completed() ? 1.0f : 0.0f) : ((type == 2) ? (a2.circle_completed() ? 1.0f : 0.0f) : o1);
        q[4] = (float)i; snap++;
      }
    }
    break; }
  case 10: { // airborne_detector
    airborne_detector_t d;
    unsigned n = (unsigned)x[0]; if( n > 5000) n = 5000;
    float pu = x[1], pd = x[2]; unsigned interval = n / 20; if( interval == 0) interval = 1; unsigned snap = 0, landings = 0, i_flip = (unsigned)x[3];
    unsigned crit_sum = 0;
    for( unsigned i = 0; i < n; i++)
    {
      float up = (i < i_flip) ? pu : pd; // Phase 1 hoch, danach tief
      unsigned crit = crit_of( nz2( i, 7), up);
      crit_sum += crit;
      d.report_to_be_airborne( crit);
      if( d.detect_just_landed()) { if( landings < 20) out[40 + landings] = (float)i; ++landings; }
      if( (i % interval) == interval - 1 && snap < 20) { out[2 * snap] = d.is_airborne() ? 1.0f : 0.0f; out[2 * snap + 1] = (float)d.airborne_counter; snap++; }
    }
    out[100] = (float)landings; out[101] = (float)crit_sum; out[102] = d.is_airborne() ? 1.0f : 0.0f; out[103] = (float)d.airborne_counter;
    break; }
  case 11: { // gyro_gain_adjust (linear_least_square_fit<double>)
    gyro_gain_adjust g;
    unsigned nr = (unsigned)p0, nl = (unsigned)p1; if( nr > 9000) nr = 9000; if( nl > 9000) nl = 9000;
    double slope = (double)p2, offset = (double)x[0], noise = (double)x[1], scale = (double)x[2]; double gain = (double)x[3];
    unsigned early = (unsigned)x[4]; bool early_ok = false;
    unsigned total = nr + nl; unsigned ir = 0, il = 0;
    for( unsigned i = 0; i < total; i++)
    {
      bool right = (ir < nr) && ((il >= nl) || (nz2( i, 9) > 0.0f));
      double mag = scale * (0.05 + (double)fabsf( nz2( i, 1)));
      double value = right ? mag : -mag; if( right) ++ir; else ++il;
      double corr = slope * value + offset + noise * (double)nz2( i, 2);
      g.learn( value, corr);
      if( i == early) early_ok = g.calculate();
    }
    bool c1 = g.calculate();
    double g1 = gain; bool u1 = g.update_gain( g1);
    bool c2 = g.calculate();
    double g2 = g1; bool u2 = g.update_gain( g2);
    out[0] = early_ok ? 1.0f : 0.0f; out[1] = c1 ? 1.0f : 0.0f; out[2] = u1 ? 1.0f : 0.0f; out[3] = c2 ? 1.0f : 0.0f; out[4] = u2 ? 1.0f : 0.0f;
    out[5] = (float)g1; out[6] = (float)(g1 - (double)(float)g1); out[7] = (float)g2; out[8] = (float)(g2 - (double)(float)g2);
    out[9] = (float)g.samples_right; out[10] = (float)g.samples_left; out[11] = (float)ir; out[12] = (float)il;
    break; }
  default: break;
  }
}
