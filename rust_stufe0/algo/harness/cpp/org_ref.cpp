// C++-Referenz fuer den Organizer (organizer.cpp + organizer.h der Originaldateien, unveraendert).
// Eintrag: 256 Floats [op, ...] -> 256 Floats; Plattform-Symbole kommen aus nav_ref.cpp (g_conf, system_state, permanent_data_file).
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stddef.h>
#include <new>
#include <stdio.h>
#include <stdlib.h>
#define private public
#include "organizer.h"
#include "signal_flight_event.h"
#undef private

extern compass_calibrator_3D_t compass_calibrator_3D;
extern compass_calibrator_3D_t external_compass_calibrator_3D;
extern float g_conf[256];
extern uint32_t system_state;
extern unsigned g_org_nev; extern uint32_t g_org_events[64];
extern unsigned g_org_nw; extern float g_org_writes[64];
static magnetic_calculation_data_t mag_o;
static uint32_t flash_o[65536]; // grosse Speicherflaeche: der Pruefstand soll nicht an der Seitengroesse des Test-EEPROMs scheitern
static unsigned char org_buf[sizeof(organizer_t)] __attribute__((aligned(8)));
static organizer_t * org;
static measurement_data_t g_obs; // wie die Variable `observations` der Firmware: ein dauerhaftes Objekt
static const EEPROM_PARAMETER_ID CONF_IDS[15] = { PITOT_OFFSET, PITOT_SPAN, QNH_OFFSET, SENS_TILT_ROLL, SENS_TILT_PITCH, SENS_TILT_YAW,
  ANT_SLAVE_DOWN, ANT_SLAVE_RIGHT, ANT_BASELENGTH, GNSS_CONFIGURATION, VARIO_P_TC, VARIO_TC, WIND_TC, MEAN_WIND_TC, VARIO_INT_TC };

static void fresh_o( compass_calibrator_3D_t & cc)
{
  memset( (void *)&cc, 0, sizeof cc);
  new (&cc) compass_calibrator_3D_t( mag_o);
  memset( (void *)cc.c, 0, sizeof cc.c); memset( (void *)cc.observation_matrix, 0, sizeof cc.observation_matrix);
  memset( (void *)cc.target_vector, 0, sizeof cc.target_vector);
}
static measurement_data_t get_m( const float * r)
{
  measurement_data_t m; memset( &m, 0, sizeof m);
  for( int i = 0; i < 3; i++) { m.acc[i] = r[i]; m.gyro[i] = r[3 + i]; m.mag[i] = r[6 + i]; }
  m.pitot_pressure = r[9]; m.static_pressure = r[10];
  return m;
}
//! 13 Floats: lat lon alt vel[3] speed_acc hour minute second fix nano rel_heading
static D_GNSS_coordinates_t get_c( const float * r)
{
  D_GNSS_coordinates_t c; memset( &c, 0, sizeof c);
  c.latitude = r[0]; c.longitude = r[1]; c.GNSS_MSL_altitude = r[2];
  for( int i = 0; i < 3; i++) c.velocity[i] = r[3 + i];
  c.speed_acc = r[6]; c.hour = (uint8_t) r[7]; c.minute = (uint8_t) r[8]; c.second = (uint8_t) r[9];
  c.sat_fix_type = (uint8_t) r[10]; c.nano = (int32_t) r[11]; c.relPosHeading = r[12];
  return c;
}

extern "C" void org_run( const float * rec, float * out)
{
  int op = (int) rec[0];
  if( op != 0) system_state = (uint32_t) rec[255];
  const float * a = rec + 1;
  for( int i = 0; i < 256; i++) out[i] = 0.0f;
  float ret = 0.0f;
  switch( op)
  {
  case 0: { // Reset: conf[15], hasmag, mag[12], hasext, ext[12], hasacc, acc[6], system_state
    memset( g_conf, 0, sizeof(float) * 256);
    for( int i = 0; i < 15; i++) g_conf[CONF_IDS[i]] = a[i];
    permanent_data_file.initialize_memory_area( flash_o, flash_o + 65536);
    permanent_data_file.set_memory_virgin( flash_o, flash_o + 65536);
    permanent_data_file.store_data( SENS_TILT_ROLL, 1, &g_conf[SENS_TILT_ROLL]);
    permanent_data_file.store_data( SENS_TILT_PITCH, 1, &g_conf[SENS_TILT_PITCH]);
    permanent_data_file.store_data( SENS_TILT_YAW, 1, &g_conf[SENS_TILT_YAW]);
    if( a[15] != 0.0f) permanent_data_file.store_data( MAG_SENSOR_XFER_MATRIX, 12, a + 16);
    if( a[28] != 0.0f) permanent_data_file.store_data( EXT_MAG_SENSOR_XFER_MATRIX, 12, a + 29);
    if( a[41] != 0.0f) { bool sk = permanent_data_file.store_data( ACCELEROMETER_CALIBRATION, 6, a + 42); float t6[6]={9,9,9,9,9,9}; bool rk = permanent_data_file.retrieve_data( ACCELEROMETER_CALIBRATION, 6, t6); if(getenv("ORG_DBG")) fprintf(stderr,"store %d retr %d %g (in %g)\n",(int)sk,(int)rk,t6[3],a[45]); }
    system_state = (uint32_t) a[48];
    g_org_nev = 0; g_org_nw = 0;
    fresh_o( compass_calibrator_3D); fresh_o( external_compass_calibrator_3D);
    memset( org_buf, 0, sizeof org_buf);
    org = new (org_buf) organizer_t();
    break; }
  case 11: org->navigator.ahrs.magnetic_calibration_updated = a[0] != 0.0f; org->navigator.ahrs.external_magnetic_calibration_updated = a[1] != 0.0f;
    if( a[0] != 0.0f) compass_calibrator_3D.set_current_parameters( a + 2, false);
    if( a[1] != 0.0f) external_compass_calibrator_3D.set_current_parameters( a + 14, false);
    break; // Test: Kalibrierung als aktualisiert markieren
  case 1: { float tt[6]={0}; bool k = permanent_data_file.retrieve_data( ACCELEROMETER_CALIBRATION, 6, tt); org->initialize_before_measurement(); if(getenv("ORG_DBG")) fprintf(stderr,"cpp acc avail %d %g off %g\n",(int)k,tt[0],org->accelerometer_offset[0]); break; }
  case 2: { measurement_data_t m = get_m( a); D_GNSS_coordinates_t c = get_c( a + 11); org->initialize_after_first_measurement( c, m); break; }
  case 3: { measurement_data_t m = get_m( a); float3vector x; for( int i = 0; i < 3; i++) x[i] = a[12 + i];
    org->update_at_100_Hz( m, (uint32_t) a[11], x); break; }
  case 4: { D_GNSS_coordinates_t c = get_c( a); measurement_data_t m = get_m( a + 13); ret = org->update_at_10Hz( c, m) ? 1.0f : 0.0f; break; }
  case 5: { D_GNSS_coordinates_t c = get_c( a + 1); measurement_data_t m = get_m( a + 14);
    // die Quelle des Mittelwerts zeigt auf observations.acc: fuer den Test ein dauerhaftes Objekt
    g_obs = m;
    if( getenv("ORG_DBG2") && (int)a[0] == 4) { const float * cp = compass_calibrator_3D.get_current_parameters(); fprintf(stderr, "C++ pre cmd4: measured %d status %d p0 %.9g coll L %.9g %.9g %.9g\n", (int)compass_calibrator_3D.is_measured(), (int)compass_calibrator_3D.calibration_status, cp ? cp[0] : -99.0f, org->vector_average_collection.acc_observed_left[0], org->vector_average_collection.acc_observed_right[0], org->vector_average_collection.acc_observed_level[0]); }
    float3matrix pm = org->sensor_mapping;
    ret = org->on_command( (communicator_command_t)(int) a[0], c, g_obs) ? 1.0f : 0.0f;
    if( getenv("ORG_DBG2") && (int)a[0] == 4) { float mx = 0; for(int i=0;i<3;i++) for(int j=0;j<3;j++){ float r = org->sensor_mapping.e[i][0]*pm.e[j][0]+org->sensor_mapping.e[i][1]*pm.e[j][1]+org->sensor_mapping.e[i][2]*pm.e[j][2]; float d=fabsf(r-(i==j?1.0f:0.0f)); if(d>mx)mx=d;} fprintf(stderr,"C++ post cmd4: ret %d maxdev %.9g measured %d status %d\n", (int)ret, mx, (int)compass_calibrator_3D.is_measured(), (int)compass_calibrator_3D.calibration_status); }
    break; }
  case 6: { D_GNSS_coordinates_t c = get_c( a); org->update_GNSS_data( c); break; }
  case 7: org->on_new_pressure_data( a[0], a[1]); break;
  case 8: { D_GNSS_coordinates_t c; memset( &c, 0, sizeof c); g_obs = get_m( a);
    org->manage_attitude_setup_in_progress( c, g_obs); break; }
  case 9: org->set_attitude( a[0], a[1], a[2]); break;
  case 10: break;
  }
  // Ausgabe: Rueckgabe, Systemzustand, Ereignisse, EEPROM-Schreibzugriffe, Meldedaten, innere Zustaende
  out[0] = ret; out[1] = (float) system_state; out[2] = (float) g_org_nev; out[3] = (float) g_org_nw;
  for( unsigned i = 0; i < g_org_nev && i < 12; i++) out[4 + i] = (float) g_org_events[i];
  for( unsigned i = 0; i < g_org_nw && i < 12 && i < 62; i++) out[16 + i] = g_org_writes[i];
  out[28] = g_conf[SENS_TILT_ROLL]; out[29] = g_conf[SENS_TILT_PITCH]; out[30] = g_conf[SENS_TILT_YAW];
  state_vector_t d; memset( &d, 0, sizeof d);
  org->report_data( d);
  float * o = out + 40;
  *o++ = d.TAS; *o++ = d.IAS; *o++ = d.ground_speed; *o++ = d.ground_track;
  *o++ = d.euler.roll; *o++ = d.euler.pitch; *o++ = d.euler.yaw;
  for( int i = 0; i < 4; i++) *o++ = d.q[i];
  *o++ = d.vario; *o++ = d.vario_average;
  for( int i = 0; i < 3; i++) *o++ = d.user_wind[i];
  for( int i = 0; i < 3; i++) *o++ = d.user_wind_average[i];
  *o++ = d.effective_vertical_acceleration; *o++ = d.flight_mode; *o++ = d.turn_rate; *o++ = d.slip_angle; *o++ = d.pitch_angle;
  *o++ = d.G_load; *o++ = d.pressure_altitude; *o++ = d.magnetic_disturbance; *o++ = d.air_density;
  for( int i = 0; i < 3; i++) *o++ = d.nav_induction[i];
  o = out + 80;
  for( int i = 0; i < 3; i++) for( int j = 0; j < 3; j++) *o++ = org->sensor_mapping.e[i][j];
  for( int i = 0; i < 3; i++) *o++ = org->accelerometer_offset[i];
  for( int i = 0; i < 3; i++) *o++ = org->accelerometer_gain[i];
  *o++ = org->pitot_offset; *o++ = org->pitot_span; *o++ = org->QNH_offset;
  *o++ = (float) org->acceleration_calibration_time_to_go; *o++ = (float) org->acceleration_measurement_complete;
  *o++ = (float) org->acceleration_count_down; *o++ = (float) org->samples_outside; *o++ = (float) org->attitude_in_progress;
  *o++ = (float) org->vector_average_organizer.counter;
  for( int i = 0; i < 3; i++) *o++ = org->vector_average_collection.acc_observed_left[i];
  for( int i = 0; i < 3; i++) *o++ = org->vector_average_collection.acc_observed_right[i];
  for( int i = 0; i < 3; i++) *o++ = org->vector_average_collection.acc_observed_level[i];
  *o++ = (float) org->magnetic_induction_update_counter; *o++ = (float) org->system_error_counter;
  for( int i = 0; i < 6; i++) *o++ = org->acceleration_sums[i];
  // gespeicherte Parameter (permanent_data_file) und Kalibrator-Zustand
  float t[12]; bool ok;
  memset( t, 0, sizeof t); ok = permanent_data_file.retrieve_data( ACCELEROMETER_CALIBRATION, 6, t); *o++ = ok ? 1.0f : 0.0f; for( int i = 0; i < 6; i++) *o++ = ok ? t[i] : 0.0f;
  memset( t, 0, sizeof t); ok = permanent_data_file.retrieve_data( MAG_SENSOR_XFER_MATRIX, 12, t); *o++ = ok ? 1.0f : 0.0f; for( int i = 0; i < 12; i++) *o++ = ok ? t[i] : 0.0f;
  const float * cp = compass_calibrator_3D.get_current_parameters();
  *o++ = cp ? 1.0f : 0.0f; for( int i = 0; i < 12; i++) *o++ = cp ? cp[i] : 0.0f;
  *o++ = (float) compass_calibrator_3D.calibration_status;
  *o++ = (float) org->navigator.ahrs.get_euler().yaw;
  memset( t, 0, sizeof t); ok = permanent_data_file.retrieve_data( EXT_MAG_SENSOR_XFER_MATRIX, 12, t); *o++ = ok ? 1.0f : 0.0f; for( int i = 0; i < 12; i++) *o++ = ok ? t[i] : 0.0f;
  const float * ep = external_compass_calibrator_3D.get_current_parameters();
  *o++ = ep ? 1.0f : 0.0f; for( int i = 0; i < 12; i++) *o++ = ep ? ep[i] : 0.0f;
  *o++ = (float) external_compass_calibrator_3D.calibration_status;
}
