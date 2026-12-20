// Flug-Wiedergabe (Einheit 5, Stufe 1): C++-Referenz-Navigator, Eingabe = ein Messwert-Satz (100 Hz) aus einer .f124-Datei.
// Originaldateien unveraendert. Spalten des Eingabesatzes: siehe replay/extract.py (0-26 Eingaben).
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stddef.h>
#include <new>
#include <stdio.h>
#define private public
#include "navigator.h"
#include "compass_calibrator_3D.h"
#undef private

extern compass_calibrator_3D_t compass_calibrator_3D;
extern compass_calibrator_3D_t external_compass_calibrator_3D;
extern float g_conf[256];
static magnetic_calculation_data_t mag3;
static unsigned char nv_buf[sizeof(navigator_t)] __attribute__((aligned(8)));
static navigator_t * nv;
static int32_t prev_t[4];
static unsigned long long cnt;

static void fresh3( compass_calibrator_3D_t & cc)
{
  memset( (void *)&cc, 0, sizeof cc);
  new (&cc) compass_calibrator_3D_t( mag3);
  memset( (void *)cc.c, 0, sizeof cc.c); memset( (void *)cc.observation_matrix, 0, sizeof cc.observation_matrix);
  memset( (void *)cc.target_vector, 0, sizeof cc.target_vector);
}

extern "C" void rp_init( const double * r)
{
  g_conf[ANT_SLAVE_DOWN] = 0.0f; g_conf[ANT_SLAVE_RIGHT] = 0.0f; g_conf[ANT_BASELENGTH] = 1.44f; g_conf[GNSS_CONFIGURATION] = 2.0f;
  g_conf[VARIO_P_TC] = 3.0f; g_conf[VARIO_TC] = 2.0f; g_conf[WIND_TC] = 5.0f; g_conf[MEAN_WIND_TC] = 30.0f; g_conf[VARIO_INT_TC] = 30.0f;
  fresh3( compass_calibrator_3D); fresh3( external_compass_calibrator_3D);
  memset( nv_buf, 0, sizeof nv_buf);
  nv = new (nv_buf) navigator_t();
  nv->update_magnetic_induction_data( 3.0f, 64.0f);
  nv->set_earth_rotation( (float)(r[14] * 0.017453292519943295));
  nv->set_gnss_type( GNSS_F9P_F9P);
  float3vector acc0, mag0;
  for( int c = 0; c < 3; c++) { acc0[c] = (float)r[c]; mag0[c] = (float)r[6 + c]; }
  nv->set_from_acc_mag( acc0, mag0);
  nv->initialize_QFF_density_metering( (float)r[16]);
  prev_t[0] = prev_t[1] = prev_t[2] = prev_t[3] = -1; cnt = 0;
}

// out: 40 Floats wenn der Rueckgabewert 1 ist (alle 10 Saetze)
extern "C" int rp_step( const double * r, float * q)
{
  nv->update_pressure( (float)r[10]);
  nv->update_pitot( (float)r[9]);
  int32_t t[4] = { (int32_t)r[21], (int32_t)r[22], (int32_t)r[23], (int32_t)r[25] };
  if( memcmp( t, prev_t, sizeof t) != 0)
  {
    memcpy( prev_t, t, sizeof t);
    D_GNSS_coordinates_t g; memset( (void *)&g, 0, sizeof g);
    g.sat_fix_type = (uint8_t)r[24];
    g.velocity[0] = (float)r[17]; g.velocity[1] = (float)r[18]; g.velocity[2] = (float)r[19];
    g.GNSS_MSL_altitude = (float)r[16]; g.speed_acc = (float)r[20];
    g.hour = (uint8_t)r[21]; g.minute = (uint8_t)r[22]; g.second = (uint8_t)r[23]; g.nano = (int32_t)r[25];
    g.relPosHeading = (float)r[26];
    nv->update_GNSS_data( g);
  }
  float3vector acc, gyro, mag, xmag;
  for( int c = 0; c < 3; c++) { acc[c] = (float)r[c]; gyro[c] = (float)r[3 + c]; mag[c] = (float)r[6 + c]; xmag[c] = (float)r[11 + c]; }
  bool xvalid = (r[11] != 0.0) || (r[12] != 0.0) || (r[13] != 0.0);
  nv->update_at_100Hz( acc, mag, gyro, xmag, xvalid);
  bool emit = (cnt % 10) == 9; cnt++;
  if( !emit) return 0;
  bool landed = nv->update_at_10Hz( true);
  state_vector_t d; memset( (void *)&d, 0, sizeof d);
  nv->report_data( d);
  int k = 0;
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
  q[k++] = landed ? 1.0f : 0.0f;
  q[k++] = nv->get_pressure_altitude();
  return 1;
}
