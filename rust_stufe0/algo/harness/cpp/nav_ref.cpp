// C++-Referenz fuer NAV_Algorithms (Originaldateien unveraendert). Eintrag: 256 Floats [id,p0,p1,p2,252 Werte] -> 256 Floats.
// Gleiche Datei laeuft auf dem Host (g++ -ffp-contract=off) und im Geraete-Orakel (arm-none-eabi-g++ -O3, FMA-Kontraktion).
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stddef.h>
#include <new>
#define private public
#include "atmosphere.h"
#include "variometer.h"
#include "KalmanVario.h"
#include "KalmanVario_PVA.h"
#include "Kalman_V_A_observer.h"
#include "Kalman_V_A_Aoff_observer.h"
#include "AHRS.h"
#include "compass_calibrator_3D.h"
#include "abstract_EEPROM_storage.h"
#undef private

// Plattform-Symbole, die in der Firmware anderswo liegen
float g_conf[256];
float configuration( EEPROM_PARAMETER_ID id) { return g_conf[(uint8_t)id]; }
uint32_t system_state;
EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> permanent_data_file;
void FLASH_write( uint32_t * dest, uint32_t * source, unsigned n_words, bool){ memcpy(dest,source,n_words*4);}
bool read_EEPROM_value( EEPROM_PARAMETER_ID id, float &value){ return true;}
unsigned g_org_nw; float g_org_writes[64];
bool write_EEPROM_value( EEPROM_PARAMETER_ID id, float value)
{ // Organizer-Pruefstand: wie das echte EEPROM (configuration() sieht den neuen Wert)
  if( g_org_nw < 62) { g_org_writes[g_org_nw] = (float) id; g_org_writes[g_org_nw+1] = value; } g_org_nw += 2;
  g_conf[(uint8_t)id] = value; permanent_data_file.store_data( id, 1, &value); return true; }
static magnetic_calculation_data_t mag_calculation_data;
compass_calibrator_3D_t compass_calibrator_3D( mag_calculation_data);
compass_calibrator_3D_t external_compass_calibrator_3D( mag_calculation_data);
static unsigned g_trigger[2];
void trigger_compass_calibrator_3D_calculation( bool ext) { ++g_trigger[ext ? 1 : 0]; }
static unsigned char ahrs_buf[sizeof(AHRS_type)] __attribute__((aligned(8)));
static uint32_t g_events[64]; static unsigned g_nev;
unsigned g_org_nev; uint32_t g_org_events[64];
void signal_logger_event( uint32_t e) { if( g_nev < 64) g_events[g_nev++] = e; if( g_org_nev < 64) g_org_events[g_org_nev++] = e; }

#pragma GCC push_options
#pragma GCC optimize ("fp-contract=off")
// Erzeuger-Funktionen: keine Kontraktion, damit die Eingabefolge auf Host und Geraet identisch ist
static float nz( uint32_t i, uint32_t ch)
{
  uint32_t h = i * 2654435761u + ch * 40503u + 12345u;
  h ^= h >> 15; h *= 2246822519u; h ^= h >> 13; h *= 3266489917u; h ^= h >> 16;
  return (float)((int)((h >> 8) & 0xFFFF) - 32768) / 32768.0f;
}
static float nmul( float a, float b) { volatile float r = a * b; return r; }
static float nadd( float a, float b) { volatile float r = a + b; return r; }
#pragma GCC pop_options

__attribute__((noinline)) static void nav_set_from_euler( AHRS_type *a, float r, float p, float h) { a->set_from_euler(r,p,h); }

extern "C" void n2_run( const float * rec, float * out);
extern "C" void n_run( const float * rec, float * out)
{
  int id = (int) rec[0]; float p0 = rec[1], p1 = rec[2], p2 = rec[3]; const float * x = rec + 4;
  for( int i = 0; i < 256; i++) out[i] = 0.0f;
  g_nev = 0;
  switch( id)
  {
  case 0: { // atmosphere: Funktionen
    atmosphere_t a( p0);
    int k = 0;
    out[k++] = a.get_std_density( x[0]);
    out[k++] = a.get_pressure_density( x[1]);
    out[k++] = a.get_TAS_from_IAS_by_pressure( x[2]);
    out[k++] = a.get_density();
    out[k++] = a.get_negative_pressure_altitude();
    out[k++] = a.get_TAS_from_dynamic_pressure( x[3]);
    out[k++] = a.get_IAS_from_dynamic_pressure( x[3]);
    out[k++] = a.get_QFF();
    out[k++] = a.get_pressure();
    out[k++] = a.calculateSaturationVaporPressure( x[4]);
    out[k++] = a.calculateGasConstantHumAir( x[5], x[6], x[4]);
    out[k++] = a.calculateAirDensity( x[5], x[6], x[4]);
    // update_density: ohne Messung, danach mit gesetzten Korrekturwerten
    a.update_density( x[0], x[7] > 0.5f);
    out[k++] = a.get_density();
    a.density_correction_factor = x[8];
    a.update_density( x[0], true);
    out[k++] = a.get_density();
    a.density_offset = x[9]; a.density_slope = x[10];
    a.update_density( x[0], true);
    out[k++] = a.get_density();
    a.update_density( x[0], false);
    out[k++] = a.get_density();
    a.set_pressure( x[11]);
    out[k++] = a.get_pressure();
    out[k++] = a.get_density();
    out[k++] = a.get_negative_pressure_altitude();
    out[k++] = a.get_TAS_from_IAS_by_pressure( x[2]);
    break; }
  case 1: { // air_density_observer / atmosphere: Messfolge aus Parametern
    // p0 = Bodendruck, x: 0 h0, 1 Amplitude, 2 Periode, 3 Schritte, 4 Dichtefaktor k, 5 Rauschen Hoehe, 6 Rauschen Druck,
    // 7 initialize(h0)?, 8 Boden-Refresh-Intervall, 9 Boden-Schritte
    float h0 = x[0], amp = x[1]; uint32_t period = (uint32_t)x[2]; uint32_t n = (uint32_t)x[3];
    float k = x[4], na = x[5], np = x[6];
    if( period < 2) period = 2; if( n > 24000) n = 24000;
    uint32_t refresh = (uint32_t)x[8], ground = (uint32_t)x[9];
    atmosphere_t a( p0);
    air_density_observer_t o;
    air_density_observer_t & obs = ( p2 > 0.5f) ? o : a.air_density_observer;
    if( x[7] > 0.5f) { if( p2 > 0.5f) o.initialize( h0); else a.initialize( h0); }
    unsigned ne = 0; int base = 0; unsigned valid_count = 0;
    for( uint32_t i = 0; i < n; i++)
    {
      float alt, pr;
      {
        uint32_t ph = i % period, half = period / 2; uint32_t fr = ph < half ? ph : period - ph;
        if( i < ground) fr = 0;
        float f = nmul( amp, (float)fr); f = f / (float)half;
        alt = nadd( h0, f);
        alt = nadd( alt, nmul( na, nz( i, 1)));
        float dens = nmul( k, 1.2255f);
        float dp = nmul( nmul( dens, 9.81f), nadd( alt, -h0));
        pr = nadd( p0, -dp);
        pr = nadd( pr, nmul( np, nz( i, 2)));
      }
      if( refresh && i < ground && i % refresh == refresh - 1)
      {
        if( p2 > 0.5f) o.refresh_on_ground( alt); else a.refresh_density_metering_on_ground( alt);
      }
      if( p2 > 0.5f)
      {
        air_data_result r = o.feed_metering( pr, alt);
        if( r.valid) { valid_count++; if( ne < 24) { float * q = out + base; q[0] = (float)i; q[1] = r.density_correction; q[2] = r.QFF; q[3] = 1.0f; base += 4; ne++; } }
      }
      else
      {
        g_nev = 0;
        a.air_density_metering( pr, alt);
        if( g_nev && ne < 24) { float * q = out + base; q[0] = (float)i; q[1] = (float)(g_events[0] & 0x300); q[2] = a.density_correction_factor; q[3] = a.density_offset; base += 4; ne++; valid_count++; }
        if( i % 25 == 0) a.update_density( alt, (i % 7) != 0);
      }
    }
    (void)obs;
    out[100] = (float)valid_count; out[101] = (float)ne;
    if( p2 <= 0.5f) { out[102] = a.get_density(); out[103] = a.density_correction_factor; out[104] = a.get_negative_pressure_altitude(); }
    else { out[102] = o.min_altitude; out[103] = o.max_altitude; out[104] = o.window_min; out[105] = o.window_max; out[106] = (float)o.decimation_counter; }
    break; }
  case 2: { // Kalman-Familie, p0 = Modell 0..3, x[0..3] Anfangszustand, x[4..] Eingaben (je Schritt 2 bzw. 3), 50 Schritte + 2000 Zyklen
    int model = (int)p0; const float * d = x + 4;
    int nin = (model == 1) ? 3 : 2; int nstate = (model == 0 || model == 1) ? 4 : (model == 2 ? 2 : 3);
    KalmanVario_t k0( x[0], x[1], x[2], x[3]); KalmanVario_PVA_t k1( x[0], x[1], x[2], x[3]);
    Kalman_V_A_observer_t k2( x[0], x[1]); Kalman_V_A_Aoff_observer_t k3( x[0], x[1]);
    unsigned rs = (unsigned)p1 % 50; (void)p2;
    for( unsigned i = 0; i < 2050; i++)
    {
      const float * in = d + nin * (i % 50);
      if( i == 25 && ((unsigned)p2 & 1)) { if( model == 0) k0.reset( in[0], in[1]); else if( model == 1) k1.reset( in[0], in[1]); else if( model == 3) k3.reset( in[0]); }
      if( i == rs && ((unsigned)p2 & 2)) { if( model == 0) k0.reset( in[0], in[1]); else if( model == 1) k1.reset( in[0], in[1]); else if( model == 3) k3.reset( in[0]); }
      float r = 0;
      switch( model) { case 0: r = k0.update( in[0], in[1]); break; case 1: r = k1.update( in[0], in[1], in[2]); break;
        case 2: r = k2.update( in[0], in[1]); break; default: k3.update( in[0], in[1]); r = k3.x[1]; break; }
      if( i < 50) { out[i] = r; }
      if( i == 49 || i == 2049)
      {
        float * s = out + 50 + (i == 2049 ? 8 : 0);
        for( int j = 0; j < nstate; j++) s[j] = (model == 0) ? k0.x[j] : model == 1 ? k1.x[j] : model == 2 ? k2.x[j] : k3.x[j];
      }
    }
    if( model == 0) { out[70] = k0.get_x( KalmanVario_t::ACCELERATION_OBSERVED); out[71] = k0.get_x( (KalmanVario_t::state)4); }
    if( model == 1) { out[70] = k1.get_x( KalmanVario_PVA_t::ACCELERATION_OBSERVED); out[71] = k1.get_x( (KalmanVario_PVA_t::state)4); }
    break; }
  case 4: { // AHRS
    float Ts = p0; int mode = (int)p1; (void)p2;
    g_conf[ANT_SLAVE_DOWN] = x[0]; g_conf[ANT_SLAVE_RIGHT] = x[1]; g_conf[ANT_BASELENGTH] = x[2]; g_conf[GNSS_CONFIGURATION] = x[3];
    memset( &compass_calibrator_3D, 0, sizeof compass_calibrator_3D); memset( &external_compass_calibrator_3D, 0, sizeof external_compass_calibrator_3D);
    new (&compass_calibrator_3D) compass_calibrator_3D_t( mag_calculation_data);
    new (&external_compass_calibrator_3D) compass_calibrator_3D_t( mag_calculation_data);
    g_trigger[0] = g_trigger[1] = 0;
    if( x[11] >= 0.5f) compass_calibrator_3D.set_current_parameters( x + 12, false);
    if( x[11] >= 1.5f) external_compass_calibrator_3D.set_current_parameters( x + 12, false);
    memset( ahrs_buf, 0, sizeof ahrs_buf);
    AHRS_type * ah = new (ahrs_buf) AHRS_type( Ts);
    ah->update_magnetic_induction_data( x[4], x[5]);
    ah->set_earth_rotation( x[6]);
    float3vector gyro0(x + 24), acc0(x + 28), mag0(x + 32), ga0(x + 36);
    float gyn = x[27], accn = x[31], magn = x[35], gan = x[39], gh0 = x[40], gh_rate = x[41];
    uint32_t hv0 = (uint32_t)x[42], hv1 = (uint32_t)x[43], ext_period = (uint32_t)x[44], ext_on = (uint32_t)x[45]; float ext_scale = x[46];
    uint32_t c0 = (uint32_t)x[47], c1 = (uint32_t)x[48]; float turn = x[49]; uint32_t rev = (uint32_t)x[50];
    float tas0 = x[51], tasa = x[52]; uint32_t tas0s = (uint32_t)x[53], tas1s = (uint32_t)x[54];
    uint32_t gav_end = (uint32_t)x[55], rav_end = (uint32_t)x[56]; uint32_t n = (uint32_t)x[57]; if( n > 2600) n = 2600; if( n < 8) n = 8;
    uint32_t e0 = (uint32_t)x[59], e1 = (uint32_t)x[60];
    if( x[7] > 0.5f && x[7] < 1.5f) ah->attitude_setup( acc0, mag0);
    else if( x[7] > 1.5f) nav_set_from_euler( ah, x[8], x[9], x[10]);
    uint32_t snap_at[6] = { 0, 1, 2, n / 3, 2 * n / 3, n - 1 };
    if( x[58] > 0.5f) { uint32_t b = (uint32_t)x[58], d = (uint32_t)x[61]; if( d == 0) d = 1; for( int j = 0; j < 6; j++) snap_at[j] = b + j * d; }
    unsigned snap = 0;
    for( uint32_t i = 0; i < n; i++)
    {
      float3vector gyro, acc, mag, xmag, ga;
      for( int j = 0; j < 3; j++)
      {
        gyro[j] = nadd( gyro0[j], nmul( gyn, nz( i, j)));
        acc[j] = nadd( acc0[j], nmul( accn, nz( i, 3 + j)));
        mag[j] = nadd( mag0[j], nmul( magn, nz( i, 6 + j)));
        xmag[j] = nadd( nmul( mag0[j], ext_scale), nmul( magn, nz( i, 9 + j)));
        ga[j] = nadd( ga0[j], nmul( gan, nz( i, 12 + j)));
      }
      if( i >= c0 && i < c1) gyro[2] = nadd( gyro[2], i < rev ? turn : -turn);
      float gh = nadd( gh0, nmul( gh_rate, (float)i));
      bool hvalid = i >= hv0 && i < hv1;
      bool xvalid = ext_period != 0 && (i % ext_period) < ext_on;
      float tas = (i >= tas0s && i < tas1s) ? nadd( tas0, nmul( tasa, nz( i, 15))) : 0.0f;
      if( i == gav_end) ah->set_GNSS_acceleration_valid( false);
      if( i == rav_end) ah->set_reference_acceleration_valid( false);
      if( mode == 1 && i >= e0 && i < e1) ah->update_experimental( gyro, acc, ga);
      else ah->update( gyro, acc, mag, xmag, xvalid, ga, gh, hvalid, tas);
      if( snap < 6 && i == snap_at[snap])
      {
        float * q = out + 40 * snap; int k = 0;
        eulerangle<float> eu = ah->get_euler();
        q[k++] = eu.roll; q[k++] = eu.pitch; q[k++] = eu.yaw;
        for( int j = 0; j < 4; j++) q[k++] = ah->attitude.e[j];
        for( int j = 0; j < 3; j++) q[k++] = ah->acceleration_nav_frame_INS[j];
        for( int j = 0; j < 3; j++) q[k++] = ah->induction_nav_frame[j];
        for( int j = 0; j < 3; j++) q[k++] = ah->nav_correction[j];
        for( int j = 0; j < 3; j++) q[k++] = ah->gyro_correction[j];
        for( int j = 0; j < 3; j++) q[k++] = ah->gyro_integrator[j];
        q[k++] = ah->get_cross_acc_correction(); q[k++] = ah->get_turn_rate(); q[k++] = ah->get_G_load(); q[k++] = ah->getSlipAngle();
        q[k++] = ah->getPitchAngle(); q[k++] = (float)ah->get_circling_state(); q[k++] = ah->getMagneticDisturbance();
        q[k++] = ah->getHeadingDifferenceAhrsDgnss(); q[k++] = ah->getGyro_correction_Power();
        for( int j = 0; j < 3; j++) q[k++] = ah->body_induction[j];
        for( int j = 0; j < 3; j++) q[k++] = ah->body_induction_error[j];
        snap++;
      }
    }
    out[240] = (float)g_trigger[0]; out[241] = (float)g_trigger[1]; out[242] = (float)compass_calibrator_3D.populated_sectors;
    out[243] = (float)external_compass_calibrator_3D.populated_sectors; out[244] = (float)ah->circling_counter;
    out[245] = compass_calibrator_3D.mag_disturbance_sum; out[246] = (float)compass_calibrator_3D.last_sector_collected;
    break; }
  case 3: { // variometer: Eingangsfolge aus Parametern
    g_conf[VARIO_P_TC] = p0; g_conf[VARIO_TC] = p1;
    variometer_t vv; variometer_t * v = &vv;
    float3vector gv0(x), ac0(x + 4), hd(x + 8), w0(x + 19);
    float gva = x[3], acca = x[7], alt0 = x[11], climb = x[12], altn = x[13], pdiff = x[14], tas0 = x[15], tasa = x[16];
    uint32_t jump_step = (uint32_t)x[17]; float jump = x[18]; float winda = x[22];
    uint32_t drop0 = (uint32_t)x[23], drop1 = (uint32_t)x[24], spike = (uint32_t)x[25]; float spike_val = x[26];
    uint32_t n = (uint32_t)x[27]; if( n > 3000) n = 3000; if( n < 30) n = 30;
    uint32_t reset_step = (uint32_t)x[28]; uint32_t interval = n / 30;
    unsigned snap = 0; (void)p2;
    for( uint32_t i = 0; i < n; i++)
    {
      float3vector gv, ac, w; float gna, pna, tas;
      for( int j = 0; j < 3; j++)
      {
        gv[j] = nadd( gv0[j], nmul( gva, nz( i, j)));
        ac[j] = nadd( ac0[j], nmul( acca, nz( i, 3 + j)));
        w[j] = nadd( w0[j], nmul( winda, nz( i, 8 + j)));
      }
      float t = nmul( (float)i, 0.01f); float c = nmul( climb, t);
      gna = nadd( -nadd( alt0, c), nmul( altn, nz( i, 6)));
      pna = nadd( gna, pdiff);
      tas = nadd( tas0, nmul( tasa, nz( i, 7)));
      if( i == jump_step) tas = nadd( tas, jump);
      if( i == spike) gv[0] = spike_val;
      bool fix = !( i >= drop0 && i < drop1);
      if( i == reset_step) v->reset( pna, gna);
      v->update_at_100Hz( gv, ac, hd, gna, pna, tas, w, fix);
      if( (i % interval) == interval - 1 && snap < 30)
      {
        float * q = out + 8 * snap;
        q[0] = v->get_vario_pressure(); q[1] = v->get_vario_GNSS(); q[2] = v->get_active_vario(); q[3] = v->get_speed_compensation_GNSS();
        q[4] = v->get_speed_compensation_IAS(); q[5] = v->get_speed_compensation(1); q[6] = v->get_speed_compensation(3); q[7] = v->get_filtered_GNSS_altitude();
        snap++;
      }
    }
    out[240] = v->get_vario_uncompensated_GNSS(); out[241] = v->get_effective_vertical_acceleration(); out[242] = v->GNSS_altitude_is_current() ? 1.0f : 0.0f;
    out[243] = v->get_speed_compensation(0); out[244] = v->get_speed_compensation(2);
    break; }
  default: n2_run( rec, out); break;
  }
}

// ---------------------------------------------------------------------------------------------------------
// Flugnachbildung (Modulebene): atmosphere + AHRS + variometer, ein Abtastwert je 10 ms.
// Eingabe je Schritt (12 Floats, Koerperrahmen vorn/rechts/unten): p, T, q_dyn, acc[3], gyro[3], mag[3]; Ausgabe 24 Floats.
static unsigned char fl_atm_buf[sizeof(atmosphere_t)] __attribute__((aligned(8)));
static unsigned char fl_var_buf[sizeof(variometer_t)] __attribute__((aligned(8)));
static atmosphere_t * fl_atm; static variometer_t * fl_var; static AHRS_type * fl_ah; static bool fl_first;
extern "C" void flight_init( void)
{
  g_conf[ANT_SLAVE_DOWN] = 0.0f; g_conf[ANT_SLAVE_RIGHT] = 0.0f; g_conf[ANT_BASELENGTH] = 1.44f; g_conf[GNSS_CONFIGURATION] = 0.0f;
  g_conf[VARIO_P_TC] = 2.5f; g_conf[VARIO_TC] = 3.0f;
  memset( &compass_calibrator_3D, 0, sizeof compass_calibrator_3D); memset( &external_compass_calibrator_3D, 0, sizeof external_compass_calibrator_3D);
  new (&compass_calibrator_3D) compass_calibrator_3D_t( mag_calculation_data);
  new (&external_compass_calibrator_3D) compass_calibrator_3D_t( mag_calculation_data);
  g_trigger[0] = g_trigger[1] = 0;
  memset( ahrs_buf, 0, sizeof ahrs_buf);
  fl_ah = new (ahrs_buf) AHRS_type( 0.01f);
  fl_ah->update_magnetic_induction_data( 2.0f, 65.0f);
  fl_ah->set_earth_rotation( 0.88f);
  fl_first = true;
}
extern "C" void flight_step( const float * s, float * o)
{
  if( fl_first)
  {
    memset( fl_atm_buf, 0, sizeof fl_atm_buf); memset( fl_var_buf, 0, sizeof fl_var_buf);
    fl_atm = new (fl_atm_buf) atmosphere_t( s[0]);
    fl_var = new (fl_var_buf) variometer_t();
  }
  fl_atm->set_pressure( s[0]);
  float neg_alt = fl_atm->get_negative_pressure_altitude();
  float tas = s[2] > 0.0f ? fl_atm->get_TAS_from_dynamic_pressure( s[2]) : 0.0f;
  float3vector acc( s + 3), gyro( s + 6), mag( s + 9), zero;
  zero[0] = zero[1] = zero[2] = 0.0f;
  if( fl_first) { fl_ah->attitude_setup( acc, mag); fl_first = false; }
  fl_ah->update( gyro, acc, mag, mag, false, zero, 0.0f, false, tas);
  float3vector hv; hv[0] = fl_ah->body2nav.e[0][0]; hv[1] = fl_ah->body2nav.e[1][0]; hv[2] = fl_ah->body2nav.e[2][0];
  fl_var->update_at_100Hz( zero, fl_ah->acceleration_nav_frame_INS, hv, 0.0f, neg_alt, tas, zero, false);
  int k = 0;
  eulerangle<float> eu = fl_ah->get_euler();
  o[k++] = eu.roll; o[k++] = eu.pitch; o[k++] = eu.yaw;
  o[k++] = fl_ah->get_turn_rate(); o[k++] = fl_ah->get_G_load(); o[k++] = fl_ah->getSlipAngle(); o[k++] = fl_ah->getPitchAngle(); o[k++] = fl_ah->getMagneticDisturbance();
  for( int j = 0; j < 3; j++) o[k++] = fl_ah->gyro_correction[j];
  for( int j = 0; j < 3; j++) o[k++] = fl_ah->gyro_integrator[j];
  for( int j = 0; j < 3; j++) o[k++] = fl_ah->acceleration_nav_frame_INS[j];
  o[k++] = (float)fl_ah->get_circling_state();
  o[k++] = fl_var->get_vario_pressure(); o[k++] = fl_var->get_active_vario(); o[k++] = fl_var->get_speed_compensation_IAS();
  o[k++] = tas; o[k++] = neg_alt; o[k++] = fl_atm->get_density();
}
