/* C-Schnittstelle zur Rust-Bibliothek larus_fw (Teil der lokalen Rust-Roadmap, Stufe 2). */
#ifndef LARUS_RS_H_
#define LARUS_RS_H_
#include <stdint.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
#define LARUS_ATMOSPHERE_SIZE 256
#define LARUS_VARIOMETER_SIZE 184

void  larus_atmosphere_init(void *a, float p_abs);
void  larus_atmosphere_update_density(void *a, float alt, bool valid);
void  larus_atmosphere_initialize(void *a, float alt);
void  larus_atmosphere_refresh_density_metering_on_ground(void *a, float alt);
void  larus_atmosphere_set_pressure(void *a, float p);
float larus_atmosphere_get_pressure(const void *a);
float larus_atmosphere_get_std_density(const void *a, float alt);
float larus_atmosphere_get_pressure_density(const void *a, float sp);
float larus_atmosphere_get_tas_from_ias_by_pressure(const void *a, float ias);
float larus_atmosphere_get_density(const void *a);
float larus_atmosphere_get_negative_pressure_altitude(const void *a);
float larus_atmosphere_get_tas_from_dynamic_pressure(const void *a, float q);
float larus_atmosphere_get_ias_from_dynamic_pressure(const void *a, float q);
float larus_atmosphere_get_qff(const void *a);
uint32_t larus_atmosphere_air_density_metering(void *a, float pressure, float msl);

void  larus_variometer_init(void *v, float vario_p_tc, float vario_tc);
void  larus_variometer_tune(void *v, float vario_p_tc, float vario_tc);
void  larus_variometer_update_at_100hz(void *v, const float *gnss_velocity, const float *ahrs_acceleration,
        const float *heading_vector, float gnss_negative_altitude, float negative_pressure_altitude,
        float tas, const float *wind, bool gnss_fix_available);
void  larus_variometer_reset(void *v, float pressure_altitude, float gnss_altitude);
float larus_variometer_get_speed_compensation(const void *v, uint32_t index);
float larus_variometer_get_speed_compensation_ias(const void *v);
float larus_variometer_get_speed_compensation_gnss(const void *v);
float larus_variometer_get_vario_uncompensated_gnss(const void *v);
float larus_variometer_get_vario_pressure(const void *v);
float larus_variometer_get_vario_gnss(const void *v);
bool  larus_variometer_gnss_altitude_is_current(const void *v);
float larus_variometer_get_filtered_gnss_altitude(const void *v);
float larus_variometer_get_effective_vertical_acceleration(const void *v);
float larus_variometer_get_active_vario(const void *v);
#ifdef __cplusplus
}
#endif
#endif
