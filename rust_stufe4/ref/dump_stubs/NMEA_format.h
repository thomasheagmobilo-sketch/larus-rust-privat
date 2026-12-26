// nur die Felder, die sensor_dump.cpp liest
#pragma once
#include <stdint.h>
#include "embedded_memory.h"
#include "float3vector.h"
enum { NORTH, EAST, DOWN};
#define SAT_FIX 	1
#define SAT_HEADING 	2
struct measurement_data_t { float3vector acc, gyro, mag; float pitot_pressure, static_pressure, static_sensor_temperature, supply_voltage; };
struct state_vector_t { struct { float roll, pitch, yaw; } euler; float3vector nav_induction; float magnetic_disturbance; };
struct D_GNSS_coordinates_t { float speed_acc; uint8_t hour, minute, second, SATS_number, sat_fix_type; float3vector relPosNED; float relPosHeading; };
class string_buffer_t { public: enum{ BUFLEN = 1024-sizeof(uint32_t)}; char string[BUFLEN]; uint32_t length; };
