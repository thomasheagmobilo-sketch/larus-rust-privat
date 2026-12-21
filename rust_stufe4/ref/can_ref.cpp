// Referenz: ORIGINAL CAN_output.cpp (Host-Bau, -ffp-contract=off). CAN_send schreibt "id dlc bytes".
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "CAN_output.h"
uint32_t system_state;
uint32_t UNIQUE_ID[4];
bool CAN_send(const CANpacket &p, unsigned) {
  printf("%03x %u ", p.id, p.dlc);
  for (unsigned i = 0; i < 8; i++) printf("%02x", i < p.dlc ? p.data_b[i] : 0);
  printf("\n");
  return true;
}
static float F(const char *s) { uint32_t u = strtoul(s, 0, 16); float f; memcpy(&f, &u, 4); return f; }
int main(int, char **argv) {
  FILE *fp = fopen(argv[1], "r"); char line[4096];
  while (fgets(line, sizeof line, fp)) {
    char *t[80]; int n = 0; for (char *s = strtok(line, " \n"); s; s = strtok(0, " \n")) t[n++] = s;
    int i = 0;
    bool hor = atoi(t[i++]);
    measurement_data_t m; memset(&m, 0, sizeof m);
    state_vector_t x; memset(&x, 0, sizeof x);
    D_GNSS_coordinates_t c; memset(&c, 0, sizeof c);
    x.euler.roll = F(t[i++]); x.euler.pitch = F(t[i++]); x.euler.yaw = F(t[i++]); x.turn_rate = F(t[i++]);
    x.TAS = F(t[i++]); x.IAS = F(t[i++]); x.vario = F(t[i++]); x.vario_average = F(t[i++]);
    for (int k = 0; k < 3; k++) x.user_wind[k] = F(t[i++]);
    for (int k = 0; k < 3; k++) x.user_wind_average[k] = F(t[i++]);
    x.pressure_altitude = F(t[i++]); x.air_density = F(t[i++]); x.G_load = F(t[i++]); x.effective_vertical_acceleration = F(t[i++]);
    x.slip_angle = F(t[i++]); x.pitch_angle = F(t[i++]); m.supply_voltage = F(t[i++]);
    x.flight_mode = (decltype(x.flight_mode)) atoi(t[i++]);
    x.magnetic_disturbance = F(t[i++]); x.ground_track = F(t[i++]); x.ground_speed = F(t[i++]); c.speed_acc = F(t[i++]);
    c.GNSS_MSL_altitude = F(t[i++]);
    c.relPosNED[0] = F(t[i++]); c.relPosNED[1] = F(t[i++]); c.relPosNED[2] = F(t[i++]); c.relPosHeading = F(t[i++]);
    system_state = strtoul(t[i++], 0, 16);
    c.year = atoi(t[i++]); c.month = atoi(t[i++]); c.day = atoi(t[i++]); c.hour = atoi(t[i++]); c.minute = atoi(t[i++]); c.second = atoi(t[i++]);
    c.SATS_number = atoi(t[i++]); c.sat_fix_type = atoi(t[i++]); c.geo_sep_dm = atoi(t[i++]);
    uint64_t u = strtoull(t[i++], 0, 16); memcpy(&c.latitude, &u, 8);
    u = strtoull(t[i++], 0, 16); memcpy(&c.longitude, &u, 8);
    CAN_output(m, c, x, hor);
    printf("-\n");
  }
}
