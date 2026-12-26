// Fuettert die echte CAN_listener.cpp mit Zufallsrahmen und protokolliert Eingabe und Wirkungen
// Zeile: "now airborne rx id dlc daten | wirkungen"
#include <string.h>
#include <math.h>
#include "firmware_stubs.h"
#include "CAN_listener.cpp"

flag sensor_orientation_changed;
Queue<communicator_command_t> communicator_command_queue;
float external_magnetometer[3];
const char *user_reset_reason;
bool user_initiated_reset;

static uint64_t seed = 12345;
static uint32_t rnd (uint32_t n)
{
  seed = seed * 6364136223846793005ull + 1442695040888963407ull;
  return (uint32_t) (seed >> 33) % n;
}
static uint32_t bits_of (float f) { uint32_t u; memcpy (&u, &f, 4); return u; }

static TickType_t now;
static bool airborne;
static float stored[64];
static bool has[64];
struct done {};

TickType_t xTaskGetTickCount (void) { return now; }
bool is_airborne (void) { return airborne; }
bool read_EEPROM_value (EEPROM_PARAMETER_ID id, float &v) { if (! has[id]) return true; v = stored[id]; return false; }
bool write_EEPROM_value (EEPROM_PARAMETER_ID id, float v)
{
  if (id == 31) return false;
  uint32_t u = bits_of (v) & 0xffff0000u;
  memcpy (&stored[id], &u, 4);
  has[id] = true;
  return true;
}
void signal_logger_event (uint32_t e) { printf (" ev=%u", e); }
void host_send (const parameter_setting_message &m) { printf (" set=%u:%08x", (unsigned) m.type, bits_of (m.value)); }
void host_send (const communicator_command_t &c) { printf (" cmd=%u", (unsigned) c); }
bool CAN_enqueue (const CANpacket &p, unsigned)
{
  printf (" ans=%u:%u:", p.id, p.dlc);
  for (int i = 0; i < 8; ++i) printf ("%02x", p.data_b[i]);
  return true;
}
void update_system_state_set (unsigned bit)
{
  if (bit == EXTERNAL_MAGNETOMETER_AVAILABLE)
    printf (" mag=%08x,%08x,%08x", bits_of (external_magnetometer[0]), bits_of (external_magnetometer[1]),
	    bits_of (external_magnetometer[2]));
}
void update_system_state_clear (unsigned bit) { if (bit == EXTERNAL_MAGNETOMETER_AVAILABLE) printf (" expired"); }

static uint32_t random_value (void)
{
  static const float special[] = { 0.0f, -0.0f, 1.0f, -1.0f, 5.0f, 5.0001f, 87000.0f, 110000.0f, 101325.0f, 0.1f, 1e9f, -1e9f,
      NAN, INFINITY, -INFINITY, 1e-40f, 3.14159f };
  switch (rnd (4))
    {
    case 0: return (rnd (65536) << 16) | rnd (65536);
    case 1: return bits_of ((float) rnd (200000) * 0.01f);
    case 2: return bits_of ((float) rnd (8) * 0.1f); // wiederholte Werte
    default: return bits_of (special[rnd (sizeof(special) / sizeof(float))]);
    }
}

static void make_frame (CANpacket &p)
{
  static const uint16_t ids[] = { 0x070, 0x070, 0x402, 0x402, 0x402, 0x402, 0x402, 0x412, 0x522, 0x403, 0x071 };
  static const uint16_t items[] = { 0, 1, 2, 3, 4, 5, 9, 10, 11 };
  p.id = rnd (12) ? ids[rnd (sizeof(ids) / 2)] : rnd (2048);
  p.dlc = rnd (3) ? 8 : rnd (16);
  if (p.id == 0x070 && rnd (2)) p.dlc = 6;
  for (int i = 0; i < 8; ++i) p.data_b[i] = rnd (256);
  if (p.id == 0x070) return;
  switch (rnd (8))
    {
    case 0: case 1: p.data_h[0] = items[rnd (sizeof(items) / 2)]; break;
    case 2: p.data_h[0] = 0x3000 + (rnd (20) ? rnd (5) : 5 + rnd (2)); break;
    case 3: break;
    default: p.data_h[0] = 0x1ffe + rnd (22); break;
    }
  if (rnd (8)) p.data_b[2] = rnd (8) ? rnd (2) : rnd (4);
  p.data_w[1] = random_value ();
}

static unsigned steps;
void host_receive (CANpacket &item, bool &received)
{
  if (steps) printf ("\n");
  if (steps++ == 300000) throw done ();
  now += rnd (10) ? rnd (30) : rnd (150);
  if (! rnd (20000)) now = 0xffffffffu - rnd (200); // Ueberlauf des Zaehlers
  if (! rnd (50)) airborne = ! airborne;
  received = rnd (10) != 0;
  if (received) make_frame (item);
  printf ("%u %d %d %u %u ", now, airborne, received, item.id, item.dlc);
  for (int i = 0; i < 8; ++i) printf ("%02x", item.data_b[i]);
  printf (" |");
}

int main (void)
{
  try { CAN_listener_task_runnable (0); } catch (done &) {}
  return 0;
}
