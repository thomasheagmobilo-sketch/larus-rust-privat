// Ersatz fuer die Firmware um CAN_listener.cpp (nach tests/can_listener/stubs), aber mit den echten Kennungen
#pragma once
#include <stdint.h>
#include <stdio.h>
#define COMMON
#define ROM
typedef float float32_t;
typedef uint32_t TickType_t;

#include "lib/Output_Formatter/generic_CAN_driver.h"
#include "lib/Output_Formatter/parameter_setting.h"
#include "state_bits.h"
#include "lib/Persistent_Data/persistent_data.h"
#include "communicator_command.h"
#include "lib/Output_Formatter/signal_flight_event.h"
#include "can_ids.h"
#include "clip.h"

#define ASSERT(x) do { if( ! (x)) printf( " reset"); } while( 0)

void host_receive( CANpacket &item, bool &received);
void host_send( const parameter_setting_message &m);
void host_send( const communicator_command_t &c);
inline void host_send( const CANpacket &) {}

template <class T> struct Queue
{
  Queue (unsigned = 0, const char * = 0) {}
  bool send (const T &item, unsigned) { host_send (item); return true; }
  bool receive (T &item, unsigned) { bool r; host_receive (item, r); return r; }
};

struct CAN_distributor_entry { uint16_t ID_mask, ID_value; Queue<CANpacket> *queue; };
inline bool subscribe_CAN_messages (const CAN_distributor_entry &) { return true; }
bool CAN_enqueue (const CANpacket &, unsigned);
void update_system_state_set (unsigned);
void update_system_state_clear (unsigned);
TickType_t xTaskGetTickCount (void);
bool is_airborne (void);
struct flag { void set (void) { printf (" orient"); } };
extern flag sensor_orientation_changed;
extern Queue<communicator_command_t> communicator_command_queue;
extern float external_magnetometer[3];
extern const char *user_reset_reason;
extern bool user_initiated_reset;

#define COMMON_BLOCK 0
#define COMMON_SIZE 0
#define portMPU_REGION_READ_WRITE 0
#define WATCHDOG_TASK_PRIORITY 5
struct TaskParameters_t
{
  void (*code) (void *); const char *name; unsigned stack; void *parameter; unsigned priority; void *buffer;
  struct { const void *base; unsigned long size; unsigned flags; } regions[3];
};
struct RestrictedTask { RestrictedTask (const TaskParameters_t &) {} };
