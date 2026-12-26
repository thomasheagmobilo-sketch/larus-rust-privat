// CAN-Teil des Vergleichstreibers: die Stubs von tests/can_bridge fuer das echte CAN_bridge.cpp.
// (Stubs abgeleitet von den Host-Tests der Larus-Firmware, Dr. Klaus Schaefer, GPL-3.0.)
#include <stdio.h>
#include <string.h>
#include <deque>
#include <string>
#include <vector>
#include "FreeRTOS_wrapper.h"
#include "candriver.h"
#include "CAN_bridge.h"
#include "sim.h"

int host_mailboxes_busy_polls, host_busy_polls_after_send, host_sent_while_pending, host_sent_while_scheduler_running;
bool host_scheduler_suspended, host_driver_locked;
can_driver_t CAN_driver;
static unsigned microseconds;
void host_advance_us (unsigned us) { for (microseconds += us; microseconds >= 1000; microseconds -= 1000) ++sim::now; }
TickType_t xTaskGetTickCount (void) { return (TickType_t) sim::now; } // cb_tick
void delay (TickType_t ticks) { sim::block (ticks); }                 // cb_delay
void vTaskSuspendAll (void) { host_scheduler_suspended = true; }
BaseType_t xTaskResumeAll (void) { host_scheduler_suspended = false; return pdFALSE; }

struct host_queue { size_t length, item_size; std::deque<std::vector<uint8_t>> items; };
QueueHandle_t xQueueCreate (UBaseType_t length, UBaseType_t size) { return new host_queue { length, size, {} }; }
BaseType_t xQueueSendToBack (QueueHandle_t q, const void *item, TickType_t)
{
  if (q->items.size () >= q->length)
    return pdFALSE;
  const uint8_t *b = (const uint8_t *) item;
  q->items.emplace_back (b, b + q->item_size);
  return pdTRUE;
}
BaseType_t xQueueReceive (QueueHandle_t q, void *item, TickType_t)
{
  if (q->items.empty ())
    return pdFALSE;
  memcpy (item, q->items.front ().data (), q->item_size);
  q->items.pop_front ();
  return pdTRUE;
}
BaseType_t xQueueReset (QueueHandle_t q) { q->items.clear (); return pdTRUE; }
UBaseType_t uxQueueMessagesWaiting (QueueHandle_t q) { return q->items.size (); }

void ref_capture (unsigned id, unsigned seed, unsigned flags)
{
  CANpacket p ((uint16_t) id, 8);
  for (unsigned i = 0; i < 8; ++i)
    p.data_b[i] = (uint8_t) (seed + i);
  can_bridge_tap (p, (uint8_t) flags);
}
void ref_bus_mode (unsigned mode)
{
  host_mailboxes_busy_polls = mode == 1 ? -1 : 0;
  host_driver_locked = mode == 2;
}
std::string ref_take_sent (void)
{
  std::string out;
  for (const CANpacket &p : CAN_driver.sent)
    {
      char line[64];
      int n = sprintf (line, "T %u %u ", (unsigned) p.id, (unsigned) p.dlc);
      for (unsigned i = 0; i < 8; ++i)
	n += sprintf (line + n, "%02x", p.data_b[i]);
      out += line;
      out += '\n';
    }
  CAN_driver.sent.clear ();
  return out;
}
