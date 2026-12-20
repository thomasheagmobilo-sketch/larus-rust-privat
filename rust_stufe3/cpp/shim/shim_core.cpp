#include "Arduino.h"
#include "driver/spi_master.h"
#include "mock.h"
#include <stdio.h>
uint64_t g_clock_us = 0;
SerialShim Serial;
Mock *g_mock = nullptr;
static FILE *g_trace = nullptr;
static int g_ready_val = -1; static unsigned long g_ready_n = 0;
void shim_set_trace (FILE *f) { g_trace = f; }
void shim_trace_flush_ready (void)
{
  if (g_ready_n && g_trace) fprintf (g_trace, "R %d %lu\n", g_ready_val, g_ready_n);
  g_ready_n = 0; g_ready_val = -1;
}
void shim_trace (const char *fmt, ...)
{
  shim_trace_flush_ready ();
  if (! g_trace) return;
  va_list ap; va_start (ap, fmt); vfprintf (g_trace, fmt, ap); va_end (ap);
  fputc ('\n', g_trace);
}
uint32_t millis (void) { return (uint32_t) (g_clock_us / 1000u); }
void delay (uint32_t ms) { g_clock_us += (uint64_t) ms * 1000u; }
void delayMicroseconds (uint32_t us) { g_clock_us += us; }
void yield (void) { g_clock_us += 1; }
void pinMode (int, int) {}
void digitalWrite (int pin, int v) { if (pin == 5) { shim_trace ("C %d %llu", v ? 0 : 1, (unsigned long long) g_clock_us); if (g_mock) g_mock->cs_change (v == 0); } }
int digitalRead (int pin)
{
  int v = g_mock->ready () ? 1 : 0;
  if (g_ready_n && g_ready_val != v) shim_trace_flush_ready ();
  g_ready_val = v; ++g_ready_n;
  return v;
}
uint32_t esp_random (void) { uint32_t v = g_mock->rng.next (); shim_trace ("RAND %u", v); return v; }
esp_err_t spi_bus_initialize (int, const spi_bus_config_t *, int) { return 0; }
esp_err_t spi_bus_add_device (int, const spi_device_interface_config_t *, spi_device_handle_t *h) { *h = (void *) 1; return 0; }
esp_err_t spi_bus_remove_device (spi_device_handle_t) { return 0; }
esp_err_t spi_bus_free (int) { shim_trace ("RST %llu", (unsigned long long) g_clock_us); return 0; }
static void hex (std::string &o, const uint8_t *p, size_t n) { static const char *d = "0123456789abcdef"; for (size_t i = 0; i < n; ++i) { o += d[p[i] >> 4]; o += d[p[i] & 15]; } }
esp_err_t spi_device_transmit (spi_device_handle_t, spi_transaction_t *t)
{
  size_t len = t->length / 8;
  uint64_t t0 = g_clock_us;
  g_clock_us += len / 2 + 5;
  std::vector<uint8_t> rxtmp (len, 0);
  bool ok = g_mock->spi ((const uint8_t *) t->tx_buffer, rxtmp.data (), len);
  std::string txh = "-", rxh = "-";
  if (t->tx_buffer) { txh.clear (); hex (txh, (const uint8_t *) t->tx_buffer, len); }
  if (ok && t->rx_buffer) { memcpy (t->rx_buffer, rxtmp.data (), len); rxh.clear (); hex (rxh, rxtmp.data (), len); }
  shim_trace ("S %zu %s %s %s %llu", len, txh.c_str (), t->rx_buffer ? "r" : "-", ok ? (t->rx_buffer ? rxh.c_str () : "-") : "ERR", (unsigned long long) t0);
  return ok ? 0 : 1;
}
