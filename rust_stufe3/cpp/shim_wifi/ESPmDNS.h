#pragma once
#include "WiFi.h"
struct MdnsShim { void end () { wtrace ("A mdns_end"); } bool begin (const char *h) { wtrace ("A mdns_begin %s", h); return true; } void addService (const char *a, const char *b, int c) { wtrace ("A mdns_service %s %s %d", a, b, c); } };
extern MdnsShim MDNS;
