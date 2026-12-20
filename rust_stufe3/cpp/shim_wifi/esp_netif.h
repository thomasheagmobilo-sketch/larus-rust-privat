#pragma once
#include "WiFi.h"
typedef struct esp_netif_obj *esp_netif_t;
struct netif { int dummy; };
esp_netif_t *esp_netif_get_handle_from_ifkey (const char *k);
