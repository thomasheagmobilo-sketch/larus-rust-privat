#pragma once
#include "../Arduino.h"
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_ERROR_CHECK(x) do { if ((x) != ESP_OK) abort (); } while (0)
#define SPI3_HOST 2
#define SPI_DMA_CH_AUTO 3
typedef void *spi_device_handle_t;
typedef struct { int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num; int max_transfer_sz; } spi_bus_config_t;
typedef struct { uint32_t clock_speed_hz; uint8_t mode; int spics_io_num; int queue_size; } spi_device_interface_config_t;
typedef struct { size_t length; const void *tx_buffer; void *rx_buffer; } spi_transaction_t;
esp_err_t spi_bus_initialize (int, const spi_bus_config_t *, int);
esp_err_t spi_bus_add_device (int, const spi_device_interface_config_t *, spi_device_handle_t *);
esp_err_t spi_bus_remove_device (spi_device_handle_t);
esp_err_t spi_bus_free (int);
esp_err_t spi_device_transmit (spi_device_handle_t, spi_transaction_t *);
