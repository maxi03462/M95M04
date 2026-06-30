#pragma once

#include "driver/spi_master.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    spi_host_device_t host;
    int pin_mosi;
    int pin_miso;
    int pin_sclk;
    int pin_cs;
    int pin_lock;
    int pin_wp;
    uint32_t clock_hz;
    uint8_t spi_mode;
    uint8_t queue_size;
} m95m04_hal_config_t;

esp_err_t m95m04_hal_init(const m95m04_hal_config_t *cfg);
void m95m04_hal_deinit(void);
bool m95m04_hal_is_init(void);

esp_err_t m95m04_hal_cmd(const uint8_t cmd);
esp_err_t m95m04_hal_cmd_data(const uint8_t cmd, const uint8_t *tx, size_t tx_len);
esp_err_t m95m04_hal_read_cmd(const uint8_t cmd, uint8_t *rx, size_t rx_len);
esp_err_t m95m04_hal_transfer_addr(const uint8_t cmd, uint32_t addr, uint8_t *data, size_t len, bool is_read);

esp_err_t m95m04_hal_set_wp(bool allow_write);
esp_err_t m95m04_hal_set_lock(bool released);
