#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    M95M04_BP_NONE = 0,
    M95M04_BP_UPPER_QUARTER = 1,
    M95M04_BP_UPPER_HALF = 2,
    M95M04_BP_ALL = 3,
} m95m04_block_protection_t;

typedef struct {
    uint8_t manufacturer_id;
    uint8_t memory_type;
    uint8_t memory_density;
    bool valid;
} m95m04_jedec_id_t;

typedef struct {
    uint32_t array_size_bytes;
    uint16_t page_size_bytes;
    uint16_t num_pages;
    uint16_t identification_page_size;
    bool identification_page_supported;
} m95m04_geometry_t;

esp_err_t m95m04_init(void);
void m95m04_deinit(void);

esp_err_t m95m04_read_array(uint32_t addr, uint8_t *buffer, size_t len);
esp_err_t m95m04_write_array(uint32_t addr, const uint8_t *buffer, size_t len, uint32_t timeout_ms);
esp_err_t m95m04_write_page(uint32_t addr, const uint8_t *buffer, size_t len, uint32_t timeout_ms);

esp_err_t m95m04_write_enable(void);
esp_err_t m95m04_write_disable(void);
esp_err_t m95m04_read_status(uint8_t *status);
esp_err_t m95m04_write_status(uint8_t status, uint32_t timeout_ms);
esp_err_t m95m04_wait_write_complete(uint32_t timeout_ms);

esp_err_t m95m04_set_block_protection(m95m04_block_protection_t protection, uint32_t timeout_ms);
esp_err_t m95m04_get_block_protection(m95m04_block_protection_t *protection);
esp_err_t m95m04_set_srwd(bool enable, uint32_t timeout_ms);
esp_err_t m95m04_get_srwd(bool *enabled);

esp_err_t m95m04_read_identification_page_register(uint16_t reg_addr, uint8_t *value);
esp_err_t m95m04_write_identification_page_register(uint16_t reg_addr, uint8_t value, uint32_t timeout_ms);
esp_err_t m95m04_read_identification_page(uint16_t offset, uint8_t *buffer, size_t len);
esp_err_t m95m04_write_identification_page(uint16_t offset, const uint8_t *buffer, size_t len, uint32_t timeout_ms);
esp_err_t m95m04_lock_identification_page(uint32_t timeout_ms);

esp_err_t m95m04_read_jedec_id(m95m04_jedec_id_t *id);
esp_err_t m95m04_get_geometry(m95m04_geometry_t *geometry);
esp_err_t m95m04_get_id_page_size(uint16_t *size, bool *supported);

esp_err_t m95m04_chip_erase(uint32_t timeout_ms);
esp_err_t m95m04_deep_power_down(void);
esp_err_t m95m04_release_power_down(void);

esp_err_t m95m04_set_wp_pin(bool allow_write);
esp_err_t m95m04_set_lock_pin(bool released);
