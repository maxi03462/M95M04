#include "M95M04.h"

#include "M95M04_hal.h"
#include "definiciones_M95M04.h"

#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "M95M04";

static SemaphoreHandle_t s_lock = NULL;
static bool s_initialized = false;
static bool s_id_page_supported = false;

static esp_err_t chip_erase_by_fill(uint32_t timeout_ms)
{
    uint8_t page[M95M04_PAGE_SIZE];
    memset(page, 0xFF, sizeof(page));

    for (uint32_t addr = 0; addr < M95M04_SIZE_BYTES; addr += M95M04_PAGE_SIZE) {
        esp_err_t ret = m95m04_write_page(addr, page, sizeof(page), timeout_ms);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    return ESP_OK;
}

static inline bool m95m04_is_inited(void)
{
    return s_initialized && m95m04_hal_is_init();
}

static esp_err_t lock_take(void)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

static void lock_give(void)
{
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

static esp_err_t validate_array_range(uint32_t addr, size_t len)
{
    if (len == 0) {
        return ESP_OK;
    }

    if (addr >= M95M04_SIZE_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }

    if (len > (M95M04_SIZE_BYTES - addr)) {
        return ESP_ERR_INVALID_SIZE;
    }

    return ESP_OK;
}

static esp_err_t validate_id_page_range(uint16_t offset, size_t len)
{
    if (len == 0) {
        return ESP_OK;
    }

    if (offset >= M95M04_ID_PAGE_SIZE) {
        return ESP_ERR_INVALID_ARG;
    }

    if (len > ((size_t)M95M04_ID_PAGE_SIZE - offset)) {
        return ESP_ERR_INVALID_SIZE;
    }

    return ESP_OK;
}

esp_err_t m95m04_init(void)
{
    if (m95m04_is_inited()) {
        return ESP_OK;
    }

    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        ESP_RETURN_ON_FALSE(s_lock != NULL, ESP_ERR_NO_MEM, TAG, "no se pudo crear mutex");
    }

    m95m04_hal_config_t cfg = {
        .host = M95M04_SPI_HOST,
        .pin_mosi = M95M04_PIN_MOSI,
        .pin_miso = M95M04_PIN_MISO,
        .pin_sclk = M95M04_PIN_SCLK,
        .pin_cs = M95M04_PIN_CS,
        .pin_lock = M95M04_PIN_LOCK,
        .pin_wp = M95M04_PIN_WP,
        .clock_hz = M95M04_SPI_CLOCK_HZ,
        .spi_mode = M95M04_SPI_MODE,
        .queue_size = M95M04_SPI_QUEUE_SIZE,
    };

    ESP_RETURN_ON_ERROR(m95m04_hal_init(&cfg), TAG, "fallo HAL init");
    ESP_RETURN_ON_ERROR(m95m04_hal_set_lock(true), TAG, "fallo lock pin");
    ESP_RETURN_ON_ERROR(m95m04_hal_set_wp(true), TAG, "fallo wp pin");

    s_initialized = true;

    m95m04_jedec_id_t id = {0};
    if (m95m04_read_jedec_id(&id) == ESP_OK && id.valid) {
        s_id_page_supported = true;
        ESP_LOGI(TAG, "JEDEC ID: %02X %02X %02X", id.manufacturer_id, id.memory_type, id.memory_density);
    } else {
        s_id_page_supported = false;
        ESP_LOGW(TAG, "No se pudo validar JEDEC ID, ID page se considera no soportada");
    }

    return ESP_OK;
}

void m95m04_deinit(void)
{
    s_initialized = false;
    m95m04_hal_deinit();

    if (s_lock != NULL) {
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
    }
}

esp_err_t m95m04_write_enable(void)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    return m95m04_hal_cmd(M95M04_CMD_WREN);
}

esp_err_t m95m04_write_disable(void)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    return m95m04_hal_cmd(M95M04_CMD_WRDI);
}

esp_err_t m95m04_read_status(uint8_t *status)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(status != NULL, ESP_ERR_INVALID_ARG, TAG, "status nulo");

    return m95m04_hal_read_cmd(M95M04_CMD_RDSR, status, 1);
}

esp_err_t m95m04_wait_write_complete(uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");

    uint64_t start = esp_timer_get_time();
    uint64_t timeout_us = (uint64_t)timeout_ms * 1000ULL;

    while (1) {
        uint8_t status = 0;
        esp_err_t ret = m95m04_read_status(&status);
        if (ret != ESP_OK) {
            return ret;
        }

        if ((status & M95M04_SR_WIP) == 0) {
            return ESP_OK;
        }

        if ((esp_timer_get_time() - start) >= timeout_us) {
            return ESP_ERR_TIMEOUT;
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

esp_err_t m95m04_write_status(uint8_t status, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");

    esp_err_t ret = lock_take();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = m95m04_write_enable();
    if (ret != ESP_OK) {
        lock_give();
        return ret;
    }

    ret = m95m04_hal_cmd_data(M95M04_CMD_WRSR, &status, 1);
    if (ret == ESP_OK) {
        ret = m95m04_wait_write_complete(timeout_ms);
    }

    lock_give();
    return ret;
}

esp_err_t m95m04_read_array(uint32_t addr, uint8_t *buffer, size_t len)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(buffer != NULL || len == 0, ESP_ERR_INVALID_ARG, TAG, "buffer invalido");
    ESP_RETURN_ON_ERROR(validate_array_range(addr, len), TAG, "rango invalido");

    if (len == 0) {
        return ESP_OK;
    }

    esp_err_t ret = lock_take();
    if (ret != ESP_OK) {
        return ret;
    }

    size_t done = 0;
    while (done < len) {
        size_t chunk = len - done;
        if (chunk > 512) {
            chunk = 512;
        }

        ret = m95m04_hal_transfer_addr(M95M04_CMD_READ, addr + done, &buffer[done], chunk, true);
        if (ret != ESP_OK) {
            break;
        }

        done += chunk;
    }

    lock_give();
    return ret;
}

esp_err_t m95m04_write_page(uint32_t addr, const uint8_t *buffer, size_t len, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(buffer != NULL || len == 0, ESP_ERR_INVALID_ARG, TAG, "buffer invalido");
    ESP_RETURN_ON_ERROR(validate_array_range(addr, len), TAG, "rango invalido");
    ESP_RETURN_ON_FALSE(len <= M95M04_PAGE_SIZE, ESP_ERR_INVALID_SIZE, TAG, "len > page size");

    if (len == 0) {
        return ESP_OK;
    }

    size_t offset_in_page = addr % M95M04_PAGE_SIZE;
    ESP_RETURN_ON_FALSE((offset_in_page + len) <= M95M04_PAGE_SIZE, ESP_ERR_INVALID_SIZE, TAG, "cruza pagina");

    esp_err_t ret = lock_take();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = m95m04_write_enable();
    if (ret == ESP_OK) {
        ret = m95m04_hal_transfer_addr(M95M04_CMD_WRITE, addr, (uint8_t *)buffer, len, false);
    }
    if (ret == ESP_OK) {
        ret = m95m04_wait_write_complete(timeout_ms);
    }

    lock_give();
    return ret;
}

esp_err_t m95m04_write_array(uint32_t addr, const uint8_t *buffer, size_t len, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(buffer != NULL || len == 0, ESP_ERR_INVALID_ARG, TAG, "buffer invalido");
    ESP_RETURN_ON_ERROR(validate_array_range(addr, len), TAG, "rango invalido");

    if (len == 0) {
        return ESP_OK;
    }

    size_t processed = 0;
    while (processed < len) {
        uint32_t current_addr = addr + processed;
        size_t page_offset = current_addr % M95M04_PAGE_SIZE;
        size_t room = M95M04_PAGE_SIZE - page_offset;
        size_t chunk = (len - processed) < room ? (len - processed) : room;

        esp_err_t ret = m95m04_write_page(current_addr, &buffer[processed], chunk, timeout_ms);
        if (ret != ESP_OK) {
            return ret;
        }

        processed += chunk;
    }

    return ESP_OK;
}

esp_err_t m95m04_set_block_protection(m95m04_block_protection_t protection, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(protection <= M95M04_BP_ALL, ESP_ERR_INVALID_ARG, TAG, "proteccion invalida");

    uint8_t status = 0;
    ESP_RETURN_ON_ERROR(m95m04_read_status(&status), TAG, "no se pudo leer status");

    status &= (uint8_t)(~M95M04_SR_BP_MASK);
    status |= (uint8_t)(((uint8_t)protection << 2) & M95M04_SR_BP_MASK);

    return m95m04_write_status(status, timeout_ms);
}

esp_err_t m95m04_get_block_protection(m95m04_block_protection_t *protection)
{
    ESP_RETURN_ON_FALSE(protection != NULL, ESP_ERR_INVALID_ARG, TAG, "proteccion nulo");

    uint8_t status = 0;
    ESP_RETURN_ON_ERROR(m95m04_read_status(&status), TAG, "no se pudo leer status");

    *protection = (m95m04_block_protection_t)((status & M95M04_SR_BP_MASK) >> 2);
    return ESP_OK;
}

esp_err_t m95m04_set_srwd(bool enable, uint32_t timeout_ms)
{
    uint8_t status = 0;
    ESP_RETURN_ON_ERROR(m95m04_read_status(&status), TAG, "no se pudo leer status");

    if (enable) {
        status |= M95M04_SR_SRWD;
    } else {
        status &= (uint8_t)(~M95M04_SR_SRWD);
    }

    return m95m04_write_status(status, timeout_ms);
}

esp_err_t m95m04_get_srwd(bool *enabled)
{
    ESP_RETURN_ON_FALSE(enabled != NULL, ESP_ERR_INVALID_ARG, TAG, "enabled nulo");

    uint8_t status = 0;
    ESP_RETURN_ON_ERROR(m95m04_read_status(&status), TAG, "no se pudo leer status");

    *enabled = (status & M95M04_SR_SRWD) != 0;
    return ESP_OK;
}

esp_err_t m95m04_read_identification_page_register(uint16_t reg_addr, uint8_t *value)
{
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value nulo");
    return m95m04_read_identification_page(reg_addr, value, 1);
}

esp_err_t m95m04_write_identification_page_register(uint16_t reg_addr, uint8_t value, uint32_t timeout_ms)
{
    return m95m04_write_identification_page(reg_addr, &value, 1, timeout_ms);
}

esp_err_t m95m04_read_identification_page(uint16_t offset, uint8_t *buffer, size_t len)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(buffer != NULL || len == 0, ESP_ERR_INVALID_ARG, TAG, "buffer invalido");
    ESP_RETURN_ON_ERROR(validate_id_page_range(offset, len), TAG, "rango id page invalido");
    ESP_RETURN_ON_FALSE(s_id_page_supported, ESP_ERR_NOT_SUPPORTED, TAG, "id page no soportada");

    if (len == 0) {
        return ESP_OK;
    }

    esp_err_t ret = lock_take();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = m95m04_hal_transfer_addr(M95M04_CMD_READ_ID_PAGE, offset, buffer, len, true);

    lock_give();
    return ret;
}

esp_err_t m95m04_write_identification_page(uint16_t offset, const uint8_t *buffer, size_t len, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(buffer != NULL || len == 0, ESP_ERR_INVALID_ARG, TAG, "buffer invalido");
    ESP_RETURN_ON_ERROR(validate_id_page_range(offset, len), TAG, "rango id page invalido");
    ESP_RETURN_ON_FALSE(s_id_page_supported, ESP_ERR_NOT_SUPPORTED, TAG, "id page no soportada");

    if (len == 0) {
        return ESP_OK;
    }

    esp_err_t ret = lock_take();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = m95m04_write_enable();
    if (ret == ESP_OK) {
        ret = m95m04_hal_transfer_addr(M95M04_CMD_WRITE_ID_PAGE, offset, (uint8_t *)buffer, len, false);
    }
    if (ret == ESP_OK) {
        ret = m95m04_wait_write_complete(timeout_ms);
    }

    lock_give();
    return ret;
}

esp_err_t m95m04_lock_identification_page(uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(s_id_page_supported, ESP_ERR_NOT_SUPPORTED, TAG, "id page no soportada");

    esp_err_t ret = lock_take();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = m95m04_write_enable();
    if (ret == ESP_OK) {
        ret = m95m04_hal_cmd(M95M04_CMD_LOCK_ID_PAGE);
    }
    if (ret == ESP_OK) {
        ret = m95m04_wait_write_complete(timeout_ms);
    }

    lock_give();
    return ret;
}

esp_err_t m95m04_read_jedec_id(m95m04_jedec_id_t *id)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(id != NULL, ESP_ERR_INVALID_ARG, TAG, "id nulo");

    uint8_t raw[3] = {0};
    esp_err_t ret = m95m04_hal_read_cmd(M95M04_CMD_RDID, raw, sizeof(raw));
    if (ret != ESP_OK) {
        return ret;
    }

    id->manufacturer_id = raw[0];
    id->memory_type = raw[1];
    id->memory_density = raw[2];
    id->valid = !((raw[0] == 0x00 && raw[1] == 0x00 && raw[2] == 0x00) ||
                  (raw[0] == 0xFF && raw[1] == 0xFF && raw[2] == 0xFF));

    return ESP_OK;
}

esp_err_t m95m04_get_geometry(m95m04_geometry_t *geometry)
{
    ESP_RETURN_ON_FALSE(geometry != NULL, ESP_ERR_INVALID_ARG, TAG, "geometry nulo");

    geometry->array_size_bytes = M95M04_SIZE_BYTES;
    geometry->page_size_bytes = M95M04_PAGE_SIZE;
    geometry->num_pages = M95M04_NUM_PAGES;
    geometry->identification_page_size = M95M04_ID_PAGE_SIZE;
    geometry->identification_page_supported = s_id_page_supported;
    return ESP_OK;
}

esp_err_t m95m04_get_id_page_size(uint16_t *size, bool *supported)
{
    ESP_RETURN_ON_FALSE(size != NULL && supported != NULL, ESP_ERR_INVALID_ARG, TAG, "punteros invalidos");

    *size = M95M04_ID_PAGE_SIZE;
    *supported = s_id_page_supported;
    return ESP_OK;
}

esp_err_t m95m04_chip_erase(uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");

    esp_err_t ret = lock_take();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = m95m04_write_enable();
    if (ret == ESP_OK) {
        ret = m95m04_hal_cmd(M95M04_CMD_CHIP_ERASE);
    }

    if (ret == ESP_OK) {
        ret = m95m04_wait_write_complete(timeout_ms == 0 ? M95M04_ERASE_TIMEOUT_MS : timeout_ms);
    }

    lock_give();

    if (ret == ESP_OK) {
        return ESP_OK;
    }

    ESP_LOGW(TAG, "CHIP_ERASE no disponible, usando borrado por llenado");
    return chip_erase_by_fill(timeout_ms == 0 ? M95M04_WRITE_TIMEOUT_MS : timeout_ms);
}

esp_err_t m95m04_deep_power_down(void)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");

    esp_err_t ret = lock_take();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = m95m04_hal_cmd(M95M04_CMD_DPD);
    lock_give();
    return ret;
}

esp_err_t m95m04_release_power_down(void)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");

    esp_err_t ret = lock_take();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = m95m04_hal_cmd(M95M04_CMD_RDPD);
    if (ret == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    lock_give();
    return ret;
}

esp_err_t m95m04_set_wp_pin(bool allow_write)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    return m95m04_hal_set_wp(allow_write);
}

esp_err_t m95m04_set_lock_pin(bool released)
{
    ESP_RETURN_ON_FALSE(m95m04_is_inited(), ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    return m95m04_hal_set_lock(released);
}
