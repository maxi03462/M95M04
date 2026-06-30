#include "M95M04_hal.h"

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "M95M04_HAL";

static spi_device_handle_t s_spi = NULL;
static spi_host_device_t s_host = SPI2_HOST;
static int s_pin_lock = -1;
static int s_pin_wp = -1;

esp_err_t m95m04_hal_init(const m95m04_hal_config_t *cfg)
{
    ESP_RETURN_ON_FALSE(cfg != NULL, ESP_ERR_INVALID_ARG, TAG, "cfg nulo");
    ESP_RETURN_ON_FALSE(s_spi == NULL, ESP_ERR_INVALID_STATE, TAG, "ya inicializado");

    spi_bus_config_t buscfg = {
        .mosi_io_num = cfg->pin_mosi,
        .miso_io_num = cfg->pin_miso,
        .sclk_io_num = cfg->pin_sclk,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4 + 4096,
    };

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = (int)cfg->clock_hz,
        .mode = cfg->spi_mode,
        .spics_io_num = cfg->pin_cs,
        .queue_size = cfg->queue_size,
    };

    s_host = cfg->host;
    ESP_RETURN_ON_ERROR(spi_bus_initialize(s_host, &buscfg, SPI_DMA_CH_AUTO), TAG, "fallo spi_bus_initialize");
    esp_err_t ret = spi_bus_add_device(s_host, &devcfg, &s_spi);
    if (ret != ESP_OK) {
        spi_bus_free(s_host);
        ESP_RETURN_ON_ERROR(ret, TAG, "fallo spi_bus_add_device");
    }

    s_pin_lock = cfg->pin_lock;
    s_pin_wp = cfg->pin_wp;

    if (s_pin_lock >= 0) {
        gpio_set_direction(s_pin_lock, GPIO_MODE_OUTPUT);
        gpio_set_level(s_pin_lock, 1);
    }

    if (s_pin_wp >= 0) {
        gpio_set_direction(s_pin_wp, GPIO_MODE_OUTPUT);
        gpio_set_level(s_pin_wp, 1);
    }

    ESP_LOGI(TAG, "SPI EEPROM inicializado");
    return ESP_OK;
}

void m95m04_hal_deinit(void)
{
    if (s_spi != NULL) {
        spi_bus_remove_device(s_spi);
        spi_bus_free(s_host);
        s_spi = NULL;
    }
}

bool m95m04_hal_is_init(void)
{
    return s_spi != NULL;
}

esp_err_t m95m04_hal_cmd(const uint8_t cmd)
{
    ESP_RETURN_ON_FALSE(s_spi != NULL, ESP_ERR_INVALID_STATE, TAG, "no inicializado");

    spi_transaction_t t = {0};
    t.length = 8;
    t.tx_buffer = &cmd;

    return spi_device_polling_transmit(s_spi, &t);
}

esp_err_t m95m04_hal_cmd_data(const uint8_t cmd, const uint8_t *tx, size_t tx_len)
{
    ESP_RETURN_ON_FALSE(s_spi != NULL, ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(tx != NULL || tx_len == 0, ESP_ERR_INVALID_ARG, TAG, "tx invalido");
    ESP_RETURN_ON_FALSE(tx_len <= 32, ESP_ERR_INVALID_SIZE, TAG, "tx_len muy grande");

    uint8_t frame[1 + 32] = {0};
    frame[0] = cmd;
    if (tx_len > 0) {
        memcpy(&frame[1], tx, tx_len);
    }

    spi_transaction_t t = {0};
    t.length = (1 + tx_len) * 8;
    t.tx_buffer = frame;

    return spi_device_polling_transmit(s_spi, &t);
}

esp_err_t m95m04_hal_read_cmd(const uint8_t cmd, uint8_t *rx, size_t rx_len)
{
    ESP_RETURN_ON_FALSE(s_spi != NULL, ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(rx != NULL && rx_len > 0, ESP_ERR_INVALID_ARG, TAG, "rx invalido");
    ESP_RETURN_ON_FALSE(rx_len <= 32, ESP_ERR_INVALID_SIZE, TAG, "rx_len muy grande");

    uint8_t tx_buf[1 + 32] = {0};
    uint8_t rx_buf[1 + 32] = {0};
    tx_buf[0] = cmd;

    spi_transaction_t t = {0};
    t.length = (8 * (1 + rx_len));
    t.rxlength = (8 * (1 + rx_len));
    t.tx_buffer = tx_buf;
    t.rx_buffer = rx_buf;

    esp_err_t ret = spi_device_polling_transmit(s_spi, &t);
    if (ret != ESP_OK) {
        return ret;
    }

    memcpy(rx, &rx_buf[1], rx_len);
    return ESP_OK;
}

esp_err_t m95m04_hal_transfer_addr(const uint8_t cmd, uint32_t addr, uint8_t *data, size_t len, bool is_read)
{
    ESP_RETURN_ON_FALSE(s_spi != NULL, ESP_ERR_INVALID_STATE, TAG, "no inicializado");
    ESP_RETURN_ON_FALSE(data != NULL || len == 0, ESP_ERR_INVALID_ARG, TAG, "buffer invalido");

    uint8_t hdr[4] = {
        cmd,
        (uint8_t)((addr >> 16) & 0xFF),
        (uint8_t)((addr >> 8) & 0xFF),
        (uint8_t)(addr & 0xFF),
    };

    if (!is_read) {
        if (len == 0) {
            spi_transaction_t t = {0};
            t.length = 32;
            t.tx_buffer = hdr;
            return spi_device_polling_transmit(s_spi, &t);
        }

        uint8_t tx_buf[4 + 256];
        if (len > 256) {
            return ESP_ERR_INVALID_SIZE;
        }

        memcpy(tx_buf, hdr, 4);
        memcpy(&tx_buf[4], data, len);

        spi_transaction_t t = {0};
        t.length = (8 * (4 + len));
        t.tx_buffer = tx_buf;
        return spi_device_polling_transmit(s_spi, &t);
    }

    if (len == 0) {
        return ESP_OK;
    }

    uint8_t tx_buf[4 + 512] = {0};
    uint8_t rx_buf[4 + 512] = {0};
    memcpy(tx_buf, hdr, 4);

    size_t done = 0;
    while (done < len) {
        size_t chunk = len - done;
        if (chunk > 512) {
            chunk = 512;
        }

        uint32_t chunk_addr = addr + done;
        tx_buf[0] = cmd;
        tx_buf[1] = (uint8_t)((chunk_addr >> 16) & 0xFF);
        tx_buf[2] = (uint8_t)((chunk_addr >> 8) & 0xFF);
        tx_buf[3] = (uint8_t)(chunk_addr & 0xFF);

        spi_transaction_t t = {0};
        t.length = (8 * (4 + chunk));
        t.rxlength = (8 * (4 + chunk));
        t.tx_buffer = tx_buf;
        t.rx_buffer = rx_buf;

        esp_err_t ret = spi_device_polling_transmit(s_spi, &t);
        if (ret != ESP_OK) {
            return ret;
        }

        memcpy(&data[done], &rx_buf[4], chunk);
        done += chunk;
    }

    return ESP_OK;
}

esp_err_t m95m04_hal_set_wp(bool allow_write)
{
    if (s_pin_wp < 0) {
        return ESP_OK;
    }

    gpio_set_level(s_pin_wp, allow_write ? 1 : 0);
    return ESP_OK;
}

esp_err_t m95m04_hal_set_lock(bool released)
{
    if (s_pin_lock < 0) {
        return ESP_OK;
    }

    gpio_set_level(s_pin_lock, released ? 1 : 0);
    return ESP_OK;
}
