#pragma once

#include "driver/spi_master.h"
#include <stddef.h>
#include <stdint.h>

// Pines default del SPI y control de proteccion
#define M95M04_PIN_MOSI 23
#define M95M04_PIN_MISO 19
#define M95M04_PIN_SCLK 18
#define M95M04_PIN_CS 5
#define M95M04_PIN_LOCK 16
#define M95M04_PIN_WP 17

// Configuracion del bus SPI
#define M95M04_SPI_HOST SPI2_HOST
#define M95M04_SPI_CLOCK_HZ (10 * 1000 * 1000)
#define M95M04_SPI_MODE 0
#define M95M04_SPI_QUEUE_SIZE 3

// Geometria del dispositivo
#define M95M04_SIZE_BYTES (512U * 1024U)
#define M95M04_PAGE_SIZE 256U
#define M95M04_NUM_PAGES (M95M04_SIZE_BYTES / M95M04_PAGE_SIZE)

// Pagina de identificacion
#define M95M04_ID_PAGE_SIZE 256U
#define M95M04_ID_PAGE_ADDR_MAX (M95M04_ID_PAGE_SIZE - 1U)

// Timeouts
#define M95M04_WRITE_TIMEOUT_MS 100
#define M95M04_ERASE_TIMEOUT_MS 120000

// Comandos SPI
#define M95M04_CMD_WREN 0x06
#define M95M04_CMD_WRDI 0x04
#define M95M04_CMD_RDSR 0x05
#define M95M04_CMD_WRSR 0x01
#define M95M04_CMD_READ 0x03
#define M95M04_CMD_WRITE 0x02
#define M95M04_CMD_RDID 0x9F
#define M95M04_CMD_DPD 0xB9
#define M95M04_CMD_RDPD 0xAB
#define M95M04_CMD_CHIP_ERASE 0xC7

// Comandos de Identification Page
#define M95M04_CMD_READ_ID_PAGE 0x83
#define M95M04_CMD_WRITE_ID_PAGE 0x82
#define M95M04_CMD_LOCK_ID_PAGE 0x85

// Bits del registro de estado
#define M95M04_SR_WIP 0x01
#define M95M04_SR_WEL 0x02
#define M95M04_SR_BP0 0x04
#define M95M04_SR_BP1 0x08
#define M95M04_SR_SRWD 0x80

#define M95M04_SR_BP_MASK (M95M04_SR_BP0 | M95M04_SR_BP1)
