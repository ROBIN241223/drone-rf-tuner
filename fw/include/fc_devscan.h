/**
 * @file fc_devscan.h
 * @brief Detect which sensors/radios are fitted and at which address. Plain C, no HAL.
 *
 * - I2C: probe every 7-bit address, then identify the part from its chip-ID register.
 * - SPI: read the WHO_AM_I / CHIP_ID register of the IMU on each bus.
 * - NRF24L01 UART bridge: parse the module's "AT?" configuration reply.
 *
 * Bus access is injected (devscan_i2c_t / devscan_spi_t), so the firmware (devscan_hal.c),
 * the host tests and the PC tuner all use this same identification code.
 */
#ifndef FC_DEVSCAN_H
#define FC_DEVSCAN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DEVSCAN_BUS_I2C1 = 0,
    DEVSCAN_BUS_SPI1 = 1,
    DEVSCAN_BUS_SPI2 = 2,
} devscan_bus_t;

typedef enum {
    DEV_UNKNOWN = 0,   /* answers on the bus, chip ID not recognised */
    DEV_ICM42688P, DEV_ICM42605, DEV_ICM42670P, DEV_MPU6000, DEV_MPU6500, DEV_MPU9250,
    DEV_ICM20602, DEV_ICM20608, DEV_ICM20689, DEV_ICM20948, DEV_BMI270, DEV_BMI088,
    DEV_MPU6050,
    DEV_BMM150, DEV_IST8310, DEV_AK09916, DEV_AK8963, DEV_QMC5883L, DEV_HMC5883L, DEV_LIS3MDL,
    DEV_BMP280, DEV_BME280, DEV_BMP388, DEV_BMP390, DEV_DPS310, DEV_MS5611_OR_UNKNOWN_BARO,
    DEV_KIND_COUNT
} devscan_kind_t;

typedef struct {
    uint8_t bus;    /* devscan_bus_t */
    uint8_t addr;   /* 7-bit I2C address; 0 for SPI */
    uint8_t id;     /* chip-ID value read */
    uint8_t kind;   /* devscan_kind_t */
} devscan_entry_t;

typedef struct {
    bool (*probe)(void *ctx, uint8_t addr);                          /* ACK on the address */
    bool (*read)(void *ctx, uint8_t addr, uint8_t reg, uint8_t *val);
    bool (*write)(void *ctx, uint8_t addr, uint8_t reg, uint8_t val);
    void (*delay_ms)(void *ctx, uint32_t ms);
    void *ctx;
} devscan_i2c_t;

typedef struct {
    bool (*read)(void *ctx, uint8_t reg, uint8_t *val);   /* one register, read bit added by caller */
    void *ctx;
} devscan_spi_t;

/* NRF24L01 UART-bridge configuration from its "AT?" reply. */
typedef struct {
    bool valid;            /* at least the frequency or an address was found */
    uint16_t freq_mhz;     /* 2400..2525, 0 = not reported */
    uint16_t rate_kbps;    /* 250 / 1000 / 2000, 0 = not reported */
    uint32_t baud;         /* UART baud the module reports, 0 = not reported */
    uint8_t rx_addr[5];
    uint8_t tx_addr[5];
    bool has_rx_addr;
    bool has_tx_addr;
} devscan_nrf_cfg_t;

/* Scan 0x08..0x77; returns the number of entries written to out (<= max). */
uint32_t DevScan_I2C(const devscan_i2c_t *bus, devscan_entry_t *out, uint32_t max);
/* Identify the IMU on one SPI bus; false if nothing answers (all 0x00 / 0xFF). */
bool DevScan_Spi(const devscan_spi_t *spi, uint8_t bus_id, devscan_entry_t *out);
/* Tolerant parser for "AT?" replies (BAUD/RATE/RX/TX/FREQ keys, any case/separators). */
bool DevScan_ParseNrfConfig(const char *reply, devscan_nrf_cfg_t *cfg);

const char *DevScan_KindName(uint8_t kind);
const char *DevScan_BusName(uint8_t bus);

#ifdef __cplusplus
}
#endif

#endif /* FC_DEVSCAN_H */
