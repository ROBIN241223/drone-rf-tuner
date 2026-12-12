#include "fc_devscan.h"
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

static const char *const kind_names[DEV_KIND_COUNT] = {
    "unknown", "ICM-42688-P", "ICM-42605", "ICM-42670-P", "MPU-6000", "MPU-6500", "MPU-9250",
    "ICM-20602", "ICM-20608", "ICM-20689", "ICM-20948", "BMI270", "BMI088",
    "MPU-6050",
    "BMM150", "IST8310", "AK09916", "AK8963", "QMC5883L", "HMC5883L", "LIS3MDL",
    "BMP280", "BME280", "BMP388", "BMP390", "DPS310", "MS5611 or unknown baro",
};

const char *DevScan_KindName(uint8_t kind)
{
    return (kind < DEV_KIND_COUNT) ? kind_names[kind] : "?";
}

const char *DevScan_BusName(uint8_t bus)
{
    static const char *const names[] = { "I2C1", "SPI1", "SPI2" };
    return (bus < 3U) ? names[bus] : "?";
}

/* Chip-ID checks, tried in order for a responding address. */
typedef struct {
    uint8_t addr_lo, addr_hi;   /* address range this part can live at */
    uint8_t reg, value;
    uint8_t kind;
} i2c_id_t;

static const i2c_id_t i2c_ids[] = {
    { 0x0C, 0x0C, 0x01, 0x09, DEV_AK09916 },    /* WIA2 */
    { 0x0C, 0x0F, 0x00, 0x48, DEV_AK8963 },     /* WIA */
    { 0x0C, 0x0E, 0x00, 0x10, DEV_IST8310 },    /* WAI */
    { 0x0D, 0x0D, 0x0D, 0xFF, DEV_QMC5883L },   /* chip ID */
    { 0x1C, 0x1E, 0x0F, 0x3D, DEV_LIS3MDL },    /* WHO_AM_I */
    { 0x1E, 0x1E, 0x0A, 0x48, DEV_HMC5883L },   /* ID_A = 'H' */
    { 0x68, 0x69, 0x75, 0x68, DEV_MPU6050 },
    { 0x68, 0x69, 0x75, 0x71, DEV_MPU9250 },
    { 0x68, 0x69, 0x75, 0x70, DEV_MPU6500 },
    { 0x68, 0x69, 0x75, 0x47, DEV_ICM42688P },
    { 0x68, 0x69, 0x00, 0xEA, DEV_ICM20948 },
    { 0x76, 0x77, 0xD0, 0x58, DEV_BMP280 },
    { 0x76, 0x77, 0xD0, 0x60, DEV_BME280 },
    { 0x76, 0x77, 0x00, 0x50, DEV_BMP388 },
    { 0x76, 0x77, 0x00, 0x60, DEV_BMP390 },
    { 0x76, 0x77, 0x0D, 0x10, DEV_DPS310 },
};

#define BMM150_REG_CHIP_ID 0x40U
#define BMM150_REG_POWER   0x4BU
#define BMM150_CHIP_ID     0x32U

static void identify_i2c(const devscan_i2c_t *bus, uint8_t addr, devscan_entry_t *e)
{
    uint8_t v = 0U;
    e->bus = DEVSCAN_BUS_I2C1;
    e->addr = addr;
    e->id = 0U;
    e->kind = DEV_UNKNOWN;
    for (size_t i = 0U; i < sizeof(i2c_ids) / sizeof(i2c_ids[0]); i++) {
        const i2c_id_t *c = &i2c_ids[i];
        if ((addr >= c->addr_lo) && (addr <= c->addr_hi) &&
            bus->read(bus->ctx, addr, c->reg, &v) && (v == c->value)) {
            e->id = v;
            e->kind = c->kind;
            return;
        }
    }
    /* BMM150 reads chip ID 0 while suspended: set the power bit, wait, read again. */
    if ((addr >= 0x10U) && (addr <= 0x13U) && (bus->write != NULL)) {
        if (bus->read(bus->ctx, addr, BMM150_REG_CHIP_ID, &v) && (v != BMM150_CHIP_ID)) {
            (void)bus->write(bus->ctx, addr, BMM150_REG_POWER, 0x01U);
            if (bus->delay_ms != NULL) { bus->delay_ms(bus->ctx, 3U); }
        }
        if (bus->read(bus->ctx, addr, BMM150_REG_CHIP_ID, &v) && (v == BMM150_CHIP_ID)) {
            e->id = v;
            e->kind = DEV_BMM150;
            return;
        }
    }
    if ((addr == 0x76U) || (addr == 0x77U)) {
        e->kind = DEV_MS5611_OR_UNKNOWN_BARO;   /* MS5611 has no ID register */
    }
}

uint32_t DevScan_I2C(const devscan_i2c_t *bus, devscan_entry_t *out, uint32_t max)
{
    uint32_t n = 0U;
    if ((bus == NULL) || (bus->probe == NULL) || (bus->read == NULL) || (out == NULL)) {
        return 0U;
    }
    for (uint8_t addr = 0x08U; (addr <= 0x77U) && (n < max); addr++) {
        if (bus->probe(bus->ctx, addr)) {
            identify_i2c(bus, addr, &out[n++]);
        }
    }
    return n;
}

typedef struct { uint8_t reg, value, kind; } spi_id_t;

static const spi_id_t spi_ids[] = {
    { 0x75, 0x47, DEV_ICM42688P }, { 0x75, 0x42, DEV_ICM42605 }, { 0x75, 0x67, DEV_ICM42670P },
    { 0x75, 0x68, DEV_MPU6000 },   { 0x75, 0x70, DEV_MPU6500 },  { 0x75, 0x71, DEV_MPU9250 },
    { 0x75, 0x12, DEV_ICM20602 },  { 0x75, 0xAF, DEV_ICM20608 }, { 0x75, 0x98, DEV_ICM20689 },
    { 0x00, 0xEA, DEV_ICM20948 },  { 0x00, 0x24, DEV_BMI270 },   { 0x00, 0x1E, DEV_BMI088 },
};

bool DevScan_Spi(const devscan_spi_t *spi, uint8_t bus_id, devscan_entry_t *out)
{
    uint8_t r75 = 0xFFU, r00 = 0xFFU, dummy;
    if ((spi == NULL) || (spi->read == NULL) || (out == NULL)) {
        return false;
    }
    /* Bosch parts start in I2C mode; the first SPI read only switches them over. */
    (void)spi->read(spi->ctx, 0x00U, &dummy);
    bool ok75 = spi->read(spi->ctx, 0x75U, &r75);
    bool ok00 = spi->read(spi->ctx, 0x00U, &r00);
    out->bus = bus_id;
    out->addr = 0U;
    for (size_t i = 0U; i < sizeof(spi_ids) / sizeof(spi_ids[0]); i++) {
        uint8_t v = (spi_ids[i].reg == 0x75U) ? r75 : r00;
        bool ok = (spi_ids[i].reg == 0x75U) ? ok75 : ok00;
        if (ok && (v == spi_ids[i].value)) {
            out->id = v;
            out->kind = spi_ids[i].kind;
            return true;
        }
    }
    /* MISO stuck high/low on both registers = nothing on this bus */
    if ((!ok75 && !ok00) || (((r75 == 0x00U) || (r75 == 0xFFU)) && ((r00 == 0x00U) || (r00 == 0xFFU)))) {
        return false;
    }
    out->id = ok75 ? r75 : r00;
    out->kind = DEV_UNKNOWN;
    return true;
}

/* ---- NRF24 "AT?" reply parser ------------------------------------------- */

/* key (upper case) matched case-insensitively at the start of a line: "Baud rate" is BAUD, not RATE */
static const char *find_key_line(const char *s, const char *key)
{
    size_t kl = strlen(key);
    bool line_start = true;
    for (; *s != '\0'; s++) {
        if ((*s == '\n') || (*s == '\r')) { line_start = true; continue; }
        if (!line_start) { continue; }
        if ((*s == ' ') || (*s == '\t')) { continue; }
        line_start = false;
        size_t i = 0U;
        while ((i < kl) && (s[i] != '\0') && (toupper((unsigned char)s[i]) == key[i])) {
            i++;
        }
        if (i == kl) {
            return s + kl;
        }
    }
    return NULL;
}

/* key anywhere (used inside one line for units) */
static const char *find_key(const char *s, const char *key)
{
    size_t kl = strlen(key);
    for (; *s != '\0'; s++) {
        size_t i = 0U;
        while ((i < kl) && (s[i] != '\0') && (toupper((unsigned char)s[i]) == key[i])) {
            i++;
        }
        if (i == kl) {
            return s + kl;
        }
    }
    return NULL;
}

/* rest of the line after the key */
static void line_after(const char *p, char *buf, size_t n)
{
    size_t i = 0U;
    while ((*p != '\0') && (*p != '\r') && (*p != '\n') && (i + 1U < n)) {
        buf[i++] = *p++;
    }
    buf[i] = '\0';
}

static bool parse_addr(const char *line, uint8_t out[5])
{
    int count = 0;
    const char *p = line;
    while ((*p != '\0') && (count < 5)) {
        if ((p[0] == '0') && ((p[1] == 'x') || (p[1] == 'X'))) {
            char *end;
            long v = strtol(p + 2, &end, 16);
            if ((end == p + 2) || (v < 0) || (v > 255)) {
                return false;
            }
            out[count++] = (uint8_t)v;
            p = end;
        } else {
            p++;
        }
    }
    return count == 5;
}

static long first_number(const char *line, double *frac_out)
{
    while ((*line != '\0') && !isdigit((unsigned char)*line)) {
        line++;
    }
    if (*line == '\0') {
        return -1;
    }
    char *end;
    double v = strtod(line, &end);
    if (frac_out != NULL) {
        *frac_out = v;
    }
    return (long)v;
}

bool DevScan_ParseNrfConfig(const char *reply, devscan_nrf_cfg_t *cfg)
{
    char line[96];
    const char *p;
    double d;
    if ((reply == NULL) || (cfg == NULL)) {
        return false;
    }
    memset(cfg, 0, sizeof(*cfg));
    if ((p = find_key_line(reply, "BAUD")) != NULL) {
        line_after(p, line, sizeof(line));
        long b = first_number(line, NULL);
        cfg->baud = (b >= 1200) ? (uint32_t)b : 0U;
    }
    if ((p = find_key_line(reply, "RATE")) != NULL) {
        line_after(p, line, sizeof(line));
        long r = first_number(line, &d);
        if (r >= 0) {
            if (find_key(line, "K") != NULL) { cfg->rate_kbps = (uint16_t)r; }               /* "250Kbps" */
            else if (find_key(line, "M") != NULL) { cfg->rate_kbps = (uint16_t)(d * 1000.0); } /* "2Mbps" */
        }
    }
    if ((p = find_key_line(reply, "FREQ")) != NULL) {
        line_after(p, line, sizeof(line));
        first_number(line, &d);
        double mhz = (d < 10.0) ? d * 1000.0 : d;   /* "2.440GHz" or "2440MHz" */
        if ((mhz >= 2400.0) && (mhz <= 2525.0)) {
            cfg->freq_mhz = (uint16_t)(mhz + 0.5);
        }
    }
    if ((p = find_key_line(reply, "RX")) != NULL) {
        line_after(p, line, sizeof(line));
        cfg->has_rx_addr = parse_addr(line, cfg->rx_addr);
    }
    if ((p = find_key_line(reply, "TX")) != NULL) {
        line_after(p, line, sizeof(line));
        cfg->has_tx_addr = parse_addr(line, cfg->tx_addr);
    }
    cfg->valid = (cfg->freq_mhz != 0U) || cfg->has_rx_addr || cfg->has_tx_addr;
    return cfg->valid;
}
