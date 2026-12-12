#include "bmp581.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "nvs.h"

#include "bmp5.h"
#include "units.h"

/* ---- Configure these for your board ---- */
#define BMP581_I2C_PORT   I2C_NUM_0
#define BMP581_SDA_GPIO   21
#define BMP581_SCL_GPIO   4
/* Bosch's names: BMP5_I2C_ADDR_PRIM = 0x46 (SDO to GND), BMP5_I2C_ADDR_SEC =
 * 0x47 (SDO to VDDIO). If the sensor answers only at the other one, init
 * uses that and logs a warning. */
#define BMP581_I2C_ADDR   BMP5_I2C_ADDR_SEC    /* 0x47 */
/* 100 kHz: the bus runs on the ESP32's internal pull-ups (~45 kOhm), too weak
 * for clean 400 kHz edges. With external 4.7-10 kOhm pull-ups to 3.3 V, 400 kHz
 * works too; one reading a second needs nowhere near either. */
#define BMP581_I2C_HZ     100000
/* Added to the die temperature. The sensor sits on the board, so it reads a
 * little warm or cold against the air outside: compare with a thermometer and
 * put the difference here (e.g. -2.5f if it reads 2.5 C high). */
#define BMP581_TEMP_OFFSET_C  0.0f
/* ---------------------------------------- */

#define STD_SEA_LEVEL_PA  101325.0f
#define SLP_MIN_PA        87000.0f      /* lowest/highest sea-level pressures on record, rounded */
#define SLP_MAX_PA        108500.0f
#define CAL_ALT_MIN_M     -500.0f       /* sane range for a manual altitude calibration */
#define CAL_ALT_MAX_M     9000.0f
#define I2C_TIMEOUT_MS    100
#define PROBE_TIMEOUT_MS  20
#define MAX_WRITE_LEN     32

#define NVS_NAMESPACE     "bmp581"
#define NVS_KEY_SLP       "slp"         /* u32: sea-level pressure in 0.1 Pa */

static const char *TAG = "bmp581";

static struct bmp5_dev                  s_dev;
static struct bmp5_osr_odr_press_config s_cfg;
static i2c_master_dev_handle_t          s_i2c_dev;
static bool                             s_ready;
static SemaphoreHandle_t                s_read_lock;   /* readers: GPS task and main loop */

/* Calibration: sea-level reference and where it came from */
static portMUX_TYPE        s_cal_mux = portMUX_INITIALIZER_UNLOCKED;
static float               s_sea_level_pa = STD_SEA_LEVEL_PA;
static bmp581_cal_source_t s_cal_source = BMP581_CAL_NONE;

/* ---- Bosch driver glue ---- */

static BMP5_INTF_RET_TYPE i2c_read_cb(uint8_t reg, uint8_t *data, uint32_t len, void *intf_ptr)
{
    i2c_master_dev_handle_t dev = *(i2c_master_dev_handle_t *)intf_ptr;
    return i2c_master_transmit_receive(dev, &reg, 1, data, len, I2C_TIMEOUT_MS) == ESP_OK ? 0 : -1;
}

static BMP5_INTF_RET_TYPE i2c_write_cb(uint8_t reg, const uint8_t *data, uint32_t len, void *intf_ptr)
{
    if (len > MAX_WRITE_LEN) {
        return -1;
    }
    i2c_master_dev_handle_t dev = *(i2c_master_dev_handle_t *)intf_ptr;
    uint8_t buf[MAX_WRITE_LEN + 1];
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    return i2c_master_transmit(dev, buf, len + 1, I2C_TIMEOUT_MS) == ESP_OK ? 0 : -1;
}

static void delay_us_cb(uint32_t us, void *intf_ptr)
{
    esp_rom_delay_us(us);
}

/* ---- Calibration storage ---- */

static bool slp_in_range(float pa)
{
    return isfinite(pa) && pa >= SLP_MIN_PA && pa <= SLP_MAX_PA;
}

static void cal_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return;                         /* nothing saved yet */
    }
    uint32_t v = 0;
    esp_err_t err = nvs_get_u32(h, NVS_KEY_SLP, &v);
    nvs_close(h);
    float pa = (float)v / 10.0f;
    if (err != ESP_OK || !slp_in_range(pa)) {
        return;
    }
    taskENTER_CRITICAL(&s_cal_mux);
    s_sea_level_pa = pa;
    s_cal_source = BMP581_CAL_SAVED;
    taskEXIT_CRITICAL(&s_cal_mux);
    ESP_LOGI(TAG, "saved calibration: sea level %.2f hPa", units_pa_to_hpa(pa));
}

/* pa <= 0: erase the saved value */
static esp_err_t cal_save(float pa)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    if (pa > 0.0f) {
        err = nvs_set_u32(h, NVS_KEY_SLP, (uint32_t)lroundf(pa * 10.0f));
    } else {
        err = nvs_erase_key(h, NVS_KEY_SLP);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            err = ESP_OK;
        }
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "saving calibration failed: %s", esp_err_to_name(err));
    }
    return err;
}

/* ---- Math ---- */

float bmp581_altitude_from_pressure(float pressure_pa, float sea_level_pa)
{
    return 44330.0f * (1.0f - powf(pressure_pa / sea_level_pa, 0.190295f));
}

float bmp581_sea_level_from_altitude(float pressure_pa, float altitude_m)
{
    return pressure_pa / powf(1.0f - altitude_m / 44330.0f, 1.0f / 0.190295f);
}

/* ---- Bus check ---- */

/* Finds the sensor before talking to it. Returns the address to use (the
 * configured one, or the BMP581's other address if only that one answers),
 * or 0 if neither answers. Then it scans the whole bus and logs what is there,
 * which tells a wiring problem from an address problem. */
static uint16_t probe_sensor(i2c_master_bus_handle_t bus)
{
    const uint16_t want  = BMP581_I2C_ADDR;
    const uint16_t other = (want == BMP5_I2C_ADDR_PRIM) ? BMP5_I2C_ADDR_SEC : BMP5_I2C_ADDR_PRIM;

    esp_err_t err = i2c_master_probe(bus, want, PROBE_TIMEOUT_MS);
    if (err == ESP_OK) {
        return want;
    }
    if (i2c_master_probe(bus, other, PROBE_TIMEOUT_MS) == ESP_OK) {
        ESP_LOGW(TAG, "found at 0x%02x, not 0x%02x (the SDO pin sets it: VDDIO = 0x47, GND = 0x46); "
                 "using 0x%02x", other, want, other);
        return other;
    }

    if (err == ESP_ERR_TIMEOUT) {
        ESP_LOGE(TAG, "I2C bus timeout: SDA/SCL held low, or no pull-ups on the lines");
        return 0;
    }
    int found = 0;
    for (uint16_t a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(bus, a, PROBE_TIMEOUT_MS) == ESP_OK) {
            ESP_LOGW(TAG, "other device answering at 0x%02x", a);
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGE(TAG, "nothing answers on SDA GPIO%d / SCL GPIO%d: check SDA/SCL not swapped, "
                 "3.3 V on VDD and VDDIO, common GND, CSB tied high", BMP581_SDA_GPIO, BMP581_SCL_GPIO);
    }
    return 0;
}

/* ---- Public API ---- */

/* Init failed after the bus was created: release it, so the pins and the
 * I2C port are free again (a later init can then succeed) */
static void init_cleanup(i2c_master_bus_handle_t bus)
{
    if (s_i2c_dev != NULL) {
        i2c_master_bus_rm_device(s_i2c_dev);
        s_i2c_dev = NULL;
    }
    i2c_del_master_bus(bus);
}

esp_err_t bmp581_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }
    if (s_read_lock == NULL) {
        s_read_lock = xSemaphoreCreateMutex();
        if (s_read_lock == NULL) {
            return ESP_ERR_NO_MEM;
        }
        cal_load();
    }

    /* I2C bus + device */
    i2c_master_bus_handle_t bus;
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = BMP581_I2C_PORT,
        .sda_io_num        = BMP581_SDA_GPIO,
        .scl_io_num        = BMP581_SCL_GPIO,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed: %s", esp_err_to_name(err));
        return err;
    }
    // The bus uses the internal pull-ups: keep them (and the idle-high lines)
    // during light sleep instead of letting the sleep GPIO isolation float them
    gpio_sleep_sel_dis(BMP581_SDA_GPIO);
    gpio_sleep_sel_dis(BMP581_SCL_GPIO);

    uint16_t addr = probe_sensor(bus);
    if (addr == 0) {
        ESP_LOGE(TAG, "sensor not found at 0x%02x or 0x%02x", BMP5_I2C_ADDR_PRIM, BMP5_I2C_ADDR_SEC);
        init_cleanup(bus);
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = BMP581_I2C_HZ,
    };
    err = i2c_master_bus_add_device(bus, &dev_cfg, &s_i2c_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add device failed: %s", esp_err_to_name(err));
        s_i2c_dev = NULL;
        init_cleanup(bus);
        return err;
    }

    /* Bosch driver */
    memset(&s_dev, 0, sizeof(s_dev));
    s_dev.intf     = BMP5_I2C_INTF;
    s_dev.intf_ptr = &s_i2c_dev;
    s_dev.read     = i2c_read_cb;
    s_dev.write    = i2c_write_cb;
    s_dev.delay_us = delay_us_cb;

    /* Start from a known state, as Bosch's reference code does: an ESP32
     * reset does not power-cycle the sensor, so it may still be configured
     * (or mid-measurement) from the last run. Not fatal: init checks again. */
    int8_t rc = bmp5_soft_reset(&s_dev);
    if (rc != BMP5_OK) {
        ESP_LOGW(TAG, "soft reset: rc %d", rc);
    }

    rc = bmp5_init(&s_dev);
    if (rc != BMP5_OK) {
        /* Something answers at addr, but init failed. Raw registers for the
         * log: CHIP_ID should be 0x50 (BMP581) or 0x51 (BMP585); STATUS needs
         * bit 1 (NVM ready) set and bit 2 (NVM error) clear. Values that
         * change between boots, or 0xFF / 0x00, mean bad reads: pull-ups or
         * wiring. */
        uint8_t chip = 0, status = 0;
        int8_t rc_chip = bmp5_get_regs(BMP5_REG_CHIP_ID, &chip, 1, &s_dev);
        int8_t rc_stat = bmp5_get_regs(BMP5_REG_STATUS, &status, 1, &s_dev);
        ESP_LOGE(TAG, "device at 0x%02x answers but BMP5 init failed (rc %d); "
                 "CHIP_ID 0x%02x (read rc %d), STATUS 0x%02x (read rc %d)",
                 addr, rc, chip, rc_chip, status, rc_stat);
        init_cleanup(bus);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "BMP581 at 0x%02x (chip id 0x%02x)", addr, s_dev.chip_id);

    /* Configure in standby, then start continuous measurement */
    bmp5_set_power_mode(BMP5_POWERMODE_STANDBY, &s_dev);
    bmp5_get_osr_odr_press_config(&s_cfg, &s_dev);
    s_cfg.osr_t    = BMP5_OVERSAMPLING_2X;
    s_cfg.osr_p    = BMP5_OVERSAMPLING_16X;
    s_cfg.press_en = BMP5_ENABLE;   /* pressure is off by default */
    s_cfg.odr      = BMP5_ODR_05_HZ; /* read at most once a second (5 s asleep) */

    if (bmp5_set_osr_odr_press_config(&s_cfg, &s_dev) != BMP5_OK ||
        bmp5_set_power_mode(BMP5_POWERMODE_NORMAL, &s_dev) != BMP5_OK) {
        ESP_LOGE(TAG, "sensor configuration failed");
        init_cleanup(bus);
        return ESP_FAIL;
    }

    vTaskDelay(pdMS_TO_TICKS(50));  /* let the first conversion finish */
    s_ready = true;
    return ESP_OK;
}

bool bmp581_is_ready(void)
{
    return s_ready;
}

esp_err_t bmp581_power_down(void)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_read_lock, portMAX_DELAY);
    s_ready = false;                /* readers get .valid = false from now on */
    int8_t rc = bmp5_set_power_mode(BMP5_POWERMODE_DEEP_STANDBY, &s_dev);
    xSemaphoreGive(s_read_lock);
    if (rc != BMP5_OK) {
        ESP_LOGW(TAG, "deep standby failed: rc %d", rc);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "deep standby");
    return ESP_OK;
}

bmp581_reading_t bmp581_get_reading(void)
{
    bmp581_reading_t r = {0};
    struct bmp5_sensor_data data;

    if (!s_ready) {
        return r;
    }
    xSemaphoreTake(s_read_lock, portMAX_DELAY);
    int8_t rc = bmp5_get_sensor_data(&data, &s_cfg, &s_dev);
    xSemaphoreGive(s_read_lock);
    if (rc != BMP5_OK || !(data.pressure > 0.0f)) {
        return r;       /* no pressure (e.g. first conversion not done): no altitude */
    }

    taskENTER_CRITICAL(&s_cal_mux);
    float slp = s_sea_level_pa;
    taskEXIT_CRITICAL(&s_cal_mux);

    r.valid         = true;
    r.temperature_c = data.temperature + BMP581_TEMP_OFFSET_C;
    r.temperature_f = units_c_to_f(r.temperature_c);
    r.pressure_pa   = data.pressure;
    r.sea_level_pa  = slp;
    r.altitude_m    = bmp581_altitude_from_pressure(data.pressure, slp);
    r.altitude_ft   = units_m_to_ft(r.altitude_m);
    return r;
}

/* ---- Calibration ---- */

esp_err_t bmp581_set_sea_level_pa(float pa, bmp581_cal_source_t source)
{
    if (!slp_in_range(pa) || source == BMP581_CAL_NONE) {
        return ESP_ERR_INVALID_ARG;
    }
    taskENTER_CRITICAL(&s_cal_mux);
    float old = s_sea_level_pa;
    s_sea_level_pa = pa;
    s_cal_source = source;
    taskEXIT_CRITICAL(&s_cal_mux);
    ESP_LOGI(TAG, "calibrated (%s): sea level %.2f -> %.2f hPa", bmp581_cal_source_name(source),
             units_pa_to_hpa(old), units_pa_to_hpa(pa));
    return cal_save(pa);
}

esp_err_t bmp581_set_sea_level_hpa(float hpa)
{
    return bmp581_set_sea_level_pa(units_hpa_to_pa(hpa), BMP581_CAL_MANUAL);
}

esp_err_t bmp581_calibrate_to_altitude_m(float altitude_m)
{
    if (!isfinite(altitude_m) || altitude_m < CAL_ALT_MIN_M || altitude_m > CAL_ALT_MAX_M) {
        return ESP_ERR_INVALID_ARG;
    }
    bmp581_reading_t r = bmp581_get_reading();
    if (!r.valid) {
        return s_ready ? ESP_FAIL : ESP_ERR_INVALID_STATE;
    }
    float slp = bmp581_sea_level_from_altitude(r.pressure_pa, altitude_m);
    return bmp581_set_sea_level_pa(slp, BMP581_CAL_MANUAL);
}

esp_err_t bmp581_calibrate_to_altitude_ft(float altitude_ft)
{
    return bmp581_calibrate_to_altitude_m(units_ft_to_m(altitude_ft));
}

esp_err_t bmp581_clear_calibration(void)
{
    taskENTER_CRITICAL(&s_cal_mux);
    s_sea_level_pa = STD_SEA_LEVEL_PA;
    s_cal_source = BMP581_CAL_NONE;
    taskEXIT_CRITICAL(&s_cal_mux);
    ESP_LOGI(TAG, "calibration cleared: standard atmosphere");
    return cal_save(0.0f);
}

float bmp581_get_sea_level_hpa(void)
{
    taskENTER_CRITICAL(&s_cal_mux);
    float pa = s_sea_level_pa;
    taskEXIT_CRITICAL(&s_cal_mux);
    return units_pa_to_hpa(pa);
}

bmp581_cal_source_t bmp581_get_cal_source(void)
{
    taskENTER_CRITICAL(&s_cal_mux);
    bmp581_cal_source_t src = s_cal_source;
    taskEXIT_CRITICAL(&s_cal_mux);
    return src;
}

const char *bmp581_cal_source_name(bmp581_cal_source_t source)
{
    switch (source) {
    case BMP581_CAL_SAVED:  return "saved";
    case BMP581_CAL_GPS:    return "gps";
    case BMP581_CAL_MANUAL: return "manual";
    case BMP581_CAL_NONE:
    default:                return "none";
    }
}
