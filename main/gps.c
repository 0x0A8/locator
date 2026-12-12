// LC86G GNSS receiver driver: UART NMEA reader + RMC/GGA parser + 1PPS counter,
// plus the raw $PAIR command transport used by gps_config.c.
//
// Wiring (Locator schematic rev v1, pinout table):
//   ESP32 TX  -> GPIO14 (net GPS_RXD) -> LC86G RXD
//   ESP32 RX  <- GPIO15 (net GPS_TXD) <- LC86G TXD
//   1PPS      -> GPIO16
// If the periodic status log shows GPS bytes_rx stuck at 0, swap GPS_UART_TX_GPIO / GPS_UART_RX_GPIO.

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_sleep.h"
#if CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "gps.h"
#include "units.h"
#include "watchdog.h"

static const char *TAG = "gps";

#define GPS_UART_NUM        UART_NUM_1
#define GPS_UART_TX_GPIO    14
#define GPS_UART_RX_GPIO    15
#define GPS_PPS_GPIO        16
#define GPS_BAUD            115200
#define GPS_UART_BUF_SIZE   (1024 * 4)

#define GPS_TASK_STACK      6144
#define GPS_TASK_PRIO       5

#define MAX_FIELDS          20
#define GPS_SENTENCE_MAX    128     // NMEA 0183 max is 82 chars; leave margin


#define GPS_CMD_BODY_MAX    80      // "$" + body + "*hh" + CR/LF must fit a sentence

// Light sleep: RX edges on the UART wake the chip (the first few characters
// are lost, so a sentence or so may fail its checksum). After a wake the
// gps_rx lock keeps the chip out of light sleep until the line has been quiet 
// this long, so the rest of an NMEA burst (1 Hz while the module runs)
// arrives intact.
#define GPS_UART_WAKE_EDGES 3       // minimum the hardware allows
#define GPS_RX_QUIET_MS     1500
// RX FIFO interrupt threshold: 1 byte while light sleep is allowed, so the
// first byte after a wake reaches the task before the idle task can sleep
// again; the driver default (fewer interrupts) while the lock is held
#define GPS_RX_FULL_IDLE    1
#define GPS_RX_FULL_BUSY    120

// The RMC and GGA of one fix carry the same UTC time and arrive back to back,
// tens of ms apart; the next fix comes 1 s later at the earliest. A held half
// older than this lost its partner, even when both time fields are empty.
#define GPS_PAIR_MAX_GAP_MS 800

// The task's longest wait while it is being watched is GPS_RX_QUIET_MS
#define GPS_WATCHDOG_MS     10000

// RMC + GGA accumulator: the two halves of one fix, paired by their UTC time
typedef struct {
    gps_data_t data;
    int32_t    time_key;    // UTC time of the held half, see nmea_time_key()
    TickType_t since;       // tick count when the held half arrived
} gps_acc_t;

static QueueHandle_t s_uart_queue;
static void (*s_callback)(gps_data_t) = NULL;
static volatile bool s_raw_echo = false;
static void (*volatile s_pair_callback)(const char *line) = NULL;
static SemaphoreHandle_t s_tx_mutex;

static gps_stats_t s_stats;
static volatile uint32_t s_pps_count;

#if CONFIG_PM_ENABLE
static esp_pm_lock_handle_t s_rx_lock;
#endif

/* ---------- Parsing helpers ---------- */

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// NMEA ddmm.mmmm / dddmm.mmmm + hemisphere -> signed decimal degrees
static double nmea_to_decimal(const char *value, const char *hemi)
{
    if (value == NULL || value[0] == '\0') {
        return 0.0;
    }
    double v = atof(value);
    int deg = (int)(v / 100.0);
    double minutes = v - (double)deg * 100.0;
    double dec = (double)deg + minutes / 60.0;
    if (hemi && (hemi[0] == 'S' || hemi[0] == 'W')) {
        dec = -dec;
    }
    return dec;
}

// Split in place on ',' keeping empty fields. Returns field count.
static int split_fields(char *s, char *fields[], int max_fields)
{
    int n = 0;
    fields[n++] = s;
    for (char *p = s; *p != '\0' && n < max_fields; p++) {
        if (*p == ',') {
            *p = '\0';
            fields[n++] = p + 1;
        }
    }
    return n;
}

gps_nmea_type_t gps_parse_sentence(const char *sentence, gps_data_t *acc)
{
    if (sentence == NULL || acc == NULL || sentence[0] != '$') {
        return GPS_NMEA_INVALID;
    }

    size_t len = strnlen(sentence, GPS_SENTENCE_MAX);
    if (len >= GPS_SENTENCE_MAX) {
        return GPS_NMEA_INVALID;
    }

    char buf[GPS_SENTENCE_MAX];
    memcpy(buf, sentence, len + 1);

    // Validate "*hh" checksum: XOR of every char between '$' and '*'
    char *star = strchr(buf, '*');
    if (star == NULL || (size_t)(star - buf) + 3 > len) {
        return GPS_NMEA_INVALID;
    }
    uint8_t sum = 0;
    for (char *p = buf + 1; p < star; p++) {
        sum ^= (uint8_t)*p;
    }
    int hi = hex_nibble(star[1]);
    int lo = hex_nibble(star[2]);
    if (hi < 0 || lo < 0 || sum != (uint8_t)((hi << 4) | lo)) {
        return GPS_NMEA_INVALID;
    }
    *star = '\0';

    char *f[MAX_FIELDS];
    int n = split_fields(buf + 1, f, MAX_FIELDS);   // skip '$'

    size_t hlen = strlen(f[0]);
    if (hlen < 3) {
        return GPS_NMEA_UNKNOWN;
    }
    const char *type = f[0] + hlen - 3;    // works for GP/GN/GL/GA/BD talkers

    if (strcmp(type, "RMC") == 0 && n >= 10) {
        acc->utc_time   = (uint32_t)strtoul(f[1], NULL, 10);
        acc->fix_valid  = (f[2][0] == 'A');
        acc->latitude   = nmea_to_decimal(f[3], f[4]);
        acc->longitude  = nmea_to_decimal(f[5], f[6]);
        acc->speed_mph  = units_knots_to_mph((float)atof(f[7]));
        acc->course_deg = (float)atof(f[8]);
        acc->utc_date   = (uint32_t)strtoul(f[9], NULL, 10);
        acc->struct_composition |= GPS_HAS_RMC;
        return GPS_NMEA_RMC;
    }

    if (strcmp(type, "GGA") == 0 && n >= 9) {
        acc->fix_quality     = (uint8_t)atoi(f[6]);
        acc->satellites_used = (uint8_t)atoi(f[7]);
        acc->hdop            = (float)atof(f[8]);
        // GGA altitude (f[9], meters MSL) only calibrates the barometer: the
        // altitude shown and recorded comes from the BMP581
        acc->gps_alt_msl_m   = (n >= 10 && f[9][0] != '\0') ? (float)atof(f[9]) : NAN;
        acc->struct_composition |= GPS_HAS_GGA;
        return GPS_NMEA_GGA;
    }

    return GPS_NMEA_UNKNOWN;
}

/* ---------- Time ---------- */

// Days since 1970-01-01 for a civil date (Howard Hinnant's algorithm)
static int64_t days_from_civil(int y, unsigned m, unsigned d)
{
    y -= m <= 2;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

time_t gps_utc_to_time_t(uint32_t utc_time, uint32_t utc_date)
{
    int day   = (int)(utc_date / 10000);
    int month = (int)((utc_date / 100) % 100);
    int year  = 2000 + (int)(utc_date % 100);
    int hour  = (int)(utc_time / 10000);
    int min   = (int)((utc_time / 100) % 100);
    int sec   = (int)(utc_time % 100);

    if (month < 1 || month > 12 || day < 1 || day > 31 || hour > 23 || min > 59 || sec > 60) {
        return 0;
    }
    return (time_t)(days_from_civil(year, (unsigned)month, (unsigned)day) * 86400
                    + hour * 3600 + min * 60 + sec);
}

/* ---------- Driver ---------- */

static void IRAM_ATTR pps_isr(void *arg)
{
    s_pps_count++;
}

// Field 1 of a checksum-valid RMC or GGA (hhmmss.sss UTC) as hhmmss * 1000 + ms,
// or -1 if it is empty or unreadable. A module with no time yet sends empty
// time fields: two such sentences may pair with each other, and
// GPS_PAIR_MAX_GAP_MS keeps that to one burst.
static int32_t nmea_time_key(const char *line)
{
    const char *p = strchr(line, ',');
    if (p == NULL || p[1] == ',' || p[1] == '*' || p[1] == '\0') {
        return -1;
    }
    char *end;
    double t = strtod(p + 1, &end);
    if (end == p + 1 || t < 0.0 || t >= 240000.0) {
        return -1;
    }
    return (int32_t)(t * 1000.0 + 0.5);
}

// Drops a held half whose partner never came
static void acc_clear(gps_acc_t *acc)
{
    if (acc->data.struct_composition != 0) {
        s_stats.halves_dropped++;
    }
    memset(acc, 0, sizeof(*acc));
}

static void handle_line(const char *line, gps_acc_t *acc)
{
    if (s_raw_echo) {
        printf("%s\n", line);
    }

    // Parsed onto a copy: a sentence from another fix must not overwrite
    // fields of the half already held
    gps_data_t next = acc->data;
    switch (gps_parse_sentence(line, &next)) {
    case GPS_NMEA_INVALID:
        if (line[0] == '$') {
            s_stats.sentences_bad_checksum++;
        }
        return;
    case GPS_NMEA_UNKNOWN:
        if (strncmp(line, "$PAIR", 5) == 0) {
            s_stats.sentences_pair++;
            void (*cb)(const char *) = s_pair_callback;
            if (cb) {
                cb(line);
            }
        } else {
            s_stats.sentences_unknown++;
        }
        return;
    default:
        s_stats.sentences_ok++;
        break;
    }

    // A different UTC time (or a stale half) means the held half's partner was
    // lost: drop it and start a new pair with this sentence, so one fix's
    // position never goes out with another fix's quality
    TickType_t now = xTaskGetTickCount();
    int32_t key = nmea_time_key(line);
    bool fresh = (acc->data.struct_composition == 0);
    if (!fresh && (key != acc->time_key
                   || (TickType_t)(now - acc->since) > pdMS_TO_TICKS(GPS_PAIR_MAX_GAP_MS))) {
        acc_clear(acc);
        memset(&next, 0, sizeof(next));
        gps_parse_sentence(line, &next);
        fresh = true;
    }
    acc->data = next;
    if (fresh) {
        acc->time_key = key;
        acc->since = now;
    }

    if ((acc->data.struct_composition & (GPS_HAS_RMC | GPS_HAS_GGA)) == (GPS_HAS_RMC | GPS_HAS_GGA)) {
        gps_data_t snapshot = acc->data;
        memset(acc, 0, sizeof(*acc));
        s_stats.fixes_delivered++;
        if (snapshot.fix_valid) {
            s_stats.fixes_valid++;
        }
        if (s_callback) {
            s_callback(snapshot);
        }
    }
}

static void gps_task(void *arg)
{
    uart_event_t event;
    uint8_t rx[256];
    char line[GPS_SENTENCE_MAX];
    size_t line_len = 0;
    bool overflow = false;
    gps_acc_t acc = {0};
    bool rx_lock_held = false;
    watchdog_id_t wd = watchdog_register("gps", GPS_WATCHDOG_MS);

    for (;;) {
        watchdog_checkin(wd);
        // Without the rx lock the wait is unbounded on purpose: a parked
        // module can stay silent for an hour
        bool unbounded = !rx_lock_held;
        TickType_t wait = unbounded ? portMAX_DELAY : pdMS_TO_TICKS(GPS_RX_QUIET_MS);
        if (unbounded) {
            watchdog_set_idle(wd, true);
        }
        BaseType_t got = xQueueReceive(s_uart_queue, &event, wait);
        if (unbounded) {
            watchdog_set_idle(wd, false);
        }
        if (got != pdTRUE) {
            acc_clear(&acc);                    // burst over: a lone half can't pair later
#if CONFIG_PM_ENABLE
            if (rx_lock_held) {                 // line quiet: light sleep allowed again
                uart_set_rx_full_threshold(GPS_UART_NUM, GPS_RX_FULL_IDLE);
                esp_pm_lock_release(s_rx_lock);
                rx_lock_held = false;
            }
#endif
            continue;
        }
#if CONFIG_PM_ENABLE
        // UART_WAKEUP arrives as soon as RX edges have woken the chip, before
        // any data: holding the lock from there keeps the rest of the burst
        if ((event.type == UART_DATA || event.type == UART_WAKEUP)
            && !rx_lock_held && s_rx_lock != NULL) {
            esp_pm_lock_acquire(s_rx_lock);
            rx_lock_held = true;
            uart_set_rx_full_threshold(GPS_UART_NUM, GPS_RX_FULL_BUSY);
        }
#endif

        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
            ESP_LOGW(TAG, "UART overflow, flushing");
            uart_flush_input(GPS_UART_NUM);
            xQueueReset(s_uart_queue);
            line_len = 0;
            acc_clear(&acc);                    // its partner may have been flushed
            continue;
        }
        if (event.type != UART_DATA) {
            continue;
        }

        size_t remaining = event.size;
        while (remaining > 0) {
            size_t chunk = remaining < sizeof(rx) ? remaining : sizeof(rx);
            int len = uart_read_bytes(GPS_UART_NUM, rx, chunk, 0);
            if (len <= 0) {
                break;
            }
            remaining -= (size_t)len;
            s_stats.bytes_rx += (uint32_t)len;

            for (int i = 0; i < len; i++) {
                char c = (char)rx[i];
                if (c == '\n') {
                    if (!overflow && line_len > 0) {
                        line[line_len] = '\0';
                        handle_line(line, &acc);
                    }
                    line_len = 0;
                    overflow = false;
                } else if (c == '\r') {
                    // ignore
                } else if (line_len < GPS_SENTENCE_MAX - 1) {
                    line[line_len++] = c;
                } else if (!overflow) {
                    overflow = true;            // discard until next newline
                    s_stats.sentences_dropped++;
                }
            }
        }
    }
}

esp_err_t gps_init(void (*callback)(gps_data_t))
{
    s_callback = callback;
    memset(&s_stats, 0, sizeof(s_stats));

    s_tx_mutex = xSemaphoreCreateMutex();
    if (s_tx_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    uart_config_t uart_config = {
        .baud_rate  = GPS_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,   // RTS/CTS are not wired
        .source_clk = UART_SCLK_XTAL,             // fixed 40 MHz: unaffected by DFS
    };

    esp_err_t err = uart_driver_install(GPS_UART_NUM, GPS_UART_BUF_SIZE, 0, 20, &s_uart_queue, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }
    err = uart_param_config(GPS_UART_NUM, &uart_config);
    if (err == ESP_OK) {
        err = uart_set_pin(GPS_UART_NUM, GPS_UART_TX_GPIO, GPS_UART_RX_GPIO,
                           UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART config failed: %s", esp_err_to_name(err));
        return err;
    }

    // Let module output wake the chip from light sleep (not fatal if refused)
    esp_err_t wake_err = uart_set_wakeup_threshold(GPS_UART_NUM, GPS_UART_WAKE_EDGES);
    if (wake_err == ESP_OK) {
        wake_err = esp_sleep_enable_uart_wakeup(GPS_UART_NUM);
    }
    if (wake_err != ESP_OK) {
        ESP_LOGW(TAG, "UART light-sleep wakeup unavailable: %s", esp_err_to_name(wake_err));
    }
#if CONFIG_PM_ENABLE
    if (esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "gps_rx", &s_rx_lock) != ESP_OK) {
        ESP_LOGW(TAG, "gps_rx PM lock unavailable; NMEA may be cut by light sleep");
        s_rx_lock = NULL;
    } else {
        uart_set_rx_full_threshold(GPS_UART_NUM, GPS_RX_FULL_IDLE);   // lock starts released
    }
#endif

    // 1PPS input (diagnostic only; a missing PPS is not fatal)
    gpio_config_t pps_conf = {
        .pin_bit_mask = 1ULL << GPS_PPS_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_POSEDGE,
    };
    if (gpio_config(&pps_conf) == ESP_OK) {
        esp_err_t isr_err = gpio_install_isr_service(0);
        if (isr_err == ESP_OK || isr_err == ESP_ERR_INVALID_STATE) {   // already installed is fine
            gpio_isr_handler_add(GPS_PPS_GPIO, pps_isr, NULL);
        } else {
            ESP_LOGW(TAG, "PPS ISR unavailable: %s", esp_err_to_name(isr_err));
        }
    }

    if (xTaskCreate(gps_task, "gps", GPS_TASK_STACK, NULL, GPS_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create GPS task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "UART%d @ %d baud, TX=%d RX=%d PPS=%d",
             GPS_UART_NUM, GPS_BAUD, GPS_UART_TX_GPIO, GPS_UART_RX_GPIO, GPS_PPS_GPIO);
    return ESP_OK;
}

gps_stats_t gps_get_stats(void)
{
    gps_stats_t s = s_stats;
    s.pps_pulses = s_pps_count;
    return s;
}

void gps_set_raw_echo(bool enable)
{
    s_raw_echo = enable;
}

esp_err_t gps_send_command(const char *body)
{
    if (body == NULL || s_tx_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    size_t len = strlen(body);
    if (len == 0 || len > GPS_CMD_BODY_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum ^= (uint8_t)body[i];
    }
    char buf[GPS_CMD_BODY_MAX + 8];
    int n = snprintf(buf, sizeof(buf), "$%s*%02X\r\n", body, sum);

    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    int written = uart_write_bytes(GPS_UART_NUM, buf, (size_t)n);
    xSemaphoreGive(s_tx_mutex);

    if (s_raw_echo) {
        printf(">> %.*s\n", n - 2, buf);
    }
    return written == n ? ESP_OK : ESP_FAIL;
}

void gps_set_pair_callback(void (*callback)(const char *line))
{
    s_pair_callback = callback;
}
