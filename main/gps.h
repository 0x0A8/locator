#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Bits in gps_data_t.struct_composition: which sentences contributed to the struct
#define GPS_HAS_RMC (1u << 0)
#define GPS_HAS_GGA (1u << 1)

typedef struct {
    double latitude;        // signed decimal degrees (+N / -S)
    double longitude;       // signed decimal degrees (+E / -W)

    float altitude_m;       // filled by nav_state from the BMP581, not by the GPS driver
    float gps_alt_msl_m;    // GGA altitude above mean sea level (NAN if none); only
                            // used to calibrate the barometer (see nav_state.c)
    float speed_mph;
    float course_deg;

    float hdop;
    uint8_t satellites_used;

    bool fix_valid;         // RMC status == 'A'
    uint8_t fix_quality;    // GGA fix quality (0 = no fix)

    uint32_t utc_time;      // HHMMSS
    uint32_t utc_date;      // DDMMYY

    uint8_t struct_composition;

    // Set by nav_state's outlier filter (nav_filter.h), not by the GPS driver.
    // speed_mph is the filtered speed as well.
    bool pos_rejected;      // position failed the jump check (or not locked on yet):
                            // when the filter holds a position, lat/lon are that position
    bool pos_relocated;     // accepted after a confirmed jump or a (re)lock: the way
                            // from the previous position is unknown, do not count it
} gps_data_t;

typedef struct {
    uint32_t bytes_rx;
    uint32_t sentences_ok;
    uint32_t sentences_bad_checksum;
    uint32_t sentences_unknown;     // valid but not RMC/GGA/PAIR
    uint32_t sentences_pair;        // valid $PAIR replies (handed to the PAIR callback)
    uint32_t sentences_dropped;     // overflowed the line buffer
    uint32_t pps_pulses;
    uint32_t fixes_delivered;       // RMC+GGA pairs sent to the callback
    uint32_t fixes_valid;           // of those, pairs with a valid fix (RMC status 'A')
    uint32_t halves_dropped;        // RMC or GGA dropped: no partner with the same UTC time
} gps_stats_t;

// Configures UART1 + PPS input and starts the GPS reader task.
// callback is called from the GPS task each time an RMC and a GGA with the same
// UTC time have been parsed (a sentence whose partner was lost is dropped).
esp_err_t gps_init(void (*callback)(gps_data_t));

gps_stats_t gps_get_stats(void);

// Send one proprietary command to the LC86G. body is the sentence without the
// leading '$' or the "*hh" checksum, e.g. "PAIR382,1"; this adds both plus CR/LF.
// Thread-safe. Returns ESP_ERR_INVALID_ARG if body is too long.
esp_err_t gps_send_command(const char *body);

// Register a handler for $PAIR sentences from the module (ACKs and query
// replies). Called from the GPS task with the full checksum-valid line (no
// CR/LF); it must return quickly. Pass NULL to remove it.
void gps_set_pair_callback(void (*callback)(const char *line));

// Print every raw NMEA line to the console (debug).
void gps_set_raw_echo(bool enable);

typedef enum {
    GPS_NMEA_INVALID = 0,   // not NMEA, or bad checksum
    GPS_NMEA_UNKNOWN,       // valid NMEA but not a sentence we decode
    GPS_NMEA_RMC,
    GPS_NMEA_GGA,
} gps_nmea_type_t;

// Pure parser: decode one NMEA sentence (no trailing CR/LF) into *acc, setting
// the matching GPS_HAS_* bit. Has no side effects besides *acc, so it is safe
// to call from any task while the GPS task is running.
gps_nmea_type_t gps_parse_sentence(const char *sentence, gps_data_t *acc);

// Convert GPS utc_time (HHMMSS) + utc_date (DDMMYY) to a UTC time_t.
// Timezone-independent. Returns 0 if the date is invalid.
time_t gps_utc_to_time_t(uint32_t utc_time, uint32_t utc_date);

#ifdef __cplusplus
}
#endif
