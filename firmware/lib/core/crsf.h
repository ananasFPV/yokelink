// CRSF (Crossfire / ExpressLRS) frame encoding — portable C, no hardware deps.
// Spec reference: https://github.com/crsf-wg/crsf/wiki
#pragma once
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

#define CRSF_ADDR_MODULE        0xEE   // handset -> TX module
#define CRSF_ADDR_RADIO         0xEA
#define CRSF_FRAME_RC_CHANNELS  0x16
#define CRSF_FRAME_LINK_STATS   0x14
#define CRSF_FRAME_BATTERY      0x08
#define CRSF_NUM_CHANNELS       16
#define CRSF_CH_MIN             172    //  988 us
#define CRSF_CH_MID             992    // 1500 us
#define CRSF_CH_MAX             1811   // 2012 us
#define CRSF_RC_FRAME_LEN       26     // addr + len + type + 22 payload + crc
#define CRSF_MAX_FRAME          64

uint8_t  crsf_crc8(const uint8_t *data, size_t len);
uint16_t crsf_us_to_ticks(uint16_t us);              // 988..2012 us -> 173..1811 (172 = 987.5 us)
uint16_t crsf_ticks_to_us(uint16_t ticks);
// Pack 16 channels (11-bit ticks) into out[CRSF_RC_FRAME_LEN]. Returns bytes written.
size_t   crsf_pack_rc(const uint16_t ch[CRSF_NUM_CHANNELS], uint8_t *out);
int      crsf_unpack_rc(const uint8_t *frame, size_t len, uint16_t ch[CRSF_NUM_CHANNELS]);

// Telemetry parser (byte-by-byte from the half-duplex line)
typedef struct {
    uint8_t  uplink_rssi1, uplink_lq, downlink_lq;
    int8_t   uplink_snr;
    uint8_t  rf_mode, tx_power;
    uint16_t batt_dv;   // decivolts
    uint16_t batt_da;   // deciamps
    uint8_t  batt_pct;
    uint32_t frames_ok, frames_bad;
} crsf_telemetry_t;

typedef struct { uint8_t buf[CRSF_MAX_FRAME]; uint8_t pos; } crsf_parser_t;
// Returns frame type when a complete valid frame was consumed, 0 otherwise.
uint8_t  crsf_parse_byte(crsf_parser_t *p, uint8_t b, crsf_telemetry_t *t);

#ifdef __cplusplus
}
#endif
