#include "crsf.h"
#include <string.h>

uint8_t crsf_crc8(const uint8_t *d, size_t n) {
    uint8_t crc = 0;
    while (n--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
    return crc;
}

uint16_t crsf_us_to_ticks(uint16_t us) {
    if (us < 988) us = 988;
    if (us > 2012) us = 2012;
    // ticks = (us - 1500) * 8/5 + 992   (exact inverse of the ELRS mapping)
    int32_t t = ((int32_t)us - 1500) * 8 / 5 + CRSF_CH_MID;
    if (t < CRSF_CH_MIN) t = CRSF_CH_MIN;
    if (t > CRSF_CH_MAX) t = CRSF_CH_MAX;
    return (uint16_t)t;
}

uint16_t crsf_ticks_to_us(uint16_t t) {
    return (uint16_t)(((int32_t)t - CRSF_CH_MID) * 5 / 8 + 1500);
}

size_t crsf_pack_rc(const uint16_t ch[CRSF_NUM_CHANNELS], uint8_t *out) {
    out[0] = CRSF_ADDR_MODULE;
    out[1] = 24;                       // type + 22 payload + crc
    out[2] = CRSF_FRAME_RC_CHANNELS;
    uint8_t *p = &out[3];
    memset(p, 0, 22);
    uint32_t bitpos = 0;
    for (int i = 0; i < CRSF_NUM_CHANNELS; i++) {
        uint32_t v = ch[i] & 0x7FF;
        for (int b = 0; b < 11; b++, bitpos++)
            if (v & (1u << b)) p[bitpos >> 3] |= (uint8_t)(1u << (bitpos & 7));
    }
    out[25] = crsf_crc8(&out[2], 23);
    return CRSF_RC_FRAME_LEN;
}

int crsf_unpack_rc(const uint8_t *f, size_t len, uint16_t ch[CRSF_NUM_CHANNELS]) {
    if (len < CRSF_RC_FRAME_LEN || f[1] != 24 || f[2] != CRSF_FRAME_RC_CHANNELS) return -1;
    if (crsf_crc8(&f[2], 23) != f[25]) return -2;
    const uint8_t *p = &f[3];
    uint32_t bitpos = 0;
    for (int i = 0; i < CRSF_NUM_CHANNELS; i++) {
        uint16_t v = 0;
        for (int b = 0; b < 11; b++, bitpos++)
            if (p[bitpos >> 3] & (1u << (bitpos & 7))) v |= (uint16_t)(1u << b);
        ch[i] = v;
    }
    return 0;
}

static void handle_frame(const uint8_t *f, crsf_telemetry_t *t) {
    const uint8_t type = f[2];
    const uint8_t *pl = &f[3];
    if (type == CRSF_FRAME_LINK_STATS) {
        t->uplink_rssi1 = pl[0];
        t->uplink_lq    = pl[2];
        t->uplink_snr   = (int8_t)pl[3];
        t->rf_mode      = pl[5];
        t->tx_power     = pl[6];
        t->downlink_lq  = pl[8];
    } else if (type == CRSF_FRAME_BATTERY) {
        t->batt_dv  = (uint16_t)((pl[0] << 8) | pl[1]);
        t->batt_da  = (uint16_t)((pl[2] << 8) | pl[3]);
        t->batt_pct = pl[7];
    }
}

uint8_t crsf_parse_byte(crsf_parser_t *p, uint8_t b, crsf_telemetry_t *t) {
    if (p->pos == 0 && b != CRSF_ADDR_RADIO && b != CRSF_ADDR_MODULE && b != 0xC8) return 0;
    p->buf[p->pos++] = b;
    if (p->pos == 2 && (b < 2 || b > CRSF_MAX_FRAME - 2)) { p->pos = 0; return 0; }
    if (p->pos >= 2 && p->pos == (uint8_t)(p->buf[1] + 2)) {
        uint8_t type = 0;
        if (crsf_crc8(&p->buf[2], p->buf[1] - 1) == p->buf[p->pos - 1]) {
            handle_frame(p->buf, t);
            t->frames_ok++;
            type = p->buf[2];
        } else {
            t->frames_bad++;
        }
        p->pos = 0;
        return type;
    }
    return 0;
}
