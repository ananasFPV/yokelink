// Host unit tests:  gcc -I../lib/core test_core.c ../lib/core/*.c -lm && ./a.out
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "crsf.h"
#include "mixer.h"
#include "hid_axes.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static void test_crc(void) {
    // CRC-8/DVB-S2 check value for "123456789" is 0xBC
    CHECK(crsf_crc8((const uint8_t *)"123456789", 9) == 0xBC);
}

static void test_us_mapping(void) {
    CHECK(crsf_us_to_ticks(1500) == 992);
    CHECK(crsf_us_to_ticks(988) == 173 && crsf_ticks_to_us(172) == 988);
    CHECK(crsf_us_to_ticks(2012) == 1811);
    CHECK(crsf_us_to_ticks(500) == 173);
    for (int us = 988; us <= 2012; us += 4) CHECK(abs(crsf_ticks_to_us(crsf_us_to_ticks(us)) - us) <= 1);
}

static void test_pack_roundtrip(void) {
    uint16_t ch[16], back[16]; uint8_t f[CRSF_RC_FRAME_LEN];
    for (int i = 0; i < 16; i++) ch[i] = (uint16_t)(172 + i * 100);
    CHECK(crsf_pack_rc(ch, f) == 26);
    CHECK(f[0] == 0xEE && f[1] == 24 && f[2] == 0x16);
    CHECK(crsf_unpack_rc(f, sizeof f, back) == 0);
    CHECK(memcmp(ch, back, sizeof ch) == 0);
    f[10] ^= 1; CHECK(crsf_unpack_rc(f, sizeof f, back) == -2);
    // all-centre frame: first payload byte is low 8 bits of 992 = 0xE0
    for (int i = 0; i < 16; i++) ch[i] = 992;
    crsf_pack_rc(ch, f); CHECK(f[3] == 0xE0 && f[4] == 0x03);
}

static void test_telemetry_parser(void) {
    uint8_t fr[] = { 0xEA, 12, 0x14, 0x40, 0x00, 98, 9, 0, 4, 2, 0x45, 100, 7, 0 };
    fr[13] = crsf_crc8(&fr[2], 11);
    crsf_parser_t p = {0}; crsf_telemetry_t t = {0}; uint8_t type = 0;
    uint8_t noise[] = { 0x00, 0x13, 0x55 };
    for (size_t i = 0; i < sizeof noise; i++) crsf_parse_byte(&p, noise[i], &t);
    for (size_t i = 0; i < sizeof fr; i++) type = crsf_parse_byte(&p, fr[i], &t);
    CHECK(type == 0x14 && t.uplink_lq == 98 && t.uplink_snr == 9 && t.downlink_lq == 100 && t.frames_ok == 1);
}

static void test_mixer(void) {
    mixer_cfg_t c; mixer_default_aetr(&c);
    inputs_t in = {0}; in.device_present = true; in.last_update_ms = 1000;
    uint16_t out[16];
    // centred yoke, throttle at max (axis -1 inverted -> +1), NOT armed -> throttle cut
    in.axis[2] = -1.0f;
    CHECK(mixer_run(&c, &in, false, 1010, out) == STATE_SAFE);
    CHECK(out[0] == 992 && out[1] == 992 && out[2] == 172 && out[4] == 172);
    // armed -> full throttle, arm channel high
    CHECK(mixer_run(&c, &in, true, 1010, out) == STATE_ARMED);
    CHECK(out[2] == 1811 && out[4] == 1811);
    // full right roll -> max
    in.axis[0] = 1.0f; mixer_run(&c, &in, true, 1010, out); CHECK(out[0] == 1811);
    // expo makes half deflection softer than linear
    in.axis[0] = 0.5f; mixer_run(&c, &in, true, 1010, out); CHECK(out[0] > 992 && out[0] < 992 + 410);
    // stale input -> failsafe: throttle cut, surfaces neutral, disarmed
    CHECK(mixer_run(&c, &in, true, 1500, out) == STATE_FAILSAFE);
    CHECK(out[2] == 172 && out[0] == 992 && out[4] == 172);
    // unplugged device -> failsafe
    in.device_present = false; CHECK(mixer_run(&c, &in, true, 1010, out) == STATE_FAILSAFE);
    // elevon mix
    in.device_present = true; c.mode = MIX_ELEVON; c.ch[0].expo = c.ch[1].expo = 0; c.ch[0].deadband = c.ch[1].deadband = 0;
    in.axis[0] = 0.5f; in.axis[1] = 0.5f; mixer_run(&c, &in, true, 1010, out);
    CHECK(out[0] == 1811 && out[1] == 992);
}

static void test_hid(void) {
    // Joystick-style descriptor: Report ID 1, X/Y 16-bit (0..65535), Rz 10-bit signed (-512..511),
    // 1 const padding bits, 12 buttons, 4 bit padding, plus a Simulation "Throttle" 8-bit axis.
    const uint8_t desc[] = {
        0x05,0x01, 0x09,0x04, 0xA1,0x01, 0x85,0x01,
        0x05,0x01, 0x09,0x30, 0x09,0x31, 0x15,0x00, 0x27,0xFF,0xFF,0x00,0x00, 0x75,0x10, 0x95,0x02, 0x81,0x02,
        0x09,0x35, 0x16,0x00,0xFE, 0x26,0xFF,0x01, 0x75,0x0A, 0x95,0x01, 0x81,0x02,
        0x75,0x06, 0x95,0x01, 0x81,0x03,
        0x05,0x09, 0x19,0x01, 0x29,0x0C, 0x15,0x00, 0x25,0x01, 0x75,0x01, 0x95,0x0C, 0x81,0x02,
        0x75,0x04, 0x95,0x01, 0x81,0x03,
        0x05,0x02, 0x09,0xBB, 0x15,0x00, 0x26,0xFF,0x00, 0x75,0x08, 0x95,0x01, 0x81,0x02,
        0xC0 };
    hid_layout_t l;
    CHECK(hid_parse_layout(desc, sizeof desc, &l) == 0);
    CHECK(l.report_id == 1 && l.n_axes == 4 && l.n_buttons == 12);
    CHECK(l.axes[0].usage == 0x30 && l.axes[0].bit_offset == 0 && l.axes[0].bit_size == 16 && l.axes[0].logical_max == 65535);
    CHECK(l.axes[2].usage == 0x35 && l.axes[2].bit_offset == 32 && l.axes[2].logical_min == -512);
    CHECK(l.button_bit_offset[0] == 48 && l.axes[3].usage == 0x1BB && l.axes[3].bit_offset == 64);
    // report: X=65535 (right), Y=0 (up), Rz=-512, buttons 1 and 12, throttle 255
    uint8_t r[10] = {0x01, 0xFF,0xFF, 0x00,0x00, 0x00,0x02, 0x01,0x08, 0xFF};
    float ax[12]; uint32_t bt;
    CHECK(hid_decode(&l, r, sizeof r, ax, &bt));
    CHECK(fabsf(ax[0] - 1.0f) < 1e-4f && fabsf(ax[1] + 1.0f) < 1e-4f && fabsf(ax[2] + 1.0f) < 1e-4f && fabsf(ax[3] - 1.0f) < 1e-4f);
    CHECK(bt == ((1u << 0) | (1u << 11)));
    r[0] = 2; CHECK(!hid_decode(&l, r, sizeof r, ax, &bt));   // other report id ignored
}

int main(void) {
    test_hid();
    test_crc(); test_us_mapping(); test_pack_roundtrip(); test_telemetry_parser(); test_mixer();
    printf(fails ? "%d test(s) FAILED\n" : "all tests passed\n", fails);
    return fails != 0;
}
