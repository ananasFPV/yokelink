// Minimal HID report-descriptor parser: finds joystick axes and buttons so that
// ANY yoke / throttle quadrant / pedals work without per-model drivers.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif

#define HID_MAX_AXES    12
#define HID_MAX_BUTTONS 32

typedef struct {
    uint16_t usage;        // 0x30 X, 0x31 Y, 0x32 Z, 0x33 Rx, 0x34 Ry, 0x35 Rz, 0x36 Slider, 0x37 Dial, 0xC4/0xC5 sim
    uint16_t bit_offset;   // inside report (after report-ID byte)
    uint8_t  bit_size;
    int32_t  logical_min, logical_max;
} hid_axis_t;

typedef struct {
    uint8_t     report_id;           // 0 = device uses no report IDs
    uint8_t     n_axes, n_buttons;
    hid_axis_t  axes[HID_MAX_AXES];
    uint16_t    button_bit_offset[HID_MAX_BUTTONS];
} hid_layout_t;

int  hid_parse_layout(const uint8_t *desc, size_t len, hid_layout_t *out);       // 0 = ok
// Decode one input report into normalised axes (-1..1) and a button bitfield.
bool hid_decode(const hid_layout_t *l, const uint8_t *report, size_t len, float *axes, uint32_t *buttons);

#ifdef __cplusplus
}
#endif
