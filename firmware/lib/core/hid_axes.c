#include "hid_axes.h"
#include <string.h>

#define MAX_USAGES 16

static int32_t sext(uint32_t v, int size) {   // sign-extend item data
    if (size == 1) return (int8_t)v;
    if (size == 2) return (int16_t)v;
    return (int32_t)v;
}

int hid_parse_layout(const uint8_t *d, size_t len, hid_layout_t *o) {
    memset(o, 0, sizeof(*o));
    uint16_t usage_page = 0, usages[MAX_USAGES]; int n_usages = 0;
    uint16_t umin = 0, umax = 0; bool have_range = false;
    int32_t lmin = 0, lmax = 0; uint32_t rsize = 0, rcount = 0;
    uint16_t bitpos = 0; uint8_t first_id = 0; bool counting = true;
    size_t i = 0;
    while (i < len) {
        uint8_t pfx = d[i++];
        if (pfx == 0xFE) { if (i + 1 >= len) break; i += 2 + d[i]; continue; }   // long item: skip
        int size = (pfx & 3) == 3 ? 4 : (pfx & 3);
        if (i + (size_t)size > len) return -1;
        uint32_t v = 0;
        for (int k = 0; k < size; k++) v |= (uint32_t)d[i + k] << (8 * k);
        i += size;
        uint8_t tag = pfx & 0xFC;
        switch (tag) {
        case 0x04: usage_page = (uint16_t)v; break;                 // Usage Page
        case 0x14: lmin = sext(v, size); break;                     // Logical Min
        case 0x24: lmax = (size < 4 && lmin >= 0) ? (int32_t)v : sext(v, size); break;
        case 0x74: rsize = v; break;                                // Report Size
        case 0x94: rcount = v; break;                               // Report Count
        case 0x84:                                                  // Report ID
            if (!first_id) { first_id = (uint8_t)v; o->report_id = first_id; bitpos = 0; }
            else counting = ((uint8_t)v == first_id);
            break;
        case 0x08: if (n_usages < MAX_USAGES) usages[n_usages++] = (uint16_t)v; break;   // Usage
        case 0x18: umin = (uint16_t)v; have_range = true; break;
        case 0x28: umax = (uint16_t)v; have_range = true; break;
        case 0x80: {                                                // Input
            bool constant = v & 1;
            if (counting && !constant) {
                for (uint32_t k = 0; k < rcount; k++) {
                    uint16_t u = 0;
                    if (n_usages) u = usages[k < (uint32_t)n_usages ? k : (uint32_t)n_usages - 1];
                    else if (have_range) u = (uint16_t)(umin + k <= umax ? umin + k : umax);
                    uint16_t off = (uint16_t)(bitpos + k * rsize);
                    bool sim_axis = usage_page == 0x02;              // Simulation Controls (rudder/throttle)
                    if ((usage_page == 0x01 && u >= 0x30 && u <= 0x37) || sim_axis) {
                        if (rsize > 1 && o->n_axes < HID_MAX_AXES)
                            o->axes[o->n_axes++] = (hid_axis_t){ (uint16_t)(sim_axis ? 0x100 | u : u), off,
                                                                (uint8_t)rsize, lmin, lmax };
                    } else if (usage_page == 0x09 && rsize == 1 && o->n_buttons < HID_MAX_BUTTONS) {
                        o->button_bit_offset[o->n_buttons++] = off;
                    }
                }
            }
            if (counting) bitpos = (uint16_t)(bitpos + rsize * rcount);
        }
        __attribute__((fallthrough));   /* Input/Output/Feature/Collection clear local items */
        case 0x90: case 0xB0: case 0xA0: case 0xC0:
            n_usages = 0; have_range = false; umin = umax = 0;
            break;
        default: break;
        }
    }
    return (o->n_axes || o->n_buttons) ? 0 : -2;
}

static uint32_t get_bits(const uint8_t *p, size_t len, uint16_t off, uint8_t n) {
    uint32_t v = 0;
    for (uint8_t b = 0; b < n; b++) {
        uint16_t bit = off + b;
        if ((size_t)(bit >> 3) >= len) break;
        if (p[bit >> 3] & (1u << (bit & 7))) v |= 1u << b;
    }
    return v;
}

bool hid_decode(const hid_layout_t *l, const uint8_t *r, size_t len, float *axes, uint32_t *buttons) {
    if (l->report_id) {
        if (!len || r[0] != l->report_id) return false;
        r++; len--;
    }
    for (int a = 0; a < l->n_axes; a++) {
        const hid_axis_t *ax = &l->axes[a];
        uint32_t raw = get_bits(r, len, ax->bit_offset, ax->bit_size);
        int32_t val = (ax->logical_min < 0 && (raw & (1u << (ax->bit_size - 1))))
                      ? (int32_t)(raw | (~0u << ax->bit_size)) : (int32_t)raw;
        float span = (float)(ax->logical_max - ax->logical_min);
        axes[a] = span > 0 ? 2.0f * (float)(val - ax->logical_min) / span - 1.0f : 0.0f;
    }
    uint32_t b = 0;
    for (int k = 0; k < l->n_buttons; k++)
        if (get_bits(r, len, l->button_bit_offset[k], 1)) b |= 1u << k;
    *buttons = b;
    return true;
}
