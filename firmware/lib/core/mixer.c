#include "mixer.h"
#include "crsf.h"
#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void mixer_default_aetr(mixer_cfg_t *c) {
    memset(c, 0, sizeof(*c));
    for (int i = 0; i < MIX_CHANNELS; i++) c->ch[i] = (chan_cfg_t){ SRC_NONE, 0, false, 0.0f, 0.0f, 1.0f, 0.0f, false };
    // yoke roll -> CH1, yoke pitch -> CH2, throttle quadrant -> CH3, pedals -> CH4
    c->ch[0] = (chan_cfg_t){ SRC_AXIS, 0, false, 0.02f, 0.30f, 1.0f, 0.0f, false };
    c->ch[1] = (chan_cfg_t){ SRC_AXIS, 1, false, 0.02f, 0.30f, 1.0f, 0.0f, false };
    c->ch[2] = (chan_cfg_t){ SRC_AXIS, 2, true,  0.00f, 0.00f, 1.0f, 0.0f, true  };
    c->ch[3] = (chan_cfg_t){ SRC_AXIS, 3, false, 0.03f, 0.20f, 1.0f, 0.0f, false };
    c->ch[4] = (chan_cfg_t){ SRC_CONST, 0, false, 0, 0, 1.0f, 0, false };   // AUX1 = arm, set in run()
    c->ail_ch = 0; c->ele_ch = 1; c->thr_ch = 2; c->rud_ch = 3; c->arm_ch = 4;
    c->mode = MIX_NORMAL;
    c->input_timeout_ms = 200;
}

float mixer_shape(float x, const chan_cfg_t *c) {
    x = clampf(x, -1.0f, 1.0f);
    if (c->invert) x = -x;
    if (c->unipolar) return clampf(x * c->rate + c->trim, -1.0f, 1.0f);   // throttle: no expo/deadband
    float ax = fabsf(x);
    if (ax <= c->deadband) x = 0.0f;
    else x = copysignf((ax - c->deadband) / (1.0f - c->deadband), x);
    x = (1.0f - c->expo) * x + c->expo * x * x * x;                        // classic RC expo
    return clampf(x * c->rate + c->trim, -1.0f, 1.0f);
}

static uint16_t to_ticks(float v) {   // -1..1 -> 172..1811
    return (uint16_t)lrintf(CRSF_CH_MID + v * (v >= 0 ? (CRSF_CH_MAX - CRSF_CH_MID) : (CRSF_CH_MID - CRSF_CH_MIN)));
}

link_state_t mixer_run(const mixer_cfg_t *c, const inputs_t *in, bool arm_switch,
                       uint32_t now_ms, uint16_t out[MIX_CHANNELS]) {
    float v[MIX_CHANNELS] = {0};
    for (int i = 0; i < MIX_CHANNELS; i++) {
        const chan_cfg_t *cc = &c->ch[i];
        float raw = 0.0f;
        switch (cc->kind) {
            case SRC_AXIS:   raw = in->axis[cc->index % MIX_MAX_INPUTS]; break;
            case SRC_BUTTON: raw = (in->buttons >> (cc->index & 31)) & 1u ? 1.0f : -1.0f; break;
            case SRC_CONST:  raw = cc->trim; break;
            default:         raw = 0.0f;
        }
        v[i] = (cc->kind == SRC_CONST) ? raw : mixer_shape(raw, cc);
        if (cc->kind == SRC_NONE) v[i] = 0.0f;
    }
    if (c->mode == MIX_ELEVON) {
        float a = v[c->ail_ch], e = v[c->ele_ch];
        v[c->ail_ch] = clampf(e + a, -1, 1);
        v[c->ele_ch] = clampf(e - a, -1, 1);
    } else if (c->mode == MIX_VTAIL) {
        float e = v[c->ele_ch], r = v[c->rud_ch];
        v[c->ele_ch] = clampf(e + r, -1, 1);
        v[c->rud_ch] = clampf(e - r, -1, 1);
    }

    bool stale = !in->device_present || (uint32_t)(now_ms - in->last_update_ms) > c->input_timeout_ms;
    link_state_t st = stale ? STATE_FAILSAFE : (arm_switch ? STATE_ARMED : STATE_SAFE);

    if (st != STATE_ARMED) v[c->thr_ch] = -1.0f;              // throttle cut unless armed
    if (st == STATE_FAILSAFE) {                               // controls to neutral
        v[c->ail_ch] = v[c->ele_ch] = v[c->rud_ch] = 0.0f;
    }
    v[c->arm_ch] = (st == STATE_ARMED) ? 1.0f : -1.0f;

    for (int i = 0; i < MIX_CHANNELS; i++) out[i] = to_ticks(v[i]);
    return st;
}
