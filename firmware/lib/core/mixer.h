// Input -> channel mixer for fixed-wing control with flight-sim hardware.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif

#define MIX_MAX_INPUTS 32       // axes from all connected HID devices (yoke+throttle+pedals)
#define MIX_CHANNELS   16

typedef enum { SRC_NONE = 0, SRC_AXIS, SRC_BUTTON, SRC_CONST } src_kind_t;

typedef struct {
    src_kind_t kind;
    uint8_t    index;       // axis / button index in the flattened input table
    bool       invert;
    float      deadband;    // 0..0.2 of full scale, around centre
    float      expo;        // 0..1  (0 = linear)
    float      rate;        // 0..1.25 (endpoint scaling)
    float      trim;        // -0.25..0.25
    bool       unipolar;    // throttle-like axis: -1..1 maps to min..max, no centre
} chan_cfg_t;

typedef enum { MIX_NORMAL = 0, MIX_ELEVON, MIX_VTAIL } mix_mode_t;

typedef struct {
    chan_cfg_t ch[MIX_CHANNELS];
    mix_mode_t mode;
    uint8_t    ail_ch, ele_ch, thr_ch, rud_ch, arm_ch;   // AETR + AUX1 roles
    uint16_t   input_timeout_ms;                        // failsafe if HID goes silent
} mixer_cfg_t;

typedef struct {
    float    axis[MIX_MAX_INPUTS];   // normalised -1..1
    uint32_t buttons;                // bitfield
    uint32_t last_update_ms;
    bool     device_present;
} inputs_t;

typedef enum { STATE_SAFE = 0, STATE_ARMED, STATE_FAILSAFE } link_state_t;

void         mixer_default_aetr(mixer_cfg_t *c);
float        mixer_shape(float x, const chan_cfg_t *c);
// Computes CRSF ticks for 16 channels. arm_switch = physical guarded toggle.
link_state_t mixer_run(const mixer_cfg_t *c, const inputs_t *in, bool arm_switch,
                       uint32_t now_ms, uint16_t out_ticks[MIX_CHANNELS]);

#ifdef __cplusplus
}
#endif
