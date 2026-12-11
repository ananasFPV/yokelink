// YokeLink — USB flight-sim controls -> CRSF -> ExpressLRS TX module.
// Status: architecture skeleton. Core logic (CRSF, HID parsing, mixer, failsafe) lives in
// lib/core and is unit-tested on the PC (test/test_core.c). Hardware glue below must be
// brought up and verified on a real Pico 2 W — see docs/test-plan.md.
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include "Adafruit_TinyUSB.h"
#include "pio_usb.h"
extern "C" {
#include "crsf.h"
#include "hid_axes.h"
#include "mixer.h"
}

// ---- pins (see docs/wiring.md) -------------------------------------------
constexpr uint8_t PIN_USBH_DP   = 0;    // PIO-USB D+ (D- = 1) -> hub upstream
constexpr uint8_t PIN_CRSF_TX   = 4;    // UART1 TX -> 1k resistor -> module S.Port/CRSF pin
constexpr uint8_t PIN_CRSF_RX   = 5;    // UART1 RX <- same line (half-duplex, telemetry)
constexpr uint8_t PIN_ARM       = 10;   // guarded toggle, active low
constexpr uint8_t PIN_BTN_MODE  = 11, PIN_BTN_BIND = 12;
constexpr uint8_t PIN_ENC_A = 13, PIN_ENC_B = 14, PIN_ENC_SW = 15;
constexpr uint8_t PIN_LED_LINK = 16, PIN_LED_USB = 17, PIN_LED_BAT = 18;
constexpr uint8_t PIN_VBAT_ADC  = 26;   // 2S pack via 100k/33k divider
constexpr uint32_t CRSF_BAUD    = 400000;   // ELRS handset default; 1.87 Mbaud optional
constexpr uint32_t FRAME_US     = 4000;     // 250 Hz RC frames

Adafruit_USBH_Host USBHost;
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0);

// ---- shared state: core1 (USB host) writes, core0 (CRSF) reads -------------
struct Device { bool used; uint8_t addr, inst; hid_layout_t layout; uint8_t first_axis; };
static Device   devs[CFG_TUH_HID];
static volatile uint32_t last_hid_ms = 0;
static inputs_t inputs;               // flattened axes from all devices
static mixer_cfg_t mix;
static crsf_parser_t parser;
static crsf_telemetry_t telem;
static uint8_t  next_axis_slot = 0;
static mutex_t  in_lock;

// ===================== core1: USB host =====================================
void setup1() {
    pio_usb_configuration_t cfg = PIO_USB_DEFAULT_CONFIG;
    cfg.pin_dp = PIN_USBH_DP;
    USBHost.configure_pio_usb(1, &cfg);
    USBHost.begin(1);
}
void loop1() { USBHost.task(); }

extern "C" void tuh_hid_mount_cb(uint8_t addr, uint8_t inst, const uint8_t *desc, uint16_t len) {
    for (auto &d : devs) if (!d.used) {
        if (hid_parse_layout(desc, len, &d.layout) != 0) return;     // not a joystick-like device
        d.used = true; d.addr = addr; d.inst = inst;
        d.first_axis = next_axis_slot;                                // yoke: 0..n, throttle: next, pedals: next
        next_axis_slot += d.layout.n_axes;
        tuh_hid_receive_report(addr, inst);
        return;
    }
}
extern "C" void tuh_hid_umount_cb(uint8_t addr, uint8_t inst) {
    for (auto &d : devs) if (d.used && d.addr == addr && d.inst == inst) d.used = false;
    mutex_enter_blocking(&in_lock); inputs.device_present = false; mutex_exit(&in_lock);  // -> failsafe
}
extern "C" void tuh_hid_report_received_cb(uint8_t addr, uint8_t inst, const uint8_t *r, uint16_t len) {
    for (auto &d : devs) if (d.used && d.addr == addr && d.inst == inst) {
        float ax[HID_MAX_AXES]; uint32_t bt;
        if (hid_decode(&d.layout, r, len, ax, &bt)) {
            mutex_enter_blocking(&in_lock);
            for (int i = 0; i < d.layout.n_axes && d.first_axis + i < MIX_MAX_INPUTS; i++)
                inputs.axis[d.first_axis + i] = ax[i];
            inputs.buttons = bt;          // TODO: per-device button banks
            inputs.last_update_ms = millis();
            inputs.device_present = true;
            mutex_exit(&in_lock);
        }
    }
    tuh_hid_receive_report(addr, inst);
}

// ===================== core0: CRSF + UI =====================================
void setup() {
    mutex_init(&in_lock);
    mixer_default_aetr(&mix);           // TODO: load profile from flash / web UI
    pinMode(PIN_ARM, INPUT_PULLUP);
    pinMode(PIN_BTN_MODE, INPUT_PULLUP); pinMode(PIN_BTN_BIND, INPUT_PULLUP);
    pinMode(PIN_LED_LINK, OUTPUT); pinMode(PIN_LED_USB, OUTPUT); pinMode(PIN_LED_BAT, OUTPUT);
    Serial2.setTX(PIN_CRSF_TX); Serial2.setRX(PIN_CRSF_RX);
    Serial2.begin(CRSF_BAUD);
    Wire.setSDA(20); Wire.setSCL(21);
    oled.begin();
}

static void draw_ui(link_state_t st, const uint16_t *ch) {
    oled.clearBuffer();
    oled.setFont(u8g2_font_6x10_tf);
    oled.drawStr(0, 10, st == STATE_ARMED ? "ARMED" : st == STATE_SAFE ? "SAFE" : "FAILSAFE");
    char b[32];
    snprintf(b, sizeof b, "LQ %u%% RSSI -%u", telem.uplink_lq, telem.uplink_rssi1); oled.drawStr(60, 10, b);
    for (int i = 0; i < 4; i++) {                       // channel bars A E T R
        int w = (ch[i] - CRSF_CH_MIN) * 100 / (CRSF_CH_MAX - CRSF_CH_MIN);
        oled.drawFrame(20, 18 + i * 11, 104, 8); oled.drawBox(22, 20 + i * 11, w, 4);
        oled.drawStr(0, 25 + i * 11, (const char[][2]){"A", "E", "T", "R"}[i]);
    }
    oled.sendBuffer();
}

void loop() {
    static uint32_t next_us = 0, ui_ms = 0;
    while (Serial2.available()) {                        // telemetry + our own echo (filtered by addr/CRC)
        crsf_parse_byte(&parser, (uint8_t)Serial2.read(), &telem);
    }
    if ((int32_t)(micros() - next_us) < 0) return;
    next_us += FRAME_US;

    inputs_t snap;
    mutex_enter_blocking(&in_lock); snap = inputs; mutex_exit(&in_lock);
    uint16_t ch[MIX_CHANNELS];
    bool arm = digitalRead(PIN_ARM) == LOW;
    link_state_t st = mixer_run(&mix, &snap, arm, millis(), ch);

    uint8_t frame[CRSF_RC_FRAME_LEN];
    crsf_pack_rc(ch, frame);
    Serial2.write(frame, sizeof frame);

    digitalWrite(PIN_LED_USB, snap.device_present);
    digitalWrite(PIN_LED_LINK, telem.uplink_lq > 50);
    if (millis() - ui_ms > 100) { ui_ms = millis(); draw_ui(st, ch); }
}
