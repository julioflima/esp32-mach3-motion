/*
 * Esp32Motion.ino - ESP32 firmware for the "ESP32 Motion" Mach3 plugin
 *
 * A Mach3 USB motion controller on an ESP32 DevKit, with the features of the
 * common "Mach3 USB 4-axis" boards:
 *   - 4 axes STEP + DIR (+ shared ENABLE)
 *   - 4 inputs  IN1..IN4  (limits, home, E-stop, probe - assigned in Mach3 Ports and Pins)
 *   - 4 outputs OUT1..OUT4 (spindle relay, flood, mist, ... - assigned in Mach3)
 *   - spindle speed PWM (to a 0-10 V converter)
 *   - MPG handwheel (quadrature encoder, hardware counter)
 *   - homing with switches and probing (G31), latched inside the interrupt
 *
 * Board: ESP32 DevKit (ESP32-WROOM-32) | Arduino IDE, "esp32" core 3.x or newer (built with 4.0.0)
 * Pin map: see the README (diagram) or the table below.
 *
 * Performance (vs. the usual Mach3 USB boards):
 *  - the pulse interrupt runs at 200 kHz on its own CPU core (core 0); USB, parsing,
 *    homing and the MPG run on core 1, so communication never delays a pulse;
 *  - up to ~99.7 kHz per axis on all 4 axes at once, 5 us STEP pulses, >= 5 us DIR setup
 *    (set TICK_HZ to 100000 for drivers that need 10 us pulses: ~49.7 kHz per axis);
 *  - 1024-slice buffer, inputs sampled every 5 us.
 *
 * Safety:
 *  - watchdog INSIDE the interrupt: 150 ms without a valid frame from the PC -> E-stop;
 *  - every motion packet carries a sequence number: if one is missing -> E-stop;
 *  - E-stop input and limit inputs stop the motion inside the interrupt (no PC in the loop);
 *  - in E-stop no new pulse starts, ENABLE and all outputs are switched off, spindle PWM 0;
 *  - the E-stop stays latched until Mach3 sends ENABLE (RESET button).
 */

#include <Arduino.h>
#include "soc/gpio_struct.h"
#include "driver/pulse_cnt.h"

#define TICK_HZ     200000UL   /* pulse interrupt rate: STEP pulse = 1 tick (5 us) */
#define MC_TICK_HZ  TICK_HZ
#define MC_ISR_ATTR IRAM_ATTR
#include "esp_proto.h"
#include "motion_core.h"

/* ------------ configuration ------------ */
#define NUM_MOTORS  4          /* 1 to 4 (the plugin uses min(this, Motors= in the .ini)) */

/*                        STEP  DIR      Mach3 axis                          */
static const uint8_t PINS[4][2] = {
                        { 25,   26 },  /* motor 1  (X)                       */
                        { 18,   19 },  /* motor 2  (Y)                       */
                        { 27,   14 },  /* motor 3  (Z)                       */
                        { 16,   17 },  /* motor 4  (A)  * not on WROVER boards */
};
#define PIN_ENABLE  23         /* shared by all drivers; active low by default */
#define PIN_LED     2
/* Inputs: GPIO34..39 are input-only and have NO internal pull-ups: use the
 * optocoupler circuit of the README (it provides the pull-up). An input reads
 * "on" when the optocoupler conducts (switch closed to DCM). */
static const uint8_t IN_PINS[4]  = { 34, 35, 36, 39 };      /* IN1..IN4          */
static const uint8_t OUT_PINS[4] = { 13, 21, 22, 32 };      /* OUT1..OUT4 (high = on) */
#define PIN_SPINDLE 33         /* spindle PWM -> 0-10 V converter */
#define PIN_MPG_A   4          /* MPG encoder A (internal pull-up) */
#define PIN_MPG_B   5          /* MPG encoder B (internal pull-up) */
#define PWM_BITS    10
#define BAUD        921600
#define FW_VERSION  "0.6.0"

/* ------------ state ------------ */
static mc_state mc;
static ep_parser parser;
static hw_timer_t *timer = nullptr;
static pcnt_unit_handle_t mpgUnit = nullptr;

static volatile uint8_t stepInv = 0, dirInv = 0, enInv = 1;
/* masks per GPIO bank: [0] = GPIO0..31 (out), [1] = GPIO32..39 (out1) */
static uint32_t stepBit[MC_AXES][2], dirBit[MC_AXES][2];
static uint32_t outBit[4][2], outAll[2];
static uint32_t enableBit = 1UL << PIN_ENABLE;

static uint8_t lastSeq = 0;
static bool    seqSynced = false;      /* false = accept any seq (right after ENABLE) */
static uint8_t estopReason = 0;        /* EPF_WATCHDOG / EPF_SEQ_ERR / EPF_INPUT, kept until ENABLE */
static uint8_t pendingFlags = 0;
static uint32_t lastStatusMs = 0;

static uint8_t  outReq = 0, outNow = 0xFF;   /* requested / applied outputs */
static uint16_t spindleReq = 0, spindleNow = 0xFFFF;
static uint32_t pwmHz = 1000;
static int32_t  mpgCount = 0;
static int      mpgLast = 0;

/* homing sequence (runs in the loop, the latches run in the ISR) */
struct Homing {
    uint8_t state = EP_HOME_IDLE, motor = 0;
    int8_t  dir = 1;
    float   fast = 0, slow = 0, acc = 0, v = 0, frac = 0;
    uint32_t travel = 0, maxTravel = 0;
    int32_t  pos = 0;
} home;

static void pinMasks(uint8_t pin, uint32_t m[2])
{
    m[0] = (pin < 32) ? (1UL << pin) : 0;
    m[1] = (pin >= 32) ? (1UL << (pin - 32)) : 0;
}

/* ------------ ISR: 100 kHz ------------ */
void IRAM_ATTR onTimer()
{
    /* inputs first: IN1..IN4 = GPIO34, 35, 36, 39 = bits 2, 3, 4, 7 of the in1 register.
     * The optocoupler pulls the pin low when it conducts, so "on" = low. */
    uint32_t in1 = ~GPIO.in1.val;
    uint8_t raw = (uint8_t)(((in1 >> 2) & 1) | (((in1 >> 3) & 1) << 1) | (((in1 >> 4) & 1) << 2) | (((in1 >> 7) & 1) << 3));
    mc_inputs(&mc, raw);

    uint8_t steps, dirs;
    mc_tick(&mc, &steps, &dirs);
    steps ^= stepInv;
    dirs  ^= dirInv;

    uint32_t set0 = 0, clr0 = 0, set1 = 0, clr1 = 0;
    for (int a = 0; a < NUM_MOTORS; a++) {
        if (steps & (1u << a)) { set0 |= stepBit[a][0]; set1 |= stepBit[a][1]; }
        else                   { clr0 |= stepBit[a][0]; clr1 |= stepBit[a][1]; }
        if (dirs & (1u << a))  { set0 |= dirBit[a][0];  set1 |= dirBit[a][1]; }
        else                   { clr0 |= dirBit[a][0];  clr1 |= dirBit[a][1]; }
    }
    /* In E-stop: ENABLE off and every output off right here, without waiting for the loop. */
    if (mc.estop) {
        if (enInv) set0 |= enableBit; else clr0 |= enableBit;
        clr0 |= outAll[0];
        clr1 |= outAll[1];
    }

    GPIO.out_w1tc = clr0;
    GPIO.out1_w1tc.val = clr1;
    GPIO.out_w1ts = set0;
    GPIO.out1_w1ts.val = set1;
}

/* ------------ helpers ------------ */
static void applyEnable()
{
    bool on = mc.enabled && !mc.estop;
    digitalWrite(PIN_ENABLE, (on ^ (enInv != 0)) ? HIGH : LOW);
}

static bool idle() { return !mc.active && mc.head == mc.tail; }

static void applyOutputs()
{
    uint8_t want = mc.estop ? 0 : outReq;
    if (want != outNow) {
        for (int i = 0; i < 4; i++) digitalWrite(OUT_PINS[i], (want >> i) & 1 ? HIGH : LOW);
        outNow = want;
    }
    uint16_t duty = mc.estop ? 0 : spindleReq;
    if (duty != spindleNow) {
        ledcWrite(PIN_SPINDLE, (uint32_t)duty * ((1u << PWM_BITS) - 1) / 1000);
        spindleNow = duty;
    }
}

static void sendStatus()
{
    uint8_t p[EP_IO_STATUS_LEN(MC_AXES) + 2], f[EP_IO_STATUS_LEN(MC_AXES) + 6];
    uint8_t flags = pendingFlags | estopReason;
    if (mc.wdTripped) flags |= EPF_WATCHDOG;
    if (mc.ioFlags)  flags |= EPF_INPUT;
    if (mc.estop)   flags |= EPF_ESTOP;
    if (mc.enabled) flags |= EPF_ENABLED;
    if (mc.active || mc.head != mc.tail || home.state == EP_HOME_SEEK || home.state == EP_HOME_BACKOFF) flags |= EPF_MOVING;
    ep_put16(p + 0, mc_free(&mc));
    p[2] = lastSeq;
    p[3] = flags;
    ep_put16(p + 4, mc.underruns);
    p[6] = NUM_MOTORS;
    for (int a = 0; a < NUM_MOTORS; a++) ep_put32(p + EP_STATUS_HDR + 4 * a, (uint32_t)mc.pos[a]);
    int n = ep_build(f, EP_STATUS_REPLY, p, EP_STATUS_LEN(NUM_MOTORS));
    Serial.write(f, n);

    /* I/O status right after (ignored by older plugins) */
    p[0] = mc.inStable;
    p[1] = mc.inRaw;
    p[2] = outNow == 0xFF ? 0 : outNow;
    p[3] = (uint8_t)(mc.ioFlags | (mc.probeArmed ? EPIO_PROBE_ARMED : 0) | (mc.probeHit ? EPIO_PROBE_HIT : 0));
    p[4] = home.state;
    p[5] = home.motor;
    ep_put32(p + 6, (uint32_t)mpgCount);
    ep_put32(p + 10, (uint32_t)home.pos);
    p[EP_IO_STATUS_HDR] = NUM_MOTORS;
    for (int a = 0; a < NUM_MOTORS; a++) ep_put32(p + EP_IO_STATUS_HDR + 1 + 4 * a, (uint32_t)mc.probePos[a]);
    ep_put16(p + EP_IO_STATUS_LEN(NUM_MOTORS), (uint16_t)(MC_TICK_HZ / 100));   /* tells the plugin the max step rate */
    n = ep_build(f, EP_IO_STATUS, p, EP_IO_STATUS_LEN(NUM_MOTORS) + 2);
    Serial.write(f, n);

    pendingFlags = 0;
    lastStatusMs = millis();
}

static void doEstop()
{
    mc.estop = 1;
    mc.flushReq = 1;
    applyEnable();
    applyOutputs();
}

static void homeStop(uint8_t state)
{
    mc.homeArmed = 0;
    mc.homeBusy = 0;
    mc.flushReq = 1;
    home.state = state;
}

/* Generates the homing slices: seek the switch at the fast rate, then back off
 * slowly until it opens. Keeps only ~32 ms of motion queued so it reacts fast;
 * the exact positions are latched by the ISR on the switch edges. */
static void runHoming()
{
    if (home.state != EP_HOME_SEEK && home.state != EP_HOME_BACKOFF) return;
    if (mc.estop || !mc.enabled) { homeStop(EP_HOME_FAIL); return; }

    if (home.state == EP_HOME_SEEK && mc.homeHit == 1) {
        if (!idle()) return;                        /* wait for the flush */
        mc.homeHit = 0;
        home.state = EP_HOME_BACKOFF;
        home.v = 0; home.frac = 0; home.travel = 0;
        mc.homeArmed = 2;                           /* latch on release */
    }
    if (home.state == EP_HOME_BACKOFF && mc.homeHit == 2) {
        if (!idle()) return;
        mc.homeHit = 0;
        home.pos = mc.homeLatch;
        homeStop(EP_HOME_DONE);
        return;
    }
    if (home.travel > home.maxTravel) { homeStop(EP_HOME_FAIL); return; }

    const float dt = mc.ticksPerSlice / (float)MC_TICK_HZ;
    float vmax = home.state == EP_HOME_SEEK ? home.fast : home.slow;
    int8_t dir = home.state == EP_HOME_SEEK ? home.dir : (int8_t)-home.dir;
    while (mc_free(&mc) > MC_RING - 1 - 8) {
        home.v += home.acc * dt;
        if (home.v > vmax) home.v = vmax;
        home.frac += home.v * dt;
        int n = (int)home.frac;
        home.frac -= n;
        int16_t d[MC_AXES] = { 0 };
        d[home.motor] = (int16_t)(n * dir);
        mc_push(&mc, d);
        home.travel += n;
    }
}

static void readMpg()
{
    if (!mpgUnit) return;
    int c = 0;
    if (pcnt_unit_get_count(mpgUnit, &c) != ESP_OK) return;
    mpgCount += c - mpgLast;
    mpgLast = c;
    if (c > 20000 || c < -20000) { pcnt_unit_clear_count(mpgUnit); mpgLast = 0; }
}

static void setupMpg()
{
    pinMode(PIN_MPG_A, INPUT_PULLUP);
    pinMode(PIN_MPG_B, INPUT_PULLUP);
    pcnt_unit_config_t ucfg = {};
    ucfg.low_limit = -30000;
    ucfg.high_limit = 30000;
    if (pcnt_new_unit(&ucfg, &mpgUnit) != ESP_OK) { mpgUnit = nullptr; return; }
    pcnt_glitch_filter_config_t flt = {};
    flt.max_glitch_ns = 1000;
    pcnt_unit_set_glitch_filter(mpgUnit, &flt);
    pcnt_chan_config_t ca = {}, cb = {};
    ca.edge_gpio_num = PIN_MPG_A; ca.level_gpio_num = PIN_MPG_B;
    cb.edge_gpio_num = PIN_MPG_B; cb.level_gpio_num = PIN_MPG_A;
    pcnt_channel_handle_t cha = nullptr, chb = nullptr;
    pcnt_new_channel(mpgUnit, &ca, &cha);
    pcnt_new_channel(mpgUnit, &cb, &chb);
    /* full quadrature: 4 counts per encoder cycle */
    pcnt_channel_set_edge_action(cha, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(cha, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(chb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_unit_enable(mpgUnit);
    pcnt_unit_clear_count(mpgUnit);
    pcnt_unit_start(mpgUnit);
}

static void handleFrame()
{
    const uint8_t *b = parser.buf;
    mc_feed_watchdog(&mc);               /* any valid frame feeds the watchdog */

    switch (parser.type) {
    case EP_MOVE: {
        if (parser.len < 3) break;
        uint8_t seq = b[0], n = b[1], ax = b[2];
        if (ax < 1 || ax > MC_AXES || parser.len < 3 + 2 * n * ax) break;
        if (!mc.estop && mc.enabled && seqSynced && seq != (uint8_t)(lastSeq + 1)) {
            /* a motion packet is missing: position is no longer trusted -> stop all */
            estopReason |= EPF_SEQ_ERR;
            doEstop();
        } else if (mc_free(&mc) < n || mc.estop || home.state == EP_HOME_SEEK || home.state == EP_HOME_BACKOFF) {
            pendingFlags |= EPF_OVERFLOW;    /* the plugin must respect the free space */
        } else {
            for (int i = 0; i < n; i++) {
                int16_t d[MC_AXES] = { 0 };
                for (int a = 0; a < ax && a < NUM_MOTORS; a++)
                    d[a] = (int16_t)ep_get16(b + 3 + 2 * (i * ax + a));
                mc_push(&mc, d);
            }
            lastSeq = seq;
            seqSynced = true;
        }
        sendStatus();                          /* reply = acknowledge + credit */
        break;
    }
    case EP_STATUS:
    case EP_HELLO:
        sendStatus();
        break;
    case EP_ESTOP:
        doEstop();
        sendStatus();
        break;
    case EP_ENABLE:
        if (parser.len >= 1) {
            mc.flushReq = 1;
            if (b[0]) {
                estopReason = 0;
                mc.wdTripped = 0;
                mc.ioFlags = 0;
                mc.probeHit = 0;
                if (home.state != EP_HOME_SEEK && home.state != EP_HOME_BACKOFF) home.state = EP_HOME_IDLE;
                seqSynced = false;
                mc_feed_watchdog(&mc);
                mc.estop = 0;
                mc.enabled = 1;
            }
            else      { mc.enabled = 0; }
            applyEnable();
        }
        sendStatus();
        break;
    case EP_CONFIG:
        /* STEP/DIR/ENABLE levels only change while the motors are disabled,
         * so a level change can never become an edge (= a step) on the driver */
        if (parser.len >= 5 && (!mc.enabled || mc.estop)) {
            stepInv = b[0];
            dirInv  = b[1];
            enInv   = b[2];
            uint16_t us = ep_get16(b + 3);
            if (us >= 400 && us <= 20000 && idle())
                mc.ticksPerSlice = (uint16_t)((MC_TICK_HZ * us) / 1000000UL);
            applyEnable();
        }
        sendStatus();
        break;
    case EP_SETPOS:
        if (parser.len >= 1 && idle()) {
            uint8_t ax = b[0];
            for (int a = 0; a < ax && a < NUM_MOTORS && parser.len >= 1 + 4 * (a + 1); a++)
                mc.pos[a] = (int32_t)ep_get32(b + 1 + 4 * a);
        }
        sendStatus();
        break;
    case EP_IOCFG:
        /* input roles and levels: like CONFIG, only while disabled (no false edges) */
        if (parser.len >= 6 && (!mc.enabled || mc.estop)) {
            mc.inInvert  = b[0] & 0x0F;
            mc.estopMask = b[1] & 0x0F;
            mc.limitMask = b[2] & 0x0F;
            uint32_t t = (uint32_t)(b[3] ? b[3] : 1) * (MC_TICK_HZ / 100000UL);   /* 10 us units -> ticks */
            mc.debounce  = (uint8_t)(t > 255 ? 255 : t);
            uint16_t hz = ep_get16(b + 4);
            if (hz >= 50 && hz <= 20000 && hz != pwmHz) {
                pwmHz = hz;
                ledcChangeFrequency(PIN_SPINDLE, pwmHz, PWM_BITS);
                spindleNow = 0xFFFF;
            }
        }
        sendStatus();
        break;
    case EP_OUTPUTS:
        if (parser.len >= 3) {
            outReq = b[0] & 0x0F;
            uint16_t d = ep_get16(b + 1);
            spindleReq = d > 1000 ? 1000 : d;
            applyOutputs();
        }
        break;                                   /* no reply needed */
    case EP_PROBE:
        if (parser.len >= 2) {
            mc.probeHit = 0;
            mc.probeInput = b[1] & 3;
            mc.probeArmed = b[0] ? 1 : 0;
        }
        sendStatus();
        break;
    case EP_HOME:
        if (parser.len >= 1 && b[0] == 0xFF) { if (home.state == EP_HOME_SEEK || home.state == EP_HOME_BACKOFF) homeStop(EP_HOME_FAIL); }
        else if (parser.len >= 16 && b[0] < NUM_MOTORS && idle() && mc.enabled && !mc.estop) {
            home.motor = b[0];
            home.dir = (int8_t)b[1] < 0 ? -1 : 1;
            mc.homeInput = b[2] & 3;
            mc.homeMotor = home.motor;
            home.fast = ep_get16(b + 3);
            home.slow = ep_get16(b + 5);
            home.acc = (float)ep_get32(b + 7);
            home.maxTravel = ep_get32(b + 11);
            if (home.fast < 1) home.fast = 1;
            if (home.slow < 1) home.slow = 1;
            if (home.acc < 1) home.acc = home.fast * 4;
            home.v = 0; home.frac = 0; home.travel = 0;
            mc.homeHit = 0;
            mc.homeBusy = 1;
            if (mc.inStable & (1u << mc.homeInput)) {   /* already on the switch: just back off */
                home.state = EP_HOME_BACKOFF;
                mc.homeArmed = 2;
            } else {
                home.state = EP_HOME_SEEK;
                mc.homeArmed = 1;
            }
        }
        sendStatus();
        break;
    }
}

/* ------------ setup / loop ------------ */
static void startPulseTimer(void *)
{
    timer = timerBegin(1000000);                          /* 1 MHz base */
    timerAttachInterrupt(timer, &onTimer);
    timerAlarm(timer, 1000000UL / MC_TICK_HZ, true, 0);   /* every 5 us */
    vTaskDelete(NULL);
}

void setup()
{
    Serial.setRxBufferSize(4096);
    Serial.begin(BAUD);

    for (int a = 0; a < NUM_MOTORS; a++) {
        pinMode(PINS[a][0], OUTPUT);
        pinMode(PINS[a][1], OUTPUT);
        pinMasks(PINS[a][0], stepBit[a]);
        pinMasks(PINS[a][1], dirBit[a]);
    }
    for (int i = 0; i < 4; i++) {
        pinMode(IN_PINS[i], INPUT);
        pinMode(OUT_PINS[i], OUTPUT);
        digitalWrite(OUT_PINS[i], LOW);
        pinMasks(OUT_PINS[i], outBit[i]);
        outAll[0] |= outBit[i][0];
        outAll[1] |= outBit[i][1];
    }
    pinMode(PIN_ENABLE, OUTPUT);
    pinMode(PIN_LED, OUTPUT);
    ledcAttach(PIN_SPINDLE, pwmHz, PWM_BITS);
    ledcWrite(PIN_SPINDLE, 0);
    setupMpg();

    mc_init(&mc, EP_DEFAULT_SLICE_US, NUM_MOTORS);
    mc_set_watchdog_ms(&mc, EP_WATCHDOG_MS);
    ep_parser_init(&parser);
    applyEnable();

    /* The timer interrupt is installed from a task on core 0, so it runs there;
     * the Arduino loop (USB, parser, homing, MPG) stays on core 1. */
    xTaskCreatePinnedToCore(startPulseTimer, "pulse", 4096, NULL, configMAX_PRIORITIES - 1, NULL, 0);
}

void loop()
{
    while (Serial.available()) {
        ep_push(&parser, (uint8_t)Serial.read());
        int r;
        while ((r = ep_poll(&parser)) != 0) {
            if (r == 1) handleFrame();
            else pendingFlags |= EPF_CRC_ERR;
        }
    }

    uint32_t now = millis();

    /* E-stop raised inside the interrupt (watchdog, E-stop input, limit): keep pins consistent */
    if (mc.estop) { applyEnable(); applyOutputs(); }
    if (mc.ioFlags) estopReason |= EPF_INPUT;

    runHoming();
    readMpg();

    /* periodic status (position for the Mach3 DROs, inputs, MPG) */
    if (now - lastStatusMs > 20) sendStatus();

    /* LED: on = enabled, blinking = E-stop */
    if (mc.estop) digitalWrite(PIN_LED, (now / 200) & 1);
    else          digitalWrite(PIN_LED, mc.enabled ? HIGH : LOW);
}
