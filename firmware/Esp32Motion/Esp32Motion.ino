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
 *  - the pulse interrupt runs at 200 kHz alone on CPU core 1; Wi-Fi, USB, parsing, homing,
 *    the MPG, the web page and the status reports run on core 0 (task "comm"), so
 *    communication never delays a pulse and the pulses never starve communication;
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
 *
 * Wi-Fi (optional, together with USB - see docs/wifi.md):
 *  - the same protocol over TCP port 5150; the PC finds the ESP32 with a UDP broadcast (5151);
 *  - only one link controls the machine; the other link can take over only while the
 *    motors are disabled or in E-stop;
 *  - over Wi-Fi the watchdog is 400 ms (Wi-Fi has larger delay spikes than USB);
 *  - setup: with no network saved (or not reachable for 20 s) the ESP32 opens the OPEN setup
 *    network "ESP32-Motion-XXXX" (no password); open http://192.168.4.1 and enter your Wi-Fi.
 *    As soon as it joins your Wi-Fi (protected by your Wi-Fi password) the setup network is
 *    switched off.
 *    Hold BOOT for 3 s while powering on to forget the saved network and the pairing.
 *
 * Pairing (see docs/wifi.md):
 *  - every Mach3 has an ID (sent in HELLO); every ESP32 has a chip ID (from its MAC);
 *  - a Mach3 connected by USB pairs the ESP32 with itself (PAIR is accepted only over USB);
 *    the pairing is kept in flash after power off;
 *  - over Wi-Fi a paired ESP32 accepts only its Mach3; an unpaired one accepts any Mach3
 *    while the motors are stopped (the plugin connects by itself only if it is the only one).
 */

#include <Arduino.h>
#include "soc/gpio_struct.h"
#include "driver/pulse_cnt.h"
#include "esp_system.h"

#define WIFI_ENABLE 1          /* 0 = USB only (no Wi-Fi code at all) */
#if WIFI_ENABLE
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#endif
#include <Preferences.h>

#define TICK_HZ     200000UL   /* pulse interrupt rate: STEP pulse = 1 tick (5 us) */
#define MC_TICK_HZ  TICK_HZ
#define MC_ISR_ATTR IRAM_ATTR
#include "esp_proto.h"
#include "motion_core.h"
#include "web_page.h"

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
#define FW_VERSION  "0.9.1"
#define PIN_BOOT    0          /* BOOT button: hold 3 s at power on = forget the Wi-Fi network */
#define AP_PASS     ""         /* setup network password: "" = open (it is switched off once
                                  the ESP32 joins your Wi-Fi); or 8+ characters */

/* ------------ state ------------ */
static mc_state mc;
/* Links: frames can arrive over USB or Wi-Fi (TCP). Only the active link controls the machine. */
enum { LINK_USB = 0, LINK_TCP = 1 };
static ep_parser parsers[2];
static uint8_t activeLink = LINK_USB;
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

/* identity and pairing (kept in flash, namespace "motion") */
static Preferences prefs;
static char chipId[8];                              /* last 4 hex digits of the factory MAC */
static char machineName[EP_ID_MAX + 1] = "esp32-motion";   /* http://<name>.local */
static char pairedId[EP_ID_MAX + 1] = "";           /* Mach3 ID this ESP32 is paired with */
static char helloId[2][EP_ID_MAX + 1];              /* Mach3 ID last seen on each link */
enum { SEEN_USB = 0, SEEN_TCP = 1, SEEN_SEARCH = 2 };  /* how a Mach3 was seen */
static bool tcpDenied = false;                      /* the Wi-Fi client is not the paired Mach3 */
static uint32_t lastUsbMs = 0;                      /* last valid frame over USB */

/* Mach3 instances that talked to this ESP32 (shown on the page) */
struct SeenMach3 { char id[EP_ID_MAX + 1]; char name[EP_ID_MAX + 1]; char prof[EP_ID_MAX + 1]; uint8_t link; uint32_t ip; uint32_t ms; bool denied; };
static SeenMach3 seen[6];

static void cleanId(const char *in, int n, char *out)
{
    int k = 0;
    for (int i = 0; i < n && k < EP_ID_MAX; i++) {
        char c = in[i];
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_') out[k++] = c;
    }
    out[k] = 0;
}

/* reads one "u8 len + chars" field at *k */
static void readField(const uint8_t *b, int len, int *k, char *out)
{
    out[0] = 0;
    if (*k >= len) return;
    int n = b[(*k)++];
    if (n > len - *k) n = len - *k;
    cleanId((const char *)b + *k, n, out);
    *k += n;
}

static void readId(const uint8_t *b, int len, char *out) { int k = 0; readField(b, len, &k, out); }

static void noteSeen(const char *id, const char *name, const char *prof, uint8_t link, uint32_t ip, bool denied)
{
    if (!id[0]) return;
    int slot = -1;
    for (int i = 0; i < 6 && slot < 0; i++) if (strcmp(seen[i].id, id) == 0) slot = i;   /* one row per Mach3 */
    if (slot < 0) { slot = 0; for (int i = 1; i < 6; i++) if (seen[i].ms < seen[slot].ms) slot = i; }  /* oldest */
    /* a search does not hide a real connection seen in the last 5 s */
    if (link == SEEN_SEARCH && seen[slot].ms && strcmp(seen[slot].id, id) == 0 && seen[slot].link != SEEN_SEARCH &&
        millis() - seen[slot].ms < 5000) return;
    bool fresh = strcmp(seen[slot].id, id) != 0;
    strcpy(seen[slot].id, id);
    if (name[0] || fresh) strcpy(seen[slot].name, name);
    if (prof[0] || fresh) strcpy(seen[slot].prof, prof);
    seen[slot].link = link;
    seen[slot].ip = ip;
    seen[slot].ms = millis() | 1;
    seen[slot].denied = denied;
}

static void loadIdentity()
{
    uint64_t mac = ESP.getEfuseMac();            /* factory MAC: unique per chip */
    snprintf(chipId, sizeof(chipId), "%02X%02X",
             (unsigned)((mac >> 32) & 0xFF), (unsigned)((mac >> 40) & 0xFF));

    /* BOOT held for 3 s at power on: forget the Wi-Fi network, the pairing and the name */
    pinMode(PIN_BOOT, INPUT_PULLUP);
    uint32_t t0 = millis();
    while (digitalRead(PIN_BOOT) == LOW && millis() - t0 < 3000) { digitalWrite(PIN_LED, (millis() / 100) & 1); delay(10); }
    if (digitalRead(PIN_BOOT) == LOW) {
        prefs.begin("wifi", false); prefs.clear(); prefs.end();
        prefs.begin("motion", false); prefs.clear(); prefs.end();
    }
    digitalWrite(PIN_LED, LOW);

    prefs.begin("motion", true);
    String n = prefs.getString("name", "esp32-motion");
    String pr = prefs.getString("pair", "");
    prefs.end();
    cleanId(n.c_str(), n.length(), machineName);
    if (!machineName[0]) strcpy(machineName, "esp32-motion");
    cleanId(pr.c_str(), pr.length(), pairedId);
}

static void savePair(const char *id)
{
    strncpy(pairedId, id, EP_ID_MAX);
    pairedId[EP_ID_MAX] = 0;
    prefs.begin("motion", false);
    prefs.putString("pair", pairedId);
    prefs.end();
}

static void sendInfo(uint8_t link);

#if WIFI_ENABLE
static WiFiServer tcpServer(EP_TCP_PORT);
static WiFiClient tcpClient;
static WiFiUDP    udp;
static WebServer  web(80);
static DNSServer  dns;                /* captive portal while the setup network is open */
static String     wifiSsid, wifiPass;
static uint32_t   wifiStartMs = 0;
static bool       apOn = false, mdnsOn = false;
static uint32_t   lastOnlineMs = 0;   /* last time the saved Wi-Fi was connected */
#endif

static bool wifiSafeMode = false;      /* Wi-Fi not started after a crash or power-dip restart */

static void writeLink(uint8_t link, const uint8_t *f, int n)
{
#if WIFI_ENABLE
    if (link == LINK_TCP) { if (tcpClient && tcpClient.connected()) tcpClient.write(f, n); return; }
#endif
    Serial.write(f, n);
}

static void sendStatus(uint8_t link)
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
    writeLink(link, f, n);

    /* I/O status right after (ignored by older plugins) */
    p[0] = mc.inStable;
    p[1] = mc.inRaw;
    p[2] = outNow == 0xFF ? 0 : outNow;
    p[3] = (uint8_t)(mc.ioFlags | (mc.probeArmed ? EPIO_PROBE_ARMED : 0) | (mc.probeHit ? EPIO_PROBE_HIT : 0) |
                     ((link == LINK_TCP && tcpDenied) ? EPIO_DENIED : 0));
    p[4] = home.state;
    p[5] = home.motor;
    ep_put32(p + 6, (uint32_t)mpgCount);
    ep_put32(p + 10, (uint32_t)home.pos);
    p[EP_IO_STATUS_HDR] = NUM_MOTORS;
    for (int a = 0; a < NUM_MOTORS; a++) ep_put32(p + EP_IO_STATUS_HDR + 1 + 4 * a, (uint32_t)mc.probePos[a]);
    ep_put16(p + EP_IO_STATUS_LEN(NUM_MOTORS), (uint16_t)(MC_TICK_HZ / 100));   /* tells the plugin the max step rate */
    n = ep_build(f, EP_IO_STATUS, p, EP_IO_STATUS_LEN(NUM_MOTORS) + 2);
    writeLink(link, f, n);

    if (link == activeLink) {
        pendingFlags = 0;
        lastStatusMs = millis();
    }
}

static void sendStatus() { sendStatus(activeLink); }

static void sendInfo(uint8_t link)
{
    uint8_t p[3 + 8 + 2 * EP_ID_MAX], f[sizeof(p) + 4];
    int n = 0;
    uint8_t l = (uint8_t)strlen(chipId);       p[n++] = l; memcpy(p + n, chipId, l); n += l;
    l = (uint8_t)strlen(machineName);          p[n++] = l; memcpy(p + n, machineName, l); n += l;
    l = (uint8_t)strlen(pairedId);             p[n++] = l; memcpy(p + n, pairedId, l); n += l;
    int fn = ep_build(f, EP_INFO, p, (uint8_t)n);
    writeLink(link, f, fn);
}

/* The link that controls the machine changes only while the motors cannot move. */
static void selectLink(uint8_t link)
{
    if (link == activeLink) return;
    activeLink = link;
    seqSynced = false;
    mc_set_watchdog_ms(&mc, link == LINK_TCP ? EP_WATCHDOG_WIFI_MS : EP_WATCHDOG_MS);
    mc_feed_watchdog(&mc);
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

/* Pairing change (page + BOOT, or USB). Allowed while the machine runs, but if the Mach3
 * that drives it is no longer the paired one (or the board is unpaired), the machine stops. */
static void applyPairChange(const char *id)
{
    const char *driver = helloId[activeLink];
    bool live = mc.enabled && !mc.estop;
    bool driverLoses = !id[0] || strcmp(driver, id) != 0;
    savePair(id);
    if (live && driverLoses) {
        mc.ioFlags |= EPIO_PAIR_CHANGED;
        doEstop();
    }
#if WIFI_ENABLE
    if (activeLink == LINK_TCP && pairedId[0] && strcmp(helloId[LINK_TCP], pairedId) != 0) {
        tcpDenied = true;                /* that Wi-Fi Mach3 can no longer drive the machine */
        selectLink(LINK_USB);
    }
#endif
}

static void handleFrame(uint8_t link)
{
    ep_parser &parser = parsers[link];
    const uint8_t *b = parser.buf;
    if (link == LINK_USB) lastUsbMs = millis();

    if (parser.type == EP_HELLO) {
        char nm[EP_ID_MAX + 1], pf[EP_ID_MAX + 1];
        int k = 0;
        readField(b, parser.len, &k, helloId[link]);
        readField(b, parser.len, &k, nm);
        readField(b, parser.len, &k, pf);
        uint32_t ip = 0;
#if WIFI_ENABLE
        if (link == LINK_TCP) {
            ip = (uint32_t)tcpClient.remoteIP();
            /* paired: over Wi-Fi only the paired Mach3 may connect */
            tcpDenied = pairedId[0] && strcmp(helloId[link], pairedId) != 0;
        }
#endif
        noteSeen(helloId[link], nm, pf, link == LINK_TCP ? SEEN_TCP : SEEN_USB, ip, link == LINK_TCP && tcpDenied);
        if (link == LINK_TCP && tcpDenied) { sendStatus(link); sendInfo(link); return; }
    }
    if (parser.type == EP_PAIR) {
        /* pairing is accepted only over the USB cable (the cable proves who is at the machine) */
        if (link == LINK_USB) {
            char id[EP_ID_MAX + 1];
            readId(b, parser.len, id);
            applyPairChange(id);
        }
        sendInfo(link);
        return;
    }

    if (link != activeLink) {
        /* HELLO from the other link takes over, but only while the motors cannot move.
         * Otherwise that link only gets status answers (auto detection still works)
         * and its frames do NOT feed the watchdog. */
        if (parser.type == EP_HELLO && (!mc.enabled || mc.estop)) selectLink(link);
        else {
            if (parser.type == EP_HELLO || parser.type == EP_STATUS) sendStatus(link);
            if (parser.type == EP_HELLO) sendInfo(link);
            return;
        }
    }
    mc_feed_watchdog(&mc);               /* any valid frame on the active link feeds the watchdog */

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
        sendStatus();
        break;
    case EP_HELLO:
        sendStatus();
        sendInfo(link);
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

/* ------------ Wi-Fi ------------ */
#if WIFI_ENABLE
static bool motorsLive() { return mc.enabled && !mc.estop; }

/* other ESP32 Motion boards found on the network (shown on the page) */
struct Peer { uint32_t ip; char name[EP_ID_MAX + 1]; char ver[12]; char chip[8]; char state[8]; char pair[EP_ID_MAX + 1]; uint32_t ms; };
static Peer peers[8];
static uint32_t lastPeerQueryMs = 0;

/* pairing from the page: confirmed by pressing BOOT on the board within 30 s */
static char     pendingPair[EP_ID_MAX + 1];
static bool     pendingActive = false;      /* pendingPair = "" means unpair */
static uint32_t pendingMs = 0;

static void pollPendingPair()
{
    if (!pendingActive) return;
    if (millis() - pendingMs > 30000) { pendingActive = false; return; }
    if (digitalRead(PIN_BOOT) == LOW) { applyPairChange(pendingPair); pendingActive = false; }
}

static bool deviceBusy()
{
    if (motorsLive()) return true;
    if (activeLink == LINK_TCP && tcpClient && tcpClient.connected() && !tcpDenied) return true;
    return activeLink == LINK_USB && lastUsbMs && millis() - lastUsbMs < 1000;
}

static uint32_t setupHoldUntil = 0;     /* keep the setup network open until then (first setup) */

static String jsonEsc(const String &s)
{
    String o;
    for (size_t i = 0; i < s.length(); i++) {
        char c = s[i];
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if ((uint8_t)c < 0x20) o += ' ';
        else o += c;
    }
    return o;
}

static const char *stateName()
{
    if (mc.estop) return "E-stop";
    return mc.enabled ? "Running" : "Stopped";
}

static void sendJson(int code, const String &body)
{
    web.sendHeader("Access-Control-Allow-Origin", "*");   /* other boards' pages call this API */
    web.sendHeader("Cache-Control", "no-store");
    web.send(code, "application/json", body);
}

static void apiError(const char *text) { sendJson(200, String("{\"ok\":false,\"error\":\"") + text + "\"}"); }

static void apiState()
{
    String j = "{\"chip\":\"" + String(chipId) + "\",\"name\":\"" + machineName + "\",\"fw\":\"" FW_VERSION "\",\"state\":\"" + stateName() + "\"";
    j += ",\"paired\":\"" + String(pairedId) + "\",\"pairedName\":\"";
    for (int i = 0; i < 6; i++) if (seen[i].ms && pairedId[0] && strcmp(seen[i].id, pairedId) == 0) { j += seen[i].name; break; }
    j += "\"";
    bool con = WiFi.status() == WL_CONNECTED;
    j += ",\"wifi\":{\"ssid\":\"" + jsonEsc(wifiSsid) + "\",\"saved\":" + (wifiSsid.length() ? "true" : "false") +
         ",\"connected\":" + (con ? "true" : "false") + ",\"rssi\":" + String(con ? WiFi.RSSI() : 0) +
         ",\"ip\":\"" + (con ? WiFi.localIP().toString() : String("")) + "\",\"ap\":" + (apOn ? "true" : "false") + ",\"safe\":false}";
    j += ",\"pending\":{\"active\":" + String(pendingActive ? "true" : "false") + ",\"id\":\"" + pendingPair + "\",\"left\":" +
         String(pendingActive ? (30000 - (millis() - pendingMs)) / 1000 : 0) + "}";
    j += ",\"mach3\":[";
    bool first = true;
    for (int i = 0; i < 6; i++) {
        if (!seen[i].ms) continue;
        bool active = seen[i].link != SEEN_SEARCH && seen[i].link == activeLink && strcmp(helloId[activeLink], seen[i].id) == 0 &&
                      (seen[i].link == LINK_USB ? (lastUsbMs && millis() - lastUsbMs < 1000) : (tcpClient && tcpClient.connected() && !tcpDenied));
        if (!first) j += ",";
        first = false;
        j += "{\"id\":\"" + String(seen[i].id) + "\",\"name\":\"" + seen[i].name + "\",\"prof\":\"" + seen[i].prof + "\",\"link\":\"" +
             (seen[i].link == SEEN_USB ? "usb" : (seen[i].link == SEEN_TCP ? "wifi" : "search")) + "\",\"ip\":\"" +
             (seen[i].ip ? IPAddress(seen[i].ip).toString() : String("")) + "\",\"ago\":" + String((millis() - seen[i].ms) / 1000) +
             ",\"connected\":" + (active ? "true" : "false") + "}";
    }
    j += "],\"peers\":[";
    first = true;
    for (int i = 0; i < 8; i++) {
        if (!peers[i].ms || millis() - peers[i].ms > 45000) continue;
        if (!first) j += ",";
        first = false;
        j += "{\"ip\":\"" + IPAddress(peers[i].ip).toString() + "\",\"name\":\"" + jsonEsc(peers[i].name) + "\",\"chip\":\"" +
             jsonEsc(peers[i].chip) + "\",\"state\":\"" + jsonEsc(peers[i].state) + "\",\"pair\":\"" + jsonEsc(peers[i].pair) + "\"}";
    }
    j += "]}";
    sendJson(200, j);
}

static void apiPair()
{
    /* allowed while the machine runs; confirmed by the BOOT button of THIS board */
    String a = web.arg("id");
    cleanId(a.c_str(), a.length(), pendingPair);
    pendingActive = true;
    pendingMs = millis();
    sendJson(200, "{\"ok\":true}");
}

static void apiName()
{
    char n[EP_ID_MAX + 1];
    String a = web.arg("name");
    a.toLowerCase();
    cleanId(a.c_str(), a.length(), n);
    if (!n[0]) { apiError("Enter a name: letters, digits and -"); return; }
    strcpy(machineName, n);
    prefs.begin("motion", false);
    prefs.putString("name", machineName);
    prefs.end();
    WiFi.setHostname(machineName);
    if (mdnsOn) { MDNS.end(); mdnsOn = false; }   /* pollWifi announces the new name */
    sendJson(200, "{\"ok\":true}");
}

static void apiWifi()
{
    if (motorsLive()) { apiError("Stop the machine first (E-stop in Mach3)."); return; }
    String ssid = web.arg("ssid"), pass = web.arg("pass");
    if (!ssid.length()) { apiError("Enter the network name."); return; }
    if (!pass.length() && ssid == wifiSsid) pass = wifiPass;      /* empty = keep the password */
    prefs.begin("wifi", false);
    prefs.putString("ssid", ssid);
    prefs.putString("pass", pass);
    prefs.end();
    wifiSsid = ssid;
    wifiPass = pass;
    setupHoldUntil = millis() + 180000;       /* keep the setup network: the phone may be on it */
    lastOnlineMs = millis();
    WiFi.disconnect(false);
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    sendJson(200, "{\"ok\":true}");
}

static void apiForget()
{
    if (motorsLive()) { apiError("Stop the machine first (E-stop in Mach3)."); return; }
    prefs.begin("wifi", false);
    prefs.clear();
    prefs.end();
    sendJson(200, "{\"ok\":true}");
    delay(500);
    ESP.restart();
}

static void startAp()
{
    if (apOn) return;
    WiFi.mode(WIFI_AP_STA);                      /* keeps trying the saved network meanwhile */
    char apName[32];
    snprintf(apName, sizeof(apName), "ESP32-Motion-%s", chipId);
    if (strlen(AP_PASS) >= 8) WiFi.softAP(apName, AP_PASS);
    else WiFi.softAP(apName);                    /* open: only for the first setup */
    /* captive portal: every name points to this board, so the phone opens the setup page
     * by itself ("Sign in to network") and does not send it to mobile data */
    dns.setErrorReplyCode(DNSReplyCode::NoError);
    dns.start(53, "*", WiFi.softAPIP());
    apOn = true;
}

static void stopAp()
{
    if (!apOn) return;
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    dns.stop();
    apOn = false;
}

static void setupWifi()
{
    prefs.begin("wifi", true);
    wifiSsid = prefs.getString("ssid", "");
    wifiPass = prefs.getString("pass", "");
    prefs.end();

    WiFi.persistent(false);
    WiFi.setHostname(machineName);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);                        /* no power save: lowest delay */
    WiFi.setTxPower(WIFI_POWER_15dBm);           /* lower current peaks (weak USB supplies) */
    WiFi.setAutoReconnect(true);
    if (wifiSsid.length()) WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    else startAp();
    wifiStartMs = millis();
    lastOnlineMs = wifiStartMs;

    tcpServer.begin();
    tcpServer.setNoDelay(true);
    udp.begin(EP_UDP_PORT);
    web.on("/", HTTP_GET, []() { web.send_P(200, "text/html", WEB_PAGE); });
    web.on("/api/state", HTTP_GET, apiState);
    web.on("/api/pair", HTTP_POST, apiPair);
    web.on("/api/name", HTTP_POST, apiName);
    web.on("/api/wifi", HTTP_POST, apiWifi);
    web.on("/api/forget", HTTP_POST, apiForget);
    web.on("/api/done", HTTP_POST, []() { setupHoldUntil = 0; sendJson(200, "{\"ok\":true}"); });
    /* any other address (phone connectivity checks, typed names) -> the setup page */
    web.onNotFound([]() {
        if (apOn) {
            web.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
            web.send(302, "text/plain", "");
        } else {
            web.send(404, "text/plain", "Not found");
        }
    });
    web.begin();
}

static void pollWifi()
{
    /* setup network: open only while the saved Wi-Fi is missing or unreachable for 20 s,
     * switched off again as soon as the ESP32 is on your Wi-Fi */
    if (WiFi.status() == WL_CONNECTED) {
        lastOnlineMs = millis();
        if (apOn && (int32_t)(millis() - setupHoldUntil) >= 0) stopAp();   /* not during the first setup */
    } else if (!apOn && (!wifiSsid.length() || millis() - lastOnlineMs > 20000)) {
        startAp();
    }
    if (!mdnsOn && WiFi.status() == WL_CONNECTED) {
        mdnsOn = MDNS.begin(machineName);   /* a name already taken on the network gets -2 */
        if (mdnsOn) MDNS.addService("esp32motion", "tcp", EP_TCP_PORT);
    }

    /* one TCP client; a new one replaces the old one unless the old one is driving the motors */
    if (tcpServer.hasClient()) {
        WiFiClient c = tcpServer.accept();
        bool busy = tcpClient && tcpClient.connected() && activeLink == LINK_TCP && motorsLive();
        if (busy) c.stop();
        else {
            tcpClient.stop();
            tcpClient = c;
            tcpClient.setNoDelay(true);
            tcpDenied = false;
            helloId[LINK_TCP][0] = 0;
            ep_parser_init(&parsers[LINK_TCP]);
        }
    }
    if (tcpClient && tcpClient.connected()) {
        uint8_t buf[256];
        int n;
        while ((n = tcpClient.available()) > 0) {
            n = tcpClient.read(buf, n > (int)sizeof(buf) ? (int)sizeof(buf) : n);
            for (int i = 0; i < n; i++) {
                ep_push(&parsers[LINK_TCP], buf[i]);
                int r;
                while ((r = ep_poll(&parsers[LINK_TCP])) != 0) {
                    if (r == 1) handleFrame(LINK_TCP);
                    else if (activeLink == LINK_TCP) pendingFlags |= EPF_CRC_ERR;
                }
            }
        }
    }

    /* discovery: answer "ESP32MOTION?"; collect the answers of the other boards */
    int len = udp.parsePacket();
    if (len > 0) {
        char q[128] = { 0 };
        udp.read((uint8_t *)q, sizeof(q) - 1);
        if (strncmp(q, EP_DISCOVER_QUERY, strlen(EP_DISCOVER_QUERY)) == 0) {
            /* a Mach3 searching: remember it (with its name) for the list on the page */
            char sid[32] = "", snm[32] = "", spf[32] = "", cid[EP_ID_MAX + 1], cnm[EP_ID_MAX + 1], cpf[EP_ID_MAX + 1];
            sscanf(q + strlen(EP_DISCOVER_QUERY), "%31s %31s %31s", sid, snm, spf);
            cleanId(sid, strlen(sid), cid); cleanId(snm, strlen(snm), cnm); cleanId(spf, strlen(spf), cpf);
            if (cid[0]) noteSeen(cid, cnm, cpf, SEEN_SEARCH, (uint32_t)udp.remoteIP(), pairedId[0] && strcmp(cid, pairedId) != 0);
            char a[128];
            int an = snprintf(a, sizeof(a), "%s %s %s %s %s %s", EP_DISCOVER_REPLY, machineName, FW_VERSION, chipId,
                              deviceBusy() ? "busy" : "free", pairedId[0] ? pairedId : "-");
            udp.beginPacket(udp.remoteIP(), udp.remotePort());
            udp.write((const uint8_t *)a, an);
            udp.endPacket();
        } else if (strncmp(q, EP_DISCOVER_REPLY " ", strlen(EP_DISCOVER_REPLY) + 1) == 0) {
            Peer pe = {};
            if (sscanf(q + strlen(EP_DISCOVER_REPLY) + 1, "%24s %11s %7s %7s %24s", pe.name, pe.ver, pe.chip, pe.state, pe.pair) >= 3 &&
                strcmp(pe.chip, chipId) != 0) {
                pe.ip = (uint32_t)udp.remoteIP();
                pe.ms = millis() | 1;
                int slot = 0;
                for (int i = 0; i < 8; i++) {
                    if (strcmp(peers[i].chip, pe.chip) == 0) { slot = i; break; }
                    if (peers[i].ms < peers[slot].ms) slot = i;
                }
                peers[slot] = pe;
            }
        }
    }
    /* ask the other boards every 15 s (for the list on the page) */
    if (WiFi.status() == WL_CONNECTED && millis() - lastPeerQueryMs > 15000) {
        lastPeerQueryMs = millis();
        udp.beginPacket(IPAddress(255, 255, 255, 255), EP_UDP_PORT);
        udp.write((const uint8_t *)EP_DISCOVER_QUERY, strlen(EP_DISCOVER_QUERY));
        udp.endPacket();
    }
    pollPendingPair();
    if (apOn) dns.processNextRequest();
    web.handleClient();
}
#endif

/* ------------ setup / loop ------------ */
static void commTask(void *);
static void commLoop();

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
    ep_parser_init(&parsers[LINK_USB]);
    ep_parser_init(&parsers[LINK_TCP]);
    applyEnable();

    loadIdentity();
#if WIFI_ENABLE
    /* Safety net: if the last restart was a crash or a power dip, start without Wi-Fi this
     * time, so the board never restarts in a loop (USB keeps working). Power it off and on
     * to try Wi-Fi again. */
    esp_reset_reason_t rr = esp_reset_reason();
    wifiSafeMode = rr == ESP_RST_BROWNOUT || rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT ||
                   rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT;
    if (!wifiSafeMode) setupWifi();     /* Wi-Fi first: its start-up work runs on core 0 */
#endif

    /* The pulse timer interrupt is installed from a task pinned to core 1, so it runs there.
     * Core 0 is left to Wi-Fi: Wi-Fi interrupts on the same core as a 200 kHz interrupt
     * can starve it and trip the interrupt watchdog (restart loop seen in 0.7.0-0.7.2). */
    xTaskCreatePinnedToCore(startPulseTimer, "pulse", 4096, NULL, configMAX_PRIORITIES - 1, NULL, 1);

    /* Communication, homing, MPG, web page and status run in their own task on core 0.
     * Core 1 is left to the pulse interrupt alone (see the header). */
    xTaskCreatePinnedToCore(commTask, "comm", 8192, NULL, 5, NULL, 0);
}

/* the Arduino loop (core 1) has nothing to do: everything runs in commTask on core 0 */
void loop()
{
    vTaskDelay(1000);
}

static void commTask(void *)
{
    for (;;) {
        commLoop();
        vTaskDelay(1);      /* 1 ms: lets Wi-Fi, TCP/IP and the idle task run on core 0 */
    }
}

static void commLoop()
{
    while (Serial.available()) {
        ep_push(&parsers[LINK_USB], (uint8_t)Serial.read());
        int r;
        while ((r = ep_poll(&parsers[LINK_USB])) != 0) {
            if (r == 1) handleFrame(LINK_USB);
            else if (activeLink == LINK_USB) pendingFlags |= EPF_CRC_ERR;
        }
    }
#if WIFI_ENABLE
    if (!wifiSafeMode) pollWifi();
#endif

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
