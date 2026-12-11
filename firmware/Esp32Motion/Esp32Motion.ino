/*
 * Esp32Motion.ino — Firmware ESP32 para o plugin Mach3 "ESP32 Motion"
 * 2 motores, saídas STEP + DIR (e ENABLE opcional), ligação USB serial.
 *
 * Placa: ESP32 DevKit (ESP32-WROOM-32)  |  Arduino IDE, core "esp32" 3.x
 * Copie a pasta "common" para dentro desta pasta do sketch OU deixe como está
 * (os #include abaixo usam caminho relativo ../../common).
 *
 * Pinagem (todas < GPIO32 para escrita direta e rápida no registrador):
 *   X STEP = GPIO25   X DIR = GPIO26
 *   Y STEP = GPIO18   Y DIR = GPIO19
 *   ENABLE = GPIO23   (opcional; ativo em nível baixo por padrão)
 *   LED    = GPIO2    (aceso = habilitado, piscando = E-stop)
 */

#include <Arduino.h>
#include "soc/gpio_reg.h"
#include "soc/gpio_struct.h"

#define MC_ISR_ATTR IRAM_ATTR
#include "esp_proto.h"
#include "motion_core.h"

/* ------------ configuração ------------ */
#define BAUD        921600
#define PIN_X_STEP  25
#define PIN_X_DIR   26
#define PIN_Y_STEP  18
#define PIN_Y_DIR   19
#define PIN_ENABLE  23
#define PIN_LED     2
#define LINK_TIMEOUT_MS 1000   /* sem pacotes do PC por esse tempo -> para tudo */

static const uint32_t STEP_PINS[MC_AXES] = { PIN_X_STEP, PIN_Y_STEP };
static const uint32_t DIR_PINS[MC_AXES]  = { PIN_X_DIR,  PIN_Y_DIR  };

/* ------------ estado ------------ */
static mc_state mc;
static ep_parser parser;
static hw_timer_t *timer = nullptr;

static volatile uint8_t stepInv = 0, dirInv = 0, enInv = 1; /* enInv=1: ENABLE ativo em 0 */
static volatile uint32_t stepAllMask = 0;
static volatile uint32_t dirBit[MC_AXES], stepBit[MC_AXES];

static uint8_t lastSeq = 0;
static uint8_t pendingFlags = 0;
static uint32_t lastRxMs = 0, lastStatusMs = 0;

/* ------------ ISR: 100 kHz ------------ */
void IRAM_ATTR onTimer()
{
    uint8_t steps, dirs;
    mc_tick(&mc, &steps, &dirs);

    steps ^= stepInv;
    dirs  ^= dirInv;

    uint32_t set = 0, clr = 0;
    for (int a = 0; a < MC_AXES; a++) {
        if (steps & (1u << a)) set |= stepBit[a]; else clr |= stepBit[a];
        if (dirs  & (1u << a)) set |= dirBit[a];  else clr |= dirBit[a];
    }
    GPIO.out_w1tc = clr;
    GPIO.out_w1ts = set;
}

/* ------------ helpers ------------ */
static void applyEnable()
{
    bool on = mc.enabled && !mc.estop;
    digitalWrite(PIN_ENABLE, (on ^ enInv) ? HIGH : LOW);
}

static void sendStatus()
{
    uint8_t p[EP_STATUS_LEN], f[EP_STATUS_LEN + 4];
    uint8_t flags = pendingFlags;
    if (mc.estop)   flags |= EPF_ESTOP;
    if (mc.enabled) flags |= EPF_ENABLED;
    if (mc.active || mc.head != mc.tail) flags |= EPF_MOVING;
    ep_put16(p + 0, mc_free(&mc));
    p[2] = lastSeq;
    p[3] = flags;
    ep_put32(p + 4, (uint32_t)mc.pos[0]);
    ep_put32(p + 8, (uint32_t)mc.pos[1]);
    ep_put16(p + 12, mc.underruns);
    int n = ep_build(f, EP_STATUS_REPLY, p, EP_STATUS_LEN);
    Serial.write(f, n);
    pendingFlags = 0;
    lastStatusMs = millis();
}

static void doEstop()
{
    mc.estop = 1;
    mc.flushReq = 1;
    applyEnable();
}

static void handleFrame()
{
    const uint8_t *b = parser.buf;
    lastRxMs = millis();

    switch (parser.type) {
    case EP_MOVE: {
        if (parser.len < 2) break;
        uint8_t seq = b[0], n = b[1];
        if (parser.len < 2 + 4 * n) break;
        if (mc_free(&mc) < n || mc.estop) {      /* plugin deve respeitar o espaço livre */
            pendingFlags |= EPF_OVERFLOW;
        } else {
            for (int i = 0; i < n; i++) {
                const uint8_t *q = b + 2 + 4 * i;
                mc_push(&mc, (int16_t)ep_get16(q), (int16_t)ep_get16(q + 2));
            }
            lastSeq = seq;
        }
        sendStatus();                             /* resposta = confirmação + crédito */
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
            if (b[0]) { mc.flushReq = 1; mc.estop = 0; mc.enabled = 1; }
            else      { mc.enabled = 0; mc.flushReq = 1; }
            applyEnable();
        }
        sendStatus();
        break;
    case EP_CONFIG:
        if (parser.len >= 5) {
            stepInv = b[0];
            dirInv  = b[1];
            enInv   = b[2];
            uint16_t us = ep_get16(b + 3);
            if (us >= 100 && us <= 10000 && !mc.active && mc.head == mc.tail)
                mc.ticksPerSlice = (uint16_t)((MC_TICK_HZ * us) / 1000000UL);
            applyEnable();
        }
        sendStatus();
        break;
    case EP_SETPOS:
        if (parser.len >= 8 && !mc.active && mc.head == mc.tail) {
            mc.pos[0] = (int32_t)ep_get32(b);
            mc.pos[1] = (int32_t)ep_get32(b + 4);
        }
        sendStatus();
        break;
    }
}

/* ------------ setup / loop ------------ */
void setup()
{
    Serial.setRxBufferSize(4096);
    Serial.begin(BAUD);

    for (int a = 0; a < MC_AXES; a++) {
        pinMode(STEP_PINS[a], OUTPUT);
        pinMode(DIR_PINS[a], OUTPUT);
        stepBit[a] = 1UL << STEP_PINS[a];
        dirBit[a]  = 1UL << DIR_PINS[a];
    }
    pinMode(PIN_ENABLE, OUTPUT);
    pinMode(PIN_LED, OUTPUT);

    mc_init(&mc, EP_DEFAULT_SLICE_US);
    ep_parser_init(&parser);
    applyEnable();

    timer = timerBegin(1000000);                 /* 1 MHz base */
    timerAttachInterrupt(timer, &onTimer);
    timerAlarm(timer, 1000000UL / MC_TICK_HZ, true, 0);  /* 10 us */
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

    /* perda de comunicação com movimento em andamento -> E-stop */
    if (mc.enabled && !mc.estop && (now - lastRxMs) > LINK_TIMEOUT_MS) doEstop();

    /* status periódico (posição para os DROs do Mach3) */
    if (now - lastStatusMs > 50) sendStatus();

    /* LED */
    if (mc.estop) digitalWrite(PIN_LED, (now / 200) & 1);
    else          digitalWrite(PIN_LED, mc.enabled ? HIGH : LOW);
}
