/*
 * Esp32Motion.ino — Firmware ESP32 para o plugin Mach3 "ESP32 Motion"
 * N motores (1 a 6), saídas STEP + DIR (e ENABLE opcional), ligação USB serial.
 *
 * Placa: ESP32 DevKit (ESP32-WROOM-32)  |  Arduino IDE, pacote "esp32" 3.x ou mais novo (compilado na 4.0.0)
 *
 * >>> Para mudar o número de motores, edite só NUM_MOTORS abaixo. <<<
 * O plugin pergunta ao ESP32 quantos motores ele tem e se ajusta sozinho
 * (e usa no máximo o que estiver em "Motores=" no Esp32Motion.ini).
 *
 * Segurança de comunicação:
 *  - watchdog DENTRO da interrupção: 150 ms sem quadro válido do PC -> E-stop;
 *  - cada pacote de movimento tem número de sequência: se faltar um -> E-stop;
 *  - em E-stop nenhum pulso novo começa; um pulso já iniciado só termina
 *    (volta ao nível de repouso), sem borda extra; ENABLE é desligado;
 *  - E-stop fica travado até o Mach3 mandar ENABLE (botão RESET).
 */

#include <Arduino.h>
#include "soc/gpio_struct.h"

#define MC_ISR_ATTR IRAM_ATTR
#include "esp_proto.h"
#include "motion_core.h"

/* ------------ configuração ------------ */
#define NUM_MOTORS  2          /* 1 a 6 */

/*                        STEP  DIR      eixo sugerido no Mach3            */
static const uint8_t PINS[6][2] = {
                        { 25,   26 },  /* motor 1  (X)                       */
                        { 18,   19 },  /* motor 2  (Y)                       */
                        { 27,   14 },  /* motor 3  (Z)                       */
                        { 16,   17 },  /* motor 4  (A)  * não use em WROVER   */
                        { 32,   33 },  /* motor 5  (B)                       */
                        { 21,   22 },  /* motor 6  (C)                       */
};
#define PIN_ENABLE  23         /* comum a todos os drivers; ativo em 0 por padrão */
#define PIN_LED     2
#define BAUD        921600

/* ------------ estado ------------ */
static mc_state mc;
static ep_parser parser;
static hw_timer_t *timer = nullptr;

static volatile uint8_t stepInv = 0, dirInv = 0, enInv = 1;
/* máscaras por banco de GPIO: [0] = GPIO0..31 (out), [1] = GPIO32..39 (out1) */
static uint32_t stepBit[MC_AXES][2], dirBit[MC_AXES][2];

static uint8_t lastSeq = 0;
static bool    seqSynced = false;      /* false = aceita qualquer seq (logo após ENABLE) */
static uint8_t estopReason = 0;        /* EPF_WATCHDOG / EPF_SEQ_ERR, fica até o ENABLE */
static uint32_t enableBit = 1UL << PIN_ENABLE;
static uint8_t pendingFlags = 0;
static uint32_t lastRxMs = 0, lastStatusMs = 0;

static void pinMasks(uint8_t pin, uint32_t m[2])
{
    m[0] = (pin < 32) ? (1UL << pin) : 0;
    m[1] = (pin >= 32) ? (1UL << (pin - 32)) : 0;
}

/* ------------ ISR: 100 kHz ------------ */
void IRAM_ATTR onTimer()
{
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
    /* Em E-stop o ENABLE é desligado aqui mesmo, sem esperar o loop. */
    if (mc.estop) { if (enInv) set0 |= enableBit; else clr0 |= enableBit; }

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

static void sendStatus()
{
    uint8_t p[EP_STATUS_LEN(MC_AXES)], f[EP_STATUS_LEN(MC_AXES) + 4];
    uint8_t flags = pendingFlags | estopReason;
    if (mc.wdTripped) flags |= EPF_WATCHDOG;
    if (mc.estop)   flags |= EPF_ESTOP;
    if (mc.enabled) flags |= EPF_ENABLED;
    if (mc.active || mc.head != mc.tail) flags |= EPF_MOVING;
    ep_put16(p + 0, mc_free(&mc));
    p[2] = lastSeq;
    p[3] = flags;
    ep_put16(p + 4, mc.underruns);
    p[6] = NUM_MOTORS;
    for (int a = 0; a < NUM_MOTORS; a++) ep_put32(p + EP_STATUS_HDR + 4 * a, (uint32_t)mc.pos[a]);
    int n = ep_build(f, EP_STATUS_REPLY, p, EP_STATUS_LEN(NUM_MOTORS));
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

static bool idle() { return !mc.active && mc.head == mc.tail; }

static void handleFrame()
{
    const uint8_t *b = parser.buf;
    lastRxMs = millis();
    mc_feed_watchdog(&mc);               /* qualquer quadro válido alimenta o watchdog */

    switch (parser.type) {
    case EP_MOVE: {
        if (parser.len < 3) break;
        uint8_t seq = b[0], n = b[1], ax = b[2];
        if (ax < 1 || ax > MC_AXES || parser.len < 3 + 2 * n * ax) break;
        if (!mc.estop && mc.enabled && seqSynced && seq != (uint8_t)(lastSeq + 1)) {
            /* faltou um pacote de movimento: posição já não é confiável -> para tudo */
            estopReason |= EPF_SEQ_ERR;
            doEstop();
        } else if (mc_free(&mc) < n || mc.estop) {
            pendingFlags |= EPF_OVERFLOW;    /* o plugin deve respeitar o espaço livre */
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
        sendStatus();                          /* resposta = confirmação + crédito */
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
        /* níveis de STEP/DIR/ENABLE só mudam com os motores desabilitados,
         * para a troca de nível nunca virar uma borda (= passo) no driver */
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
    }
}

/* ------------ setup / loop ------------ */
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
    pinMode(PIN_ENABLE, OUTPUT);
    pinMode(PIN_LED, OUTPUT);

    mc_init(&mc, EP_DEFAULT_SLICE_US, NUM_MOTORS);
    mc_set_watchdog_ms(&mc, EP_WATCHDOG_MS);
    ep_parser_init(&parser);
    applyEnable();

    timer = timerBegin(1000000);                          /* base de 1 MHz */
    timerAttachInterrupt(timer, &onTimer);
    timerAlarm(timer, 1000000UL / MC_TICK_HZ, true, 0);   /* a cada 10 us */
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

    /* E-stop disparado pelo watchdog na interrupção: mantém o pino ENABLE coerente */
    if (mc.estop) applyEnable();

    /* status periódico (posição para os DROs do Mach3) */
    if (now - lastStatusMs > 50) sendStatus();

    /* LED: aceso = habilitado, piscando = E-stop */
    if (mc.estop) digitalWrite(PIN_LED, (now / 200) & 1);
    else          digitalWrite(PIN_LED, mc.enabled ? HIGH : LOW);
}
