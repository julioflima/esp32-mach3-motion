/* host_test.c — testa no PC o mesmo gerador de pulsos e protocolo usados no ESP32.
 * gcc -O2 -Wall -o host_test tests/host_test.c && ./host_test */
#include <stdio.h>
#include <stdlib.h>
#include "../common/esp_proto.h"
#include "../common/motion_core.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FALHA: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static mc_state s;

/* Roda a ISR até esvaziar; confere regras de temporização dos pulsos. */
static void run_and_check(const char *name, long long *expect)
{
    uint8_t prevStep = 0, prevDir = s.dirMask;
    int sinceDirChange[MC_AXES], sinceStep[MC_AXES];
    long long count[MC_AXES] = { 0 };
    for (int a = 0; a < MC_AXES; a++) sinceDirChange[a] = sinceStep[a] = 1000;
    long ticks = 0;
    int idle = 0;
    while (idle < 10 && ticks < 50000000L) {
        uint8_t st, dr;
        mc_tick(&s, &st, &dr);
        ticks++;
        for (int a = 0; a < MC_AXES; a++) {
            uint8_t b = (uint8_t)(1u << a);
            if ((dr ^ prevDir) & b) {
                CHECK(!(prevStep & b), "%s: DIR mudou com STEP alto (eixo %d)", name, a);
                sinceDirChange[a] = 0;
            } else sinceDirChange[a]++;
            if (st & b) {
                CHECK(!(prevStep & b), "%s: dois ticks seguidos de STEP (eixo %d)", name, a);
                CHECK(sinceDirChange[a] >= 1, "%s: STEP sem setup de DIR (eixo %d)", name, a);
                count[a] += (dr & b) ? -1 : 1;
                sinceStep[a] = 0;
            } else sinceStep[a]++;
        }
        prevStep = st; prevDir = dr;
        int pend = 0; for (int a = 0; a < s.axes; a++) pend |= (s.carry[a] != 0);
        idle = (!s.active && s.head == s.tail && !pend) ? idle + 1 : 0;
    }
    for (int a = 0; a < s.axes; a++) {
        CHECK(count[a] == expect[a], "%s: eixo %d contou %lld passos, esperado %lld", name, a, count[a], expect[a]);
        CHECK(s.pos[a] == expect[a], "%s: pos[%d]=%d esperado %lld", name, a, (int)s.pos[a], expect[a]);
    }
    printf("ok  %-38s", name);
    for (int a = 0; a < s.axes; a++) printf(" %c=%lld", "XYZABC"[a], count[a]);
    printf(" (%ld ticks)\n", ticks);
}

static void reset_n(int n) { mc_init(&s, EP_DEFAULT_SLICE_US, (uint8_t)n); s.enabled = 1; }
static void reset(void) { reset_n(2); }
static int push2(int16_t dx, int16_t dy) { int16_t d[MC_AXES] = { dx, dy }; return mc_push(&s, d); }

int main(void)
{
    /* 1. passos simples, com inversões de sentido a cada fatia */
    reset();
    long long e1[2] = { 0, 0 };
    for (int i = 0; i < 500; i++) {
        int16_t dx = (int16_t)((i % 2) ? -137 : 151), dy = (int16_t)(i % 7 - 3);
        push2(dx, dy); e1[0] += dx; e1[1] += dy;
    }
    run_and_check("inversao de sentido a cada fatia", e1);

    /* 2. velocidade máxima e acima do máximo (excesso vai para o carry) */
    reset();
    long long e2[2] = { 0, 0 };
    for (int i = 0; i < 200; i++) { push2(199, -250); e2[0] += 199; e2[1] -= 250; }
    run_and_check("velocidade maxima + excesso (carry)", e2);

    /* 3. aleatório */
    reset(); srand(1);
    long long e3[2] = { 0, 0 };
    for (int i = 0; i < 1000; i++) {
        int16_t dx = (int16_t)(rand() % 399 - 199), dy = (int16_t)(rand() % 399 - 199);
        push2(dx, dy); e3[0] += dx; e3[1] += dy;
    }
    run_and_check("aleatorio 1000 fatias", e3);

    /* 3b. seis motores, aleatório, um deles parado */
    reset_n(6); srand(2);
    long long e6[MC_AXES] = { 0 };
    for (int i = 0; i < 800; i++) {
        int16_t d[MC_AXES];
        for (int a = 0; a < 6; a++) { d[a] = (a == 4) ? 0 : (int16_t)(rand() % 399 - 199); e6[a] += d[a]; }
        mc_push(&s, d);
    }
    run_and_check("6 motores aleatorio", e6);

    /* 4. buffer cheio */
    reset();
    int pushed = 0;
    while (push2(1, 1)) pushed++;
    CHECK(pushed == MC_RING - 1, "buffer aceitou %d, esperado %d", pushed, MC_RING - 1);
    CHECK(mc_free(&s) == 0, "free deveria ser 0");
    printf("ok  buffer cheio = %d fatias\n", pushed);

    /* 5. E-stop para na hora */
    reset();
    for (int i = 0; i < 100; i++) push2(100, 100);
    for (int i = 0; i < 1000; i++) { uint8_t a, b; mc_tick(&s, &a, &b); }
    s.estop = 1; s.flushReq = 1;
    int32_t p0 = s.pos[0];
    for (int i = 0; i < 100000; i++) { uint8_t a, b; mc_tick(&s, &a, &b); CHECK(a == 0, "STEP apos E-stop"); if (a) break; }
    CHECK(s.pos[0] == p0 && s.head == s.tail, "E-stop nao parou/limpou");
    printf("ok  E-stop para e limpa o buffer (parou em %d passos)\n", (int)p0);

    /* 5b. watchdog: PC fica mudo no meio do movimento -> nenhuma borda nova */
    {
        reset();
        mc_set_watchdog_ms(&s, EP_WATCHDOG_MS);
        for (int i = 0; i < 500; i++) push2(150, -150);
        long t = 0, lastRise = -1, trip = -1;
        uint8_t prev = 0, st, dr, prevDir = 0;
        int risesAfter = 0, dirChangesAfter = 0;
        while (t < 400000) {                      /* 4 s, o PC nunca alimenta o watchdog */
            mc_tick(&s, &st, &dr);
            if ((st & ~prev) & 3) { lastRise = t; if (trip >= 0) risesAfter++; }
            if (trip >= 0 && dr != prevDir) dirChangesAfter++;
            if (trip < 0 && s.estop) trip = t;
            prev = st; prevDir = dr; t++;
        }
        long expectTrip = (long)(MC_TICK_HZ / 1000) * EP_WATCHDOG_MS;
        CHECK(trip >= expectTrip && trip <= expectTrip + 2, "watchdog disparou no tick %ld, esperado ~%ld", trip, expectTrip);
        CHECK(s.wdTripped == 1, "wdTripped nao marcado");
        CHECK(risesAfter == 0, "%d bordas de STEP depois do watchdog", risesAfter);
        CHECK(dirChangesAfter == 0, "DIR mudou depois do watchdog");
        CHECK(prev == 0, "STEP ficou ativo depois do watchdog");
        CHECK(s.head == s.tail, "buffer nao foi limpo");
        printf("ok  watchdog: E-stop em %.1f ms, 0 bordas depois (ultima borda %ld ticks antes)\n",
               trip / (MC_TICK_HZ / 1000.0), trip - lastRise);

        /* com o PC falando (alimentando a cada 20 ms), não dispara */
        reset();
        mc_set_watchdog_ms(&s, EP_WATCHDOG_MS);
        for (int i = 0; i < 300; i++) push2(50, 50);
        for (long k = 0; k < 200000; k++) { uint8_t a, b; if (k % 2000 == 0) mc_feed_watchdog(&s); mc_tick(&s, &a, &b); }
        CHECK(!s.estop, "watchdog disparou com o PC comunicando");
        printf("ok  watchdog nao dispara com o PC comunicando a cada 20 ms\n");
    }

    /* 6. protocolo: montar e ler quadros, inclusive com lixo e CRC errado */
    {
        const int AX = 3, NS = EP_SLICES_PER_PACKET(3);
        uint8_t pay[EP_MAX_PAYLOAD], f[EP_MAX_FRAME], stream[1024];
        pay[0] = 7; pay[1] = (uint8_t)NS; pay[2] = (uint8_t)AX;
        for (int i = 0; i < NS; i++) for (int a = 0; a < AX; a++)
            ep_put16(pay + 3 + 2 * (i * AX + a), (uint16_t)(int16_t)((a + 1) * (i - 20)));
        int n = ep_build(f, EP_MOVE, pay, (uint8_t)(3 + 2 * NS * AX));
        int k = 0;
        stream[k++] = 0x00; stream[k++] = EP_SYNC; stream[k++] = 0x13;         /* lixo */
        memcpy(stream + k, f, n); k += n;
        memcpy(stream + k, f, n); stream[k + n - 1] ^= 0xFF; k += n;           /* CRC errado */
        memcpy(stream + k, f, n); k += n;
        ep_parser p; ep_parser_init(&p);
        int good = 0, bad = 0;
        for (int i = 0; i < k; i++) {
            ep_push(&p, stream[i]);
            int r;
            while ((r = ep_poll(&p)) != 0) {
            if (r == 1) {
                good++;
                CHECK(p.type == EP_MOVE && p.buf[0] == 7 && p.buf[1] == NS && p.buf[2] == AX, "conteudo do quadro");
                CHECK((int16_t)ep_get16(p.buf + 3 + 2 * (5 * AX + 2)) == -45, "valores do quadro");
            } else if (r < 0) bad++;
            }
        }
        CHECK(good == 2, "quadros validos = %d, esperado 2", good);
        CHECK(bad >= 1, "CRC errado nao detectado");
        printf("ok  protocolo: %d quadros validos, %d com CRC errado detectados (quadro de %d bytes)\n", good, bad, n);
    }

    printf(fails ? "\n%d FALHA(S)\n" : "\nTODOS OS TESTES PASSARAM\n", fails);
    return fails ? 1 : 0;
}
