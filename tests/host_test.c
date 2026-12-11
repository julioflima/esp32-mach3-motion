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
static void run_and_check(const char *name, long long expect[2])
{
    uint8_t prevStep = 0, prevDir = s.dirMask;
    int sinceDirChange[MC_AXES] = { 1000, 1000 };
    int sinceStep[MC_AXES] = { 1000, 1000 };
    long long count[2] = { 0, 0 };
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
        idle = (!s.active && s.head == s.tail && s.carry[0] == 0 && s.carry[1] == 0) ? idle + 1 : 0;
    }
    for (int a = 0; a < 2; a++) {
        CHECK(count[a] == expect[a], "%s: eixo %d contou %lld passos, esperado %lld", name, a, count[a], expect[a]);
        CHECK(s.pos[a] == expect[a], "%s: pos[%d]=%d esperado %lld", name, a, (int)s.pos[a], expect[a]);
    }
    printf("ok  %-38s X=%lld Y=%lld (%ld ticks)\n", name, count[0], count[1], ticks);
}

static void reset(void) { mc_init(&s, EP_DEFAULT_SLICE_US); s.enabled = 1; }

int main(void)
{
    /* 1. passos simples, com inversões de sentido a cada fatia */
    reset();
    long long e1[2] = { 0, 0 };
    for (int i = 0; i < 500; i++) {
        int16_t dx = (int16_t)((i % 2) ? -137 : 151), dy = (int16_t)(i % 7 - 3);
        mc_push(&s, dx, dy); e1[0] += dx; e1[1] += dy;
    }
    run_and_check("inversao de sentido a cada fatia", e1);

    /* 2. velocidade máxima e acima do máximo (excesso vai para o carry) */
    reset();
    long long e2[2] = { 0, 0 };
    for (int i = 0; i < 200; i++) { mc_push(&s, 199, -250); e2[0] += 199; e2[1] -= 250; }
    run_and_check("velocidade maxima + excesso (carry)", e2);

    /* 3. aleatório */
    reset(); srand(1);
    long long e3[2] = { 0, 0 };
    for (int i = 0; i < 1000; i++) {
        int16_t dx = (int16_t)(rand() % 399 - 199), dy = (int16_t)(rand() % 399 - 199);
        mc_push(&s, dx, dy); e3[0] += dx; e3[1] += dy;
    }
    run_and_check("aleatorio 1000 fatias", e3);

    /* 4. buffer cheio */
    reset();
    int pushed = 0;
    while (mc_push(&s, 1, 1)) pushed++;
    CHECK(pushed == MC_RING - 1, "buffer aceitou %d, esperado %d", pushed, MC_RING - 1);
    CHECK(mc_free(&s) == 0, "free deveria ser 0");
    printf("ok  buffer cheio = %d fatias\n", pushed);

    /* 5. E-stop para na hora */
    reset();
    for (int i = 0; i < 100; i++) mc_push(&s, 100, 100);
    for (int i = 0; i < 1000; i++) { uint8_t a, b; mc_tick(&s, &a, &b); }
    s.estop = 1; s.flushReq = 1;
    int32_t p0 = s.pos[0];
    for (int i = 0; i < 100000; i++) { uint8_t a, b; mc_tick(&s, &a, &b); CHECK(a == 0, "STEP apos E-stop"); if (a) break; }
    CHECK(s.pos[0] == p0 && s.head == s.tail, "E-stop nao parou/limpou");
    printf("ok  E-stop para e limpa o buffer (parou em %d passos)\n", (int)p0);

    /* 6. protocolo: montar e ler quadros, inclusive com lixo e CRC errado */
    {
        uint8_t pay[2 + 4 * EP_MAX_SLICES], f[EP_MAX_FRAME], stream[1024];
        pay[0] = 7; pay[1] = EP_MAX_SLICES;
        for (int i = 0; i < EP_MAX_SLICES; i++) { ep_put16(pay + 2 + 4 * i, (uint16_t)(int16_t)(i - 20)); ep_put16(pay + 4 + 4 * i, (uint16_t)(int16_t)(-i)); }
        int n = ep_build(f, EP_MOVE, pay, (uint8_t)(2 + 4 * EP_MAX_SLICES));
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
                CHECK(p.type == EP_MOVE && p.buf[0] == 7 && p.buf[1] == EP_MAX_SLICES, "conteudo do quadro");
                CHECK((int16_t)ep_get16(p.buf + 2 + 4 * 5) == -15 && (int16_t)ep_get16(p.buf + 4 + 4 * 5) == -5, "valores do quadro");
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
