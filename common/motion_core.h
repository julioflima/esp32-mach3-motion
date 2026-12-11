/*
 * motion_core.h — gerador de pulsos step/dir por fatias de tempo (1 a 6 eixos).
 *
 * O PC manda "fatias": quantos passos cada eixo deve dar em sliceUs
 * microssegundos (padrão 1000 us = 1 kernel tick do Mach3).
 * Uma interrupção de timer a MC_TICK_HZ chama mc_tick(); dentro de cada fatia
 * os passos são distribuídos por DDA (Bresenham) centrado, de modo que:
 *   - o pulso de STEP dura exatamente 1 tick (10 us a 100 kHz);
 *   - nunca há dois passos seguidos (máx. ticksPorFatia/2 - 1 passos/fatia,
 *     ou seja 49 kHz por eixo com fatia de 1 ms);
 *   - o 1º passo da fatia ocorre >= 1 tick depois da troca de DIR e o
 *     último termina >= 1 tick antes da próxima troca (setup/hold de DIR).
 * Passos que excedem o limite da fatia são carregados para a próxima.
 *
 * Código C puro, sem dependência de hardware: o firmware só escreve os GPIOs
 * com as máscaras devolvidas, e o teste no PC roda o mesmo código.
 */
#ifndef MOTION_CORE_H
#define MOTION_CORE_H

#include <stdint.h>
#include <string.h>

#ifndef MC_ISR_ATTR
#define MC_ISR_ATTR
#endif

#define MC_AXES     6               /* máximo de eixos (Mach3 tem 6) */
#define MC_RING     1024            /* fatias no buffer (1024 ms com fatia de 1 ms) */
#define MC_TICK_HZ  100000UL        /* frequência da interrupção */

typedef struct { int16_t d[MC_AXES]; } mc_slice;

typedef struct {
    mc_slice ring[MC_RING];
    volatile uint16_t head;          /* escrito só pelo loop principal */
    volatile uint16_t tail;          /* escrito só pela ISR            */

    volatile int32_t pos[MC_AXES];   /* posição real em passos         */
    volatile uint8_t enabled;
    volatile uint8_t estop;
    volatile uint8_t active;         /* executando uma fatia           */
    volatile uint16_t underruns;     /* buffer esvaziou com fatia pendente de chegar */
    volatile uint8_t  flushReq;      /* pedido de limpeza (feito pela ISR) */
    volatile uint32_t wdTicks;       /* ticks desde o último quadro válido */
    uint32_t wdLimit;                /* 0 = watchdog desligado             */
    volatile uint8_t  wdTripped;     /* 1 = E-stop causado pelo watchdog   */

    uint16_t ticksPerSlice;
    uint16_t tickInSlice;
    int16_t  cur[MC_AXES];
    int32_t  carry[MC_AXES];
    uint16_t acc[MC_AXES];
    uint8_t  dirMask;                /* bit=1 -> sentido negativo */
    uint8_t  axes;                   /* eixos em uso (1..MC_AXES)  */
    uint8_t  wasRunning;
} mc_state;

static inline void mc_init(mc_state *s, uint32_t sliceUs, uint8_t axes)
{
    memset((void *)s, 0, sizeof(*s));
    s->axes = (axes < 1) ? 1 : (axes > MC_AXES ? MC_AXES : axes);
    s->ticksPerSlice = (uint16_t)((MC_TICK_HZ * sliceUs) / 1000000UL);
    if (s->ticksPerSlice < 4) s->ticksPerSlice = 4;
}

static inline uint16_t mc_free(const mc_state *s)
{
    uint16_t used = (uint16_t)((s->head - s->tail) & (MC_RING - 1));
    return (uint16_t)(MC_RING - 1 - used);
}

/* Produtor (loop principal): d[] tem s->axes valores. Retorna 0 se não couber. */
static inline int mc_push(mc_state *s, const int16_t *d)
{
    if (mc_free(s) == 0) return 0;
    uint16_t h = s->head;
    for (int a = 0; a < MC_AXES; a++) s->ring[h].d[a] = (a < s->axes) ? d[a] : 0;
    s->head = (uint16_t)((h + 1) & (MC_RING - 1));
    return 1;
}

/* Chamar a cada quadro válido recebido do PC. */
static inline void mc_feed_watchdog(mc_state *s) { s->wdTicks = 0; }

static inline void mc_set_watchdog_ms(mc_state *s, uint32_t ms)
{
    s->wdLimit = (uint32_t)((MC_TICK_HZ / 1000UL) * ms);
}

/* Chamada a cada tick do timer. Devolve em *stepMask os pinos STEP que
 * devem ficar em nível alto neste tick (todos os outros em baixo) e em
 * *dirMask o nível lógico de DIR (bit=1 -> negativo). */
static inline MC_ISR_ATTR void mc_tick(mc_state *s, uint8_t *stepMask, uint8_t *dirMask)
{
    uint8_t steps = 0;

    /* Watchdog dentro da própria interrupção: mesmo que o loop principal
     * trave, nenhum pulso novo sai depois que o PC fica mudo. */
    if (s->enabled && !s->estop && s->wdLimit && ++s->wdTicks > s->wdLimit) {
        s->estop = 1;
        s->flushReq = 1;
        s->wdTripped = 1;
    }

    if (s->flushReq) {
        s->tail = s->head;
        s->active = 0;
        for (int a = 0; a < MC_AXES; a++) s->carry[a] = 0;
        s->flushReq = 0;
        s->wasRunning = 0;
    }

    if (!s->enabled || s->estop) {
        s->active = 0;
        *stepMask = 0;
        *dirMask = s->dirMask;
        return;
    }

    if (!s->active) {
        if (s->head == s->tail) {
            /* sem dados: se ainda há passos carregados, executa fatia "vazia" */
            int pend = 0;
            for (int a = 0; a < s->axes; a++) pend |= (s->carry[a] != 0);
            if (!pend) {
                if (s->wasRunning) { s->underruns++; s->wasRunning = 0; }
                *stepMask = 0;
                *dirMask = s->dirMask;
                return;
            }
        }
        int fromRing = (s->head != s->tail);
        int16_t maxd = (int16_t)(s->ticksPerSlice / 2 - 1);
        for (int a = 0; a < s->axes; a++) {
            int32_t v = s->carry[a] + (fromRing ? s->ring[s->tail].d[a] : 0);
            int32_t c = v;
            if (c >  maxd) c =  maxd;
            if (c < -maxd) c = -maxd;
            s->carry[a] = v - c;
            s->cur[a] = (int16_t)c;
            s->acc[a] = (uint16_t)(s->ticksPerSlice / 2);
            if (c < 0) s->dirMask |= (uint8_t)(1u << a);
            else if (c > 0) s->dirMask &= (uint8_t)~(1u << a);
        }
        if (fromRing) s->tail = (uint16_t)((s->tail + 1) & (MC_RING - 1));
        s->tickInSlice = 0;
        s->active = 1;
        s->wasRunning = 1;
    }

    for (int a = 0; a < s->axes; a++) {
        int16_t c = s->cur[a];
        if (!c) continue;
        uint16_t m = (uint16_t)(c < 0 ? -c : c);
        s->acc[a] = (uint16_t)(s->acc[a] + m);
        if (s->acc[a] >= s->ticksPerSlice) {
            s->acc[a] = (uint16_t)(s->acc[a] - s->ticksPerSlice);
            steps |= (uint8_t)(1u << a);
            s->pos[a] += (c < 0) ? -1 : 1;
        }
    }

    if (++s->tickInSlice >= s->ticksPerSlice) s->active = 0;

    *stepMask = steps;
    *dirMask = s->dirMask;
}

#endif /* MOTION_CORE_H */
