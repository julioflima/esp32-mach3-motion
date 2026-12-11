/*
 * motion_core.h - time-slice step/dir pulse generator (1 to 6 axes).
 *
 * The PC sends "slices": how many steps each axis must make in sliceUs
 * microseconds (default 4000 us = the plugin's ExTime).
 * A timer interrupt at MC_TICK_HZ calls mc_tick(); inside each slice the
 * steps are spread with a centered DDA (Bresenham), so that:
 *   - a STEP pulse lasts exactly 1 tick (5 us at 200 kHz, 10 us at 100 kHz);
 *   - two steps are never back to back (max ticksPerSlice/2 - 1 steps per
 *     slice, i.e. ~99.7 kHz per axis at 200 kHz, ~49.7 kHz at 100 kHz);
 *   - the first step of a slice comes >= 1 tick after a DIR change and the
 *     last one ends >= 1 tick before the next change (DIR setup/hold).
 * Steps above the per-slice limit are carried over to the next slice.
 *
 * Plain C, no hardware dependency: the firmware only writes the GPIOs with
 * the returned masks, and the PC test runs this very same code.
 */
#ifndef MOTION_CORE_H
#define MOTION_CORE_H

#include <stdint.h>
#include <string.h>

#ifndef MC_ISR_ATTR
#define MC_ISR_ATTR
#endif

#define MC_AXES     6               /* max axes (Mach3 has 6)        */
#define MC_RING     1024            /* slices in the buffer (~4 s with 4 ms slices) */
#ifndef MC_TICK_HZ
#define MC_TICK_HZ  100000UL        /* interrupt frequency (the firmware uses 200 kHz) */
#endif

typedef struct { int16_t d[MC_AXES]; } mc_slice;

typedef struct {
    mc_slice ring[MC_RING];
    volatile uint16_t head;          /* written by the main loop only */
    volatile uint16_t tail;          /* written by the ISR only       */

    volatile int32_t pos[MC_AXES];   /* actual position in steps      */
    volatile uint8_t enabled;
    volatile uint8_t estop;
    volatile uint8_t active;         /* a slice is running            */
    volatile uint16_t underruns;     /* buffer ran empty while moving */
    volatile uint8_t  flushReq;      /* flush request (done by the ISR)   */
    volatile uint32_t wdTicks;       /* ticks since the last valid frame  */
    uint32_t wdLimit;                /* 0 = watchdog disabled             */
    volatile uint8_t  wdTripped;     /* 1 = E-stop caused by the watchdog */

    uint16_t ticksPerSlice;
    uint16_t tickInSlice;
    int16_t  cur[MC_AXES];
    int32_t  carry[MC_AXES];
    uint16_t acc[MC_AXES];
    uint8_t  dirMask;                /* bit=1 -> negative direction */
    uint8_t  axes;                   /* axes in use (1..MC_AXES)     */
    uint8_t  wasRunning;

    /* ---- inputs (IN1..IN4), sampled in the ISR every tick ---- */
    uint8_t  inInvert;               /* bit=1: input is active when its raw bit is 0 */
    uint8_t  estopMask;              /* inputs that act as E-stop (level)          */
    uint8_t  limitMask;              /* inputs that act as limits (edge while moving) */
    uint8_t  debounce;               /* ticks a change must last                   */
    uint8_t  inCnt[8];
    volatile uint8_t inRaw;          /* last raw sample                            */
    volatile uint8_t inStable;       /* debounced, logical (1 = active)            */
    volatile uint8_t ioFlags;        /* latched EPIO_LIMIT_TRIP / EPIO_ESTOP_INPUT */

    /* probe: latch the position on the activation edge and stop */
    volatile uint8_t probeArmed, probeHit;
    uint8_t  probeInput;
    volatile int32_t probePos[MC_AXES];

    /* homing: latch one motor position on an edge of its home input and stop */
    volatile uint8_t homeArmed;      /* 0 = off, 1 = on activation, 2 = on release */
    volatile uint8_t homeHit;        /* which edge was seen (1 or 2)               */
    volatile uint8_t homeBusy;       /* homing running: its input is not a limit   */
    uint8_t  homeInput, homeMotor;
    volatile int32_t homeLatch;
} mc_state;

static inline void mc_init(mc_state *s, uint32_t sliceUs, uint8_t axes)
{
    memset((void *)s, 0, sizeof(*s));
    s->axes = (axes < 1) ? 1 : (axes > MC_AXES ? MC_AXES : axes);
    s->ticksPerSlice = (uint16_t)((MC_TICK_HZ * sliceUs) / 1000000UL);
    if (s->ticksPerSlice < 4) s->ticksPerSlice = 4;
    s->debounce = 3;
}

/* Called by the ISR every tick, BEFORE mc_tick(), with the raw input bits
 * (bit0 = IN1). Debounces them and runs the safety actions right here, with
 * no PC in the loop:
 *   - E-stop input active            -> E-stop (latched until ENABLE)
 *   - limit input becomes active while moving -> E-stop (an edge, so the
 *     machine can still be jogged off a switch after RESET)
 *   - probe armed and its input becomes active -> latch position, stop
 *   - homing armed and its edge is seen -> latch position, stop            */
static inline MC_ISR_ATTR void mc_inputs(mc_state *s, uint8_t raw)
{
    s->inRaw = raw;
    uint8_t cur = (uint8_t)(raw ^ s->inInvert), rise = 0, fall = 0;
    for (int i = 0; i < 8; i++) {
        uint8_t b = (uint8_t)(1u << i);
        if ((cur ^ s->inStable) & b) {
            if (++s->inCnt[i] >= s->debounce) {
                s->inCnt[i] = 0;
                s->inStable ^= b;
                if (s->inStable & b) rise |= b; else fall |= b;
            }
        } else {
            s->inCnt[i] = 0;
        }
    }
    int moving = s->active || s->head != s->tail;
    if (s->enabled && !s->estop) {
        uint8_t limits = s->limitMask;
        if (s->homeBusy) limits &= (uint8_t)~(1u << s->homeInput);
        if (s->inStable & s->estopMask) { s->estop = 1; s->flushReq = 1; s->ioFlags |= 0x08; }
        else if ((rise & limits) && moving) { s->estop = 1; s->flushReq = 1; s->ioFlags |= 0x04; }
    }
    if (s->probeArmed && (rise & (1u << s->probeInput))) {
        for (int a = 0; a < MC_AXES; a++) s->probePos[a] = s->pos[a];
        s->probeHit = 1;
        s->probeArmed = 0;
        s->flushReq = 1;
    }
    if (s->homeArmed) {
        uint8_t b = (uint8_t)(1u << s->homeInput);
        if ((s->homeArmed == 1 && (rise & b)) || (s->homeArmed == 2 && (fall & b))) {
            s->homeLatch = s->pos[s->homeMotor];
            s->homeHit = s->homeArmed;
            s->homeArmed = 0;
            s->flushReq = 1;
        }
    }
}

static inline uint16_t mc_free(const mc_state *s)
{
    uint16_t used = (uint16_t)((s->head - s->tail) & (MC_RING - 1));
    return (uint16_t)(MC_RING - 1 - used);
}

/* Producer (main loop): d[] holds s->axes values. Returns 0 if full. */
static inline int mc_push(mc_state *s, const int16_t *d)
{
    if (mc_free(s) == 0) return 0;
    uint16_t h = s->head;
    for (int a = 0; a < MC_AXES; a++) s->ring[h].d[a] = (a < s->axes) ? d[a] : 0;
    s->head = (uint16_t)((h + 1) & (MC_RING - 1));
    return 1;
}

/* Call on every valid frame received from the PC. */
static inline void mc_feed_watchdog(mc_state *s) { s->wdTicks = 0; }

static inline void mc_set_watchdog_ms(mc_state *s, uint32_t ms)
{
    s->wdLimit = (uint32_t)((MC_TICK_HZ / 1000UL) * ms);
}

/* Called on every timer tick. Returns in *stepMask the STEP pins that must
 * be active during this tick (all others inactive) and in *dirMask the
 * logical DIR level (bit=1 -> negative). */
static inline MC_ISR_ATTR void mc_tick(mc_state *s, uint8_t *stepMask, uint8_t *dirMask)
{
    uint8_t steps = 0;

    /* Watchdog inside the interrupt itself: even if the main loop hangs,
     * no new pulse is started once the PC goes silent. */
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
            /* no data: if carried-over steps remain, run an "empty" slice */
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
