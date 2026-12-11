/*
 * motion_core.h - time-slice step/dir pulse generator (1 to 6 axes).
 *
 * The PC sends "slices": how many steps each axis must make in sliceUs
 * microseconds (default 4000 us = the plugin's ExTime).
 * A timer interrupt at MC_TICK_HZ calls mc_tick(); inside each slice the
 * steps are spread with a centered DDA (Bresenham), so that:
 *   - a STEP pulse lasts exactly 1 tick (10 us at 100 kHz);
 *   - two steps are never back to back (max ticksPerSlice/2 - 1 steps per
 *     slice, i.e. ~49.7 kHz per axis);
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
#define MC_TICK_HZ  100000UL        /* interrupt frequency        */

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
