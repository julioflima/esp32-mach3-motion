/* host_test.c - tests on the PC the same pulse generator and protocol used on the ESP32.
 * gcc -O2 -Wall -o host_test tests/host_test.c && ./host_test */
#include <stdio.h>
#include <stdlib.h>
#include "../common/esp_proto.h"
#include "../common/motion_core.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static mc_state s;

/* Runs the ISR until the buffer is empty; checks the pulse timing rules. */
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
                CHECK(!(prevStep & b), "%s: DIR changed while STEP was active (axis %d)", name, a);
                sinceDirChange[a] = 0;
            } else sinceDirChange[a]++;
            if (st & b) {
                CHECK(!(prevStep & b), "%s: two STEP ticks back to back (axis %d)", name, a);
                CHECK(sinceDirChange[a] >= 1, "%s: STEP without DIR setup time (axis %d)", name, a);
                count[a] += (dr & b) ? -1 : 1;
                sinceStep[a] = 0;
            } else sinceStep[a]++;
        }
        prevStep = st; prevDir = dr;
        int pend = 0; for (int a = 0; a < s.axes; a++) pend |= (s.carry[a] != 0);
        idle = (!s.active && s.head == s.tail && !pend) ? idle + 1 : 0;
    }
    for (int a = 0; a < s.axes; a++) {
        CHECK(count[a] == expect[a], "%s: axis %d counted %lld steps, expected %lld", name, a, count[a], expect[a]);
        CHECK(s.pos[a] == expect[a], "%s: pos[%d]=%d expected %lld", name, a, (int)s.pos[a], expect[a]);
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
    /* 1. simple steps, direction reversal on every slice */
    reset();
    long long e1[2] = { 0, 0 };
    for (int i = 0; i < 500; i++) {
        int16_t dx = (int16_t)((i % 2) ? -137 : 151), dy = (int16_t)(i % 7 - 3);
        push2(dx, dy); e1[0] += dx; e1[1] += dy;
    }
    run_and_check("direction reversal on every slice", e1);

    /* 2. max speed and above max (the excess goes to the carry) */
    reset();
    long long e2[2] = { 0, 0 };
    for (int i = 0; i < 200; i++) { push2(199, -250); e2[0] += 199; e2[1] -= 250; }
    run_and_check("max speed + excess (carry)", e2);

    /* 3. random */
    reset(); srand(1);
    long long e3[2] = { 0, 0 };
    for (int i = 0; i < 1000; i++) {
        int16_t dx = (int16_t)(rand() % 399 - 199), dy = (int16_t)(rand() % 399 - 199);
        push2(dx, dy); e3[0] += dx; e3[1] += dy;
    }
    run_and_check("random, 1000 slices", e3);

    /* 3b. six motors, random, one of them idle */
    reset_n(6); srand(2);
    long long e6[MC_AXES] = { 0 };
    for (int i = 0; i < 800; i++) {
        int16_t d[MC_AXES];
        for (int a = 0; a < 6; a++) { d[a] = (a == 4) ? 0 : (int16_t)(rand() % 399 - 199); e6[a] += d[a]; }
        mc_push(&s, d);
    }
    run_and_check("6 motors, random", e6);

    /* 4. full buffer */
    reset();
    int pushed = 0;
    while (push2(1, 1)) pushed++;
    CHECK(pushed == MC_RING - 1, "buffer accepted %d, expected %d", pushed, MC_RING - 1);
    CHECK(mc_free(&s) == 0, "free should be 0");
    printf("ok  full buffer = %d slices\n", pushed);

    /* 5. E-stop stops immediately */
    reset();
    for (int i = 0; i < 100; i++) push2(100, 100);
    for (int i = 0; i < 1000; i++) { uint8_t a, b; mc_tick(&s, &a, &b); }
    s.estop = 1; s.flushReq = 1;
    int32_t p0 = s.pos[0];
    for (int i = 0; i < 100000; i++) { uint8_t a, b; mc_tick(&s, &a, &b); CHECK(a == 0, "STEP after E-stop"); if (a) break; }
    CHECK(s.pos[0] == p0 && s.head == s.tail, "E-stop did not stop/flush");
    printf("ok  E-stop stops and flushes the buffer (stopped at %d steps)\n", (int)p0);

    /* 5b. watchdog: the PC goes silent mid-move -> no new edge */
    {
        reset();
        mc_set_watchdog_ms(&s, EP_WATCHDOG_MS);
        for (int i = 0; i < 500; i++) push2(150, -150);
        long t = 0, lastRise = -1, trip = -1;
        uint8_t prev = 0, st, dr, prevDir = 0;
        int risesAfter = 0, dirChangesAfter = 0;
        while (t < 400000) {                      /* 4 s, the PC never feeds the watchdog */
            mc_tick(&s, &st, &dr);
            if ((st & ~prev) & 3) { lastRise = t; if (trip >= 0) risesAfter++; }
            if (trip >= 0 && dr != prevDir) dirChangesAfter++;
            if (trip < 0 && s.estop) trip = t;
            prev = st; prevDir = dr; t++;
        }
        long expectTrip = (long)(MC_TICK_HZ / 1000) * EP_WATCHDOG_MS;
        CHECK(trip >= expectTrip && trip <= expectTrip + 2, "watchdog tripped at tick %ld, expected ~%ld", trip, expectTrip);
        CHECK(s.wdTripped == 1, "wdTripped not set");
        CHECK(risesAfter == 0, "%d STEP edges after the watchdog", risesAfter);
        CHECK(dirChangesAfter == 0, "DIR changed after the watchdog");
        CHECK(prev == 0, "STEP left active after the watchdog");
        CHECK(s.head == s.tail, "buffer not flushed");
        printf("ok  watchdog: E-stop at %.1f ms, 0 edges afterwards (last edge %ld ticks before)\n",
               trip / (MC_TICK_HZ / 1000.0), trip - lastRise);

        /* with the PC talking (feeding every 20 ms) it must not trip */
        reset();
        mc_set_watchdog_ms(&s, EP_WATCHDOG_MS);
        for (int i = 0; i < 300; i++) push2(50, 50);
        for (long k = 0; k < 200000; k++) { uint8_t a, b; if (k % 2000 == 0) mc_feed_watchdog(&s); mc_tick(&s, &a, &b); }
        CHECK(!s.estop, "watchdog tripped while the PC was talking");
        printf("ok  watchdog does not trip with the PC talking every 20 ms\n");
    }

    /* 7. inputs: debounce, E-stop input, limits, probe and home latches */
    {
        uint8_t st, dr;
        #define TICKS(n, raw) for (int _k = 0; _k < (n); _k++) { mc_inputs(&s, (raw)); mc_tick(&s, &st, &dr); }

        /* debounce: a 2-tick glitch is ignored, a 3-tick level is accepted */
        reset();
        TICKS(5, 0);
        TICKS(2, 0x01);
        TICKS(5, 0);
        CHECK(s.inStable == 0, "2-tick glitch was accepted");
        TICKS(3, 0x01);
        CHECK(s.inStable == 0x01, "3-tick level was not accepted");
        s.inInvert = 0x01;
        TICKS(3, 0x01);
        CHECK(s.inStable == 0x00, "inverted input still active");
        printf("ok  inputs: 20 us glitch ignored, 30 us level accepted, inversion works\n");

        /* E-stop input: stops at once, no new STEP edge, flag set */
        reset();
        s.estopMask = 0x08;                       /* IN4 */
        for (int i = 0; i < 50; i++) push2(150, 150);
        TICKS(2000, 0);
        int32_t p0 = s.pos[0];
        int edges = 0;
        uint8_t prev = 0;
        for (int k = 0; k < 5000; k++) { mc_inputs(&s, 0x08); mc_tick(&s, &st, &dr); if (k > 3 && (st & ~prev)) edges++; prev = st; }
        CHECK(s.estop && (s.ioFlags & 0x08), "E-stop input did not stop");
        CHECK(edges == 0, "%d STEP edges after the E-stop input", edges);
        CHECK(s.pos[0] - p0 <= 2, "moved %d steps after the E-stop input", (int)(s.pos[0] - p0));
        printf("ok  E-stop input: stops within the debounce time, no step afterwards\n");

        /* limit: an edge while moving stops; already active at start (jog off) does not */
        reset();
        s.limitMask = 0x01;
        for (int i = 0; i < 50; i++) push2(150, 0);
        TICKS(1000, 0);
        TICKS(10, 0x01);
        CHECK(s.estop && (s.ioFlags & 0x04), "limit edge while moving did not stop");
        reset();
        s.limitMask = 0x01;
        TICKS(10, 0x01);                          /* sitting on the switch, idle */
        for (int i = 0; i < 20; i++) push2(-150, 0);
        TICKS(20 * 400, 0x01);                    /* jog off while it is still pressed */
        CHECK(!s.estop && s.pos[0] == -3000, "could not jog off an active limit (estop=%d pos=%d)", s.estop, (int)s.pos[0]);
        printf("ok  limits: edge while moving stops; jogging off an active switch works\n");

        /* probe: latch the position at the touch and stop (no E-stop) */
        reset();
        s.probeInput = 2; s.probeArmed = 1;
        for (int i = 0; i < 100; i++) push2(0, -50);
        TICKS(3000, 0);
        TICKS(3, 0x04);
        int32_t latched = s.probePos[1];
        TICKS(4000, 0x04);
        CHECK(s.probeHit && !s.probeArmed && !s.estop, "probe hit not reported");
        CHECK(latched < 0 && s.pos[1] - latched >= -1 && s.pos[1] - latched <= 1, "probe latch %d vs final %d", (int)latched, (int)s.pos[1]);
        CHECK(s.head == s.tail && !s.active, "probe hit did not stop the motion");
        printf("ok  probe: latched at %d steps, motion stopped, no E-stop\n", (int)latched);

        /* home: seek until activation, back off until release, latch both */
        reset();
        s.limitMask = 0x02; s.homeInput = 1; s.homeMotor = 0; s.homeBusy = 1; s.homeArmed = 1;
        for (int i = 0; i < 100; i++) push2(100, 0);
        TICKS(2000, 0);
        TICKS(3, 0x02);                           /* the home switch closes */
        CHECK(s.homeHit == 1 && !s.estop, "home activation not latched (or stopped as a limit)");
        int32_t h1 = s.homeLatch;
        s.homeArmed = 2;
        for (int i = 0; i < 100; i++) push2(-5, 0);
        TICKS(1000, 0x02);
        TICKS(3, 0);                              /* the switch opens again */
        CHECK(s.homeHit == 2 && s.homeLatch < h1, "home release not latched");
        printf("ok  home: activation latched at %d, release at %d, home switch not treated as a limit\n", (int)h1, (int)s.homeLatch);
        #undef TICKS
    }

    /* 6. protocol: build and parse frames, including garbage and bad CRC */
    {
        const int AX = 3, NS = EP_SLICES_PER_PACKET(3);
        uint8_t pay[EP_MAX_PAYLOAD], f[EP_MAX_FRAME], stream[1024];
        pay[0] = 7; pay[1] = (uint8_t)NS; pay[2] = (uint8_t)AX;
        for (int i = 0; i < NS; i++) for (int a = 0; a < AX; a++)
            ep_put16(pay + 3 + 2 * (i * AX + a), (uint16_t)(int16_t)((a + 1) * (i - 20)));
        int n = ep_build(f, EP_MOVE, pay, (uint8_t)(3 + 2 * NS * AX));
        int k = 0;
        stream[k++] = 0x00; stream[k++] = EP_SYNC; stream[k++] = 0x13;         /* garbage */
        memcpy(stream + k, f, n); k += n;
        memcpy(stream + k, f, n); stream[k + n - 1] ^= 0xFF; k += n;           /* bad CRC */
        memcpy(stream + k, f, n); k += n;
        ep_parser p; ep_parser_init(&p);
        int good = 0, bad = 0;
        for (int i = 0; i < k; i++) {
            ep_push(&p, stream[i]);
            int r;
            while ((r = ep_poll(&p)) != 0) {
            if (r == 1) {
                good++;
                CHECK(p.type == EP_MOVE && p.buf[0] == 7 && p.buf[1] == NS && p.buf[2] == AX, "frame content");
                CHECK((int16_t)ep_get16(p.buf + 3 + 2 * (5 * AX + 2)) == -45, "frame values");
            } else if (r < 0) bad++;
            }
        }
        CHECK(good == 2, "valid frames = %d, expected 2", good);
        CHECK(bad >= 1, "bad CRC not detected");
        printf("ok  protocol: %d valid frames, %d bad-CRC frames detected (frame of %d bytes)\n", good, bad, n);
    }

    printf(fails ? "\n%d FAILURE(S)\n" : "\nALL TESTS PASSED\n", fails);
    return fails ? 1 : 0;
}
