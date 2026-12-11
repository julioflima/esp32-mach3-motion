/*
 * esp_proto.h - Mach3 <-> ESP32 serial protocol (1 to 6 motors, step/dir)
 * Shared by the plugin (Windows/MSVC) and the firmware (ESP32/Arduino).
 *
 * Frame:  [0xA5] [type] [len] [payload ... len bytes] [crc8]
 *         crc8 (poly 0x07, init 0x00) over type, len and payload.
 * All integers are little-endian.
 */
#ifndef ESP_PROTO_H
#define ESP_PROTO_H

#include <stdint.h>
#include <string.h>

#define EP_SYNC          0xA5
#define EP_MAX_PAYLOAD   200
#define EP_MAX_FRAME     (EP_MAX_PAYLOAD + 4)
#define EP_MAX_AXES      6       /* N motors: 1..6 (Mach3 axis limit)              */
/* slices per MOVE packet for N axes: 3 + n*N*2 <= EP_MAX_PAYLOAD */
#define EP_SLICES_PER_PACKET(axes) ((EP_MAX_PAYLOAD - 3) / (2 * (axes)))
#define EP_DEVICE_RING   1024    /* slice buffer size on the ESP32 (MC_RING)        */
#define EP_DEFAULT_SLICE_US 4000 /* 4 ms slice (same ExTime used by the plugin)    */

/* Packet types: PC -> ESP32 */
enum {
    EP_MOVE   = 0x01,  /* u8 seq, u8 n, u8 N, n x N x i16: steps per axis per slice     */
    EP_STATUS = 0x02,  /* (empty) requests a STATUS_REPLY                                 */
    EP_ESTOP  = 0x03,  /* (empty) stops everything and flushes the buffer                */
    EP_ENABLE = 0x04,  /* u8 on: 1 = enable, 0 = disable (1 also clears E-stop)          */
    EP_CONFIG = 0x05,  /* u8 stepInv, u8 dirInv, u8 enInv, u16 sliceUs                     */
    EP_SETPOS = 0x06,  /* u8 N, N x i32: sets the position counters (e.g. after homing)  */
    EP_HELLO  = 0x07,  /* handshake, the ESP32 answers with STATUS_REPLY (+ IO_STATUS, INFO).
                          Payload (optional, >= 0.8.0): u8 idLen + Mach3 ID,
                          [u8 len + Mach3 name (PC name), u8 len + Mach3 profile]          */
    /* I/O extension (firmware >= 0.6.0; older firmware ignores these frames): */
    EP_IOCFG   = 0x08, /* u8 invertMask, u8 estopMask, u8 limitMask, u8 filter (10 us units),
                          u16 pwmHz                                                       */
    EP_OUTPUTS = 0x09, /* u8 outBits (OUT1 = bit0), u16 spindle duty in 1/1000            */
    EP_PROBE   = 0x0A, /* u8 arm (1/0), u8 inputIndex (0..3)                              */
    EP_HOME    = 0x0B,  /* u8 motor (0xFF = abort), i8 dir (+1/-1), u8 inputIndex,
                          u16 fastRate, u16 slowRate (steps/s), u32 accel (steps/s^2),
                          u32 maxTravel (steps)                                            */
    /* Pairing (firmware >= 0.8.0): accepted ONLY over USB, only while the motors are stopped */
    EP_PAIR    = 0x0C  /* u8 idLen, idLen chars: pair this ESP32 with that Mach3 ID
                          (idLen 0 = unpair). Stored in flash, kept after power off.     */
};

/* Packet types: ESP32 -> PC */
enum {
    EP_STATUS_REPLY = 0x82, /* u16 free, u8 lastSeq, u8 flags, u16 underruns, u8 N, N x i32 pos */
    EP_INFO         = 0x84, /* u8 chipLen, chip id; u8 nameLen, name; u8 pairLen, paired Mach3 ID
                               (sent after HELLO and PAIR, firmware >= 0.8.0)               */
    EP_IO_STATUS    = 0x83  /* u8 inputs (logical, after invert), u8 inputsRaw, u8 outBits,
                               u8 ioFlags, u8 homeState, u8 homeMotor, i32 mpgCount, i32 homePos,
                               u8 N, N x i32 probePos, u16 tick rate in units of 100 Hz    */
};
#define EP_IO_STATUS_HDR 14     /* bytes before N */
#define EP_IO_STATUS_LEN(axes) (EP_IO_STATUS_HDR + 1 + 4 * (axes))

/* EP_IO_STATUS ioFlags */
#define EPIO_PROBE_ARMED  0x01
#define EPIO_PROBE_HIT    0x02  /* probe touched; probePos holds the latched position  */
#define EPIO_LIMIT_TRIP   0x04  /* a limit input stopped the motion (E-stop)          */
#define EPIO_ESTOP_INPUT  0x08  /* the E-stop input stopped the motion                */
#define EPIO_DENIED       0x10  /* Wi-Fi: this ESP32 is paired with another Mach3 ID  */
#define EPIO_PAIR_CHANGED 0x20  /* stopped: the Mach3 driving it lost the pairing    */

/* EP_IO_STATUS homeState */
enum { EP_HOME_IDLE = 0, EP_HOME_SEEK, EP_HOME_BACKOFF, EP_HOME_DONE, EP_HOME_FAIL };

#define EP_IO_INPUTS  4         /* IN1..IN4  */
#define EP_IO_OUTPUTS 4         /* OUT1..OUT4 */
#define EP_STATUS_HDR 7
#define EP_STATUS_LEN(axes) (EP_STATUS_HDR + 4 * (axes))

/* STATUS_REPLY flag bits */
#define EPF_ESTOP     0x01
#define EPF_ENABLED   0x02
#define EPF_MOVING    0x04
#define EPF_CRC_ERR   0x08  /* CRC error since the last status          */
#define EPF_OVERFLOW  0x10  /* MOVE dropped: not enough buffer space    */
#define EPF_WATCHDOG  0x20  /* E-stop: PC silent for too long           */
#define EPF_SEQ_ERR   0x40  /* E-stop: a MOVE packet was lost (seq gap) */
#define EPF_INPUT     0x80  /* E-stop: E-stop or limit input (see EP_IO_STATUS) */

/* Communication watchdog: no valid frame from the PC for this long and
 * the ESP32 cuts the pulses (E-stop latched until an explicit ENABLE).
 * The plugin sends something every <= 20 ms. */
#define EP_WATCHDOG_MS   150
/* On the PC: MOVE not acknowledged for this long -> E-stop in Mach3. */
#define EP_ACK_TIMEOUT_MS 150

/* Wi-Fi link (firmware >= 0.7.0). The same frames travel over a TCP stream; Wi-Fi has
 * larger delay spikes than USB, so the watchdog and the ack timeout are longer there. */
#define EP_TCP_PORT            5150   /* control link: one client at a time               */
#define EP_UDP_PORT            5151   /* discovery: PC broadcasts EP_DISCOVER_QUERY       */
#define EP_WATCHDOG_WIFI_MS    400
#define EP_ACK_TIMEOUT_WIFI_MS 400
#define EP_DISCOVER_QUERY      "ESP32MOTION?"  /* + optional " <Mach3 ID> <name> <profile>" */
#define EP_DISCOVER_REPLY      "ESP32MOTION"
/* reply: "ESP32MOTION <name> <fw version> <chip id> <free|busy> <paired Mach3 ID or ->" */
#define EP_ID_MAX              24     /* Mach3 ID / machine name: up to 24 chars [A-Za-z0-9-] */

/* ---------- helpers ---------- */
static inline uint8_t ep_crc8(const uint8_t *d, int n, uint8_t crc)
{
    for (int i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++)
            crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x07 : (crc << 1));
    }
    return crc;
}

static inline void     ep_put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void     ep_put32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static inline uint16_t ep_get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t ep_get32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

/* Builds a frame in out[] (size >= len+4). Returns the total byte count. */
static inline int ep_build(uint8_t *out, uint8_t type, const uint8_t *payload, uint8_t len)
{
    out[0] = EP_SYNC;
    out[1] = type;
    out[2] = len;
    if (len) memcpy(out + 3, payload, len);
    out[3 + len] = ep_crc8(out + 1, len + 2, 0);
    return len + 4;
}

/* ---------- windowed parser (resynchronizes after garbage / bad CRC) ----------
 * Usage:  ep_push(&p, byte);  while ((r = ep_poll(&p)) != 0) { r==1: frame in p.type/p.buf/p.len; r<0: error }
 * On a bad CRC only the SYNC byte is dropped, so a good frame "hidden" inside
 * a false header is still recovered. */
typedef struct {
    uint8_t type, len;
    uint8_t buf[EP_MAX_PAYLOAD];
    uint8_t win[2 * EP_MAX_FRAME];
    int     n;
} ep_parser;

static inline void ep_parser_init(ep_parser *p) { memset(p, 0, sizeof(*p)); }

static inline void ep_drop(ep_parser *p, int k)
{
    if (k >= p->n) { p->n = 0; return; }
    memmove(p->win, p->win + k, (size_t)(p->n - k));
    p->n -= k;
}

static inline void ep_push(ep_parser *p, uint8_t c)
{
    if (p->n >= (int)sizeof(p->win)) ep_drop(p, 1);
    p->win[p->n++] = c;
}

static inline int ep_poll(ep_parser *p)
{
    for (;;) {
        int i = 0;
        while (i < p->n && p->win[i] != EP_SYNC) i++;
        if (i) ep_drop(p, i);
        if (p->n < 3) return 0;
        uint8_t len = p->win[2];
        if (len > EP_MAX_PAYLOAD) { ep_drop(p, 1); continue; }
        if (p->n < len + 4) return 0;
        if (ep_crc8(p->win + 1, len + 2, 0) != p->win[3 + len]) { ep_drop(p, 1); return -1; }
        p->type = p->win[1];
        p->len = len;
        memcpy(p->buf, p->win + 3, len);
        ep_drop(p, len + 4);
        return 1;
    }
}

#endif /* ESP_PROTO_H */
