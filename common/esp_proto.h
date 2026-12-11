/*
 * esp_proto.h — Protocolo serial Mach3 <-> ESP32 (2 eixos, step/dir)
 * Compartilhado pelo plugin (Windows/MSVC) e pelo firmware (ESP32/Arduino).
 *
 * Quadro:  [0xA5] [tipo] [len] [payload ... len bytes] [crc8]
 *          crc8 (poly 0x07, init 0x00) calculado sobre tipo, len e payload.
 * Inteiros sempre little-endian.
 */
#ifndef ESP_PROTO_H
#define ESP_PROTO_H

#include <stdint.h>
#include <string.h>

#define EP_SYNC          0xA5
#define EP_MAX_PAYLOAD   200
#define EP_MAX_FRAME     (EP_MAX_PAYLOAD + 4)
#define EP_AXES          2
#define EP_MAX_SLICES    48      /* fatias por pacote MOVE: 2 + 48*4 = 194 bytes */

/* Tipos de pacote: PC -> ESP32 */
enum {
    EP_MOVE   = 0x01,  /* u8 seq, u8 n, n x (i16 dX, i16 dY): passos por fatia de tempo   */
    EP_STATUS = 0x02,  /* (vazio) pede um STATUS_REPLY                                     */
    EP_ESTOP  = 0x03,  /* (vazio) para tudo e limpa o buffer                               */
    EP_ENABLE = 0x04,  /* u8 on: 1 liga, 0 desliga (também limpa E-stop quando 1)          */
    EP_CONFIG = 0x05,  /* u8 stepInv, u8 dirInv, u8 enInv, u16 sliceUs                     */
    EP_SETPOS = 0x06,  /* i32 X, i32 Y: redefine contadores de posição (ex.: após home)    */
    EP_HELLO  = 0x07   /* (vazio) handshake, ESP32 responde STATUS_REPLY                   */
};

/* Tipos de pacote: ESP32 -> PC */
enum {
    EP_STATUS_REPLY = 0x82 /* u16 livre, u8 lastSeq, u8 flags, i32 X, i32 Y, u16 underruns */
};
#define EP_STATUS_LEN 14

/* Bits de flags no STATUS_REPLY */
#define EPF_ESTOP     0x01
#define EPF_ENABLED   0x02
#define EPF_MOVING    0x04
#define EPF_CRC_ERR   0x08  /* houve erro de CRC desde o último status */
#define EPF_OVERFLOW  0x10  /* MOVE descartado por falta de espaço     */

/* ---------- utilitários ---------- */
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

/* Monta um quadro em out[] (tamanho >= len+4). Retorna o total de bytes. */
static inline int ep_build(uint8_t *out, uint8_t type, const uint8_t *payload, uint8_t len)
{
    out[0] = EP_SYNC;
    out[1] = type;
    out[2] = len;
    if (len) memcpy(out + 3, payload, len);
    out[3 + len] = ep_crc8(out + 1, len + 2, 0);
    return len + 4;
}

/* ---------- parser byte a byte ---------- */
typedef struct {
    uint8_t state, type, len, idx;
    uint8_t buf[EP_MAX_PAYLOAD];
} ep_parser;

static inline void ep_parser_init(ep_parser *p) { memset(p, 0, sizeof(*p)); }

/* Alimenta um byte. Retorna 1 = quadro válido em p->type/p->buf/p->len,
 * -1 = erro de CRC, 0 = ainda incompleto. */
static inline int ep_feed(ep_parser *p, uint8_t c)
{
    switch (p->state) {
    case 0: if (c == EP_SYNC) p->state = 1; return 0;
    case 1: p->type = c; p->state = 2; return 0;
    case 2:
        if (c > EP_MAX_PAYLOAD) { p->state = (c == EP_SYNC) ? 1 : 0; return 0; }
        p->len = c; p->idx = 0; p->state = c ? 3 : 4; return 0;
    case 3:
        p->buf[p->idx++] = c;
        if (p->idx >= p->len) p->state = 4;
        return 0;
    case 4: {
        uint8_t hdr[2] = { p->type, p->len };
        uint8_t crc = ep_crc8(hdr, 2, 0);
        crc = ep_crc8(p->buf, p->len, crc);
        p->state = 0;
        return (crc == c) ? 1 : -1;
    }
    }
    p->state = 0;
    return 0;
}

#endif /* ESP_PROTO_H */
