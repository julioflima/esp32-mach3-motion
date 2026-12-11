/*
 * esp_proto.h — Protocolo serial Mach3 <-> ESP32 (1 a 6 motores, step/dir)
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
#define EP_MAX_AXES      6       /* N motores: 1..6 (limite de eixos do Mach3)    */
/* fatias por pacote MOVE para N eixos: 3 + n*N*2 <= EP_MAX_PAYLOAD */
#define EP_SLICES_PER_PACKET(axes) ((EP_MAX_PAYLOAD - 3) / (2 * (axes)))
#define EP_DEVICE_RING   1024    /* tamanho do buffer de fatias no ESP32 (MC_RING)  */
#define EP_DEFAULT_SLICE_US 4000 /* fatia de 4 ms (mesmo ExTime usado no plugin)   */

/* Tipos de pacote: PC -> ESP32 */
enum {
    EP_MOVE   = 0x01,  /* u8 seq, u8 n, u8 N, n x N x i16: passos de cada eixo por fatia */
    EP_STATUS = 0x02,  /* (vazio) pede um STATUS_REPLY                                     */
    EP_ESTOP  = 0x03,  /* (vazio) para tudo e limpa o buffer                               */
    EP_ENABLE = 0x04,  /* u8 on: 1 liga, 0 desliga (também limpa E-stop quando 1)          */
    EP_CONFIG = 0x05,  /* u8 stepInv, u8 dirInv, u8 enInv, u16 sliceUs                     */
    EP_SETPOS = 0x06,  /* u8 N, N x i32: redefine contadores de posição (ex.: após home)  */
    EP_HELLO  = 0x07   /* (vazio) handshake, ESP32 responde STATUS_REPLY                   */
};

/* Tipos de pacote: ESP32 -> PC */
enum {
    EP_STATUS_REPLY = 0x82 /* u16 livre, u8 lastSeq, u8 flags, u16 underruns, u8 N, N x i32 pos */
};
#define EP_STATUS_HDR 7
#define EP_STATUS_LEN(axes) (EP_STATUS_HDR + 4 * (axes))

/* Bits de flags no STATUS_REPLY */
#define EPF_ESTOP     0x01
#define EPF_ENABLED   0x02
#define EPF_MOVING    0x04
#define EPF_CRC_ERR   0x08  /* houve erro de CRC desde o último status */
#define EPF_OVERFLOW  0x10  /* MOVE descartado por falta de espaço     */
#define EPF_WATCHDOG  0x20  /* E-stop: PC ficou mudo além do limite    */
#define EPF_SEQ_ERR   0x40  /* E-stop: faltou um pacote MOVE (seq pulou) */

/* Watchdog de comunicação: sem nenhum quadro válido do PC por este tempo,
 * o ESP32 corta os pulsos (E-stop travado até um ENABLE explícito).
 * O plugin manda algo a cada <= 20 ms. */
#define EP_WATCHDOG_MS   150
/* No PC: MOVE sem confirmação (ack) por este tempo -> E-stop no Mach3. */
#define EP_ACK_TIMEOUT_MS 150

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

/* ---------- parser com janela (ressincroniza após lixo/CRC errado) ----------
 * Uso:  ep_push(&p, byte);  while ((r = ep_poll(&p)) != 0) { r==1: quadro em p.type/p.buf/p.len; r<0: erro }
 * Em caso de CRC errado só o byte de SYNC é descartado, então um quadro bom que
 * estava "escondido" dentro de um cabeçalho falso é recuperado. */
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
