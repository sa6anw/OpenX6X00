/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  The remote protocol between the HL2 server and the X6200 head (PROTOCOL.md, v0.1 draft):
 *  encode and decode only, no sockets, no OpenX6X00 headers, so the server can take this file
 *  pair as it is. Little-endian on the wire, written byte by byte (no packed structs).
 *
 *  TXAUDIO carries codec 1 only (raw PCM, section 10): Opus waits for the hand mic.
 */
#ifndef RPROTO_H
#define RPROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RP_MAGIC        0x4852
#define RP_VERSION      0
#define RP_PORT         50100
#define RP_MAX_DGRAM    1200
#define RP_HDR_LEN      16

enum {
    RP_HELLO   = 0x01,
    RP_WELCOME = 0x02,
    RP_STATE   = 0x03,
    RP_STATUS  = 0x04,
    RP_BYE     = 0x05,
    RP_IQ      = 0x10,
    RP_PSD     = 0x11,
    RP_TXAUDIO = 0x20,
};

#define RP_HELLO_MIN_LEN 3
#define RP_NAME_MAX      32
#define RP_WELCOME_LEN   12
#define RP_STATE_LEN     36
#define RP_STATUS_LEN    36
#define RP_IQ_HDR_LEN    20
#define RP_PSD_HDR_LEN   12
#define RP_PSD_BINS      512
#define RP_TICK_HZ       384000u
#define RP_TXAUDIO_HDR_LEN 8
#define RP_TXA_PCM12K      1        /* codec: s16le mono, 12000 Hz */
#define RP_TXA_RATE        12000u
#define RP_TXA_SAMPLES     240      /* 20 ms per packet */

typedef struct {
    uint8_t  version;
    uint8_t  type;
    uint32_t session;
    uint32_t seq;
    uint32_t sender_ms;
} rp_hdr_t;

typedef struct {
    uint8_t min_version, max_version;
    uint8_t name_len;
    char    name[RP_NAME_MAX + 1];
} rp_hello_t;

typedef struct {
    uint8_t  version;
    uint8_t  role;          /* 0 listen, 1 control */
    uint8_t  tx_allowed;
    uint32_t min_hz, max_hz;
} rp_welcome_t;

enum { RP_MODE_LSB, RP_MODE_USB, RP_MODE_CWL, RP_MODE_CWU, RP_MODE_AM, RP_MODE_SAM, RP_MODE_FM };

typedef struct {
    uint32_t state_seq;
    uint32_t vfo_hz;
    uint32_t ptt_id;        /* 0 RX, else a new number for each keying */
    uint32_t tx_last_seq;
    int32_t  tune_rate;
    uint32_t server_ms_echo;
    int16_t  filter_lo, filter_hi;
    uint8_t  mode;
    uint8_t  iq_profile;
    uint8_t  psd_dec;
    uint8_t  psd_fps;
    uint8_t  tx_power;
    int8_t   lna_db;
    uint8_t  flags;
} rp_state_t;

#define RP_ST_HL2       (1u << 0)
#define RP_ST_TX        (1u << 1)
#define RP_ST_TX_OK     (1u << 2)
#define RP_ST_ADC_OVL   (1u << 3)
#define RP_ST_RETUNE    (1u << 4)

typedef struct {
    uint32_t ack_state_seq;
    uint32_t head_ms_echo;
    uint32_t active_ptt_id;
    uint32_t hl2_centre_hz;
    uint32_t flags;
    uint32_t tx_ms_left;
    int16_t  temp_dc;
    uint16_t fwd_dw;
    uint8_t  swr_x10;
    uint8_t  deny;
    uint8_t  iq_profile, psd_dec;
    int8_t   lna_db;
} rp_status_t;

typedef struct {
    uint64_t first_tick;    /* 1/384000 s */
    uint32_t centre_hz;
    int16_t  cal_cdb;
    int8_t   exp;
    uint8_t  format;        /* 0: 8 bit, 1: 16 bit */
    uint16_t decim;         /* 8, 16 or 32 */
    uint16_t n;             /* complex samples */
    const uint8_t *data;    /* decode: points into the datagram */
} rp_iq_t;

typedef struct {
    uint32_t centre_hz;
    uint32_t span_hz;
    int8_t   ref_dbm;
    uint8_t  flags;
    uint16_t n;
    const uint8_t *data;    /* n bytes: 0 none, else dBm = value + ref_dbm */
} rp_psd_t;

typedef struct {
    uint32_t ptt_id;
    uint8_t  codec;         /* RP_TXA_PCM12K */
    uint8_t  flags;         /* 0 */
    uint16_t n;             /* samples */
    const uint8_t *data;    /* decode: n * 2 bytes, s16le, points into the datagram */
} rp_txaudio_t;

/* Profiles (section 6): sample rate and format */
typedef struct { uint32_t rate; uint8_t format; uint16_t per_pkt; } rp_profile_t;
bool rp_profile(uint8_t profile, rp_profile_t *out);

/* The whole datagram checked: magic, version, a known type, the exact length for that type.
 * 0 and *body / *body_len on success, -1 to drop it. The session is the caller's to check. */
int rp_parse(const uint8_t *buf, size_t len, rp_hdr_t *h, const uint8_t **body, size_t *body_len);

/* Each encoder writes header + body into buf (RP_MAX_DGRAM) and returns the length, 0 on error */
size_t rp_enc_hello(uint8_t *buf, const rp_hdr_t *h, const rp_hello_t *m);
size_t rp_enc_welcome(uint8_t *buf, const rp_hdr_t *h, const rp_welcome_t *m);
size_t rp_enc_state(uint8_t *buf, const rp_hdr_t *h, const rp_state_t *m);
size_t rp_enc_status(uint8_t *buf, const rp_hdr_t *h, const rp_status_t *m);
size_t rp_enc_bye(uint8_t *buf, const rp_hdr_t *h);
/* data: n * 2 * (format ? 2 : 1) bytes, I then Q per sample, signed */
size_t rp_enc_iq(uint8_t *buf, const rp_hdr_t *h, const rp_iq_t *m, const void *data);
size_t rp_enc_psd(uint8_t *buf, const rp_hdr_t *h, const rp_psd_t *m, const uint8_t *data);
/* pcm: m->n samples, n at most RP_TXA_SAMPLES */
size_t rp_enc_txaudio(uint8_t *buf, const rp_hdr_t *h, const rp_txaudio_t *m, const int16_t *pcm);

int rp_dec_hello(const uint8_t *b, size_t len, rp_hello_t *m);
int rp_dec_welcome(const uint8_t *b, size_t len, rp_welcome_t *m);
int rp_dec_state(const uint8_t *b, size_t len, rp_state_t *m);
int rp_dec_status(const uint8_t *b, size_t len, rp_status_t *m);
int rp_dec_iq(const uint8_t *b, size_t len, rp_iq_t *m);
int rp_dec_psd(const uint8_t *b, size_t len, rp_psd_t *m);
int rp_dec_txaudio(const uint8_t *b, size_t len, rp_txaudio_t *m);
/* Sample i of a TXAUDIO packet, -1..1 */
float rp_txaudio_sample(const rp_txaudio_t *m, unsigned i);

/* Sample i of an IQ packet as floats, full scale per the packet's exp */
void rp_iq_sample(const rp_iq_t *m, unsigned i, float *re, float *im);

/* a newer than b, counters that wrap */
static inline bool rp_seq_newer(uint32_t a, uint32_t b) { return (int32_t)(a - b) > 0; }

#endif
