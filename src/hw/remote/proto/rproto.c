/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  The remote protocol, encode and decode (rproto.h)
 */
#define _POSIX_C_SOURCE 200809L
#include "rproto.h"

#include <math.h>
#include <string.h>

static void p8(uint8_t **p, uint8_t v) { *(*p)++ = v; }
static void p16(uint8_t **p, uint16_t v) { p8(p, v); p8(p, v >> 8); }
static void p32(uint8_t **p, uint32_t v) { p16(p, v); p16(p, v >> 16); }
static void p64(uint8_t **p, uint64_t v) { p32(p, (uint32_t)v); p32(p, (uint32_t)(v >> 32)); }

static uint8_t g8(const uint8_t **p) { return *(*p)++; }
static uint16_t g16(const uint8_t **p) { uint16_t v = g8(p); return v | (uint16_t)g8(p) << 8; }
static uint32_t g32(const uint8_t **p) { uint32_t v = g16(p); return v | (uint32_t)g16(p) << 16; }
static uint64_t g64(const uint8_t **p) { uint64_t v = g32(p); return v | (uint64_t)g32(p) << 32; }

static const rp_profile_t profiles[] = {
    { 0,     0, 0   },
    { 12000, 0, 240 },  /* 20 ms */
    { 24000, 0, 480 },  /* 20 ms */
    { 24000, 1, 240 },  /* 10 ms */
    { 48000, 0, 480 },  /* 10 ms */
};

bool rp_profile(uint8_t profile, rp_profile_t *out) {
    if (profile >= sizeof profiles / sizeof profiles[0]) return false;
    *out = profiles[profile];
    return true;
}

static size_t iq_bytes(uint8_t format, uint16_t n) { return (size_t)n * 2 * (format ? 2 : 1); }

static uint8_t *put_hdr(uint8_t *buf, const rp_hdr_t *h, uint8_t type) {
    uint8_t *p = buf;
    p16(&p, RP_MAGIC);
    p8(&p, RP_VERSION);
    p8(&p, type);
    p32(&p, type == RP_HELLO ? 0 : h->session);
    p32(&p, h->seq);
    p32(&p, h->sender_ms);
    return p;
}

int rp_parse(const uint8_t *buf, size_t len, rp_hdr_t *h, const uint8_t **body, size_t *body_len) {
    if (len < RP_HDR_LEN || len > RP_MAX_DGRAM) return -1;
    const uint8_t *p = buf;
    if (g16(&p) != RP_MAGIC) return -1;
    h->version   = g8(&p);
    h->type      = g8(&p);
    h->session   = g32(&p);
    h->seq       = g32(&p);
    h->sender_ms = g32(&p);
    if (h->version != RP_VERSION) return -1;

    const uint8_t *b = buf + RP_HDR_LEN;
    size_t n = len - RP_HDR_LEN;
    switch (h->type) {
        case RP_HELLO:
            if (n < RP_HELLO_MIN_LEN || b[2] > RP_NAME_MAX || n != (size_t)RP_HELLO_MIN_LEN + b[2]) return -1;
            break;
        case RP_WELCOME: if (n != RP_WELCOME_LEN) return -1; break;
        case RP_STATE:   if (n != RP_STATE_LEN) return -1; break;
        case RP_STATUS:  if (n != RP_STATUS_LEN) return -1; break;
        case RP_BYE:     if (n != 0) return -1; break;
        case RP_IQ: {
            if (n < RP_IQ_HDR_LEN) return -1;
            uint8_t  format = b[15];
            uint16_t cnt    = (uint16_t)(b[18] | b[19] << 8);
            if (format > 1 || n != RP_IQ_HDR_LEN + iq_bytes(format, cnt)) return -1;
            break;
        }
        case RP_PSD: {
            if (n < RP_PSD_HDR_LEN) return -1;
            uint16_t cnt = (uint16_t)(b[10] | b[11] << 8);
            if (n != (size_t)RP_PSD_HDR_LEN + cnt) return -1;
            break;
        }
        case RP_TXAUDIO: {
            if (n < RP_TXAUDIO_HDR_LEN) return -1;
            uint16_t cnt = (uint16_t)(b[6] | b[7] << 8);
            if (b[4] != RP_TXA_PCM12K || cnt == 0 || cnt > RP_TXA_SAMPLES ||
                n != (size_t)RP_TXAUDIO_HDR_LEN + 2u * cnt) return -1;
            break;
        }
        default:
            return -1;
    }
    *body = b;
    *body_len = n;
    return 0;
}

size_t rp_enc_hello(uint8_t *buf, const rp_hdr_t *h, const rp_hello_t *m) {
    size_t nl = strnlen(m->name, RP_NAME_MAX);
    uint8_t *p = put_hdr(buf, h, RP_HELLO);
    p8(&p, m->min_version);
    p8(&p, m->max_version);
    p8(&p, (uint8_t)nl);
    memcpy(p, m->name, nl);
    return (size_t)(p - buf) + nl;
}

size_t rp_enc_welcome(uint8_t *buf, const rp_hdr_t *h, const rp_welcome_t *m) {
    uint8_t *p = put_hdr(buf, h, RP_WELCOME);
    p8(&p, m->version);
    p8(&p, m->role);
    p8(&p, m->tx_allowed);
    p8(&p, 0);
    p32(&p, m->min_hz);
    p32(&p, m->max_hz);
    return (size_t)(p - buf);
}

size_t rp_enc_state(uint8_t *buf, const rp_hdr_t *h, const rp_state_t *m) {
    uint8_t *p = put_hdr(buf, h, RP_STATE);
    p32(&p, m->state_seq);
    p32(&p, m->vfo_hz);
    p32(&p, m->ptt_id);
    p32(&p, m->tx_last_seq);
    p32(&p, (uint32_t)m->tune_rate);
    p32(&p, m->server_ms_echo);
    p16(&p, (uint16_t)m->filter_lo);
    p16(&p, (uint16_t)m->filter_hi);
    p8(&p, m->mode);
    p8(&p, m->iq_profile);
    p8(&p, m->psd_dec);
    p8(&p, m->psd_fps);
    p8(&p, m->tx_power);
    p8(&p, (uint8_t)m->lna_db);
    p8(&p, m->flags);
    p8(&p, 0);
    return (size_t)(p - buf);
}

size_t rp_enc_status(uint8_t *buf, const rp_hdr_t *h, const rp_status_t *m) {
    uint8_t *p = put_hdr(buf, h, RP_STATUS);
    p32(&p, m->ack_state_seq);
    p32(&p, m->head_ms_echo);
    p32(&p, m->active_ptt_id);
    p32(&p, m->hl2_centre_hz);
    p32(&p, m->flags);
    p32(&p, m->tx_ms_left);
    p16(&p, (uint16_t)m->temp_dc);
    p16(&p, m->fwd_dw);
    p8(&p, m->swr_x10);
    p8(&p, m->deny);
    p8(&p, m->iq_profile);
    p8(&p, m->psd_dec);
    p8(&p, (uint8_t)m->lna_db);
    p8(&p, 0);
    p16(&p, 0);
    return (size_t)(p - buf);
}

size_t rp_enc_bye(uint8_t *buf, const rp_hdr_t *h) {
    return (size_t)(put_hdr(buf, h, RP_BYE) - buf);
}

size_t rp_enc_iq(uint8_t *buf, const rp_hdr_t *h, const rp_iq_t *m, const void *data) {
    size_t db = iq_bytes(m->format, m->n);
    if (m->format > 1 || RP_HDR_LEN + RP_IQ_HDR_LEN + db > RP_MAX_DGRAM) return 0;
    uint8_t *p = put_hdr(buf, h, RP_IQ);
    p64(&p, m->first_tick);
    p32(&p, m->centre_hz);
    p16(&p, (uint16_t)m->cal_cdb);
    p8(&p, (uint8_t)m->exp);
    p8(&p, m->format);
    p16(&p, m->decim);
    p16(&p, m->n);
    if (m->format) {    /* 16 bit, little-endian on the wire */
        const int16_t *s = data;
        for (size_t i = 0; i < (size_t)m->n * 2; i++) p16(&p, (uint16_t)s[i]);
    } else {
        memcpy(p, data, db);
        p += db;
    }
    return (size_t)(p - buf);
}

size_t rp_enc_psd(uint8_t *buf, const rp_hdr_t *h, const rp_psd_t *m, const uint8_t *data) {
    if (RP_HDR_LEN + RP_PSD_HDR_LEN + (size_t)m->n > RP_MAX_DGRAM) return 0;
    uint8_t *p = put_hdr(buf, h, RP_PSD);
    p32(&p, m->centre_hz);
    p32(&p, m->span_hz);
    p8(&p, (uint8_t)m->ref_dbm);
    p8(&p, m->flags);
    p16(&p, m->n);
    memcpy(p, data, m->n);
    return (size_t)(p - buf) + m->n;
}

int rp_dec_hello(const uint8_t *b, size_t len, rp_hello_t *m) {
    if (len < RP_HELLO_MIN_LEN || b[2] > RP_NAME_MAX || len != (size_t)RP_HELLO_MIN_LEN + b[2]) return -1;
    m->min_version = b[0];
    m->max_version = b[1];
    m->name_len = b[2];
    memcpy(m->name, b + 3, m->name_len);
    m->name[m->name_len] = 0;
    return 0;
}

int rp_dec_welcome(const uint8_t *b, size_t len, rp_welcome_t *m) {
    if (len != RP_WELCOME_LEN) return -1;
    const uint8_t *p = b;
    m->version = g8(&p);
    m->role = g8(&p);
    m->tx_allowed = g8(&p);
    g8(&p);
    m->min_hz = g32(&p);
    m->max_hz = g32(&p);
    return 0;
}

int rp_dec_state(const uint8_t *b, size_t len, rp_state_t *m) {
    if (len != RP_STATE_LEN) return -1;
    const uint8_t *p = b;
    m->state_seq = g32(&p);
    m->vfo_hz = g32(&p);
    m->ptt_id = g32(&p);
    m->tx_last_seq = g32(&p);
    m->tune_rate = (int32_t)g32(&p);
    m->server_ms_echo = g32(&p);
    m->filter_lo = (int16_t)g16(&p);
    m->filter_hi = (int16_t)g16(&p);
    m->mode = g8(&p);
    m->iq_profile = g8(&p);
    m->psd_dec = g8(&p);
    m->psd_fps = g8(&p);
    m->tx_power = g8(&p);
    m->lna_db = (int8_t)g8(&p);
    m->flags = g8(&p);
    return 0;
}

int rp_dec_status(const uint8_t *b, size_t len, rp_status_t *m) {
    if (len != RP_STATUS_LEN) return -1;
    const uint8_t *p = b;
    m->ack_state_seq = g32(&p);
    m->head_ms_echo = g32(&p);
    m->active_ptt_id = g32(&p);
    m->hl2_centre_hz = g32(&p);
    m->flags = g32(&p);
    m->tx_ms_left = g32(&p);
    m->temp_dc = (int16_t)g16(&p);
    m->fwd_dw = g16(&p);
    m->swr_x10 = g8(&p);
    m->deny = g8(&p);
    m->iq_profile = g8(&p);
    m->psd_dec = g8(&p);
    m->lna_db = (int8_t)g8(&p);
    return 0;
}

int rp_dec_iq(const uint8_t *b, size_t len, rp_iq_t *m) {
    if (len < RP_IQ_HDR_LEN) return -1;
    const uint8_t *p = b;
    m->first_tick = g64(&p);
    m->centre_hz = g32(&p);
    m->cal_cdb = (int16_t)g16(&p);
    m->exp = (int8_t)g8(&p);
    m->format = g8(&p);
    m->decim = g16(&p);
    m->n = g16(&p);
    m->data = p;
    if (m->format > 1 || len != RP_IQ_HDR_LEN + iq_bytes(m->format, m->n)) return -1;
    if (m->decim == 0 || RP_TICK_HZ % m->decim) return -1;
    return 0;
}

int rp_dec_psd(const uint8_t *b, size_t len, rp_psd_t *m) {
    if (len < RP_PSD_HDR_LEN) return -1;
    const uint8_t *p = b;
    m->centre_hz = g32(&p);
    m->span_hz = g32(&p);
    m->ref_dbm = (int8_t)g8(&p);
    m->flags = g8(&p);
    m->n = g16(&p);
    m->data = p;
    if (len != (size_t)RP_PSD_HDR_LEN + m->n || m->span_hz == 0) return -1;
    return 0;
}

void rp_iq_sample(const rp_iq_t *m, unsigned i, float *re, float *im) {
    float scale;
    if (m->format) {
        const uint8_t *s = m->data + 4 * i;
        scale = ldexpf(1.0f, m->exp - 15);
        *re = (float)(int16_t)(s[0] | s[1] << 8) * scale;
        *im = (float)(int16_t)(s[2] | s[3] << 8) * scale;
    } else {
        const uint8_t *s = m->data + 2 * i;
        scale = ldexpf(1.0f, m->exp - 7);
        *re = (float)(int8_t)s[0] * scale;
        *im = (float)(int8_t)s[1] * scale;
    }
}

size_t rp_enc_txaudio(uint8_t *buf, const rp_hdr_t *h, const rp_txaudio_t *m, const int16_t *pcm) {
    if (m->codec != RP_TXA_PCM12K || m->n == 0 || m->n > RP_TXA_SAMPLES) return 0;
    uint8_t *p = put_hdr(buf, h, RP_TXAUDIO);
    p32(&p, m->ptt_id);
    p8(&p, m->codec);
    p8(&p, m->flags);
    p16(&p, m->n);
    for (unsigned i = 0; i < m->n; i++) p16(&p, (uint16_t)pcm[i]);
    return (size_t)(p - buf);
}

int rp_dec_txaudio(const uint8_t *b, size_t len, rp_txaudio_t *m) {
    if (len < RP_TXAUDIO_HDR_LEN) return -1;
    const uint8_t *p = b;
    m->ptt_id = g32(&p);
    m->codec  = g8(&p);
    m->flags  = g8(&p);
    m->n      = g16(&p);
    if (m->codec != RP_TXA_PCM12K || m->n == 0 || m->n > RP_TXA_SAMPLES ||
        len != (size_t)RP_TXAUDIO_HDR_LEN + 2u * m->n) return -1;
    m->data = p;
    return 0;
}

float rp_txaudio_sample(const rp_txaudio_t *m, unsigned i) {
    const uint8_t *d = m->data + 2u * i;
    return (float)(int16_t)(uint16_t)(d[0] | d[1] << 8) / 32768.0f;
}
