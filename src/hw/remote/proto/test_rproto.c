/* Unit tests for rproto: make -C src/hw/remote/proto test */
#include "rproto.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: CHECK(%s)\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static rp_hdr_t hdr(uint32_t session, uint32_t seq) {
    return (rp_hdr_t){ .session = session, .seq = seq, .sender_ms = 0xA1B2C3D4 };
}

static void test_lengths(void) {
    uint8_t b[RP_MAX_DGRAM];
    rp_hdr_t h = hdr(7, 1);
    rp_state_t st = {0};
    rp_status_t ss = {0};
    rp_welcome_t w = {0};
    rp_hello_t he = { .min_version = 0, .max_version = 0, .name = "x6200" };

    CHECK(rp_enc_state(b, &h, &st) == RP_HDR_LEN + 36);
    CHECK(rp_enc_status(b, &h, &ss) == RP_HDR_LEN + 36);
    CHECK(rp_enc_welcome(b, &h, &w) == RP_HDR_LEN + 12);
    CHECK(rp_enc_hello(b, &h, &he) == RP_HDR_LEN + 3 + 5);
    CHECK(rp_enc_bye(b, &h) == RP_HDR_LEN);

    /* Every profile's packet fits in one datagram */
    for (uint8_t p = 1; p <= 4; p++) {
        rp_profile_t pr;
        CHECK(rp_profile(p, &pr));
        size_t len = RP_HDR_LEN + RP_IQ_HDR_LEN + (size_t)pr.per_pkt * 2 * (pr.format ? 2 : 1);
        CHECK(len <= RP_MAX_DGRAM);
    }
    CHECK(RP_HDR_LEN + RP_PSD_HDR_LEN + RP_PSD_BINS <= RP_MAX_DGRAM);
    rp_profile_t pr;
    CHECK(!rp_profile(5, &pr));
}

static void test_header_and_hello(void) {
    uint8_t b[RP_MAX_DGRAM];
    rp_hdr_t h = hdr(0xDEADBEEF, 0xFFFFFFFF), g;
    rp_hello_t he = { .min_version = 0, .max_version = 0, .name = "head" }, d;
    const uint8_t *body;
    size_t bl, len = rp_enc_hello(b, &h, &he);

    CHECK(b[0] == 0x52 && b[1] == 0x48);    /* 0x4852 little-endian */
    CHECK(rp_parse(b, len, &g, &body, &bl) == 0);
    CHECK(g.type == RP_HELLO && g.session == 0);  /* HELLO always carries session 0 */
    CHECK(g.seq == 0xFFFFFFFF && g.sender_ms == 0xA1B2C3D4);
    CHECK(rp_dec_hello(body, bl, &d) == 0 && !strcmp(d.name, "head"));

    /* Rejections */
    CHECK(rp_parse(b, len - 1, &g, &body, &bl) < 0);        /* length does not match name_len */
    b[0] ^= 1;
    CHECK(rp_parse(b, len, &g, &body, &bl) < 0);            /* magic */
    b[0] ^= 1;
    b[2] = 1;
    CHECK(rp_parse(b, len, &g, &body, &bl) < 0);            /* version */
    b[2] = 0;
    b[3] = 0x7E;
    CHECK(rp_parse(b, len, &g, &body, &bl) < 0);            /* type */
    CHECK(rp_parse(b, 10, &g, &body, &bl) < 0);             /* short */
}

static void test_state_status_roundtrip(void) {
    uint8_t b[RP_MAX_DGRAM];
    rp_hdr_t h = hdr(42, 3), g;
    rp_state_t s = { .state_seq = 0x80000001, .vfo_hz = 7074000, .tune_rate = -1500, .server_ms_echo = 99,
                     .filter_lo = -2800, .filter_hi = -100, .mode = RP_MODE_LSB, .iq_profile = 2,
                     .psd_dec = 1, .psd_fps = 10, .lna_db = -12 }, d;
    const uint8_t *body;
    size_t bl;

    CHECK(rp_parse(b, rp_enc_state(b, &h, &s), &g, &body, &bl) == 0);
    CHECK(g.session == 42 && rp_dec_state(body, bl, &d) == 0);
    CHECK(d.state_seq == s.state_seq && d.vfo_hz == 7074000 && d.tune_rate == -1500);
    CHECK(d.filter_lo == -2800 && d.filter_hi == -100 && d.lna_db == -12 && d.ptt_id == 0);
    CHECK(d.iq_profile == 2 && d.psd_dec == 1 && d.psd_fps == 10);

    rp_status_t st = { .ack_state_seq = 5, .hl2_centre_hz = 7100000, .flags = RP_ST_HL2 | RP_ST_RETUNE,
                       .temp_dc = -55, .lna_db = 48, .deny = 4 }, e;
    CHECK(rp_parse(b, rp_enc_status(b, &h, &st), &g, &body, &bl) == 0);
    CHECK(rp_dec_status(body, bl, &e) == 0);
    CHECK(e.ack_state_seq == 5 && e.hl2_centre_hz == 7100000 && e.flags == (RP_ST_HL2 | RP_ST_RETUNE));
    CHECK(e.temp_dc == -55 && e.lna_db == 48 && e.deny == 4);
}

static void test_iq(void) {
    uint8_t b[RP_MAX_DGRAM];
    rp_hdr_t h = hdr(1, 1), g;
    int8_t  d8[480 * 2];
    int16_t d16[240 * 2];
    const uint8_t *body;
    size_t bl;
    rp_iq_t m = { .first_tick = 0x123456789ULL, .centre_hz = 7074000, .cal_cdb = -1234, .exp = -3,
                  .format = 0, .decim = 16, .n = 480 }, d;
    float re, im;

    for (int i = 0; i < 960; i++) d8[i] = (int8_t)(i % 2 ? -128 : 64);
    size_t len = rp_enc_iq(b, &h, &m, d8);
    CHECK(len == RP_HDR_LEN + RP_IQ_HDR_LEN + 960);
    CHECK(rp_parse(b, len, &g, &body, &bl) == 0 && rp_dec_iq(body, bl, &d) == 0);
    CHECK(d.first_tick == 0x123456789ULL && d.n == 480 && d.cal_cdb == -1234 && d.exp == -3);
    rp_iq_sample(&d, 10, &re, &im);
    CHECK(fabsf(re - 0.5f / 8) < 1e-7f && fabsf(im + 1.0f / 8) < 1e-7f);   /* 64/128 * 2^-3, -128/128 * 2^-3 */
    CHECK(rp_parse(b, len - 2, &g, &body, &bl) < 0);

    for (int i = 0; i < 480; i++) d16[i] = (int16_t)(i % 2 ? -16384 : 32767);
    m.format = 1; m.n = 240; m.exp = 0; m.decim = 16;
    len = rp_enc_iq(b, &h, &m, d16);
    CHECK(rp_parse(b, len, &g, &body, &bl) == 0 && rp_dec_iq(body, bl, &d) == 0);
    rp_iq_sample(&d, 3, &re, &im);
    CHECK(fabsf(re - 32767.0f / 32768) < 1e-6f && fabsf(im + 0.5f) < 1e-6f);

    /* Too big for a datagram */
    m.format = 1; m.n = 480;
    CHECK(rp_enc_iq(b, &h, &m, d16) == 0);
    /* A decimation that does not divide the tick rate */
    m.format = 0; m.n = 10; m.decim = 7;
    len = rp_enc_iq(b, &h, &m, d8);
    CHECK(rp_parse(b, len, &g, &body, &bl) == 0 && rp_dec_iq(body, bl, &d) < 0);
}

static void test_psd(void) {
    uint8_t b[RP_MAX_DGRAM], row[RP_PSD_BINS];
    rp_hdr_t h = hdr(9, 2), g;
    rp_psd_t m = { .centre_hz = 7100000, .span_hz = 384000, .ref_dbm = -128, .n = RP_PSD_BINS }, d;
    const uint8_t *body;
    size_t bl;

    for (int i = 0; i < RP_PSD_BINS; i++) row[i] = (uint8_t)i;
    size_t len = rp_enc_psd(b, &h, &m, row);
    CHECK(len == RP_HDR_LEN + RP_PSD_HDR_LEN + RP_PSD_BINS);
    CHECK(rp_parse(b, len, &g, &body, &bl) == 0 && rp_dec_psd(body, bl, &d) == 0);
    CHECK(d.centre_hz == 7100000 && d.span_hz == 384000 && d.ref_dbm == -128 && d.data[100] == 100);
}

static void test_txaudio(void) {
    uint8_t  b[RP_MAX_DGRAM];
    rp_hdr_t h = hdr(0xABCD, 9), hh;
    int16_t  pcm[RP_TXA_SAMPLES];
    for (int i = 0; i < RP_TXA_SAMPLES; i++) pcm[i] = (int16_t)(i * 137 - 16000);
    pcm[0] = -32768; pcm[1] = 32767;
    rp_txaudio_t m = { .ptt_id = 77, .codec = RP_TXA_PCM12K, .n = RP_TXA_SAMPLES }, d;
    size_t len = rp_enc_txaudio(b, &h, &m, pcm);
    CHECK(len == RP_HDR_LEN + RP_TXAUDIO_HDR_LEN + 2 * RP_TXA_SAMPLES);
    CHECK(len <= RP_MAX_DGRAM);
    const uint8_t *body; size_t bl;
    CHECK(rp_parse(b, len, &hh, &body, &bl) == 0 && hh.type == RP_TXAUDIO);
    CHECK(rp_dec_txaudio(body, bl, &d) == 0);
    CHECK(d.ptt_id == 77 && d.n == RP_TXA_SAMPLES);
    CHECK(rp_txaudio_sample(&d, 0) == -1.0f);
    CHECK(rp_txaudio_sample(&d, 5) == (float)pcm[5] / 32768.0f);
    CHECK(rp_parse(b, len - 2, &hh, &body, &bl) != 0);          /* short */
    b[RP_HDR_LEN + 4] = 0;                                       /* unknown codec */
    CHECK(rp_parse(b, len, &hh, &body, &bl) != 0);
    m.n = RP_TXA_SAMPLES + 1;
    CHECK(rp_enc_txaudio(b, &h, &m, pcm) == 0);
    m.n = 0;
    CHECK(rp_enc_txaudio(b, &h, &m, pcm) == 0);
}

static void test_seq(void) {
    CHECK(rp_seq_newer(1, 0));
    CHECK(!rp_seq_newer(0, 1));
    CHECK(rp_seq_newer(0, 0xFFFFFFFF));         /* wrapped */
    CHECK(rp_seq_newer(5, 0xFFFFFFF0));
    CHECK(!rp_seq_newer(0xFFFFFFF0, 5));
    CHECK(!rp_seq_newer(7, 7));
}

int main(void) {
    test_lengths();
    test_header_and_hello();
    test_state_status_roundtrip();
    test_iq();
    test_psd();
    test_txaudio();
    test_seq();
    if (fails) {
        fprintf(stderr, "%d failed\n", fails);
        return 1;
    }
    puts("rproto: all tests passed");
    return 0;
}
