/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  remote_tx.c on this PC, the network replaced by a recorder: keying, 44.1 -> 12 kHz, the pacing
 *  (audio_play blocks as a sound card would), TXAUDIO's own sequence, the release, a lost session.
 *  host/remote.sh test runs it.
 */
#include "../remote_tx.h"
#include "../remote.h"

#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

/* the recorder in place of remote_net.c */
#define MAXP 400
static struct { uint32_t ptt, seq; unsigned n; } pk[MAXP];
static int16_t  pcm[MAXP * RP_TXA_SAMPLES];
static unsigned npk, npcm;

void remote_net_send_txaudio(uint32_t ptt_id, uint32_t seq, const int16_t *p, unsigned n) {
    if (npk >= MAXP) return;
    pk[npk].ptt = ptt_id; pk[npk].seq = seq; pk[npk].n = n;
    memcpy(pcm + npcm, p, n * sizeof *p);
    npcm += n;
    npk++;
}

static double now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void play_tone(double secs, double hz, double amp) {
    static uint64_t k;
    int16_t blk[1024];
    size_t total = (size_t)(secs * 44100);
    for (size_t done = 0; done < total; done += 1024) {
        size_t n = total - done < 1024 ? total - done : 1024;
        for (size_t i = 0; i < n; i++, k++) blk[i] = (int16_t)lrint(amp * 32767 * sin(2 * M_PI * hz * k / 44100.0));
        CHECK(remote_tx_audio(blk, n));
    }
}

int main(void) {
    uint32_t id, ls;
    int16_t  blk[64] = { 0 };

    remote_tx_state(&id, &ls);
    CHECK(id == 0);
    CHECK(!remote_tx_audio(blk, 64));           /* not keyed: the speaker's */
    CHECK(!remote_tx_wait());

    /* a pass: 1.0 s of 1325 Hz */
    remote_tx_key(true);
    remote_tx_state(&id, &ls);
    uint32_t first = id;
    CHECK(id != 0 && remote_tx_keyed() && !remote_tx_on_air());
    double t0 = now_s();
    play_tone(1.0, 1325, 0.8);
    double t_play = now_s() - t0;
    CHECK(remote_tx_wait());
    double t_wait = now_s() - t0;
    printf("1.0 s of audio: audio_play took %.3f s, with the wait %.3f s; %u packets, %u samples\n",
           t_play, t_wait, npk, npcm);
    CHECK(t_play > 0.85 && t_play < 0.95);      /* 0.1 s ahead of real time */
    CHECK(t_wait > 0.97 && t_wait < 1.05);
    CHECK(abs((int)npcm - 12000) < 30);
    for (unsigned i = 0; i < npk; i++) {
        CHECK(pk[i].ptt == first && pk[i].seq == i);
        if (i + 1 < npk) CHECK(pk[i].n == RP_TXA_SAMPLES);
    }
    /* the tone at 12 kHz: 1325 Hz, the level kept */
    double complex s = 0, s2 = 0;
    unsigned a = 1200, b = npcm - 200;
    for (unsigned i = a; i < b; i++) {
        s += pcm[i] / 32768.0 * cexp(-I * 2 * M_PI * 1325 * i / 12000.0);
        s2 += pcm[i] / 32768.0 * cexp(-I * 2 * M_PI * 1500 * i / 12000.0);
    }
    double amp = 2 * cabs(s) / (b - a), off = 2 * cabs(s2) / (b - a);
    printf("tone at 12 kHz: 1325 Hz amplitude %.3f (0.8 in), 1500 Hz %.4f\n", amp, off);
    CHECK(fabs(amp - 0.8) < 0.02 && off < 0.02);

    /* the server confirms */
    remote_tx_status(first, RP_ST_TX | RP_ST_HL2, 4, 12, 0);
    CHECK(remote_tx_on_air());
    uint8_t pw, sw;
    remote_tx_meters(&pw, &sw);
    CHECK(pw == 4 && sw == 12);
    remote_tx_status(first + 1, RP_ST_TX, 4, 12, 0);        /* another pass: not ours */
    CHECK(!remote_tx_on_air());

    /* release */
    unsigned before = npk;
    remote_tx_key(false);
    remote_tx_state(&id, &ls);
    CHECK(id == 0 && ls == pk[npk - 1].seq && npk == before);   /* the wait flushed the tail already */
    CHECK(!remote_tx_keyed() && !remote_tx_on_air());

    /* a new press: a new id; the session lost while keyed: nothing more goes, STATE says 0, but the audio
     * still does not go to the speaker */
    remote_tx_key(true);
    remote_tx_state(&id, &ls);
    CHECK(id != 0 && id != first);
    uint32_t second = id;
    play_tone(0.2, 1000, 0.5);
    CHECK(pk[npk - 1].ptt == second && pk[before].seq == pk[before - 1].seq + 1);   /* the sequence runs on */
    remote_tx_session_lost();
    remote_tx_state(&id, &ls);
    CHECK(id == 0);
    before = npk;
    play_tone(0.2, 1000, 0.5);
    CHECK(npk == before);
    remote_tx_status(second, RP_ST_TX, 4, 12, 0);
    CHECK(!remote_tx_on_air());
    remote_tx_key(false);
    remote_tx_key(true);
    remote_tx_state(&id, &ls);
    CHECK(id != 0 && id != second);
    remote_tx_key(false);

    if (fails) {
        fprintf(stderr, "test_tx: %d failed\n", fails);
        return 1;
    }
    puts("test_tx: all passed");
    return 0;
}
