/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  The remote head's transmit side: remote_tx.h.
 */
#define _GNU_SOURCE
#include "remote_tx.h"
#include "remote.h"

#include <liquid/liquid.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/random.h>
#include <time.h>
#include <unistd.h>

#define IN_HZ       44100.0f        /* AUDIO_PLAY_RATE */
#define LEAD_S      0.10            /* audio sent at most this far ahead of real time */
#define BEHIND_S    0.20            /* further behind than this: the producer paused, the clock starts again */

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static bool            keyed;           /* HW_MODEM from the GUI */
static bool            dead;            /* the session went while keyed: nothing until the next press */
static uint32_t        ptt_id, last_ptt, last_seq;
static uint32_t        seq;             /* TXAUDIO's own counter: the server orders and finds losses by it */
static bool            sent_any;
static msresamp_rrrf   rs;
static int16_t         pkt[RP_TXA_SAMPLES];
static unsigned        pkt_n;
static double          t0;              /* real time of sample 0 of the pass */
static uint64_t        sent;            /* 12 kHz samples of the pass */
static bool            started;

static atomic_uint     st_active, st_flags, st_fwd, st_swr, st_deny;

static double now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* Under lock */
static void flush_pkt(void) {
    if (!pkt_n) return;
    if (ptt_id && !dead) {
        remote_net_send_txaudio(ptt_id, seq, pkt, pkt_n);
        last_seq = seq++;
        sent_any = true;
    }
    sent += pkt_n;
    pkt_n = 0;
}

void remote_tx_key(bool on) {
    pthread_mutex_lock(&lock);
    if (on && !keyed) {
        uint32_t id = 0;
        while (!id || id == last_ptt) {
            if (getrandom(&id, sizeof id, 0) != sizeof id) id = (uint32_t)(now_s() * 1e6) ^ last_ptt;
        }
        ptt_id = last_ptt = id;
        keyed = true;
        dead = false;
        sent_any = false;
        started = false;
        pkt_n = 0;
        sent = 0;
        if (rs) msresamp_rrrf_reset(rs);
        else rs = msresamp_rrrf_create(RP_TXA_RATE / IN_HZ, 60.0f);
        fprintf(stderr, "remote_tx: key, ptt_id %u\n", ptt_id);
    } else if (!on && keyed) {
        flush_pkt();
        fprintf(stderr, "remote_tx: release, %llu samples, last seq %u\n", (unsigned long long)sent, last_seq);
        keyed = false;
        ptt_id = 0;
        dead = false;
    }
    pthread_mutex_unlock(&lock);
    /* STATE at once: hw_remote.c bumps want.gen */
}

bool remote_tx_audio(const int16_t *samples, size_t n) {
    float  x[512], y[512];
    double wait = 0;

    pthread_mutex_lock(&lock);
    if (!keyed) {
        pthread_mutex_unlock(&lock);
        return false;
    }
    if (!started) {
        t0 = now_s();
        started = true;
    }
    while (n) {
        unsigned k = n > 160 ? 160 : (unsigned)n;   /* 160 in, at most ~45 out */
        unsigned ny = 0;
        for (unsigned i = 0; i < k; i++) x[i] = samples[i] / 32768.0f;
        msresamp_rrrf_execute(rs, x, k, y, &ny);
        for (unsigned i = 0; i < ny; i++) {
            float v = y[i] * 32767.0f;
            pkt[pkt_n++] = (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : (int)v);
            if (pkt_n == RP_TXA_SAMPLES) flush_pkt();
        }
        samples += k;
        n -= k;
    }
    /* Paced as a sound card: this call returns when what it sent is no more than LEAD_S ahead */
    double now = now_s(), pos = (double)sent / RP_TXA_RATE;
    if (now - t0 > pos + BEHIND_S) t0 = now - pos;          /* the app paused: no burst to catch up */
    wait = (t0 + pos - LEAD_S) - now;
    pthread_mutex_unlock(&lock);
    if (wait > 0) usleep((useconds_t)(wait * 1e6));
    return true;
}

bool remote_tx_wait(void) {
    double wait;

    pthread_mutex_lock(&lock);
    if (!keyed) {
        pthread_mutex_unlock(&lock);
        return false;
    }
    flush_pkt();
    wait = started ? t0 + (double)sent / RP_TXA_RATE - now_s() : 0;
    pthread_mutex_unlock(&lock);
    if (wait > 0) usleep((useconds_t)(wait * 1e6));
    return true;
}

void remote_tx_state(uint32_t *id, uint32_t *ls) {
    pthread_mutex_lock(&lock);
    *id = dead ? 0 : ptt_id;
    *ls = last_seq;
    pthread_mutex_unlock(&lock);
}

void remote_tx_session_lost(void) {
    pthread_mutex_lock(&lock);
    if (keyed && !dead) {
        dead = true;
        fprintf(stderr, "remote_tx: session lost while keyed: this press no longer transmits\n");
    }
    pthread_mutex_unlock(&lock);
    atomic_store(&st_active, 0);
    atomic_store(&st_flags, 0);
}

void remote_tx_status(uint32_t active, uint32_t flags, uint16_t fwd_dw, uint8_t swr_x10, uint8_t deny) {
    static uint8_t last_deny;

    atomic_store(&st_active, active);
    atomic_store(&st_flags, flags);
    atomic_store(&st_fwd, fwd_dw);
    atomic_store(&st_swr, swr_x10);
    atomic_store(&st_deny, deny);
    if (deny != last_deny) {
        static const char *why[] = { "-", "TX off on the server", "role", "outside the bands", "link lost",
                                     "maximum time", "SWR", "temperature", "HL2 not answering", "pass already ended",
                                     "mode cannot transmit", "server stalled" };
        if (deny) fprintf(stderr, "remote_tx: server: %s\n", deny < sizeof why / sizeof why[0] ? why[deny] : "?");
        last_deny = deny;
    }
}

bool remote_tx_on_air(void) {
    uint32_t id;

    pthread_mutex_lock(&lock);
    id = dead ? 0 : ptt_id;
    pthread_mutex_unlock(&lock);
    return id && atomic_load(&st_active) == id && (atomic_load(&st_flags) & RP_ST_TX);
}

bool remote_tx_keyed(void) {
    pthread_mutex_lock(&lock);
    bool k = keyed;
    pthread_mutex_unlock(&lock);
    return k;
}

void remote_tx_meters(uint8_t *pwr_dw, uint8_t *swr_x10) {
    unsigned f = atomic_load(&st_fwd);
    *pwr_dw = (uint8_t)(f > 255 ? 255 : f);
    *swr_x10 = (uint8_t)atomic_load(&st_swr);
}
