/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  The remote head's receiver: the server's IQ window demodulated here (liquid-dsp, a stand-in until
 *  WDSP is measured on the X6200, HANDOFF.md), played as a listener (audio.h), the S-meter from the
 *  passband's power and the packet's calibration.
 *
 *  The mixer's phase comes from each packet's first_tick: the server mixes the window down with
 *  phase -2pi*(centre*tick mod 384000)/384000 (PROTOCOL.md section 7), so mixing by (vfo - centre) at
 *  the same absolute tick lands every window on the same phase. A moved window joins without a click
 *  and needs no state carried across the change (the section's theta correction, done statelessly).
 *
 *  Jitter: packets queue by first_tick; playing starts at PREBUFFER_MS, a gap is played as silence
 *  of its length, more than MAX_BUFFER_MS queued drops the oldest (the HL2's clock against the
 *  sound card's). The speaker's stream keeps 100 ms at most (audio_user_open), so what PREBUFFER_MS
 *  filled stays the delay: a queue that runs dry between packets plays on, one dry for DRY_MS
 *  (the network gone) fills PREBUFFER_MS again. What a burst after a stall left queued goes by
 *  trim_queue: queued more than TRIM_ABOVE_MS all through TRIM_WINDOW_MS, the oldest go down to
 *  about TRIM_TO_MS. Measured before (2027-01-02): 0.8 s from the antenna to the speaker, the
 *  stream's 800 ms.
 */
#define _GNU_SOURCE
#include "remote.h"
#include "remote_tx.h"
#include "../../audio.h"
#include "../../dsp.h"

#include <complex.h>
#include <liquid/liquid.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define QUEUE           64      /* packets: 1.28 s of profile 2 */
#define MAX_N           512
#define PREBUFFER_MS    80
#define MAX_BUFFER_MS   400
#define MAX_GAP_MS      500
#define DRY_MS          200
#define TRIM_WINDOW_MS  2000
#define TRIM_ABOVE_MS   40
#define TRIM_TO_MS      20
#define TAPS            191
#define AUDIO_CHUNK     1024

typedef struct {
    uint64_t tick;
    uint32_t centre;
    int16_t  cal_cdb;
    uint16_t decim, n;
    float complex iq[MAX_N];
} pkt_t;

static pthread_mutex_t qlock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  qcond = PTHREAD_COND_INITIALIZER;
static pkt_t           queue[QUEUE];
static int             q_head, q_len;
static atomic_bool     reset_req;
static atomic_int      smeter = -140;

int16_t remote_smeter_dbm(void) { return (int16_t)atomic_load(&smeter); }

static uint32_t pkt_ms(const pkt_t *p) { return (uint32_t)((uint64_t)p->n * p->decim * 1000 / RP_TICK_HZ); }

static uint32_t queued_ms(void) {
    uint32_t ms = 0;
    for (int i = 0; i < q_len; i++) {
        const pkt_t *p = &queue[(q_head + i) % QUEUE];
        ms += (uint32_t)((uint64_t)p->n * p->decim * 1000 / RP_TICK_HZ);
    }
    return ms;
}

void remote_rx_push(const rp_iq_t *iq) {
    if (iq->n == 0 || iq->n > MAX_N) return;

    pthread_mutex_lock(&qlock);
    if (q_len == QUEUE) {           /* full: the oldest goes */
        q_head = (q_head + 1) % QUEUE;
        q_len--;
    }
    /* In order of first_tick: a late packet goes in its place, a duplicate is dropped */
    int pos = q_len;
    while (pos > 0 && queue[(q_head + pos - 1) % QUEUE].tick > iq->first_tick) pos--;
    if (pos > 0 && queue[(q_head + pos - 1) % QUEUE].tick == iq->first_tick) {
        pthread_mutex_unlock(&qlock);
        return;
    }
    for (int i = q_len; i > pos; i--) queue[(q_head + i) % QUEUE] = queue[(q_head + i - 1) % QUEUE];

    pkt_t *p = &queue[(q_head + pos) % QUEUE];
    p->tick = iq->first_tick;
    p->centre = iq->centre_hz;
    p->cal_cdb = iq->cal_cdb;
    p->decim = iq->decim;
    p->n = iq->n;
    for (unsigned i = 0; i < iq->n; i++) {
        float re, im;
        rp_iq_sample(iq, i, &re, &im);
        p->iq[i] = re + im * I;
    }
    q_len++;
    pthread_cond_signal(&qcond);
    pthread_mutex_unlock(&qlock);
}

void remote_rx_reset(void) {
    atomic_store(&reset_req, true);
    pthread_mutex_lock(&qlock);
    q_len = 0;
    pthread_cond_signal(&qcond);
    pthread_mutex_unlock(&qlock);
}

/* With qlock held, before a packet is taken: true when the oldest were dropped (see the top). The
 * lowest the queue was over the window is what the network's jitter did not need */
static uint32_t trim_low = UINT32_MAX;
static uint64_t trim_from;

static bool trim_queue(uint64_t now_ms) {
    uint32_t q = queued_ms();
    bool     cut = false;

    if (q < trim_low) trim_low = q;
    if (now_ms - trim_from < TRIM_WINDOW_MS) return false;
    if (trim_low != UINT32_MAX && trim_low > TRIM_ABOVE_MS) {
        uint32_t drop = trim_low - TRIM_TO_MS;
        while (q_len > 1 && drop >= pkt_ms(&queue[q_head])) {
            drop -= pkt_ms(&queue[q_head]);
            q_head = (q_head + 1) % QUEUE;
            q_len--;
            cut = true;
        }
    }
    trim_low = UINT32_MAX;
    trim_from = now_ms;
    return cut;
}

static uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

/* ---- The demodulator -------------------------------------------------------------------- */

typedef struct {
    unsigned      rate;         /* the window's sample rate */
    uint8_t       mode;
    int16_t       lo, hi;
    firfilt_cccf  bp;
    resamp_rrrf   rs;
    float         agc_env;
    float complex fm_last;
    float         dc;
} demod_t;

static demod_t d;

static void demod_setup(unsigned rate, const remote_tune_t *t) {
    float         h[TAPS];
    float complex hc[TAPS];
    float         bw = (float)(t->hi - t->lo), fc = (float)(t->hi + t->lo) / 2.0f;

    if (d.bp) firfilt_cccf_destroy(d.bp);
    if (d.rs && d.rate != rate) {
        resamp_rrrf_destroy(d.rs);
        d.rs = NULL;
    }
    if (bw < 50.0f) bw = 50.0f;
    /* A low pass of half the passband, moved up to the passband's middle: complex taps, one side only */
    liquid_firdes_kaiser(TAPS, bw / 2.0f / (float)rate, 70.0f, 0.0f, h);
    float sum = 0.0f;
    for (int k = 0; k < TAPS; k++) sum += h[k];
    for (int k = 0; k < TAPS; k++) {        /* unity gain in the passband, so the S-meter reads true */
        float ph = 2.0f * (float)M_PI * fc / (float)rate * (float)(k - (TAPS - 1) / 2);
        hc[k] = h[k] / sum * cexpf(I * ph);
    }
    d.bp = firfilt_cccf_create(hc, TAPS);
    if (!d.rs) d.rs = resamp_rrrf_create_default((float)AUDIO_PLAY_RATE / (float)rate);
    d.rate = rate;
    d.mode = t->mode;
    d.lo = t->lo;
    d.hi = t->hi;
}

/* One sample after the filter to audio */
static float detect(float complex y) {
    switch (d.mode) {
        case RP_MODE_AM:
        case RP_MODE_SAM: {
            float a = cabsf(y);
            d.dc += (a - d.dc) * 0.0005f;
            return a - d.dc;
        }
        case RP_MODE_FM: {
            float v = cargf(y * conjf(d.fm_last)) * 0.3f;
            d.fm_last = y;
            return v;
        }
        default:
            return crealf(y);
    }
}

/* Peak AGC: fast attack, about 0.5 s decay, at most 80 dB of gain */
static float agc(float x) {
    float a = fabsf(x);
    if (d.mode == RP_MODE_FM) return x;
    if (a > d.agc_env) d.agc_env = a;
    else d.agc_env *= 1.0f - 1.0f / (0.5f * (float)d.rate);
    float env = d.agc_env > 1e-4f ? d.agc_env : 1e-4f;
    return x * 0.3f / env;
}

static int16_t   out[AUDIO_CHUNK];
static int16_t   dec[AUDIO_CHUNK];     /* the same audio before the volume: for the decoders */
static size_t    out_n;
static bool      audio_open;

static bool go_on(void) { return !atomic_load(&reset_req); }

static void audio_put(float v, float vol) {
    float y[4];
    unsigned nw = 0;

    resamp_rrrf_execute(d.rs, v, y, &nw);
    for (unsigned i = 0; i < nw; i++) {
        float s = y[i] * vol * 32767.0f, u = y[i] * 32767.0f;
        dec[out_n] = (int16_t)(u > 32767.0f ? 32767 : u < -32767.0f ? -32767 : u);
        out[out_n++] = (int16_t)(s > 32767.0f ? 32767 : s < -32767.0f ? -32767 : s);
        if (out_n == AUDIO_CHUNK) {
            bool keyed = remote_tx_keyed();
            /* The decoders (FT8 and the other apps) take it here, at full scale: the capture they read on the
             * radio comes after the base's volume, and with the volume down FT8 decoded nothing. Keyed: the
             * HL2's receiver hears its own transmitter, silence instead, so their timing goes on */
            if (keyed) memset(dec, 0, sizeof dec);
            dsp_put_audio_samples(out_n, dec);
            if (!audio_open) audio_open = audio_listen_open(AUDIO_USER_SDR) >= 0;
            if (audio_open && !keyed) audio_listen_play(AUDIO_USER_SDR, out, out_n, go_on, 500);
            out_n = 0;
        }
    }
}

/* On the X6200 the base applies HW_RXVOL itself: in voice_rec our audio comes in on its line-in and goes
 * through its speaker driver, whose gain follows the volume. So the audio goes out at full scale here; a
 * second gain took the volume twice (measured on the radio: VOL 3 left the audio at -71 dBFS, inaudible,
 * while other Linux audio was heard). The PC's stub has no volume of its own: there it is applied here */
static float volume(int32_t v) {
#ifdef HOST_BUILD
    if (v <= 0) return 1.0f;
    float x = (float)(v > 55 ? 55 : v) / 55.0f;
    return x * x;
#else
    (void)v;
    return 1.0f;
#endif
}

static void process(const pkt_t *p, const remote_tune_t *t) {
    unsigned rate = RP_TICK_HZ / p->decim;

    if (!d.bp || rate != d.rate || t->mode != d.mode || t->lo != d.lo || t->hi != d.hi) demod_setup(rate, t);

    /* The mixer from the absolute tick (see the top): exp(-j*2pi*(vfo - centre)*tick/384000) */
    int64_t off  = (int64_t)t->vfo_hz - (int64_t)p->centre;
    int64_t m    = ((off % (int64_t)RP_TICK_HZ) * (int64_t)(p->tick % RP_TICK_HZ)) % (int64_t)RP_TICK_HZ;
    double  ph   = -2.0 * M_PI * (double)m / RP_TICK_HZ;
    float complex rot  = cexpf(I * (float)(-2.0 * M_PI * (double)off * p->decim / RP_TICK_HZ));
    float complex mix  = cexpf(I * (float)ph);
    float   pow_sum = 0.0f, vol = volume(t->rx_vol);

    for (unsigned i = 0; i < p->n; i++) {
        float complex x = p->iq[i] * mix, y;
        mix *= rot;
        firfilt_cccf_push(d.bp, x);
        firfilt_cccf_execute(d.bp, &y);
        pow_sum += crealf(y) * crealf(y) + cimagf(y) * cimagf(y);
        audio_put(agc(detect(y)), vol);
    }
    /* dBm in the passband: 10 log10 of the mean power, plus the packet's calibration */
    float dbm = 10.0f * log10f(pow_sum / (float)p->n + 1e-20f) + (float)p->cal_cdb / 100.0f;
    atomic_store(&smeter, (int)lrintf(dbm < -150.0f ? -150.0f : dbm > 0.0f ? 0.0f : dbm));
}

static void silence(unsigned samples) {
    float vol = 1.0f;
    for (unsigned i = 0; i < samples && d.rs; i++) audio_put(0.0f, vol);
}

static void *rx_thread(void *arg) {
    uint64_t next_tick = 0, last_take = 0;
    bool     playing = false;
    pkt_t    p;

    (void)arg;
    audio_listen_begin(AUDIO_USER_SDR);
    for (;;) {
        pthread_mutex_lock(&qlock);
        for (;;) {
            if (atomic_exchange(&reset_req, false)) {
                playing = false;
                next_tick = 0;
                out_n = 0;
                if (audio_open) {
                    audio_listen_end(AUDIO_USER_SDR);   /* what is queued goes, the speaker is given back */
                    audio_listen_begin(AUDIO_USER_SDR);
                    audio_open = false;
                }
                atomic_store(&smeter, -140);
            }
            uint64_t t = now_ms();
            if (playing && t - last_take > DRY_MS) playing = false;    /* the network was gone: fill again */
            if (!playing && q_len && queued_ms() >= PREBUFFER_MS) {
                playing = true;
                trim_low = UINT32_MAX;
                trim_from = t;
            }
            if (playing && q_len) break;
            pthread_cond_wait(&qcond, &qlock);
        }
        while (queued_ms() > MAX_BUFFER_MS && q_len > 1) {     /* too far behind: catch up */
            q_head = (q_head + 1) % QUEUE;
            q_len--;
            next_tick = 0;
        }
        last_take = now_ms();
        if (trim_queue(last_take)) next_tick = 0;
        p = queue[q_head];
        q_head = (q_head + 1) % QUEUE;
        q_len--;
        pthread_mutex_unlock(&qlock);

        if (next_tick && p.tick < next_tick) continue;     /* already played past it */
        if (next_tick && p.tick > next_tick) {              /* lost packets: their time as silence */
            uint64_t gap = (p.tick - next_tick) / p.decim;
            if (gap * 1000 / (RP_TICK_HZ / p.decim) <= MAX_GAP_MS) silence((unsigned)gap);
        }
        remote_tune_t t = remote_tune_now();
        process(&p, &t);
        next_tick = p.tick + (uint64_t)p.n * p.decim;
    }
    return NULL;
}

void remote_rx_start(void) {
    pthread_t t;
    if (pthread_create(&t, NULL, rx_thread, NULL) == 0) pthread_detach(t);
}
