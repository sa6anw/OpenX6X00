/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  The remote head behind hw.h (remote.h): the local radio's calls passed on, the dial, mode and filter
 *  kept for the server, the spectrum from the server's PSD rows, the S-meter from the IQ window.
 *  Every call returns at once: radio.c holds its lock around them.
 */
#include "local.h"
#include "remote.h"
#include "remote_tx.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static remote_want_t   want = {
    .freq = {7074000, 14074000},
    .mode = {radio_mode_usb, radio_mode_usb},
    .filter_lo = 100, .filter_hi = 2900,
    .key_tone = 600,
};

void remote_lock(void) { pthread_mutex_lock(&lock); }
void remote_unlock(void) { pthread_mutex_unlock(&lock); }
remote_want_t *remote_want(void) { return &want; }

static void changed(void) { want.gen++; }

remote_tune_t remote_tune_now(void) {
    remote_tune_t t;

    remote_lock();
    int          v    = want.vfo & 1;
    radio_mode_t m    = want.mode[v];
    int32_t      lo   = want.filter_lo, hi = want.filter_hi, tone = want.key_tone;

    t.vfo_hz = (uint32_t)want.freq[v];
    t.rx_vol = want.rx_vol;
    remote_unlock();

    if (hi <= lo) hi = lo + 100;
    switch (m) {
        case radio_mode_lsb: case radio_mode_lsb_dig:
            t.mode = RP_MODE_LSB; t.lo = -hi; t.hi = -lo; break;
        case radio_mode_cw:     /* CW-U: the carrier on the dial heard at the pitch */
            t.mode = RP_MODE_CWU; t.lo = lo - tone; t.hi = hi - tone; break;
        case radio_mode_cwr:
            t.mode = RP_MODE_CWL; t.lo = tone - hi; t.hi = tone - lo; break;
        case radio_mode_am:
            t.mode = RP_MODE_AM; t.lo = -hi; t.hi = hi; break;
        case radio_mode_sam:
            t.mode = RP_MODE_SAM; t.lo = -hi; t.hi = hi; break;
        case radio_mode_nfm: case radio_mode_wfm:
            t.mode = RP_MODE_FM; t.lo = -hi; t.hi = hi; break;
        default:
            t.mode = RP_MODE_USB; t.lo = lo; t.hi = hi; break;
    }
    return t;
}

/* ---- hw.h ------------------------------------------------------------------------------- */

bool hw_init(void) {
    if (!local_hw_init()) return false;
    remote_rx_start();
    remote_net_start();
    return true;
}

bool hw_control_init(void) { return local_hw_control_init(); }
void hw_bb_reset(void) { local_hw_bb_reset(); }

void hw_start(void) {
    local_hw_start();
    /* The local base plays Linux's audio (ours) to the speaker and, in its record mode, keeps its own
     * transmitter off (the open base firmware's voice_rec, PROTOCOL.md section 10) */
    local_hw_set_i(HW_RECORD, 1);
}

#ifdef BOARD_X6200
const uint8_t *hw_cal_block(size_t *len) { return local_hw_cal_block(len); }
radio_base_kind_t hw_base_kind(void) { return local_hw_base_kind(); }
#endif

radio_base_ver_t hw_base_ver(void) { return local_hw_base_ver(); }
const char *hw_base_ver_str(void) { return local_hw_base_ver_str(); }

/* The spectrum comes as PSD rows, zoomed as the X6200's base zooms (HW_CAP_ZOOM: radio.c sends the zoom as
 * HW_FFT_DEC, which goes to the server as psd_dec). No IF shift: the server's window */
uint32_t hw_caps(void) {
    return (local_hw_caps() | HW_CAP_PSD | HW_CAP_ZOOM) & ~(uint32_t)HW_CAP_IF_SHIFT;
}

/* The GUI's ways to key a transmitter. None reaches the local radio. The modem key (the digital apps, through
 * tx_player.c) goes to the server as a ptt_id (remote_tx.c); the others do not transmit yet */
static bool is_tx_key(hw_param_t p) {
    return p == HW_PTT || p == HW_MODEM || p == HW_ATU_TUNE || p == HW_SWRSCAN;
}

bool hw_set_i(hw_param_t p, int32_t v) {
    if (p == HW_MODEM) {
        remote_tx_key(v != 0);
        remote_lock();
        changed();          /* STATE at once */
        remote_unlock();
        return true;
    }
    if (is_tx_key(p)) {
        if (v) fprintf(stderr, "hw_remote: TX refused (only the digital apps transmit, through the server)\n");
        return false;
    }
    if (p == HW_RECORD && !v) {
        return false;   /* the local base stays in record mode */
    }

    remote_lock();
    switch (p) {
        case HW_VFO_CUR:      if (want.vfo != v) { want.vfo = v; changed(); } break;
        case HW_FILTER1_LOW:  if (want.filter_lo != v) { want.filter_lo = v; changed(); } break;
        case HW_FILTER1_HIGH: if (want.filter_hi != v) { want.filter_hi = v; changed(); } break;
        case HW_KEY_TONE:     if (want.key_tone != v) { want.key_tone = v; changed(); } break;
        case HW_FFT_DEC:      if (want.psd_dec != (uint8_t)v) { want.psd_dec = (uint8_t)(v & 3); changed(); } break;
        case HW_RXVOL:        want.rx_vol = v; break;
        default: break;
    }
    remote_unlock();
    return local_hw_set_i(p, v);
}

bool hw_set_f(hw_param_t p, float v) { return local_hw_set_f(p, v); }
int32_t hw_get_i(hw_param_t p) { return local_hw_get_i(p); }

bool hw_vfo_set_freq(radio_vfo_t vfo, int32_t hz) {
    remote_lock();
    if (want.freq[vfo & 1] != hz) {
        want.freq[vfo & 1] = hz;
        changed();
    }
    remote_unlock();
    return local_hw_vfo_set_freq(vfo, hz);
}

bool hw_vfo_set_mode(radio_vfo_t vfo, radio_mode_t mode) {
    remote_lock();
    if (want.mode[vfo & 1] != mode) {
        want.mode[vfo & 1] = mode;
        changed();
    }
    remote_unlock();
    return local_hw_vfo_set_mode(vfo, mode);
}

void hw_vfo_set_agc(radio_vfo_t vfo, radio_agc_t agc) { local_hw_vfo_set_agc(vfo, agc); }
void hw_vfo_set_att(radio_vfo_t vfo, bool on) { local_hw_vfo_set_att(vfo, on); }
void hw_vfo_set_pre(radio_vfo_t vfo, bool on) { local_hw_vfo_set_pre(vfo, on); }

void hw_poweroff(void) { local_hw_poweroff(); }
bool hw_resend_all(void) { return local_hw_resend_all(); }
bool hw_tx_keyed_by_gui(void) { return false; }
bool hw_settings_held(void) { return local_hw_settings_held(); }
void hw_send_held(void) { local_hw_send_held(); }
void hw_pin_set(hw_pin_t pin, bool on) { local_hw_pin_set(pin, on); }
void hw_base_hold(bool on) { local_hw_base_hold(on); }

/* ---- The packet stream ------------------------------------------------------------------ */

#define FILLER_MS   100         /* no row from the server: an empty one this often, so radio.c's stream goes on */
#define FILLER_DBM  -140.0f

static float     psd_db[RP_PSD_BINS * 2];
static hw_pack_t last_local;    /* the local radio's meters, kept between the rows */
static bool      power_down;    /* the POWER key went down since the last packet to radio.c */
static uint64_t  last_out_ms;

static uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

/* Each local packet gives the supply, the battery and the POWER key; its samples or its own spectrum
 * (the local antenna) are dropped. radio.c gets a packet per PSD row from the server, the local meters
 * with it; without the server an empty row every FILLER_MS. Never an empty packet: dsp.cpp's IQ path
 * would draw frames of its own beside the PSD path's */
bool hw_flow_read(hw_pack_t *p) {
    hw_pack_t loc;
    uint16_t  n;
    uint32_t  span;

    if (local_hw_flow_read(&loc)) {
        last_local = loc;
        power_down |= loc.power_key;
    }

    uint64_t now     = now_ms();
    bool     got_psd = remote_psd_take(psd_db, &n, &span);

    if (!got_psd) {
        if (now - last_out_ms < FILLER_MS) return false;
        remote_lock();
        span = RP_TICK_HZ >> remote_want()->psd_dec;
        remote_unlock();
        n = RP_PSD_BINS;
        for (int i = 0; i < n; i++) psd_db[i] = FILLER_DBM;
    }
    last_out_ms = now;

    *p = last_local;
    p->power_key  = last_local.power_key || power_down;     /* a short press between two rows still counts */
    power_down    = false;
    p->samples    = NULL;
    p->n_samples  = 0;
    /* TX as the server confirms it (STATUS active_ptt_id and its TX flag), with its readback */
    p->tx         = remote_tx_on_air();
    p->tx_power   = 0;
    p->vswr       = 0;
    if (p->tx) remote_tx_meters(&p->tx_power, &p->vswr);
    p->alc_level  = 0;
    p->lo_freq    = 0;
    p->fft_dec    = 0;
    p->vary_freq  = false;
    p->psd        = psd_db;
    p->n_psd      = n;
    p->psd_span   = span;
    p->smeter_dbm = got_psd ? remote_smeter_dbm() : (int16_t)FILLER_DBM;
    return true;
}

void hw_flow_restart(void) { local_hw_flow_restart(); }
