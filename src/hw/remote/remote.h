/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  The remote head (HW_BACKEND=remote): what hw_remote.c, remote_net.c and remote_rx.c share.
 *
 *  hw_remote.c  hw.h for radio.c: the local radio's calls passed on (the stub on a PC, hw_x6200.c on the
 *               X6200, renamed by local.h), the dial and the filter kept for the server, the spectrum
 *               taken from the server's PSD rows. Never waits on the network: radio.c holds its lock.
 *  remote_net.c the UDP session with the server (PROTOCOL.md): HELLO, STATE, STATUS, IQ and PSD in.
 *  remote_rx.c  the IQ window demodulated here, to the speaker, and the S-meter from it.
 *  remote_tx.c  the modem key as a ptt_id, the apps' audio as TXAUDIO (remote_tx.h).
 *
 *  Transmit only through the server (PROTOCOL.md section 10), and only the modem key (the digital apps):
 *  the server decides, the GUI shows TX once STATUS confirms it. hw_remote.c keeps every TX key from the
 *  local radio, whose base stays in voice_rec.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "../../radio_types.h"
#include "proto/rproto.h"

/* What the GUI has asked for, kept by hw_remote.c under remote_lock() */
typedef struct {
    int32_t      freq[2];
    radio_mode_t mode[2];
    int          vfo;           /* HW_VFO_CUR */
    int32_t      filter_lo;     /* the RX filter's audio edges (HW_FILTER1_LOW / HIGH), Hz, positive */
    int32_t      filter_hi;
    int32_t      key_tone;      /* the CW pitch (HW_KEY_TONE) */
    uint8_t      psd_dec;       /* HW_FFT_DEC: the waterfall's span is 384 kHz >> psd_dec */
    int32_t      rx_vol;        /* HW_RXVOL */
    uint32_t     gen;           /* bumped at every change */
} remote_want_t;

void remote_lock(void);
void remote_unlock(void);
remote_want_t *remote_want(void);       /* under remote_lock() */

/* The dial, mode and passband for the demodulator: the VFO in use, the passband in Hz from it
 * (LSB negative), as sent to the server in STATE */
typedef struct {
    uint32_t vfo_hz;
    uint8_t  mode;              /* RP_MODE_* */
    int16_t  lo, hi;
    int32_t  rx_vol;
} remote_tune_t;
remote_tune_t remote_tune_now(void);

/* remote_net.c */
void remote_net_start(void);
bool remote_net_connected(void);
/* One TXAUDIO packet (any thread): n samples of 12 kHz PCM, seq TXAUDIO's own counter */
void remote_net_send_txaudio(uint32_t ptt_id, uint32_t seq, const int16_t *pcm, unsigned n);

/* The newest PSD row, once: dBm per bin, the lowest frequency first, centred on the dial when it is
 * taken (shifted by whole bins). False: none new since the last take */
bool remote_psd_take(float *db, uint16_t *n, uint32_t *span_hz);
void remote_psd_put(const rp_psd_t *row);

/* remote_rx.c: one IQ packet into the jitter buffer (from the network thread) */
void remote_rx_start(void);
void remote_rx_push(const rp_iq_t *iq);
void remote_rx_reset(void);             /* session lost: what is queued goes, the audio stops */
int16_t remote_smeter_dbm(void);
