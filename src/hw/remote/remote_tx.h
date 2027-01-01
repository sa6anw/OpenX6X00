/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  The remote head's transmit side (PROTOCOL.md section 10): the GUI's modem key (HW_MODEM, what the digital
 *  apps key through tx_player.c) becomes a ptt_id in STATE, and the audio the apps play while it is keyed goes
 *  to the server as TXAUDIO instead of to the local base. The server owns the transmitter: it keys the HL2 only
 *  when its own checks pass, and the GUI shows TX only once STATUS confirms this ptt_id.
 *
 *  Never the local radio: hw_remote.c keeps every TX key from the X6200's base, which stays in voice_rec.
 *  The hand mic and the PTT button do not transmit yet.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* HW_MODEM from radio.c: a new ptt_id on true, 0 and the last TXAUDIO seq on false */
void remote_tx_key(bool on);

/* audio_play while keyed: resampled to 12 kHz, sent, and paced to real time as a sound card would. False: not
 * keyed, the audio goes to the speaker as always */
bool remote_tx_audio(const int16_t *samples, size_t n);

/* audio_play_wait while keyed: the rest sent and the real-time position caught up. False: not keyed */
bool remote_tx_wait(void);

/* For STATE: the ptt_id (0 in RX) and the last TXAUDIO of a pass let go */
void remote_tx_state(uint32_t *ptt_id, uint32_t *last_seq);

/* The session went: a key still held never transmits again, the next press does (PROTOCOL.md section 10) */
void remote_tx_session_lost(void);

/* STATUS from the server */
void remote_tx_status(uint32_t active_ptt_id, uint32_t flags, uint16_t fwd_dw, uint8_t swr_x10, uint8_t deny);

/* The server confirms this head's pass: MOX is on. For the GUI's TX indication, and the RX audio is muted */
bool remote_tx_on_air(void);
/* Keyed by the GUI (whether or not the server has confirmed it) */
bool remote_tx_keyed(void);
/* The readback while on the air: 0.1 W, SWR x10 */
void remote_tx_meters(uint8_t *pwr_dw, uint8_t *swr_x10);
