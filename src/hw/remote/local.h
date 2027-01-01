/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  The local radio under the remote head: another backend's hw.h functions under the names local_hw_*.
 *  local_stub.c (the PC) and local_x6200.c (the X6200) define LOCAL_RENAME and include that backend's
 *  file as it is, so OpenX6X00's own backends stay untouched. hw_remote.c includes this without
 *  LOCAL_RENAME for the prototypes.
 */
#pragma once

#ifdef LOCAL_RENAME
#define hw_init            local_hw_init
#define hw_control_init    local_hw_control_init
#define hw_bb_reset        local_hw_bb_reset
#define hw_start           local_hw_start
#define hw_cal_block       local_hw_cal_block
#define hw_base_kind       local_hw_base_kind
#define hw_base_ver        local_hw_base_ver
#define hw_base_ver_str    local_hw_base_ver_str
#define hw_caps            local_hw_caps
#define hw_set_i           local_hw_set_i
#define hw_set_f           local_hw_set_f
#define hw_get_i           local_hw_get_i
#define hw_vfo_set_freq    local_hw_vfo_set_freq
#define hw_vfo_set_mode    local_hw_vfo_set_mode
#define hw_vfo_set_agc     local_hw_vfo_set_agc
#define hw_vfo_set_att     local_hw_vfo_set_att
#define hw_vfo_set_pre     local_hw_vfo_set_pre
#define hw_poweroff        local_hw_poweroff
#define hw_resend_all      local_hw_resend_all
#define hw_tx_keyed_by_gui local_hw_tx_keyed_by_gui
#define hw_settings_held   local_hw_settings_held
#define hw_send_held       local_hw_send_held
#define hw_pin_set         local_hw_pin_set
#define hw_base_hold       local_hw_base_hold
#define hw_flow_read       local_hw_flow_read
#define hw_flow_restart    local_hw_flow_restart
#else
#include "../hw.h"

bool              local_hw_init(void);
bool              local_hw_control_init(void);
void              local_hw_bb_reset(void);
void              local_hw_start(void);
#ifdef BOARD_X6200
const uint8_t    *local_hw_cal_block(size_t *len);
radio_base_kind_t local_hw_base_kind(void);
#endif
radio_base_ver_t  local_hw_base_ver(void);
const char       *local_hw_base_ver_str(void);
uint32_t          local_hw_caps(void);
bool              local_hw_set_i(hw_param_t p, int32_t v);
bool              local_hw_set_f(hw_param_t p, float v);
int32_t           local_hw_get_i(hw_param_t p);
bool              local_hw_vfo_set_freq(radio_vfo_t vfo, int32_t hz);
bool              local_hw_vfo_set_mode(radio_vfo_t vfo, radio_mode_t mode);
void              local_hw_vfo_set_agc(radio_vfo_t vfo, radio_agc_t agc);
void              local_hw_vfo_set_att(radio_vfo_t vfo, bool on);
void              local_hw_vfo_set_pre(radio_vfo_t vfo, bool on);
void              local_hw_poweroff(void);
bool              local_hw_resend_all(void);
bool              local_hw_tx_keyed_by_gui(void);
bool              local_hw_settings_held(void);
void              local_hw_send_held(void);
void              local_hw_pin_set(hw_pin_t pin, bool on);
void              local_hw_base_hold(bool on);
bool              local_hw_flow_read(hw_pack_t *pack);
void              local_hw_flow_restart(void);
#endif
