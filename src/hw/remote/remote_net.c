/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  The remote head's session with the server (PROTOCOL.md): one UDP socket connected to the server,
 *  HELLO each second until WELCOME, then STATE ten times a second and at once on a change; STATUS, IQ
 *  and PSD in. Nothing for 3 s: the session is gone, HELLO again.
 *
 *  The server: REMOTE_SERVER=host[:port] in the environment, else "server=host[:port]" in
 *  BOARD_DATA/remote.conf. Neither: no session, the GUI runs with an empty waterfall.
 */
#define _GNU_SOURCE
#include "remote.h"
#include "remote_tx.h"

#include <errno.h>
#include <math.h>
#include <netdb.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#ifndef BOARD_DATA
#define BOARD_DATA "/mnt"
#endif

#define HELLO_MS        1000
#define STATE_MS        100
#define LOST_MS         3000
#define IQ_PROFILE      2       /* 24 kHz, 8 bit, the protocol's default */
#define PSD_FPS         10
#define LNA_DB          20

static atomic_bool connected;
static char        host[128], port[8];

static uint32_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000);
}

bool remote_net_connected(void) { return atomic_load(&connected); }

/* ---- The PSD row, handed to hw_flow_read ------------------------------------------------ */

static pthread_mutex_t psd_lock = PTHREAD_MUTEX_INITIALIZER;
static uint8_t  psd_raw[RP_PSD_BINS];
static rp_psd_t psd_row;
static bool     psd_new;

void remote_psd_put(const rp_psd_t *row) {
    if (row->n != RP_PSD_BINS) return;
    pthread_mutex_lock(&psd_lock);
    psd_row = *row;
    memcpy(psd_raw, row->data, RP_PSD_BINS);
    psd_row.data = psd_raw;
    psd_new = true;
    pthread_mutex_unlock(&psd_lock);
}

/* The row is centred on centre_hz; dsp_psd() draws a row on the dial. Moved by whole bins onto the
 * dial here, the edge it uncovers at the row's floor (dsp.cpp untouched; PROTOCOL.md section 8 wants
 * dsp_psd to take the centre instead, which will be finer than a bin) */
bool remote_psd_take(float *db, uint16_t *n, uint32_t *span_hz) {
    rp_psd_t row;
    uint8_t  raw[RP_PSD_BINS];

    pthread_mutex_lock(&psd_lock);
    if (!psd_new) {
        pthread_mutex_unlock(&psd_lock);
        return false;
    }
    psd_new = false;
    row = psd_row;
    memcpy(raw, psd_raw, RP_PSD_BINS);
    pthread_mutex_unlock(&psd_lock);

    remote_tune_t t = remote_tune_now();
    int64_t shift = llround(((double)row.centre_hz - (double)t.vfo_hz) * RP_PSD_BINS / row.span_hz);
    float   floor_db = 0.0f;
    float   lowest = 1e9f;

    for (int i = 0; i < RP_PSD_BINS; i++)
        if (raw[i] && raw[i] + row.ref_dbm < lowest) lowest = (float)(raw[i] + row.ref_dbm);
    floor_db = lowest < 1e9f ? lowest : -140.0f;

    for (int i = 0; i < RP_PSD_BINS; i++) {
        int64_t j = i - shift;
        db[i] = (j >= 0 && j < RP_PSD_BINS && raw[j]) ? (float)(raw[j] + row.ref_dbm) : floor_db;
    }
    *n = RP_PSD_BINS;
    *span_hz = row.span_hz;
    return true;
}

/* ---- The session ------------------------------------------------------------------------ */

static int      sock = -1;
static uint32_t session;
static uint32_t tx_seq;
static uint32_t server_ms;      /* the last sender_ms from the server, echoed in STATE */

static void send_dgram(const uint8_t *b, size_t len) {
    if (len && send(sock, b, len, MSG_DONTWAIT | MSG_NOSIGNAL) < 0 && errno != EAGAIN)
        fprintf(stderr, "remote: send: %s\n", strerror(errno));
}

static rp_hdr_t hdr(void) {
    return (rp_hdr_t){ .session = session, .seq = tx_seq++, .sender_ms = now_ms() };
}

static void send_hello(void) {
    uint8_t    b[RP_MAX_DGRAM];
    rp_hello_t m = { .min_version = RP_VERSION, .max_version = RP_VERSION };
    rp_hdr_t   h = hdr();

    if (gethostname(m.name, sizeof(m.name)) != 0) strcpy(m.name, "x6200");
    m.name[RP_NAME_MAX] = 0;
    h.session = 0;
    send_dgram(b, rp_enc_hello(b, &h, &m));
}

void remote_net_send_txaudio(uint32_t ptt_id, uint32_t seq, const int16_t *pcm, unsigned n) {
    uint8_t      b[RP_MAX_DGRAM];
    uint32_t     sess = session;
    rp_txaudio_t m = { .ptt_id = ptt_id, .codec = RP_TXA_PCM12K, .n = (uint16_t)n };

    if (!sess || sock < 0) return;
    rp_hdr_t h = { .session = sess, .seq = seq, .sender_ms = now_ms() };
    send_dgram(b, rp_enc_txaudio(b, &h, &m, pcm));
}

static void send_bye(void) {
    uint8_t  b[RP_MAX_DGRAM];
    rp_hdr_t h = hdr();
    send_dgram(b, rp_enc_bye(b, &h));
}

/* STATE from the GUI's wish. state_seq moves only when a field the server acts on changes */
static void send_state(void) {
    static rp_state_t last;
    static uint32_t   state_seq, last_ms, last_vfo;
    static float      rate;
    uint8_t           b[RP_MAX_DGRAM];
    remote_tune_t     t = remote_tune_now();
    uint8_t           dec;
    uint32_t          now = now_ms();

    remote_lock();
    dec = remote_want()->psd_dec;
    remote_unlock();

    /* How fast the dial turns, Hz/s, for where the server puts the next window */
    if (last_ms && now != last_ms) {
        float inst = (float)((int64_t)t.vfo_hz - (int64_t)last_vfo) * 1000.0f / (float)(now - last_ms);
        rate += (inst - rate) * 0.5f;
        if (fabsf(rate) < 1.0f) rate = 0.0f;
    }
    last_ms = now;
    last_vfo = t.vfo_hz;

    uint32_t ptt, last_seq;
    remote_tx_state(&ptt, &last_seq);

    /* During a pass vfo_hz is the TX frequency: tx_player.c moves the VFO in use there (radio_set_tx_freq) */
    rp_state_t s = {
        .vfo_hz = t.vfo_hz, .ptt_id = ptt, .tx_last_seq = last_seq,
        .filter_lo = t.lo, .filter_hi = t.hi, .mode = t.mode,
        .iq_profile = IQ_PROFILE, .psd_dec = dec, .psd_fps = PSD_FPS,
        .tx_power = 100, .lna_db = LNA_DB,      /* the server's ceiling, its ALC sets the level */
    };
    if (s.vfo_hz != last.vfo_hz || s.filter_lo != last.filter_lo || s.filter_hi != last.filter_hi ||
        s.mode != last.mode || s.iq_profile != last.iq_profile || s.psd_dec != last.psd_dec ||
        s.psd_fps != last.psd_fps || s.lna_db != last.lna_db || s.ptt_id != last.ptt_id ||
        s.tx_last_seq != last.tx_last_seq || s.tx_power != last.tx_power || !state_seq) {
        state_seq++;
    }
    last = s;
    s.state_seq = state_seq;
    s.tune_rate = (int32_t)lrintf(rate);
    s.server_ms_echo = server_ms;

    rp_hdr_t h = hdr();
    send_dgram(b, rp_enc_state(b, &h, &s));
}

static void lost(const char *why) {
    if (atomic_load(&connected)) fprintf(stderr, "remote: session lost (%s)\n", why);
    atomic_store(&connected, false);
    session = 0;
    remote_rx_reset();
    remote_tx_session_lost();
}

static void handle(const uint8_t *buf, size_t len, uint32_t *last_rx_ms) {
    rp_hdr_t       h;
    const uint8_t *body;
    size_t         bl;

    if (rp_parse(buf, len, &h, &body, &bl) < 0) return;

    if (h.type == RP_WELCOME) {
        rp_welcome_t w;
        if (rp_dec_welcome(body, bl, &w) < 0 || h.session == 0) return;
        if (session != h.session) {
            session = h.session;
            fprintf(stderr, "remote: session %08x, %s, %u-%u Hz, TX %s\n", session, w.role ? "control" : "listen",
                    w.min_hz, w.max_hz, w.tx_allowed ? "allowed" : "off on the server");
        }
        atomic_store(&connected, true);
        *last_rx_ms = now_ms();
        send_state();
        return;
    }
    if (!session || h.session != session) return;
    *last_rx_ms = now_ms();
    server_ms = h.sender_ms;

    switch (h.type) {
        case RP_STATUS: {
            rp_status_t s;
            static uint32_t flags = ~0u;
            if (rp_dec_status(body, bl, &s) < 0) break;
            remote_tx_status(s.active_ptt_id, s.flags, s.fwd_dw, s.swr_x10, s.deny);
            if (s.flags != flags) {
                fprintf(stderr, "remote: HL2 %s, centre %u Hz, %.1f C%s\n", s.flags & RP_ST_HL2 ? "up" : "down",
                        s.hl2_centre_hz, s.temp_dc / 10.0, s.flags & RP_ST_ADC_OVL ? ", ADC overload" : "");
                flags = s.flags;
            }
            break;
        }
        case RP_IQ: {
            rp_iq_t iq;
            if (rp_dec_iq(body, bl, &iq) == 0) remote_rx_push(&iq);
            break;
        }
        case RP_PSD: {
            rp_psd_t row;
            if (rp_dec_psd(body, bl, &row) == 0 && !(row.flags & 1)) remote_psd_put(&row);
            break;
        }
        case RP_BYE:
            lost("server said bye");
            break;
        default:
            break;
    }
}

static bool open_socket(void) {
    struct addrinfo hints = { .ai_family = AF_UNSPEC, .ai_socktype = SOCK_DGRAM }, *res, *ai;
    int             err = getaddrinfo(host, port, &hints, &res);

    if (err) {
        fprintf(stderr, "remote: %s: %s\n", host, gai_strerror(err));
        return false;
    }
    for (ai = res; ai; ai = ai->ai_next) {
        sock = socket(ai->ai_family, ai->ai_socktype | SOCK_CLOEXEC, ai->ai_protocol);
        if (sock < 0) continue;
        if (connect(sock, ai->ai_addr, ai->ai_addrlen) == 0) break;     /* only the server's datagrams */
        close(sock);
        sock = -1;
    }
    freeaddrinfo(res);
    if (sock < 0) return false;
    int rcv = 1 << 20;
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rcv, sizeof(rcv));
    return true;
}

static void *net_thread(void *arg) {
    uint8_t  buf[2048];
    uint32_t last_hello = 0, last_state = 0, last_rx = 0, gen_sent = 0;

    (void)arg;
    while (!open_socket()) sleep(5);    /* DNS or the tunnel not up yet */
    fprintf(stderr, "remote: server %s port %s\n", host, port);

    for (;;) {
        struct pollfd p = { .fd = sock, .events = POLLIN };
        int           r = poll(&p, 1, 20);

        if (r > 0 && (p.revents & POLLIN)) {
            ssize_t n;
            while ((n = recv(sock, buf, sizeof(buf), MSG_DONTWAIT)) > 0) handle(buf, (size_t)n, &last_rx);
        }
        uint32_t now = now_ms();    /* after the packets: last_rx is never ahead of it */
        if (!session) {
            if (now - last_hello >= HELLO_MS) {
                send_hello();
                last_hello = now;
            }
            continue;
        }
        if (now - last_rx > LOST_MS) {
            lost("nothing for 3 s");
            continue;
        }
        remote_lock();
        uint32_t gen = remote_want()->gen;
        remote_unlock();
        if (gen != gen_sent || now - last_state >= STATE_MS) {
            send_state();
            last_state = now;
            gen_sent = gen;
        }
    }
    return NULL;
}

static void at_exit(void) {
    if (sock >= 0 && session) send_bye();
}

/* REMOTE_SERVER, or the file's "server=" line */
static bool config(void) {
    char        line[256] = "";
    const char *v = getenv("REMOTE_SERVER");

    if (!v) {
        FILE *f = fopen(BOARD_DATA "/remote.conf", "r");
        while (f && fgets(line, sizeof(line), f)) {
            if (!strncmp(line, "server=", 7)) {
                line[strcspn(line, "\r\n")] = 0;
                v = line + 7;
                break;
            }
        }
        if (f) fclose(f);
    }
    if (!v || !*v) return false;

    snprintf(port, sizeof(port), "%d", RP_PORT);
    const char *colon = strrchr(v, ':');
    if (colon && !strchr(colon, ']') && strchr(v, ':') == colon) {     /* host:port, not a bare IPv6 */
        snprintf(host, sizeof(host), "%.*s", (int)(colon - v), v);
        snprintf(port, sizeof(port), "%s", colon + 1);
    } else {
        snprintf(host, sizeof(host), "%s", v);
    }
    return true;
}

void remote_net_start(void) {
    pthread_t t;

    if (!config()) {
        fprintf(stderr, "remote: no server (REMOTE_SERVER or %s/remote.conf)\n", BOARD_DATA);
        return;
    }
    atexit(at_exit);
    if (pthread_create(&t, NULL, net_thread, NULL) == 0) pthread_detach(t);
}
