/*
 *  SPDX-License-Identifier: LGPL-2.1-or-later
 *
 *  A pretend HL2 server for the remote head on a PC (PROTOCOL.md): answers HELLO, follows STATE, sends
 *  STATUS, the IQ window and PSD rows of a made-up 40 m band. No HL2, no transmitter: TX is never allowed.
 *
 *    remote-fake-server [bind address, default 127.0.0.1] [port, default 50100]
 *
 *  The band (dBm at the antenna, cal_cdb 0): a CW station keyed on 7.030, carriers on 7.074 and 7.100,
 *  a USB "voice" of two alternating tones on 7.150, noise. The window is moved as section 7 says, with the
 *  section's mixer phase, so a head that follows the rule hears no click when it moves.
 */
#define _GNU_SOURCE
#include "../proto/rproto.h"

#include <arpa/inet.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define HL2_SPAN    384000
#define NOISE_DBM   -112.0      /* in the whole 24 kHz window: about -122 dBm in 2.4 kHz */

typedef struct { int64_t hz; double dbm; int kind; } station_t;    /* kind 0 steady, 1 CW keyed, 2 voice */

static const station_t band[] = {
    { 7030000, -85.0, 1 },
    { 7074000, -95.0, 0 },
    { 7100000, -73.0, 0 },      /* S9 */
    { 7150000, -80.0, 2 },
};
#define N_STATIONS (sizeof band / sizeof band[0])

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000 + (uint64_t)ts.tv_nsec / 1000;
}

static double gauss(void) {
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = rand() / (double)RAND_MAX;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* Which frequencies a station puts out at tick t (in 1/384000 s): up to two, with their amplitudes */
static int station_tones(const station_t *s, uint64_t tick, int64_t *hz, double *amp) {
    double a = pow(10.0, s->dbm / 20.0);
    double sec = (double)tick / RP_TICK_HZ;

    switch (s->kind) {
        case 1:     /* dits and dahs, on and off */
            if (fmod(sec, 1.2) > 0.9 || fmod(sec * 8.0, 2.0) > 1.4) return 0;
            hz[0] = s->hz; amp[0] = a;
            return 1;
        case 2:     /* USB: the tone above the carrier, 600 Hz then 1500 Hz */
            if (fmod(sec, 2.0) > 1.6) return 0;
            hz[0] = s->hz + (fmod(sec, 1.0) < 0.5 ? 600 : 1500); amp[0] = a;
            return 1;
        default:
            hz[0] = s->hz; amp[0] = a;
            return 1;
    }
}

static int                sock;
static struct sockaddr_in head;
static socklen_t          head_len;
static uint32_t           session, seq_out;
static rp_state_t         st;
static bool               have_state;
static uint64_t           last_state_us;
static uint32_t           centre;           /* the window's */
static uint32_t           hl2_centre;
static uint64_t           tick;             /* the next IQ sample's, 1/384000 s */

static rp_hdr_t hdr(void) {
    return (rp_hdr_t){ .session = session, .seq = seq_out++, .sender_ms = (uint32_t)(now_us() / 1000) };
}

static void out(const uint8_t *b, size_t n) {
    if (n) sendto(sock, b, n, 0, (struct sockaddr *)&head, head_len);
}

/* Section 7: move the window when the passband is nearer an edge than a quarter of its width, the new
 * one ahead in the way the dial turns. The HL2 itself moves when the window would leave its span */
static void place_window(uint32_t rate) {
    int64_t lo = (int64_t)st.vfo_hz + st.filter_lo, hi = (int64_t)st.vfo_hz + st.filter_hi;
    int64_t half = rate / 2, quarter = rate / 4;

    if (!centre || lo < (int64_t)centre - half + quarter || hi > (int64_t)centre + half - quarter) {
        int64_t c = (lo + hi) / 2;
        if (st.tune_rate > 0) c += quarter / 2;
        if (st.tune_rate < 0) c -= quarter / 2;
        centre = (uint32_t)(c / 100 * 100);
    }
    if (!hl2_centre || llabs((int64_t)centre - hl2_centre) > HL2_SPAN / 2 - rate) {
        hl2_centre = centre / 10000 * 10000;
        printf("HL2 retuned to %u Hz\n", hl2_centre);
    }
}

static void send_iq(void) {
    rp_profile_t pr;
    uint8_t      b[RP_MAX_DGRAM];
    int8_t       d8[2 * 512];
    int16_t      d16[2 * 512];
    double       re[512], im[512], peak = 1e-12;

    if (!rp_profile(st.iq_profile, &pr) || !pr.rate) return;
    uint16_t decim = (uint16_t)(RP_TICK_HZ / pr.rate);
    place_window(pr.rate);

    double nrms = pow(10.0, NOISE_DBM / 20.0) / sqrt(2.0);
    for (unsigned i = 0; i < pr.per_pkt; i++) {
        uint64_t t = tick + (uint64_t)i * decim;
        re[i] = nrms * gauss();
        im[i] = nrms * gauss();
        for (size_t k = 0; k < N_STATIONS; k++) {
            int64_t hz[2];
            double  amp[2];
            int     n = station_tones(&band[k], t, hz, amp);
            for (int j = 0; j < n; j++) {
                int64_t off = hz[j] - centre;
                if (llabs(off) >= (int64_t)pr.rate / 2) continue;
                /* The station's phase at the antenna, mixed down with the section 7 phase: what is left
                 * is the offset's, at the absolute tick, in integers */
                int64_t m = ((off % RP_TICK_HZ + RP_TICK_HZ) % RP_TICK_HZ) * (int64_t)(t % RP_TICK_HZ) % RP_TICK_HZ;
                double  ph = 2.0 * M_PI * (double)m / RP_TICK_HZ;
                re[i] += amp[j] * cos(ph);
                im[i] += amp[j] * sin(ph);
            }
        }
        if (fabs(re[i]) > peak) peak = fabs(re[i]);
        if (fabs(im[i]) > peak) peak = fabs(im[i]);
    }

    rp_iq_t m = { .first_tick = tick, .centre_hz = centre, .cal_cdb = 0, .format = pr.format,
                  .decim = decim, .n = pr.per_pkt };
    m.exp = (int8_t)ceil(log2(peak));
    double full = ldexp(1.0, -m.exp) * (pr.format ? 32767.0 : 127.0);
    for (unsigned i = 0; i < pr.per_pkt; i++) {
        if (pr.format) { d16[2 * i] = (int16_t)lrint(re[i] * full); d16[2 * i + 1] = (int16_t)lrint(im[i] * full); }
        else           { d8[2 * i] = (int8_t)lrint(re[i] * full);   d8[2 * i + 1] = (int8_t)lrint(im[i] * full); }
    }
    rp_hdr_t h = hdr();
    out(b, rp_enc_iq(b, &h, &m, pr.format ? (const void *)d16 : (const void *)d8));
    tick += (uint64_t)pr.per_pkt * decim;
}

/* A row around the HL2's centre: the noise per bin, each station in its bin */
static void send_psd(void) {
    uint8_t  b[RP_MAX_DGRAM], row[RP_PSD_BINS];
    uint32_t span = HL2_SPAN >> (st.psd_dec & 3);
    double   bin_noise = NOISE_DBM + 10.0 * log10((double)span / RP_PSD_BINS / 24000.0);
    rp_psd_t m = { .centre_hz = hl2_centre, .span_hz = span, .ref_dbm = -128, .n = RP_PSD_BINS };
    double   db[RP_PSD_BINS];

    for (int i = 0; i < RP_PSD_BINS; i++) db[i] = bin_noise + 2.0 * gauss();
    for (size_t k = 0; k < N_STATIONS; k++) {
        int64_t hz[2];
        double  amp[2];
        int     n = station_tones(&band[k], tick, hz, amp);
        for (int j = 0; j < n; j++) {
            int64_t bin = ((hz[j] - (int64_t)hl2_centre) * RP_PSD_BINS / (int64_t)span) + RP_PSD_BINS / 2;
            if (bin >= 0 && bin < RP_PSD_BINS) db[bin] = 20.0 * log10(amp[j]);
        }
    }
    for (int i = 0; i < RP_PSD_BINS; i++) {
        long v = lrint(db[i] - m.ref_dbm);
        row[i] = (uint8_t)(v < 1 ? 1 : v > 255 ? 255 : v);
    }
    rp_hdr_t h = hdr();
    out(b, rp_enc_psd(b, &h, &m, row));
}

static void send_status(void) {
    uint8_t     b[RP_MAX_DGRAM];
    rp_status_t s = { .ack_state_seq = st.state_seq, .hl2_centre_hz = hl2_centre, .flags = RP_ST_HL2,
                      .temp_dc = 312, .iq_profile = st.iq_profile, .psd_dec = st.psd_dec, .lna_db = st.lna_db };
    rp_hdr_t    h = hdr();
    out(b, rp_enc_status(b, &h, &s));
}

static void handle(const uint8_t *buf, size_t len, struct sockaddr_in *from, socklen_t flen) {
    rp_hdr_t       h;
    const uint8_t *body;
    size_t         bl;

    if (rp_parse(buf, len, &h, &body, &bl) < 0) return;
    if (h.type == RP_HELLO) {
        rp_hello_t he;
        if (rp_dec_hello(body, bl, &he) < 0) return;
        if (!session || memcmp(from, &head, sizeof(head))) {
            session = (uint32_t)rand() | 1;
            head = *from;
            head_len = flen;
            have_state = false;
            printf("HELLO from %s:%u \"%s\": session %08x\n", inet_ntoa(from->sin_addr), ntohs(from->sin_port),
                   he.name, session);
        }
        uint8_t      b[RP_MAX_DGRAM];
        rp_welcome_t w = { .version = RP_VERSION, .role = 1, .tx_allowed = 0, .min_hz = 0, .max_hz = 55000000 };
        rp_hdr_t     hh = hdr();
        out(b, rp_enc_welcome(b, &hh, &w));
        return;
    }
    if (!session || h.session != session) return;
    if (h.type == RP_STATE) {
        rp_state_t s;
        if (rp_dec_state(body, bl, &s) < 0) return;
        if (s.ptt_id) printf("STATE asks for PTT %u: refused, this server never transmits\n", s.ptt_id);
        if (!have_state || rp_seq_newer(s.state_seq, st.state_seq)) {
            if (!have_state || s.vfo_hz != st.vfo_hz || s.mode != st.mode || s.psd_dec != st.psd_dec)
                printf("STATE %u: %u Hz mode %u filter %d..%d profile %u psd_dec %u\n", s.state_seq, s.vfo_hz,
                       s.mode, s.filter_lo, s.filter_hi, s.iq_profile, s.psd_dec);
            st = s;
        }
        st.tune_rate = s.tune_rate;
        have_state = true;
        last_state_us = now_us();
    } else if (h.type == RP_BYE) {
        printf("BYE\n");
        session = 0;
        have_state = false;
    }
}

int main(int argc, char **argv) {
    const char        *addr = argc > 1 ? argv[1] : "127.0.0.1";
    int                port = argc > 2 ? atoi(argv[2]) : RP_PORT;
    struct sockaddr_in me = { .sin_family = AF_INET, .sin_port = htons((uint16_t)port) };

    srand((unsigned)time(NULL));
    if (inet_pton(AF_INET, addr, &me.sin_addr) != 1) {
        fprintf(stderr, "bad address %s\n", addr);
        return 1;
    }
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0 || bind(sock, (struct sockaddr *)&me, sizeof(me)) < 0) {
        perror("bind");
        return 1;
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    printf("fake HL2 server on %s:%d (RX only)\n", addr, port);

    uint64_t next_iq = 0, next_psd = 0, next_status = 0;
    for (;;) {
        uint64_t now = now_us();
        struct pollfd p = { .fd = sock, .events = POLLIN };

        if (poll(&p, 1, 2) > 0) {
            uint8_t            buf[2048];
            struct sockaddr_in from;
            socklen_t          flen = sizeof(from);
            ssize_t            n = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&from, &flen);
            if (n > 0) handle(buf, (size_t)n, &from, flen);
        }
        now = now_us();
        if (session && have_state && now - last_state_us > 3000000) {
            printf("no STATE for 3 s: streams stopped\n");
            have_state = false;
        }
        if (!session || !have_state) {
            next_iq = next_psd = next_status = 0;
            continue;
        }
        if (!tick) tick = now * 384 / 1000;     /* the server's clock in ticks */

        rp_profile_t pr;
        if (rp_profile(st.iq_profile, &pr) && pr.rate) {
            uint64_t period = (uint64_t)pr.per_pkt * 1000000 / pr.rate;
            if (!next_iq) next_iq = now;
            while (now >= next_iq) {
                send_iq();
                next_iq += period;
            }
        }
        if (st.psd_fps) {
            if (!next_psd) next_psd = now;
            if (now >= next_psd) {
                send_psd();
                next_psd += 1000000 / st.psd_fps;
                if (now > next_psd) next_psd = now;
            }
        }
        if (!next_status) next_status = now;
        if (now >= next_status) {
            send_status();
            next_status += 100000;
        }
    }
}
