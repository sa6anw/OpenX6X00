/*
 *  The remote head's demodulator without the GUI: remote_rx.c included whole, the audio captured.
 *  A carrier 1 kHz above the dial in USB must come out as a 1 kHz tone at the S-meter's level, and a
 *  window moved under it (PROTOCOL.md section 7's mixer phase on the server side) must not click.
 *
 *    host/remote.sh test
 */
#include "../remote_rx.c"

#include <stdlib.h>

/* ---- What remote_rx.c takes from the GUI and remote.h ---------------------------------- */

static float  cap[400000];
static size_t cap_n;

void audio_listen_begin(audio_user_t u) { (void)u; }
int audio_listen_open(audio_user_t u) { (void)u; return 0; }
void audio_listen_end(audio_user_t u) { (void)u; }
int audio_listen_play(audio_user_t u, const int16_t *buf, size_t samples, bool (*go)(void), int t) {
    (void)u; (void)go; (void)t;
    for (size_t i = 0; i < samples && cap_n < sizeof cap / sizeof cap[0]; i++) cap[cap_n++] = buf[i] / 32767.0f;
    return 0;
}

static remote_tune_t tune = { .vfo_hz = 7099000, .mode = RP_MODE_USB, .lo = 100, .hi = 2900 };
remote_tune_t remote_tune_now(void) { return tune; }
bool remote_tx_keyed(void) { return false; }     /* receive only here */
void dsp_put_audio_samples(size_t n, int16_t *s) { (void)n; (void)s; }   /* the decoders: not here */

/* ---- A window as the server makes it: the carrier mixed down by the section 7 phase ----- */

static void window(pkt_t *p, uint64_t tick, uint32_t centre, int64_t carrier, double amp) {
    p->tick = tick;
    p->centre = centre;
    p->cal_cdb = 0;
    p->decim = 16;      /* 24 kHz */
    p->n = 480;
    for (unsigned i = 0; i < p->n; i++) {
        uint64_t t   = tick + (uint64_t)i * p->decim;
        int64_t  off = carrier - centre;
        int64_t  m   = ((off % RP_TICK_HZ + RP_TICK_HZ) % RP_TICK_HZ) * (int64_t)(t % RP_TICK_HZ) % RP_TICK_HZ;
        double   ph  = 2.0 * M_PI * (double)m / RP_TICK_HZ;
        p->iq[i] = (float)(amp * cos(ph)) + (float)(amp * sin(ph)) * I;
    }
}

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fprintf(stderr, "FAIL: " __VA_ARGS__); fputc('\n', stderr); fails++; } } while (0)

int main(void) {
    pkt_t    p;
    uint64_t tick = 123456789ULL * 16;      /* far from zero: the modulo arithmetic counts */
    double   amp = pow(10.0, -73.0 / 20.0); /* S9 */
    size_t   move_at = 0;

    for (int k = 0; k < 150; k++) {         /* 3 s, the window moved at 1.5 s by 7 kHz */
        uint32_t centre = k < 75 ? 7095000 : 7102000;
        if (k == 75) move_at = cap_n;
        window(&p, tick, centre, 7100000, amp);
        process(&p, &tune);
        tick += (uint64_t)p.n * p.decim;
    }

    /* The tone: zero crossings over the last second */
    size_t from = cap_n - AUDIO_PLAY_RATE, zc = 0;
    for (size_t i = from + 1; i < cap_n; i++) zc += (cap[i - 1] < 0) != (cap[i] < 0);
    double hz = zc / 2.0;
    CHECK(fabs(hz - 1000.0) < 5.0, "tone %.1f Hz, want 1000", hz);

    /* The S-meter: -73 dBm */
    int sm = remote_smeter_dbm();
    CHECK(abs(sm + 73) <= 1, "S-meter %d dBm, want -73", sm);

    /* No click at the move: around it the steps between samples stay those of the steady tone */
    float step_max = 0.0f, step_move = 0.0f;
    for (size_t i = from + 1; i < cap_n; i++) step_max = fmaxf(step_max, fabsf(cap[i] - cap[i - 1]));
    for (size_t i = move_at - 2000; i < move_at + 2000; i++) step_move = fmaxf(step_move, fabsf(cap[i] - cap[i - 1]));
    CHECK(step_move < step_max * 1.05f, "click at the move: step %.4f against %.4f", step_move, step_max);

    printf("tone %.1f Hz, S-meter %d dBm, largest step at the move %.4f (steady %.4f)\n", hz, sm, step_move, step_max);

    /* And the same move without the server's phase rule must click, or the test proves nothing */
    cap_n = 0;
    memset(&d, 0, sizeof d);
    for (int k = 0; k < 150; k++) {
        uint32_t centre = k < 75 ? 7095000 : 7102000;
        if (k == 75) move_at = cap_n;
        window(&p, tick, centre, 7100000, amp);
        if (k >= 75) for (unsigned i = 0; i < p.n; i++) p.iq[i] *= cexpf(I * 2.0f);    /* a phase jump */
        process(&p, &tune);
        tick += (uint64_t)p.n * p.decim;
    }
    step_move = 0.0f;
    for (size_t i = move_at - 2000; i < move_at + 2000; i++) step_move = fmaxf(step_move, fabsf(cap[i] - cap[i - 1]));
    CHECK(step_move > step_max * 1.2f, "a phase jump did not show: %.4f against %.4f", step_move, step_max);
    printf("with a phase jump instead: largest step %.4f\n", step_move);

    /* The trim (see remote_rx.c's top): 20 ms packets, six queued all through the window: the oldest go
     * until about TRIM_TO_MS is left; two queued (40 ms, the network's jitter) stay; in the window, nothing */
    {
        pkt_t q = { .decim = 16, .n = 480 };    /* 20 ms at 24 kHz */
        q_head = 0;
        q_len = 6;
        for (int i = 0; i < 6; i++) queue[i] = q;
        trim_low = UINT32_MAX;
        trim_from = 1000;
        CHECK(!trim_queue(1500) && q_len == 6, "trimmed inside the window: %d left", q_len);
        CHECK(trim_queue(3000) && queued_ms() >= TRIM_TO_MS && queued_ms() <= TRIM_TO_MS + 20,
              "120 ms queued all through: %u ms left", queued_ms());
        q_len = 2;
        trim_queue(3500);
        CHECK(!trim_queue(5000) && q_len == 2, "40 ms queued was trimmed: %d left", q_len);
        q_len = 6;
        trim_queue(5500);
        q_len = 1;
        trim_queue(6000);       /* a moment at 20 ms: the window's lowest */
        q_len = 6;
        CHECK(!trim_queue(7100) && q_len == 6, "trimmed though the queue was low in the window: %d left", q_len);
        printf("trim: 120 ms queued through %d ms left %u ms\n", TRIM_WINDOW_MS, (unsigned)TRIM_TO_MS);
    }

    if (fails) return 1;
    puts("remote_rx: all tests passed");
    return 0;
}
