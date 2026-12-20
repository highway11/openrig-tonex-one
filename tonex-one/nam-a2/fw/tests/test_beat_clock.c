/* The beat clock (tempo.h): a tremolo that follows the tempo runs at exactly its division, not at the
 * nearest Rate step, and after "the one" every beat finds it at its loudest, however long it plays. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../fx.h"
#include "../dsp.h"
#include "../fx_curves.h"
#include "../looper.h"

int g_ext_itcm = 1;
static uint8_t g_fake_sdram[2u * 1024u * 1024u];
static size_t  g_sdram_off = 0u;
int    sdram_ok(void) { return 1; }
size_t sdram_bytes_free(void) { return sizeof(g_fake_sdram) - g_sdram_off; }
void  *sdram_alloc(size_t n) {
    n = (n + 3u) & ~(size_t)3u;
    if (g_sdram_off + n > sizeof(g_fake_sdram)) return NULL;
    void *p = &g_fake_sdram[g_sdram_off];
    g_sdram_off += n;
    return p;
}
int cold_code_ready(void) { return 1; }

#include "../comp.c"
#include "../acoustic.c"
#include "../feedback.c"
#include "../dyneq.c"
#include "../fx_plate.c"
#include "../fx_spring.c"
#include "../fx.c"
#include "../looper.c"

void board_led_color_idx(int led, uint8_t idx) { (void)led; (void)idx; }
void board_led_set(int led, int r, int g, int b) { (void)led; (void)r; (void)g; (void)b; }
void board_led_set_rgb15(int led, uint8_t r, uint8_t g, uint8_t b) { (void)led; (void)r; (void)g; (void)b; }
void tuner_set_active(int a) { (void)a; }
float tuner_tracked_hz(void) { return 0.0f; }
#include "../tuner.h"
static tuner_state_t g_ts_stub;
const tuner_state_t *tuner_state(void) { return &g_ts_stub; }
void usb_midi_send_sysex(const uint8_t *buf, int len) { (void)buf; (void)len; }

static int g_fails = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { fprintf(stderr, "FAIL: %s\n", msg); g_fails++; } \
} while (0)

static fx_ocram_t g_fake_fxram;
#include "../tempo.h"

static void test_fx_setup(void) {
    memset(&g_fake_fxram, 0, sizeof(g_fake_fxram));
    memset(&g_rev_ram, 0, sizeof(g_rev_ram));
    memset(g_dly, 0, sizeof(g_dly));
    memset(g_rev, 0, sizeof(g_rev));
    g_dly[0].buf_l = g_fake_fxram.dly_l;
    g_dly[0].buf_r = g_fake_fxram.dly_r;
    g_dly[0].len   = DELAY_MAX_SAMPLES;
    g_dly[0].dir   = 1;
    g_rev[0].t = &g_rev_ram.rev_a;
    g_rev[1].t = &g_fake_fxram.rev_b;
    g_dly_sdram_ok = 0u;
    for (int i = 0; i < FX_ASSIGNABLE_SLOTS; i++) {
        memset(&g_slot_fx[i], 0, sizeof(g_slot_fx[i]));
        g_slot_fx[i].gate_gain = 1.0f;
    }
}

static const struct { uint8_t div; double quarters; } DIV[] = {
    { TEMPO_QUARTER, 1.0 }, { TEMPO_DOTTED8, 0.75 }, { TEMPO_EIGHTH, 0.5 },
    { TEMPO_TRIPLET8, 1.0 / 3.0 }, { TEMPO_HALF, 2.0 }, { TEMPO_SIXTEENTH, 0.25 },
};
static int g_slot;
static float g_gain[48];

static void play_block(const fx_block_t *b) { /* one audio block of DC: what comes out is the tremolo */
    float l[48], r[48];
    for (int i = 0; i < 48; i++) l[i] = r[i] = 1.0f;
    fx_beat_tick();
    fx_process_mod2(g_slot, l, r, b);
    memcpy(g_gain, l, sizeof l);
}

static void start(uint16_t bpm_x10, uint8_t div, uint8_t shape) {
    uint8_t ext[4] = { shape, 0u, 0u, 0u };
    fx_beat_free();
    fx_reset_slot_state(g_slot);
    fx_set_ext_p(g_slot, ext);
    g_beat_inc = beat_clock_inc(bpm_x10);
    g_fx_beat_cycles[g_slot] = beat_clock_cycles(div);
}

static void the_clock_is_exact(void) {
    for (uint16_t bpm = TEMPO_X10_MIN; bpm <= TEMPO_X10_MAX; bpm++) {
        double want = (double)bpm / 600000.0 / BEAT_CLOCK_QUARTERS * 4294967296.0;
        CHECK(fabs((double)beat_clock_inc(bpm) - want) / want < 6e-6, "clock within 6 ppm");
    }
    for (size_t k = 0; k < sizeof DIV / sizeof DIV[0]; k++) {
        CHECK(fabs(beat_clock_cycles(DIV[k].div) * DIV[k].quarters - BEAT_CLOCK_QUARTERS) < 1e-9, "whole cycles in a turn");
        CHECK(beat_clock_cycles(DIV[k].div) % 4u == 0u, "whole slicer patterns in a turn");
    }
    CHECK(beat_clock_cycles(TEMPO_FREE) == 0u, "free is off the clock");
}

/* Square, full depth: the time in samples of each opening, against the beat, over two minutes. */
static double worst_opening(uint16_t bpm_x10, double quarters, const fx_block_t *b, int blocks, int held) {
    double beat = 48000.0 * 600.0 / bpm_x10 * quarters, worst = 0.0, first = -1.0;
    float prev = g_gain[47];
    for (int blk = 0; blk < blocks; blk++) {
        play_block(b);
        for (int i = 0; i < 48; i++) {
            if (prev < 0.5f && g_gain[i] >= 0.5f) {
                double at = blk * 48.0 + i;
                if (first < 0.0) first = held ? 0.0 : at;
                double n = (at - first) / beat, off = fabs(n - floor(n + 0.5)) * beat;
                if (off > worst) worst = off;
            }
            prev = g_gain[i];
        }
    }
    CHECK(first >= 0.0, "it opens");
    return worst;
}

static void it_stays_on_the_beat(void) {
    fx_block_t b = { .enabled = 1u, .model = (FXCAT_MOD2 << 3) | 3u, .p = { 44u, 127u, 127u, 0u } };
    static const uint16_t BPM[] = { 400u, 735u, 1130u, 1281u, 2400u };
    for (size_t t = 0; t < sizeof BPM / sizeof BPM[0]; t++) {
        for (size_t k = 0; k < sizeof DIV / sizeof DIV[0]; k++) {
            start(BPM[t], DIV[k].div, 127u);
            for (int i = 0; i < 1234; i++) play_block(&b); /* anywhere in its cycle */
            fx_beat_one();
            CHECK(worst_opening(BPM[t], DIV[k].quarters, &b, 120000, 1) < 144.0, "within 3 ms of the beat for 2 minutes");
        }
    }
    /* Without "the one": starts with its preset, at the exact speed */
    start(1130u, TEMPO_EIGHTH, 127u);
    CHECK(worst_opening(1130u, 0.5, &b, 120000, 0) < 144.0, "exact speed without the one");
    /* What it did before, and still does set by hand: p0 44 is 3.788 Hz, so it runs away */
    start(1130u, TEMPO_FREE, 127u);
    CHECK(worst_opening(1130u, 0.5, &b, 120000, 0) > 4800.0, "p0 alone runs away");
}

static void the_beat_is_its_loudest(void) {
    for (uint8_t mode = 3u; mode <= 4u; mode++) {
        fx_block_t b = { .enabled = 1u, .model = (uint8_t)((FXCAT_MOD2 << 3) | mode), .p = { 44u, 127u, 127u, 0u } };
        static const uint8_t SHAPE[] = { 0u, 1u, 32u, 64u, 96u, 127u };
        for (size_t s = 0; s < sizeof SHAPE; s++) {
            start(1200u, TEMPO_QUARTER, SHAPE[s]);
            fx_beat_one();
            for (int blk = 0; blk < 2003; blk++) play_block(&b); /* just past a beat: 500 ms each */
            CHECK(g_slot_fx[g_slot].trem_env_l > 0.93f, "open on the beat");
            for (int blk = 0; blk < 290; blk++) play_block(&b);
            CHECK(g_slot_fx[g_slot].trem_env_l < 0.2f, "closed on the off beat");
        }
    }
}

static void other_effects_keep_their_own_start(void) { /* a jump in a delay line would click */
    fx_block_t b = { .enabled = 1u, .model = (FXCAT_MOD2 << 3) | 0u, .p = { 44u, 127u, 127u, 0u } };
    start(1130u, TEMPO_EIGHTH, 0u);
    for (int i = 0; i < 77; i++) play_block(&b);
    uint32_t before = g_slot_fx[g_slot].mod2_phase;
    fx_beat_one();
    play_block(&b);
    CHECK(g_slot_fx[g_slot].mod2_phase - before == 48u * (g_beat_inc * 48u / 48u), "a phaser runs on");
}

int main(void) {
    test_fx_setup();
    g_slot = fx_slot_index(FX_MOD2);
    the_clock_is_exact();
    it_stays_on_the_beat();
    the_beat_is_its_loudest();
    other_effects_keep_their_own_start();
    if (g_fails) return 1;
    printf("test_beat_clock: all passed\n");
    return 0;
}
