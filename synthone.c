/*
 * gbsynth.c - a Game Boy (DMG) style 4-channel synthesizer in plain C.
 *
 *   CH1: pulse + frequency sweep + volume envelope
 *   CH2: pulse + volume envelope
 *   CH3: 32-sample 4-bit programmable wave + coarse volume
 *   CH4: noise (15-bit / 7-bit LFSR) + volume envelope
 *
 * It models the real APU: a 4.194304 MHz clock, a 512 Hz frame sequencer
 * driving length (256 Hz), sweep (128 Hz) and envelope (64 Hz), and the
 * original period formulas. Output is a 16-bit mono WAV file.
 *
 * Build:  gcc -O2 -o gbsynth gbsynth.c -lm
 * Run:    ./gbsynth [out.wav] [loops]
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define CPU_HZ      4194304
#define SAMPLE_RATE 44100

/* ---------- shared pieces ---------- */

typedef struct {            /* volume envelope (NRx2) */
    int init, up, period;
    int vol, timer;
} Env;

static void env_trigger(Env *e) {
    e->vol = e->init;
    e->timer = e->period ? e->period : 8;
}
static void env_clock(Env *e) {             /* 64 Hz */
    if (!e->period) return;
    if (--e->timer <= 0) {
        e->timer = e->period;
        if (e->up && e->vol < 15) e->vol++;
        else if (!e->up && e->vol > 0) e->vol--;
    }
}

/* ---------- CH1 / CH2: pulse ---------- */

static const uint8_t DUTY[4][8] = {
    {0,0,0,0,0,0,0,1},      /* 12.5% */
    {1,0,0,0,0,0,0,1},      /* 25%   */
    {1,0,0,0,0,1,1,1},      /* 50%   */
    {0,1,1,1,1,1,1,0},      /* 75%   */
};

typedef struct {
    int enabled;
    int duty, duty_pos;
    int freq, timer;            /* 11-bit frequency register */
    int len, len_en;
    Env env;
    /* sweep (CH1 only) */
    int sw_period, sw_neg, sw_shift;
    int sw_on, sw_timer, shadow;
} Pulse;

static int sweep_calc(Pulse *p) {
    int d = p->shadow >> p->sw_shift;
    int f = p->sw_neg ? p->shadow - d : p->shadow + d;
    if (f > 2047) p->enabled = 0;           /* overflow silences channel */
    return f;
}
static void sweep_clock(Pulse *p) {         /* 128 Hz */
    if (--p->sw_timer > 0) return;
    p->sw_timer = p->sw_period ? p->sw_period : 8;
    if (p->sw_on && p->sw_period) {
        int f = sweep_calc(p);
        if (f <= 2047 && p->sw_shift) {
            p->shadow = p->freq = f;
            sweep_calc(p);
        }
    }
}
static void pulse_trigger(Pulse *p) {
    int dac = p->env.init > 0 || p->env.up;
    p->enabled = dac;
    if (p->len == 0) p->len = 64;
    p->timer = (2048 - p->freq) * 4;
    env_trigger(&p->env);
    p->shadow = p->freq;
    p->sw_timer = p->sw_period ? p->sw_period : 8;
    p->sw_on = p->sw_period || p->sw_shift;
    if (p->sw_shift) sweep_calc(p);
}
static void pulse_tick(Pulse *p) {
    if (--p->timer <= 0) {
        p->timer = (2048 - p->freq) * 4;
        p->duty_pos = (p->duty_pos + 1) & 7;
    }
}
static int pulse_out(const Pulse *p) {
    return p->enabled ? DUTY[p->duty][p->duty_pos] * p->env.vol : 0;
}

/* ---------- CH3: wave ---------- */

typedef struct {
    int enabled;
    int freq, timer, pos;
    int len, len_en;
    int vol_code;               /* 0=mute 1=100% 2=50% 3=25% */
    uint8_t ram[32];            /* 32 4-bit samples */
} Wave;

static void wave_trigger(Wave *w) {
    w->enabled = 1;
    if (w->len == 0) w->len = 256;
    w->timer = (2048 - w->freq) * 2;
    w->pos = 0;
}
static void wave_tick(Wave *w) {
    if (--w->timer <= 0) {
        w->timer = (2048 - w->freq) * 2;
        w->pos = (w->pos + 1) & 31;
    }
}
static int wave_out(const Wave *w) {
    static const int shift[4] = {4, 0, 1, 2};
    return w->enabled ? w->ram[w->pos] >> shift[w->vol_code] : 0;
}

/* ---------- CH4: noise ---------- */

typedef struct {
    int enabled;
    int div_code, shift, width7;
    int timer, lfsr;
    int len, len_en;
    Env env;
} Noise;

static void noise_trigger(Noise *n) {
    static const int dv[8] = {8, 16, 32, 48, 64, 80, 96, 112};
    int dac = n->env.init > 0 || n->env.up;
    n->enabled = dac;
    if (n->len == 0) n->len = 64;
    n->timer = dv[n->div_code] << n->shift;
    n->lfsr = 0x7FFF;
    env_trigger(&n->env);
}
static void noise_tick(Noise *n) {
    static const int dv[8] = {8, 16, 32, 48, 64, 80, 96, 112};
    if (--n->timer <= 0) {
        n->timer = dv[n->div_code] << n->shift;
        int x = (n->lfsr ^ (n->lfsr >> 1)) & 1;
        n->lfsr = (n->lfsr >> 1) | (x << 14);
        if (n->width7) n->lfsr = (n->lfsr & ~0x40) | (x << 6);
    }
}
static int noise_out(const Noise *n) {
    return (n->enabled && !(n->lfsr & 1)) ? n->env.vol : 0;
}

/* ---------- the APU ---------- */

typedef struct {
    Pulse p1, p2;
    Wave  w;
    Noise n;
    int fs_timer, fs_step;      /* frame sequencer */
    double hp_cap;              /* DC-blocking high-pass state */
} APU;

static void length_clock(int *len, int en, int *enabled) {
    if (en && *len > 0 && --(*len) == 0) *enabled = 0;
}

static void frame_step(APU *a) {
    int s = a->fs_step;
    if (!(s & 1)) {                                         /* 256 Hz */
        length_clock(&a->p1.len, a->p1.len_en, &a->p1.enabled);
        length_clock(&a->p2.len, a->p2.len_en, &a->p2.enabled);
        length_clock(&a->w.len,  a->w.len_en,  &a->w.enabled);
        length_clock(&a->n.len,  a->n.len_en,  &a->n.enabled);
    }
    if (s == 2 || s == 6) sweep_clock(&a->p1);              /* 128 Hz */
    if (s == 7) {                                           /* 64 Hz  */
        env_clock(&a->p1.env);
        env_clock(&a->p2.env);
        env_clock(&a->n.env);
    }
    a->fs_step = (s + 1) & 7;
}

static void apu_tick(APU *a) {                              /* one CPU cycle */
    if (++a->fs_timer >= 8192) { a->fs_timer = 0; frame_step(a); }
    pulse_tick(&a->p1);
    pulse_tick(&a->p2);
    wave_tick(&a->w);
    noise_tick(&a->n);
}

/* Render one output sample by averaging all CPU cycles that fit in it
 * (a box filter, which keeps aliasing low), then DC-block like the
 * real hardware's output capacitor. */
static double apu_sample(APU *a) {
    static int acc = 0;
    acc += CPU_HZ;
    int cycles = acc / SAMPLE_RATE;
    acc %= SAMPLE_RATE;

    double sum = 0;
    for (int i = 0; i < cycles; i++) {
        apu_tick(a);
        sum += pulse_out(&a->p1) + pulse_out(&a->p2)
             + wave_out(&a->w)   + noise_out(&a->n);
    }
    double x = sum / cycles / 60.0;                         /* 0..1 */
    double y = x - a->hp_cap;
    a->hp_cap = x - y * 0.996;
    return y;
}

/* ---------- note helpers ---------- */

static double midi_hz(int m) { return 440.0 * pow(2.0, (m - 69) / 12.0); }
static int pulse_reg(double hz) { return 2048 - (int)(131072.0 / hz + 0.5); }
static int wave_reg(double hz)  { return 2048 - (int)(65536.0  / hz + 0.5); }

static void pulse_note(Pulse *p, int midi, int duty, int vol,
                       int env_period, int len_ticks) {
    p->freq = pulse_reg(midi_hz(midi));
    p->duty = duty;
    p->env.init = vol; p->env.up = 0; p->env.period = env_period;
    p->len = len_ticks; p->len_en = len_ticks > 0;
    pulse_trigger(p);
}
static void wave_note(Wave *w, int midi, int vol_code) {
    w->freq = wave_reg(midi_hz(midi));
    w->vol_code = vol_code;
    w->len_en = 0;
    wave_trigger(w);
}
static void noise_hit(Noise *n, int shift, int div, int width7,
                      int vol, int env_period, int len_ticks) {
    n->shift = shift; n->div_code = div; n->width7 = width7;
    n->env.init = vol; n->env.up = 0; n->env.period = env_period;
    n->len = len_ticks; n->len_en = len_ticks > 0;
    noise_trigger(n);
}

/* ---------- demo song ---------- */

#define R -1
static const int LEAD[32] = {
    69,R,72,R,76,R,72,R, 74,R,72,R,71,R,67,R,
    69,R,72,R,76,R,81,R, 79,R,76,R,74,72,71,R };
static const int CHORD[4][3] = {
    {57,60,64}, {53,57,60}, {60,64,67}, {55,59,62} };   /* Am F C G */
static const int BASS[4] = { 45, 41, 48, 43 };

static void sequence(APU *a, int step) {
    int s = step % 32, bar = s / 8;

    /* CH1: a "pew" sweep effect at the start, then the lead melody */
    if (step == 0) {
        a->p1.sw_period = 2; a->p1.sw_neg = 1; a->p1.sw_shift = 3;
        a->p1.freq = pulse_reg(1800); a->p1.duty = 2;
        a->p1.env.init = 15; a->p1.env.up = 0; a->p1.env.period = 3;
        a->p1.len_en = 0;
        pulse_trigger(&a->p1);
    } else if (step >= 3 && LEAD[s] != R) {
        a->p1.sw_period = a->p1.sw_shift = a->p1.sw_neg = 0;
        pulse_note(&a->p1, LEAD[s], 2, 11, 2, 0);
    }

    /* CH2: quiet 25% pulse arpeggio */
    pulse_note(&a->p2, CHORD[bar][s % 3] + 12, 1, 6, 1, 0);

    /* CH3: staccato bass (mute on odd steps) */
    if (s % 2 == 0) wave_note(&a->w, BASS[bar], 1);
    else            a->w.vol_code = 0;

    /* CH4: kick / snare / hat */
    int t = s % 16;
    if (t == 0 || t == 8)      noise_hit(&a->n, 7, 3, 0, 15, 2, 0);  /* kick  */
    else if (t == 4 || t == 12) noise_hit(&a->n, 4, 3, 0, 13, 2, 0); /* snare */
    else if (t % 2 == 0)       noise_hit(&a->n, 1, 1, 1, 8, 1, 3);   /* hat   */
}

/* ---------- WAV output ---------- */

static void w16(FILE *f, uint16_t v) { fputc(v & 255, f); fputc(v >> 8, f); }
static void w32(FILE *f, uint32_t v) { w16(f, v & 0xFFFF); w16(f, v >> 16); }

static void write_wav(const char *path, const int16_t *buf, uint32_t n) {
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); exit(1); }
    fwrite("RIFF", 1, 4, f); w32(f, 36 + n * 2);
    fwrite("WAVEfmt ", 1, 8, f);
    w32(f, 16); w16(f, 1); w16(f, 1);
    w32(f, SAMPLE_RATE); w32(f, SAMPLE_RATE * 2); w16(f, 2); w16(f, 16);
    fwrite("data", 1, 4, f); w32(f, n * 2);
    fwrite(buf, 2, n, f);
    fclose(f);
}

int main(int argc, char **argv) {
    const char *path = argc > 1 ? argv[1] : "gbsynth.wav";
    int loops = argc > 2 ? atoi(argv[2]) : 2;
    if (loops < 1) loops = 1;

    const int steps_per_sec = 8;                     /* tempo */
    const int sps = SAMPLE_RATE / steps_per_sec;
    uint32_t total = (uint32_t)(32 * loops * sps) + SAMPLE_RATE;
    int16_t *buf = calloc(total, sizeof *buf);
    if (!buf) return 1;

    static APU apu;
    memset(&apu, 0, sizeof apu);
    for (int i = 0; i < 32; i++)                     /* triangle wave RAM */
        apu.w.ram[i] = i < 16 ? i : 31 - i;
    apu.n.lfsr = 0x7FFF;
    apu.p1.timer = apu.p2.timer = apu.w.timer = apu.n.timer = 1;

    uint32_t n = 0;
    for (int step = 0; step < 32 * loops; step++) {
        sequence(&apu, step);
        for (int i = 0; i < sps; i++, n++) {
            double y = apu_sample(&apu) * 1.6;
            y = y > 1 ? 1 : y < -1 ? -1 : y;
            buf[n] = (int16_t)(y * 32000);
        }
    }
    for (; n < total; n++) {                         /* tail for decay */
        double y = apu_sample(&apu) * 1.6;
        y = y > 1 ? 1 : y < -1 ? -1 : y;
        buf[n] = (int16_t)(y * 32000);
    }

    write_wav(path, buf, total);
    printf("wrote %s (%.1f s)\n", path, (double)total / SAMPLE_RATE);
    free(buf);
    return 0;
}
