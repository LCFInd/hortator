/* SPDX-License-Identifier: GPL-3.0-only
 * FRACTURE FM-X: 2026 LCF Industries */
/* FMX (dm_fmx.c, docs/fracture/FMX.md): the FRACTURE guide's acceptance gate for the FM-X voice and its DIST stage.
 * Bypass is transparent (DIST OFF, FBK 0 = a plain 2-operator PM voice, against a double-precision model), feedback
 * stays bounded over every legal setting, idle voices fall silent, nothing wraps, a hard retrigger starts from a
 * clean state, renders are deterministic, and a low kick keeps its fundamental through every DIST algorithm.
 * Each test prints one line; any failure exits 1. */
#include "drum_host.h"

static int fails;
static int check(const char *what, int ok)
{
    printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok)
        fails++;
    return ok;
}
#define SECS(s) ((uint32_t)((s) * FS) / CTL * CTL)
#define DFLT -99                                      /* a knob left at the model's default */
enum { K_TUNE, K_DECAY, K_INDEX, K_DIST, K_RATIO, K_MDEC, K_SWEEP, K_FBK };
static int32_t wl[SECS(8)], w2[SECS(8)];

static double goertzel(const int32_t *x, uint32_t n, double f)   /* magnitude of f in x[0..n), Hann-windowed */
{
    double w = 2 * M_PI * f / FS, c = 2 * cos(w), s0, s1 = 0, s2 = 0;
    uint32_t i;
    for (i = 0; i < n; i++) {
        s0 = x[i] * (0.5 - 0.5 * cos(2 * M_PI * i / n)) + c * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    return sqrt(s1 * s1 + s2 * s2 - c * s1 * s2) / n;
}

static double rms(const int32_t *x, uint32_t a, uint32_t b)
{
    double e = 0;
    uint32_t i;
    for (i = a; i < b; i++)
        e += (double)x[i] * x[i];
    return sqrt(e / (b - a));
}

static double hf_ratio(const int32_t *x, uint32_t a, uint32_t b)  /* derivative energy / energy: brightness */
{
    double e = 1e-9, d = 0;
    uint32_t i;
    for (i = a + 1; i < b; i++) {
        e += (double)x[i] * x[i];
        d += (double)(x[i] - x[i - 1]) * (x[i] - x[i - 1]);
    }
    return d / e;
}

static double zc_freq(const int32_t *x, uint32_t a, uint32_t b)   /* rising zero crossings / time */
{
    uint32_t i, n = 0;
    for (i = a + 1; i < b; i++)
        n += x[i - 1] < 0 && x[i] >= 0;
    return n * (double)FS / (b - a);
}

static void fmx_set(track_t *t, const int16_t *k)
{
    uint32_t i;
    old_set_model(t, DM_FMX);
    for (i = 0; i < 8u; i++)
        if (k[i] != DFLT)
            t->p[P_E0 + i] = k[i];
}

/* track 0 = FMX with knobs k, one hit at vel, frames rendered into dst */
static void fmx_hit(const int16_t *k, uint32_t vel, int32_t *dst, uint32_t frames)
{
    host_init();
    fmx_set(&trk[0], k);
    drum_hit(&trk[0], vel);
    render_track(&trk[0], dst, frames);
}

static int bounded(const int32_t *x, uint32_t n)
{
    uint32_t i;
    for (i = 0; i < n; i++)
        if (abs(x[i]) > 2 * VOICE_FS)
            return 0;
    return 1;
}

/* the clean path against a double-precision 2-operator PM model with the same increments and envelopes: SNR */
static void test_bypass_reference(void)
{
    static const int16_t K[8] = {-5, 90, 50, 0, 7, 70, 0, 0};   /* ~83 Hz, INDEX 50, ratio 2, DIST OFF, FBK 0 */
    const dvoice_t *v;
    double pc = 0, pm = 0, ea = 1, ef = 1, ka, kf, ic, im, idx, num = 0, den = 0, g, err = 0, sig = 0;
    uint32_t i, n = SECS(0.5);
    static double ref[SECS(0.5)];
    host_init();
    fmx_set(&trk[0], K);
    drum_hit(&trk[0], 127);
    v = trk[0].v[0].active ? &trk[0].v[0] : &trk[0].v[1];
    ic = fmx_inc(v->inc[0], pow2_q16(0)) / 4294967296.0;   /* (SWEEP 0: the block's pitch, as fmx_render) */
    im = fmx_inc(v->inc[1], pow2_q16(0)) / 4294967296.0;
    ka = v->k[0] / 65536.0;
    kf = v->k[1] / 65536.0;
    idx = K[K_INDEX] * 16.0 / 127.0;
    for (i = 0; i < n; i++) {
        double m = sin(2 * M_PI * pm);
        ref[i] = ea * sin(2 * M_PI * pc + idx * ef * m);
        pc += ic;
        pm += im;
        ea *= ka;
        ef *= kf;
    }
    render_track(&trk[0], wl, n);
    for (i = 0; i < n; i++) {
        num += wl[i] * ref[i];
        den += ref[i] * ref[i];
    }
    g = num / den;
    for (i = 0; i < n; i++) {
        err += (wl[i] - g * ref[i]) * (wl[i] - g * ref[i]);
        sig += (double)wl[i] * wl[i];
    }
    printf("     clean FMX vs the double model: SNR %.1f dB\n", 10 * log10(sig / err));
    check("bypass: DIST OFF, FBK 0 is a plain 2-op PM voice (SNR > 40 dB against the double model)",
          10 * log10(sig / err) > 40);
}

static void test_pitch_ratio(void)
{
    static const int16_t PURE[8] = {0, 127, 0, 0, 4, 127, 0, 0}, OCT[8] = {12, 127, 0, 0, 4, 127, 0, 0},
                         R2[8] = {0, 127, 40, 0, 7, 127, 0, 0};
    double a, b;
    fmx_hit(PURE, 127, wl, SECS(0.3));
    a = goertzel(wl + SECS(0.05), 8192, 110);
    b = goertzel(wl + SECS(0.05), 8192, 220) + goertzel(wl + SECS(0.05), 8192, 330);
    check("pitch: INDEX 0 is a pure sine at TUNE (110 Hz, harmonics < -40 dB)", b < a / 100);
    fmx_hit(OCT, 127, wl, SECS(0.3));
    check("pitch: TUNE +12 is an octave up", goertzel(wl + SECS(0.05), 8192, 220) >
                                                 20 * goertzel(wl + SECS(0.05), 8192, 110));
    fmx_hit(R2, 127, wl, SECS(0.3));
    check("ratio 2: sidebands at f + 2f (330 Hz) and |f - 2f| (110 Hz, folded), none at 165 Hz",
          goertzel(wl + SECS(0.05), 8192, 330) > 10 * goertzel(wl + SECS(0.05), 8192, 165));
}

static void test_sweep(void)
{
    static const int16_t SW[8] = {-12, 127, 0, 0, 4, 127, 127, 0};
    double e, l;
    fmx_hit(SW, 127, wl, SECS(0.8));
    e = zc_freq(wl, 0, SECS(0.004));
    l = zc_freq(wl, SECS(0.6), SECS(0.8));
    printf("     SWEEP 127: %.0f Hz at the hit, %.1f Hz settled\n", e, l);
    check("SWEEP 127: the pitch starts far above TUNE (> 8x) and settles on it (55 Hz)", e > 8 * l &&
          fabs(l / 55 - 1) < 0.05);
}

static void test_mdec(void)
{
    static const int16_t FAST[8] = {0, 127, 100, 0, 7, 0, 0, 0}, SLOW[8] = {0, 127, 100, 0, 7, 127, 0, 0};
    double early, late, slow_late;
    fmx_hit(FAST, 127, wl, SECS(0.4));
    early = hf_ratio(wl, 0, SECS(0.01));
    late = hf_ratio(wl, SECS(0.25), SECS(0.35));
    fmx_hit(SLOW, 127, wl, SECS(0.4));
    slow_late = hf_ratio(wl, SECS(0.25), SECS(0.35));
    check("MDEC 0: bright at the hit, a sine after; MDEC 127 stays bright", early > 2 * late && slow_late > 2 * late);
}

static void test_fbk(void)
{
    static const int16_t F0[8] = {0, 127, 60, 0, 7, 127, 0, 0}, F1[8] = {0, 127, 60, 0, 7, 127, 0, 127};
    double a, b;
    fmx_hit(F0, 127, wl, SECS(0.2));
    a = hf_ratio(wl, SECS(0.02), SECS(0.15));
    fmx_hit(F1, 127, wl, SECS(0.2));
    b = hf_ratio(wl, SECS(0.02), SECS(0.15));
    check("FBK 127 (feedback through the folder) is rougher than FBK 0", b > 1.5 * a);
}

/* the folder at gain 1 and every DIST algorithm at its largest input: bounded, odd (no DC from a symmetric input) */
static void test_shapes(void)
{
    int32_t u, a, ok = 1, id = 1;
    for (u = -32767; u <= 32767; u++)
        id &= fmx_fold(u) == u;
    check("FBK 0: the folder is the identity over the whole Q15 range (bit for bit)", id);
    for (a = 0; a < 4; a++)
        for (u = -32767 * 14; u <= 32767 * 14; u += 7) {
            int32_t y = fmx_shape((uint32_t)a, u);
            ok &= y >= -32767 && y <= 32767 && fmx_shape((uint32_t)a, -u) == -y;
        }
    check("DIST: SOFT HARD XOVER FOLD bounded to +-32767 at 14x full scale, odd (no DC)", ok);
}

static void test_dist(void)
{
    static const char *const AN[4] = {"SOFT", "HARD", "XOVER", "FOLD"};
    int16_t K[8] = {-24, 100, 30, 0, 4, 40, 40, 0};   /* a 27.5 Hz kick with a sweep */
    double clean_rms, clean_f0, clean_dc, r, f0, dc;
    uint32_t a, l, i, ok = 1, okf = 1, okdc = 1, okl = 1;
    fmx_hit(K, 127, wl, SECS(1.0));
    clean_rms = rms(wl, SECS(0.1), SECS(0.6));
    clean_f0 = goertzel(wl + SECS(0.2), 16384, 27.5);
    for (clean_dc = 0, i = SECS(0.1); i < SECS(0.6); i++)
        clean_dc += wl[i];
    clean_dc = fabs(clean_dc / (SECS(0.6) - SECS(0.1)));
    for (a = 0; a < 4u; a++)
        for (l = 0; l < 16u; l++) {
            K[K_DIST] = (int16_t)(1 + a * 16 + l);
            fmx_hit(K, 127, wl, SECS(1.0));
            ok &= bounded(wl, SECS(1.0));
            r = rms(wl, SECS(0.1), SECS(0.6));
            okl &= r > clean_rms * 0.35 && r < clean_rms * 2.0;
            f0 = goertzel(wl + SECS(0.2), 16384, 27.5);
            if (f0 < clean_f0 * 0.2) {
                okf = 0;
                printf("     %s%u: the fundamental at %.0f %% of the clean one\n", AN[a], l + 1, 100 * f0 / clean_f0);
            }
            for (dc = 0, i = SECS(0.1); i < SECS(0.6); i++)
                dc += wl[i];
            dc = fabs(dc / (SECS(0.6) - SECS(0.1)));
            if (dc > clean_dc + clean_rms * 0.02) {
                okdc = 0;
                printf("     %s%u: DC %.2f %% of the clean RMS (clean %.2f %%)\n", AN[a], l + 1, 100 * dc / clean_rms,
                       100 * clean_dc / clean_rms);
            }
        }
    check("DIST: every algorithm at every drive bounded (no wrap)", ok);
    check("DIST: the makeup keeps the level within -9 .. +6 dB of the clean voice", okl);
    check("DIST: a 27.5 Hz kick keeps its fundamental (> -14 dB) through every algorithm and drive", okf);
    check("DIST: no DC offset added (< 2 % of the clean RMS over the clean voice's own)", okdc);
}

/* every knob at min / max with the others at their extremes too, every ratio, notes +-24: bounded, ends */
static void test_extremes(void)
{
    static const int16_t LO[8] = {-24, 0, 0, 0, 0, 0, 0, 0};
    static const int16_t HI[8] = {24, 127, 127, 64, 23, 127, 127, 127};
    int16_t K[8];
    uint32_t c, r, i, ok = 1, ends = 1;
    for (c = 0; c < 256u; c++) {                      /* every corner of the 8 knobs */
        for (i = 0; i < 8u; i++)
            K[i] = (c >> i) & 1u ? HI[i] : LO[i];
        for (r = 0; r < 24u; r += 23u) {
            K[K_RATIO] = (int16_t)r;
            host_init();
            fmx_set(&trk[0], K);
            drum_play(&trk[0], 127, (c & 1u) ? 24 : -24);
            render_track(&trk[0], wl, SECS(0.25));
            ok &= bounded(wl, SECS(0.25));
        }
    }
    check("extremes: all 256 knob corners x the lowest and highest ratio x notes +-24: bounded", ok);
    for (i = 0; i < 8u; i++)
        K[i] = HI[i];
    K[K_DIST] = 48;                                   /* XOV16 */
    fmx_hit(K, 127, wl, SECS(7));
    ends = !trk[0].v[0].active && !trk[0].v[1].active;
    for (i = SECS(6.5); i < SECS(7); i++)
        ends &= wl[i] == 0;
    check("extremes: every knob at max: the voice ends and the track is silent within 7 s", ends);
}

static void test_retrigger_determinism(void)
{
    static const int16_t K[8] = {0, 110, 100, 52, 9, 110, 30, 127};   /* FLD4, long tail, full feedback */
    uint32_t i, same = 1;
    fmx_hit(K, 127, wl, SECS(0.3));
    fmx_hit(K, 127, w2, SECS(0.3));
    for (i = 0; i < SECS(0.3); i++)
        same &= wl[i] == w2[i];
    check("determinism: the same hit renders the same samples", same);
    host_init();
    fmx_set(&trk[0], K);
    drum_hit(&trk[0], 127);
    render_track(&trk[0], w2, SECS(0.2));               /* a ringing tail .. */
    drum_hit(&trk[0], 127);
    {
        const dvoice_t *v = trk[0].v[0].age > trk[0].v[1].age ? &trk[0].v[0] : &trk[0].v[1];
        check("retrigger: the new voice starts with its feedback state and phases at 0",
              v->x[3] == 0 && v->ph[0] == 0 && v->ph[1] == 0 && v->env[0] == ENV1);
    }
}

static void test_level(void)
{
    static const int16_t DEF[8] = {DFLT, DFLT, DFLT, DFLT, DFLT, DFLT, DFLT, DFLT};
    double a, b;
    fmx_hit(DEF, 127, wl, SECS(0.3));
    a = rms(wl, 0, SECS(0.3));
    host_init();
    old_set_model(&trk[0], DM_FM);
    drum_hit(&trk[0], 127);
    render_track(&trk[0], wl, SECS(0.3));
    b = rms(wl, 0, SECS(0.3));
    printf("     FMX vs FM at the defaults: %+.1f dB\n", 20 * log10(a / b));
    check("level: FMX's default within +-4 dB of FM's", fabs(20 * log10(a / b)) <= 4);
}

static void test_mix_ubsan(void)                     /* a dense 8-track pattern of FMX hits through the whole mix */
{
    static const int16_t K[8] = {0, 127, 127, 64, 23, 127, 127, 127};
    uint32_t i, t, k, ok = 1;
    host_init();
    for (t = 0; t < NTRK; t++) {
        fmx_set(&trk[t], K);
        trk[t].p[P_E0] = (int16_t)(-24 + 6 * (int32_t)t);
        for (k = 0; k < 16u; k++)
            trk[t].step[k].on = 1;
        trk[t].p[P_SLEN] = 16;
    }
    transport_req = 1;
    for (i = 0; i < SECS(2) / CTL; i++) {
        static int32_t l[CTL], r[CTL];
        render_mix(l, r, CTL);
        for (k = 0; k < CTL; k++)
            ok &= abs(l[k]) <= 32767 && abs(r[k]) <= 32767;
    }
    check("mix: 8 tracks of FMX at every knob's max, every step, 2 s: the output stays in range", ok);
}

int main(void)
{
    test_bypass_reference();
    test_pitch_ratio();
    test_sweep();
    test_mdec();
    test_fbk();
    test_shapes();
    test_dist();
    test_extremes();
    test_retrigger_determinism();
    test_level();
    test_mix_ubsan();
    printf(fails ? "fmx_test: %d FAILED\n" : "fmx_test: all passed\n", fails);
    return fails ? 1 : 0;
}
