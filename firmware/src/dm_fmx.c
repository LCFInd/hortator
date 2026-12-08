/* SPDX-License-Identifier: GPL-3.0-only
 * Drum machine fork: 2026 DEADACTIVE
 * FRACTURE FM-X: 2026 LCF Industries */
/* FMX (FRACTURE development guide rev 0.1, phase 1; docs/fracture/FMX.md): a 2-operator percussion voice with a
 * shaped feedback loop and a distortion stage inside the voice.
 *
 *   m[n] = sin(phi_m + FB * (s[n-1] + s[n-2]) / 2)     the modulator, fed back from its own shaped output
 *   s[n] = fold(GF * m[n])                             FBK's folder (GF 1 .. 3: at FBK 0 the identity, bit for bit)
 *   c[n] = sin(phi_c + INDEX * e_fm[n] * s[n])         the carrier, phase-modulated
 *   out  = e_amp[n] * (A dist(GD c[n]) + B c[n])     DIST: OFF, or SOFT / HARD / XOVER / FOLD at 16 drives each
 *
 * The pitch (carrier and modulator, RATIO apart) starts SWEEP above TUNE and falls on its own envelope (env[2]; its
 * decay is MDEC's, shorter: index * 80 / 127), set once per block as FM's. INDEX 0 .. 16 rad; FBK 0 .. pi rad of
 * feedback (the mean of the last two shaped outputs, as the DX7: bounded, as s is). The amplitude falls over DECAY.
 * Fixed point as dm_fm.c: Q15 samples, Q24 envelopes, 32-bit phases (2^32 = 2 pi; an unsigned product wraps as a
 * phase does).
 * 2 voices (a long tail is not cut by the next hit); weight 1 (2 sines a sample, as FM). */
#define FMX_PM 41u                                      /* carrier PM: Q15 x 0..8128 (INDEX x 64) -> up to 16 rad */
#define FMX_FB 516u                                     /* feedback: Q15 x 0..127 -> up to pi rad */
#define FMX_MAXINC HZ(20000)                            /* phase increments clamped below Nyquist */
#define FMX_XOV 9830                                    /* XOVER's dead zone: 0.3 of full scale */
#define FMX_NDRV 16                                     /* drive levels per DIST algorithm */
enum { FMX_SOFT, FMX_HARD, FMX_XOVER, FMX_FOLD };

static const uint16_t FMX_RATIO_Q8[24] = {32,   64,   128,  182,  256,  361,  384,  512,  617,  707,  768,  896,
                                          1024, 1329, 1382, 1536, 1792, 2048, 2355, 2816, 3405, 4096, 5555, 8192};
static const char *const N_FMXRATIO[24] = {"0.125", "0.25", "0.5", "0.71", "1",   "1.41", "1.5",  "2",
                                           "2.41",  "2.76", "3",   "3.5",  "4",   "5.19", "5.4",  "6",
                                           "7",     "8",    "9.2", "11",   "13.3", "16",  "21.7", "32"};
static const uint16_t FMX_DRV_Q8[FMX_NDRV] = {256,  304,  362,  431,  512,  609,  724,  861,
                                               1024, 1218, 1448, 1722, 2048, 2435, 2896, 3444};   /* 2^(l/4) */
/* DIST's output: (A shape(G x) + B x) >> 12, Q12, so that a full-scale sine keeps its clean RMS and at least its
 * fundamental (a folder's passes through zero and turns negative as the drive rises: B adds back what it took; a
 * low kick keeps its body). tools/gen_fmx_tables.py */
static const uint16_t FMX_A_Q12[4][FMX_NDRV] = {
    {3618, 3443, 3324, 3237, 3173, 3122, 3082, 3049, 3023, 3002, 2984, 2970, 2958, 2948, 2939, 2932},
    {4096, 3714, 3508, 3372, 3275, 3202, 3145, 3100, 3065, 3035, 3012, 2992, 2976, 2963, 2952, 2943},
    {4065, 4060, 4063, 3726, 3523, 3385, 3286, 3210, 3152, 3106, 3069, 3039, 3015, 2995, 2979, 2965},
    {4096, 3998, 3912, 3736, 3562, 3404, 3267, 3328, 3402, 3236, 3307, 3228, 3310, 3216, 3161, 3183},
};
static const uint16_t FMX_B_Q12[4][FMX_NDRV] = {
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {1529, 773, 14, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {0, 0, 389, 1106, 2009, 3096, 4364, 5234, 4511, 2629, 1991, 3653, 4096, 2159, 4133, 2291},
};
#define FMX_DN(a) a "1", a "2", a "3", a "4", a "5", a "6", a "7", a "8", a "9", a "10", a "11", a "12", a "13", \
    a "14", a "15", a "16"
static const char *const N_FMXDIST[1 + 4 * FMX_NDRV] = {"OFF", FMX_DN("SFT"), FMX_DN("HRD"), FMX_DN("XOV"),
                                                        FMX_DN("FLD")};

/* the shared nonlinear stages (Q15 in, Q15 out, bounded to +-32767 for any input below +-2^30), odd: computed on |u|,
 * the sign put back, so a symmetric input makes no DC */
static inline int32_t fmx_fold(int32_t u)               /* triangle fold: 1 - |((u + 1) mod 4) - 2| */
{
    int32_t a = u < 0 ? -u : u, w = (int32_t)((uint32_t)(a + 32768) & 0x1FFFFu), y;
    y = 32768 - (w > 65536 ? w - 65536 : 65536 - w);
    y = y > 32767 ? 32767 : y < -32767 ? -32767 : y;
    return u < 0 ? -y : y;
}

static inline int32_t fmx_shape(uint32_t alg, int32_t u)
{
    int32_t a = u < 0 ? -u : u, y;
    switch (alg) {
    case FMX_SOFT:                                      /* 1.5 (u - u^3 / 3), saturating outside +-1 */
        if (a >= 32768)
            y = 32767;
        else {
            int32_t a2 = (a * a) >> 15, a3 = (a2 * a) >> 15;
            y = (3 * a) / 2 - a3 / 2;
            y = y > 32767 ? 32767 : y;                  /* (a = 32767 rounds to 32768) */
        }
        break;
    case FMX_HARD:
        y = a > 32767 ? 32767 : a;
        break;
    case FMX_XOVER:                                     /* sign(u) max(|u| - t, 0) */
        y = a > FMX_XOV ? a - FMX_XOV : 0;
        y = y > 32767 ? 32767 : y;
        break;
    default:
        return fmx_fold(u);
    }
    return u < 0 ? -y : y;
}

/* FMX: TUNE DECAY INDEX DIST, RATIO MDEC SWEEP FBK */
static void fmx_trigger(track_t *t, dvoice_t *v)
{
    const int16_t *p = &t->p[P_E0];
    int32_t d = clamp(p[3], 0, 4 * FMX_NDRV), fbk = clamp(p[7], 0, 127), md = clamp(p[5], 0, 127);
    v->inc[0] = inc_tune(HZ(110), dm_tune(t));          /* TUNE: 110 Hz +- 24 (+- the note's 24) */
    v->inc[1] = (uint32_t)(((uint64_t)v->inc[0] * FMX_RATIO_Q8[(uint32_t)clamp(p[4], 0, 23)]) >> 8);
    v->ph[0] = v->ph[1] = 0;
    v->env[0] = v->env[1] = v->env[2] = ENV1;
    v->k[0] = dk(p[1]);                                 /* DECAY: 5 ms .. 4 s */
    v->k[1] = dk(md);                                   /* MDEC: 5 ms .. 4 s, the index */
    v->k[2] = dk(md * 80 / 127);                        /* .. and the pitch, shorter (5 .. ~340 ms) */
    v->x[0] = clamp(p[2], 0, 127);                      /* INDEX */
    v->x[1] = clamp(p[6], 0, 127) * 1152 / 127;         /* SWEEP: up to 72 semitones, in 1/16 semitone */
    v->x[2] = fbk | (256 + fbk * 512 / 127) << 8;       /* FBK: the depth (low byte), the folder's gain Q8 above */
    v->x[3] = 0;                                        /* the shaped modulator's last two outputs (int16 each) */
    v->ms.raw[0] = d;                                   /* DIST: 0 OFF, 1 + alg * 16 + level */
}

static uint32_t fmx_inc(uint32_t inc, uint32_t mult)    /* inc x mult (Q16), below Nyquist */
{
    uint64_t r = ((uint64_t)inc * mult) >> 16;
    return r > FMX_MAXINC ? FMX_MAXINC : (uint32_t)r;
}

static void fmx_render(track_t *t, dvoice_t *v, int32_t *out, uint32_t n)
{
    uint32_t i, mult, ic, im;
    int32_t idx = v->x[0], fbk = v->x[2] & 0xFF, gf = (int32_t)((uint32_t)v->x[2] >> 8);
    int32_t f1 = (int16_t)(v->x[3] & 0xFFFF), f2 = (int16_t)((uint32_t)v->x[3] >> 16);
    int32_t d = v->ms.raw[0], gd = 0, ga = 0, gb = 0;
    uint32_t alg = 0;
    (void)t;
    if (d) {                                            /* DIST: its drive, shaper and clean gains, once a block */
        uint32_t l = (uint32_t)(d - 1) % FMX_NDRV;
        alg = (uint32_t)(d - 1) / FMX_NDRV;
        gd = FMX_DRV_Q8[l];
        ga = FMX_A_Q12[alg][l];
        gb = FMX_B_Q12[alg][l];
    }
    mult = pow2_q16((v->x[1] * env_q15(v->env[2])) >> 15);   /* SWEEP: the pitch over TUNE this block (Q16) */
    ic = fmx_inc(v->inc[0], mult);
    im = fmx_inc(v->inc[1], mult);
    for (i = 0; i < n; i++) {
        int32_t fe = env_q15(v->env[1]), m, s, c;
        m = sine_i(v->ph[1] + (uint32_t)(((f1 + f2) >> 1) * fbk) * FMX_FB);
        s = fmx_fold((m * gf) >> 8);                    /* FBK's folder: shapes the feedback and the modulation */
        c = sine_i(v->ph[0] + (uint32_t)(s * ((idx * fe) >> 9)) * FMX_PM);   /* the index in 1/64 steps */
        if (d)                                          /* DIST (OFF: the carrier as it is) */
            c = clamp((fmx_shape(alg, (c * gd) >> 8) * ga + c * gb) >> 12, -32767, 32767);
        f2 = f1;
        f1 = s;
        v->ph[0] += ic;
        v->ph[1] += im;
        dm_put(v, out, i, mulq15(c, env_q15(v->env[0])));
        env_step(v, 0);
        env_step(v, 1);
        env_step(v, 2);
    }
    v->x[3] = (int32_t)(((uint32_t)(uint16_t)f2 << 16) | (uint16_t)f1);
    if (v->env[0] < ENV_END)
        dm_end(v);
}

#define DM_FMX_DEF {"FMX", 2, 0, {PD("TUNE", F_SEMI, -24, 24, -15), PD("DECAY", F_INT, 0, 127, 70), \
    PD("INDEX", F_INT, 0, 127, 30), PE("DIST", N_FMXDIST, 0), PE("RATIO", N_FMXRATIO, 4), \
    PD("MDEC", F_INT, 0, 127, 20), PD("SWEEP", F_INT, 0, 127, 50), PD("FBK", F_INT, 0, 127, 0)}, fmx_trigger, \
    fmx_render}   /* the defaults: FMXKICK, the first FMX preset (tools/presets.json) */
