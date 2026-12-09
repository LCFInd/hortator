/* SPDX-License-Identifier: GPL-3.0-only
 * FRACTURE: 2026 LCF Industries */
/* The INSERT's RAT (insert.c ins_rat) against the circuit it models, the ProCo RAT. A floating-point model of the same
 * six stages (doubles, the component values written out) is the reference; the firmware's fixed-point loop must
 * match it, and both must behave as the circuit does:
 *   1. the coefficient tables are the formulas' (the pots' tapers, the legs' corners, the op-amp's bandwidth, FILTER)
 *   2. small signals: the gain stage's shape (bass barely amplified, highs most), the firmware within 0.5 dB of the
 *      model at 100 Hz .. 8 kHz
 *   3. large signals: clipped flat at the diodes (a square-ish wave), the firmware's wave within 30 dB SNR of the model
 *   4. FILTER: darker clockwise, as on the pedal; the corner where the formula puts it
 *   5. silence stays silence; the output bounded at every setting; DIST 0 on a quiet signal nearly clean
 *   6. a lopsided wave (saws) clipped hard: no DC left (the output's coupling capacitor)
 * MIX 0 bit for bit, MIX 50 % linear, no DC and bounded at the corners: tests/insert_test.c, for every TYPE. */
#include "drum_host.h"

static int fails;
static int check(const char *what, int ok)
{
    printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok)
        fails++;
    return ok;
}

#define NS (FS / CTL * CTL)                           /* one second, whole blocks */
static int32_t in[NS], out[NS];
static double ref[NS];

/* ---- the circuit, in doubles (volts) ---- */
static double rf_of(int a) { return 100e3 * pow(a / 127.0, 3.0); }
static double k_of(double fc)
{
    fc = fc < 20000.0 ? fc : 20000.0;
    return 1.0 - exp(-2.0 * M_PI * fc / FS);
}
static double bw_of(int a)
{
    double r = rf_of(a), f = 20000.0;
    if (r > 0 && 1.0 / (2 * M_PI * r * 100e-12) < f)
        f = 1.0 / (2 * M_PI * r * 100e-12);
    if (1e6 / (1.0 + r / (47.0 * 560.0 / 607.0)) < f)
        f = 1e6 / (1.0 + r / (47.0 * 560.0 / 607.0));
    return f;
}
static double tone_of(int c) { return 1.0 / (2 * M_PI * (1.5e3 + 100e3 * c / 127.0) * 3.3e-9); }

/* the model: x in a voice's units (32768 = 0.25 V), out in a voice's units (0.6 V = 32767), as the firmware */
static void model(const int32_t *x, double *y, uint32_t n, int a, int b, int c)
{
    double r = rf_of(a), g1 = r / 560.0, g2 = r / 47.0, k60 = k_of(1.0 / (2 * M_PI * 560 * 4.7e-6));
    double k15 = k_of(1.0 / (2 * M_PI * 47 * 2.2e-6)), kb = k_of(bw_of(a)), kt = k_of(tone_of(b));
    double l60 = 0, l15 = 0, lb = 0, lt = 0, dcb = 0, vol = pow(10.0, ((c ? c : 1) - 112) / 40.0);
    uint32_t i;
    for (i = 0; i < n; i++) {
        double v = x[i] / 131072.0, h1, h2, u;
        l60 += k60 * (v - l60);
        l15 += k15 * (v - l15);
        h1 = v - l60;
        h2 = v - l15;
        u = v + g1 * h1 + g2 * h2;                    /* 1. the gain stage */
        u = u > 36.0 ? 36.0 : u < -36.0 ? -36.0 : u;  /* (the firmware's terms are flat past 8x the rails) */
        lb += kb * (u - lb);                          /* 2. the op-amp's bandwidth */
        u = lb > 4.5 ? 4.5 : lb < -4.5 ? -4.5 : lb;   /* 3. the rails */
        u = tanh(u / 0.6);                            /* 4. the diodes */
        lt += kt * (u - lt);                          /* 5. FILTER */
        y[i] = lt * 32767.0 * 0.8 * vol;              /* 6. VOLUME (0.6 V at 80 % of full scale) */
        dcb += (y[i] - dcb) / 2048.0;                 /* 7. the output's coupling capacitor */
        y[i] -= dcb;
    }
}

static void run_fw(int a, int b, int c)
{
    track_t *t = &trk[0];
    uint32_t i;
    memset(ins, 0, sizeof ins);
    t->p[P_ITYPE] = IT_RAT;
    t->p[P_IA] = (int16_t)a;
    t->p[P_IB] = (int16_t)b;
    t->p[P_IC] = (int16_t)c;
    t->p[P_IMIX] = 127;
    memcpy(out, in, sizeof in);
    for (i = 0; i < NS; i += CTL)
        track_insert(t, out + i, CTL);
}

static void sine(double hz, double amp)
{
    uint32_t i;
    for (i = 0; i < NS; i++)
        in[i] = (int32_t)lrint(amp * sin(2 * M_PI * hz * i / FS));
}
/* the amplitude of hz in s over the last half second (a single-bin DFT) */
static double amp_at(const int32_t *s32, const double *sd, double hz)
{
    double re = 0, im = 0;
    uint32_t i, n0 = NS / 2;
    for (i = n0; i < NS; i++) {
        double v = s32 ? s32[i] : sd[i];
        re += v * cos(2 * M_PI * hz * i / FS);
        im += v * sin(2 * M_PI * hz * i / FS);
    }
    return 2.0 * sqrt(re * re + im * im) / (NS - n0);
}

int main(void)
{
    char w[160];
    int a, ok;
    host_init();

    /* 1 */
    ok = RAT_K60 == (uint32_t)lrint(k_of(1.0 / (2 * M_PI * 560 * 4.7e-6)) * 65536) &&
         RAT_K1539 == (uint32_t)lrint(k_of(1.0 / (2 * M_PI * 47 * 2.2e-6)) * 65536);
    for (a = 0; a < 128; a++) {
        ok &= RAT_G1[a] == (uint32_t)lrint(256 * rf_of(a) / 560) && RAT_G2[a] == (uint32_t)lrint(256 * rf_of(a) / 47);
        ok &= RAT_KBW[a] == (uint32_t)lrint(k_of(bw_of(a)) * 65536) && RAT_KT[a] == (uint32_t)lrint(k_of(tone_of(a)) * 65536);
    }
    check("tables: the formulas' (100k audio DIST, 560 / 4.7u and 47 / 2.2u legs, 100p + ~1 MHz GBW, 1.5k + 100k / 3.3n)", ok);
    printf("     DIST 64: gain %.0fx mids, %.0fx highs, bandwidth %.0f Hz; DIST 127: %.0fx, %.0fx, %.0f Hz\n",
           1 + rf_of(64) / 560, 1 + rf_of(64) / 43.36, bw_of(64), 1 + rf_of(127) / 560, 1 + rf_of(127) / 43.36,
           bw_of(127));

    /* 2: small signals (well under the diodes' knee) at DIST 30: the firmware against the model, and the shape */
    {
        static const double HZ[6] = {100, 300, 1000, 2000, 4000, 8000};
        double gf[6], worst = 0;
        int i;
        for (i = 0; i < 6; i++) {
            double amp = 120.0;                       /* ~0.9 mV: the gain stage's output stays under ~0.2 V */
            sine(HZ[i], amp);
            run_fw(30, 0, 112);
            model(in, ref, NS, 30, 0, 112);
            gf[i] = 20 * log10(amp_at(out, 0, HZ[i]) / amp);
            {
                double d = fabs(gf[i] - 20 * log10(amp_at(0, ref, HZ[i]) / amp));
                worst = d > worst ? d : worst;
            }
        }
        printf("     DIST 30, small signal, gain in dB: 100 Hz %.1f, 300 %.1f, 1k %.1f, 2k %.1f, 4k %.1f, 8k %.1f\n", gf[0],
               gf[1], gf[2], gf[3], gf[4], gf[5]);
        snprintf(w, sizeof w, "small signal: the firmware within 0.5 dB of the circuit model at 100 Hz .. 8 kHz (worst %.2f dB)",
                 worst);
        check(w, worst < 0.5);
        check("small signal: the RAT's shape, the bass least amplified, the upper mids most (2 kHz over 100 Hz by > 15 dB)",
              gf[3] - gf[0] > 15.0 && gf[2] > gf[0] && gf[3] > gf[1]);
    }

    /* 3: large signals: a full-scale 110 Hz at DIST 100: clipped flat; the waves agree */
    {
        double se = 0, sr = 0, pk = 0, rms = 0;
        uint32_t i;
        sine(110, 24000);
        run_fw(100, 0, 112);
        model(in, ref, NS, 100, 0, 112);
        for (i = NS / 2; i < NS; i++) {
            double d = out[i] - ref[i];
            se += d * d;
            sr += ref[i] * ref[i];
            pk = fabs((double)out[i]) > pk ? fabs((double)out[i]) : pk;
            rms += (double)out[i] * out[i];
        }
        rms = sqrt(rms / (NS / 2));
        snprintf(w, sizeof w, "DIST 100, a loud 110 Hz: the firmware's wave against the model's, SNR %.1f dB (> 30)",
                 10 * log10(sr / (se + 1e-9)));
        check(w, 10 * log10(sr / (se + 1e-9)) > 30.0);
        snprintf(w, sizeof w, "DIST 100: clipped flat at the diodes, a square-ish wave (crest factor %.2f, < 1.25; a sine's is 1.41)",
                 pk / rms);
        check(w, pk / rms < 1.25 && pk > 0.8 * 28000 && pk < 0.8 * 36000);
    }

    /* 4: FILTER: a loud 3 kHz through DIST 64 at FILTR 0 and 127 */
    {
        double open, dark, fc0 = tone_of(0), fc1 = tone_of(127);
        sine(3000, 24000);
        run_fw(64, 0, 112);
        open = amp_at(out, 0, 3000);
        run_fw(64, 127, 112);
        dark = amp_at(out, 0, 3000);
        snprintf(w, sizeof w, "FILTR clockwise is darker, as the pedal's (3 kHz: %.1f dB down at 127; corners %.0f Hz .. %.0f Hz)",
                 20 * log10(open / dark), fc0, fc1);
        check(w, 20 * log10(open / dark) > 12.0 && fc0 > 30000 && fc1 > 470 && fc1 < 480);
    }

    /* 5 */
    {
        int32_t pk = 0, b, c;
        uint32_t i, any = 0;
        memset(in, 0, sizeof in);
        run_fw(127, 0, 127);
        for (i = 0; i < NS; i++)
            any |= (uint32_t)out[i];
        check("silence in, silence out (DIST 127, VOL at the top)", !any);
        sine(80, 200000);                             /* far over a voice's full scale */
        for (a = 0; a < 128; a += 127)
            for (b = 0; b < 128; b += 127)
                for (c = 0; c < 128; c += 127) {
                    run_fw(a, b, c);
                    for (i = 2u * SL_RAMP; i < NS; i++)   /* (after MIX's fade-in: the dry input before it) */
                        pk = abs(out[i]) > pk ? abs(out[i]) : pk;
                }
        snprintf(w, sizeof w, "bounded at every corner, even fed 6x full scale (peak %d, < 72000: 1.5x 0.6 V's level at +7.5 dB)", pk);
        check(w, pk < 72000);
        {
            double h1, h3;
            sine(200, 3000);                          /* a quiet hit */
            run_fw(0, 0, 112);
            h1 = amp_at(out, 0, 200);
            h3 = amp_at(out, 0, 600);
            snprintf(w, sizeof w, "DIST 0 on a quiet signal: nearly clean, as the pedal (3rd harmonic %.1f dB down)",
                     20 * log10(h1 / (h3 + 1e-9)));
            check(w, 20 * log10(h1 / (h3 + 1e-9)) > 40.0);
        }
    }

    /* 6 */
    {
        double m = 0;
        uint32_t i, v;
        for (i = 0; i < NS; i++) {
            double x = 0;
            for (v = 0; v < 3u; v++)
                x += (fmod(i * (110.0 + 55.0 * v) / FS + v * 0.37, 1.0) * 2.0 - 1.0) * 24000.0;
            in[i] = (int32_t)x;
        }
        run_fw(127, 64, 127);
        for (i = NS / 2; i < NS; i++)
            m += out[i];
        m /= NS / 2;
        snprintf(w, sizeof w, "3 saws through DIST 127: no DC left (mean %.1f, < 164: 0.5 %% of a voice's full scale)", m);
        check(w, fabs(m) < 164.0);
    }

    if (fails) {
        printf("rat: %d FAILED\n", fails);
        return 1;
    }
    printf("rat: all passed\n");
    return 0;
}
