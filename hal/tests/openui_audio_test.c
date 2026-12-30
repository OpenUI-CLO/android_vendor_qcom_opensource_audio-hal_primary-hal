/*
 * Host tests of the parts of the OpenUI audio code that need no HAL:
 * openui_stereo_dsp.h and openui_spk_guard.h. Exits with 1 on any failure.
 */
#include <stdio.h>

#include "../openui_spk_guard.h"
#include "../openui_stereo_dsp.h"

#define N OPENUI_STEREO_RATE

static int failures;

#define CHECK(cond, ...)                                  \
    do {                                                  \
        if (!(cond)) {                                    \
            failures++;                                   \
            printf("FAIL %s:%d: ", __func__, __LINE__);   \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
        }                                                 \
    } while (0)

static struct openui_stereo_dsp d;
static double spk_out[N], ear_out[N];

/* Amplitude of x at f, by correlation over one second. */
static double amplitude(const double *x, double f)
{
    double c = 0.0, s = 0.0;
    int i;

    for (i = 0; i < N; i++) {
        const double w = 2.0 * OPENUI_STEREO_PI * f * i / N;

        c += x[i] * cos(w);
        s += x[i] * sin(w);
    }
    return 2.0 * sqrt(c * c + s * s) / N;
}

/* One second of a tone after another one to settle; full scale is 1. */
static void run_tone(double f, double a, bool s24, bool eq, bool hires)
{
    int i;

    openui_stereo_dsp_init(&d, true, false, 0, 0);
    openui_stereo_set_eq(&d, eq);
    openui_stereo_set_hires(&d, hires);
    for (i = 0; i < 2 * N; i++) {
        const double v = a * sin(2.0 * OPENUI_STEREO_PI * f * i / N);
        double l, r;

        if (s24) {
            uint8_t p[6];

            openui_stereo_write_s24(p, (int32_t)lrint(v * 8388607.0));
            openui_stereo_write_s24(p + 3, (int32_t)lrint(v * 8388607.0));
            openui_stereo_process_s24(&d, p, 1);
            l = openui_stereo_read_s24(p) / 8388607.0;
            r = openui_stereo_read_s24(p + 3) / 8388607.0;
        } else {
            int16_t p[2];

            p[0] = p[1] = (int16_t)lrint(v * 32767.0);
            openui_stereo_process(&d, p, 1);
            l = p[0] / 32767.0;
            r = p[1] / 32767.0;
        }
        if (i >= N) {
            spk_out[i - N] = l;
            ear_out[i - N] = r;
        }
    }
}

static double gain_db(const double *out, double f, double a)
{
    return 20.0 * log10(amplitude(out, f) / a);
}

static bool stable(const struct openui_stereo_biquad *q)
{
    return fabs(q->a2) < 1.0 && fabs(q->a1) < 1.0 + q->a2;
}

static void test_poles(void)
{
    int i;

    openui_stereo_dsp_init(&d, true, false, 0, 0);
    for (i = 0; i < 2; i++) {
        CHECK(stable(&d.hpf[i]), "hpf %d", i);
        CHECK(stable(&d.ear_eq[i]), "ear_eq %d", i);
        CHECK(stable(&d.exc_hp[i]), "exc_hp %d", i);
    }
    for (i = 0; i < 3; i++)
        CHECK(stable(&d.spk_eq[i]), "spk_eq %d", i);
}

static void test_response(void)
{
    /* dB of the speaker EQ at -20 dBFS, pre-trim included */
    static const struct { double f, db; } eq[] = {
        { 50.0, 0.48 }, { 1000.0, -1.33 }, { 2800.0, 0.05 }, { 15000.0, 0.42 },
    };
    size_t i;
    double g;

    for (i = 0; i < sizeof(eq) / sizeof(eq[0]); i++) {
        run_tone(eq[i].f, 0.1, false, true, false);
        g = gain_db(spk_out, eq[i].f, 0.1);
        CHECK(fabs(g - eq[i].db) < 0.15, "EQ at %.0f Hz: %.2f dB, not %.2f", eq[i].f, g, eq[i].db);
    }
    /* everything off: the speaker is not touched, the earpiece only high-passed */
    run_tone(1000.0, 0.1, false, false, false);
    CHECK(fabs(gain_db(spk_out, 1000.0, 0.1)) < 0.01, "speaker not flat");
    CHECK(fabs(gain_db(ear_out, 1000.0, 0.1)) < 0.05, "earpiece not flat at 1 kHz");
    run_tone(OPENUI_STEREO_HPF_HZ, 0.1, false, false, false);
    g = gain_db(ear_out, OPENUI_STEREO_HPF_HZ, 0.1);
    CHECK(fabs(g + 3.01) < 0.1, "earpiece at the corner: %.2f dB", g);
    run_tone(OPENUI_STEREO_HPF_HZ / 2.0, 0.5, false, false, false);
    g = gain_db(ear_out, OPENUI_STEREO_HPF_HZ / 2.0, 0.5);
    CHECK(g < -23.0 && g > -25.0, "earpiece an octave below: %.2f dB", g);
}

static void test_16_against_24(void)
{
    static const double f[] = { 100.0, 1000.0, 5000.0, 15000.0 };
    size_t i;

    for (i = 0; i < sizeof(f) / sizeof(f[0]); i++) {
        double s16, e16;

        run_tone(f[i], 0.1, false, true, true);
        s16 = gain_db(spk_out, f[i], 0.1);
        e16 = gain_db(ear_out, f[i], 0.1);
        run_tone(f[i], 0.1, true, true, true);
        CHECK(fabs(s16 - gain_db(spk_out, f[i], 0.1)) < 0.02, "speaker at %.0f Hz", f[i]);
        CHECK(fabs(e16 - gain_db(ear_out, f[i], 0.1)) < 0.02, "earpiece at %.0f Hz", f[i]);
    }
}

/* The worst input wraps nothing: the sign of a full scale square survives. */
static void test_peak(void)
{
    int mode, i;

    for (mode = 0; mode < 4; mode++) {
        openui_stereo_dsp_init(&d, true, false, 0, 0);
        openui_stereo_set_eq(&d, mode & 1);
        openui_stereo_set_hires(&d, mode & 2);
        for (i = 0; i < N; i++) {
            const bool up = (i / 24) % 2 == 0;
            int16_t p[2];

            p[0] = p[1] = up ? 32767 : -32768;
            openui_stereo_process(&d, p, 1);
            if (i % 24 == 12)
                CHECK(up ? p[0] > 16000 : p[0] < -16000, "mode %d frame %d: %d", mode, i, p[0]);
        }
    }
    CHECK(openui_stereo_softclip16(1e9) <= 32767, "softclip16 +");
    CHECK(openui_stereo_softclip16(-1e9) >= -32768, "softclip16 -");
    CHECK(openui_stereo_softclip24(1e12) <= 8388607, "softclip24 +");
    CHECK(openui_stereo_softclip24(-1e12) >= -8388608, "softclip24 -");
}

static void test_s24_round_trip(void)
{
    static const int32_t v[] = { 0, 1, -1, 8388607, -8388608, 0x123456, -0x123456 };
    size_t i;

    for (i = 0; i < sizeof(v) / sizeof(v[0]); i++) {
        uint8_t p[3];

        openui_stereo_write_s24(p, v[i]);
        CHECK(openui_stereo_read_s24(p) == v[i], "%d became %d", v[i], openui_stereo_read_s24(p));
    }
}

static bool subnormal(const struct openui_stereo_biquad *q)
{
    return fpclassify(q->s1) == FP_SUBNORMAL || fpclassify(q->s2) == FP_SUBNORMAL;
}

static void test_silence(void)
{
    static int16_t b[2 * 960];
    int i, k, bad = 0;

    openui_stereo_dsp_init(&d, true, false, 0, 0);
    openui_stereo_set_hires(&d, true);
    for (i = 0; i < 2 * 960; i++)
        b[i] = (int16_t)(10000.0 * sin(i));
    openui_stereo_process(&d, b, 960);
    for (k = 0; k < 500; k++) {
        memset(b, 0, sizeof(b));
        openui_stereo_process(&d, b, 960);
        for (i = 0; i < 2; i++)
            bad += subnormal(&d.hpf[i]) + subnormal(&d.ear_eq[i]) + subnormal(&d.exc_hp[i]);
        for (i = 0; i < 3; i++)
            bad += subnormal(&d.spk_eq[i]);
    }
    CHECK(bad == 0, "%d subnormal states", bad);
}

/* Off and on again in the middle of a tone: no step beyond the slope of the tone. */
static void test_toggle(void)
{
    const double slope = 16000.0 * 2.0 * OPENUI_STEREO_PI * 100.0 / N;
    int which, i;

    for (which = 1; which < 4; which++) {
        int last[2] = { 0, 0 };
        double step = 0.0;

        openui_stereo_dsp_init(&d, true, false, 0, 0);
        openui_stereo_set_eq(&d, true);
        openui_stereo_set_hires(&d, true);
        for (i = 0; i < N; i++) {
            const bool on = i < 24120 || i >= 36120;
            int16_t p[2];

            if (which & 1)
                openui_stereo_set_eq(&d, on);
            if (which & 2)
                openui_stereo_set_hires(&d, on);
            p[0] = p[1] = (int16_t)(16000.0 * sin(2.0 * OPENUI_STEREO_PI * 100.0 * i / N));
            openui_stereo_process(&d, p, 1);
            if (i > 24000) {
                step = fmax(step, abs(p[0] - last[0]));
                step = fmax(step, abs(p[1] - last[1]));
            }
            last[0] = p[0];
            last[1] = p[1];
        }
        CHECK(step < 1.2 * slope, "toggle %d: step of %.0f, slope %.0f", which, step, slope);
    }
}

static void test_decide(void)
{
    struct openui_stereo_in ok, in;

    memset(&ok, 0, sizeof(ok));
    ok.prop = ok.config_ok = ok.mode_normal = true;
    ok.usecase_ok = ok.pcm16_stereo = ok.device_ok = true;
    ok.sample_rate = OPENUI_STEREO_RATE;
    ok.now_ns = 100000000000LL;
    CHECK(openui_stereo_decide(&ok) == OPENUI_STEREO_OK, "allowed case");
#define DENY(field, value, reason)                                              \
    do {                                                                        \
        in = ok;                                                                \
        in.field = value;                                                       \
        CHECK(openui_stereo_decide(&in) == reason, #field " gives %s",          \
              openui_stereo_reason_str(openui_stereo_decide(&in)));             \
    } while (0)
    DENY(prop, false, OPENUI_STEREO_PROP);
    DENY(config_ok, false, OPENUI_STEREO_CONFIG);
    DENY(failed, true, OPENUI_STEREO_FAILED);
    DENY(mode_normal, false, OPENUI_STEREO_MODE);
    DENY(call, true, OPENUI_STEREO_CALL);
    DENY(voip, true, OPENUI_STEREO_VOIP);
    DENY(capture, true, OPENUI_STEREO_CAPTURE);
    DENY(ultrasound, true, OPENUI_STEREO_ULTRASOUND);
    DENY(call_end_ns, ok.now_ns - 1000000000LL, OPENUI_STEREO_WAIT);
    DENY(usecase_ok, false, OPENUI_STEREO_USECASE);
    DENY(pcm16_stereo, false, OPENUI_STEREO_FORMAT);
    DENY(sample_rate, 44100, OPENUI_STEREO_FORMAT);
    DENY(device_ok, false, OPENUI_STEREO_DEVICE);
}

static void test_guard(void)
{
    static const char *const bad[] = { "", "-1", "6 ", " 6", "061", "61", "6a", "0x6" };
    size_t i;
    int db;

    CHECK(spk_guard_gain(0) == SPK_GUARD_UNITY, "0 dB is not unity");
    CHECK(spk_guard_gain(24) == 2067, "24 dB: %d", spk_guard_gain(24));
    CHECK(spk_guard_gain(60) == 32, "60 dB: %d", spk_guard_gain(60));
    CHECK(spk_guard_gain(-6) == SPK_GUARD_UNITY, "never above unity");
    for (db = 1; db <= 60; db++)
        CHECK(spk_guard_gain(db) < spk_guard_gain(db - 1), "gain at %d dB", db);

    CHECK(spk_guard_parse_db("0", 0, 60) == 0, "parse 0");
    CHECK(spk_guard_parse_db("60", 0, 60) == 60, "parse 60");
    CHECK(spk_guard_parse_db("5", 6, 60) == -1, "parse below the least");
    CHECK(spk_guard_parse_db(NULL, 0, 60) == -1, "parse NULL");
    for (i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
        CHECK(spk_guard_parse_db(bad[i], 0, 60) == -1, "parse '%s'", bad[i]);

    CHECK(spk_guard_cap_limit_for(true, 1, "full", true) == 255, "all in force");
    CHECK(spk_guard_cap_limit_for(false, 1, "full", true) == 31, "no ACDB");
    CHECK(spk_guard_cap_limit_for(true, 0, "full", true) == 31, "result not known yet");
    CHECK(spk_guard_cap_limit_for(true, -1, "full", true) == 31, "cut refused or no calibration");
    CHECK(spk_guard_cap_limit_for(true, 1, "none", true) == 31, "another cut");
    CHECK(spk_guard_cap_limit_for(true, 1, "full", false) == 31, "VI feedback off");

    CHECK(!spk_guard_unprotected(255, 255, 1), "protection running");
    CHECK(!spk_guard_unprotected(31, 31, 0), "cap at 31");
    CHECK(!spk_guard_unprotected(0, 31, 0), "cap at 0");
    CHECK(spk_guard_unprotected(32, 31, 0), "cap at 32");
    CHECK(spk_guard_unprotected(255, 255, 0), "VI feedback not started");
    CHECK(spk_guard_unprotected(255, 31, 1), "no calibration, VI feedback running");
    CHECK(spk_guard_unprotected(-1, 31, 1), "cap not read, no calibration");
    CHECK(spk_guard_unprotected(-1, 255, 0), "cap not read, no VI feedback");
}

int main(void)
{
    test_poles();
    test_response();
    test_16_against_24();
    test_peak();
    test_s24_round_trip();
    test_silence();
    test_toggle();
    test_decide();
    test_guard();
    printf("%s (%d failures)\n", failures ? "FAILED" : "OK", failures);
    return failures ? 1 : 0;
}
