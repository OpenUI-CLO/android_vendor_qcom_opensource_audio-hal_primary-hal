/*
 * OpenUI: speaker (bottom) + call earpiece (top) stereo/reinforcement mode.
 * The pure parts, with no HAL state, so that they can also be built and
 * tested on a host:
 *  - when the mode is allowed (openui_stereo_decide()), from a plain set of
 *    inputs that audio_hw.c gathers under adev->lock;
 *  - the per-sample work on a 16 bit stereo buffer (openui_stereo_process()):
 *    L/R stereo split in landscape (90/270) or mono reinforcement in portrait
 *    (0/180/unknown), a 4th order Butterworth high-pass at 500 Hz on the
 *    earpiece channel, the earpiece trim, an optional delay of either channel
 *    and saturation to 16 bits.
 * Frame layout on the combined device: frame[0] goes to the speaker (slot 0,
 * the only one the amplifier plays), frame[1] to the earpiece (RX1).
 */
#ifndef OPENUI_STEREO_DSP_H
#define OPENUI_STEREO_DSP_H

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define OPENUI_STEREO_PI 3.14159265358979323846
#define OPENUI_STEREO_RATE 48000
#define OPENUI_STEREO_WAIT_MS 5000
#define OPENUI_STEREO_HPF_HZ 30.0  /* sub-sonic DC blocker only; full-range earpiece */
#define OPENUI_STEREO_TRIM_DEFAULT_DB 0
#define OPENUI_STEREO_TRIM_MAX_DB 40
#define OPENUI_STEREO_DELAY_MAX_MS 10
#define OPENUI_STEREO_FADE (10 * OPENUI_STEREO_RATE / 1000) /* frames of a live toggle */
#define OPENUI_STEREO_RING (OPENUI_STEREO_DELAY_MAX_MS * OPENUI_STEREO_RATE / 1000)

/* Why stereo is off: the first condition that failed, in this order. */
enum {
    OPENUI_STEREO_OK = 0,
    OPENUI_STEREO_PROP,      /* persist.vendor.openui.stereo_ear is not true */
    OPENUI_STEREO_ACDB,      /* a boot with the ACDB */
    OPENUI_STEREO_CONFIG,    /* the platform info XML lacks the stereo devices */
    OPENUI_STEREO_FAILED,    /* a start or write on the combination failed */
    OPENUI_STEREO_MODE,     /* audio mode is not NORMAL */
    OPENUI_STEREO_CALL,      /* voice call or call screen */
    OPENUI_STEREO_VOIP,      /* a VoIP usecase */
    OPENUI_STEREO_CAPTURE,   /* an active capture */
    OPENUI_STEREO_ROTATION,  /* rotation unknown, 0 or 180 */
    OPENUI_STEREO_SCREEN,    /* screen off: the rotation is not followed */
    OPENUI_STEREO_WAIT,      /* less than OPENUI_STEREO_WAIT_MS after a call */
    OPENUI_STEREO_USECASE,   /* not a deep buffer / low latency PCM stream, or another kind of usecase is active */
    OPENUI_STEREO_FORMAT,    /* not 16 bit stereo PCM at 48 kHz */
    OPENUI_STEREO_DEVICE,    /* a playback stream not on the speaker alone */
    OPENUI_STEREO_ULTRASOUND,/* ultrasound proximity owns RX INT0_2 */
    /* only for the logs and the dump */
    OPENUI_STEREO_PENDING,   /* allowed, the stream has not moved yet */
    OPENUI_STEREO_STANDBY,
};

static inline const char *openui_stereo_reason_str(int reason)
{
    switch (reason) {
    case OPENUI_STEREO_OK: return "ok";
    case OPENUI_STEREO_PROP: return "prop";
    case OPENUI_STEREO_ACDB: return "acdb";
    case OPENUI_STEREO_CONFIG: return "config";
    case OPENUI_STEREO_FAILED: return "failed";
    case OPENUI_STEREO_MODE: return "mode";
    case OPENUI_STEREO_CALL: return "call";
    case OPENUI_STEREO_VOIP: return "voip";
    case OPENUI_STEREO_CAPTURE: return "capture";
    case OPENUI_STEREO_ROTATION: return "rotation";
    case OPENUI_STEREO_SCREEN: return "screen";
    case OPENUI_STEREO_WAIT: return "wait";
    case OPENUI_STEREO_USECASE: return "usecase";
    case OPENUI_STEREO_FORMAT: return "format";
    case OPENUI_STEREO_DEVICE: return "device";
    case OPENUI_STEREO_ULTRASOUND: return "ultrasound";
    case OPENUI_STEREO_PENDING: return "pending";
    case OPENUI_STEREO_STANDBY: return "standby";
    default: return "unknown";
    }
}

struct openui_stereo_in {
    bool prop;
    bool acdb;
    bool config_ok;         /* both stereo devices have a back end interface */
    bool failed;            /* the combination failed since the property was set */
    bool mode_normal;
    bool call;
    bool voip;
    bool capture;
    int rotation;           /* -1 unknown, else 0/90/180/270 */
    bool screen_off;
    int64_t now_ns;         /* CLOCK_BOOTTIME */
    int64_t call_end_ns;    /* CLOCK_BOOTTIME of the last call, VoIP or mode end */
    bool usecase_ok;
    bool pcm16_stereo;
    uint32_t sample_rate;
    bool device_ok;
    bool ultrasound;
};

/* Milliseconds still to wait after the last call end; 0 when none. */
static inline int64_t openui_stereo_wait_left_ms(int64_t now_ns, int64_t call_end_ns)
{
    const int64_t wait_ns = (int64_t)OPENUI_STEREO_WAIT_MS * 1000000LL;
    const int64_t elapsed = now_ns - call_end_ns;

    if (elapsed < 0)
        return OPENUI_STEREO_WAIT_MS;
    if (elapsed >= wait_ns)
        return 0;
    return (wait_ns - elapsed + 999999LL) / 1000000LL;
}

static inline int openui_stereo_decide(const struct openui_stereo_in *in)
{
    if (!in->prop)
        return OPENUI_STEREO_PROP;
    if (!in->config_ok)
        return OPENUI_STEREO_CONFIG;
    if (in->failed)
        return OPENUI_STEREO_FAILED;
    if (!in->mode_normal)
        return OPENUI_STEREO_MODE;
    if (in->call)
        return OPENUI_STEREO_CALL;
    if (in->voip)
        return OPENUI_STEREO_VOIP;
    if (in->capture)
        return OPENUI_STEREO_CAPTURE;
    if (in->ultrasound)
        return OPENUI_STEREO_ULTRASOUND;
    if (openui_stereo_wait_left_ms(in->now_ns, in->call_end_ns) > 0)
        return OPENUI_STEREO_WAIT;
    if (!in->usecase_ok)
        return OPENUI_STEREO_USECASE;
    if (!in->pcm16_stereo || in->sample_rate != OPENUI_STEREO_RATE)
        return OPENUI_STEREO_FORMAT;
    if (!in->device_ok)
        return OPENUI_STEREO_DEVICE;
    return OPENUI_STEREO_OK;
}

/*
 * Portrait (0, 180) or unknown (-1): both speaker and earpiece get the mono
 * mix (earpiece still high-passed). Landscape (90, 270): stereo split.
 */
static inline bool openui_stereo_mono_for(int rotation)
{
    return rotation != 90 && rotation != 270;
}

/*
 * 270: the earpiece is on the right, ch0 (L) to the speaker, ch1 (R) to the
 * earpiece. 90: the other way round. invert flips both.
 */
static inline bool openui_stereo_swap_for(int rotation, bool invert)
{
    if (rotation == 90)
        return !invert;
    if (rotation == 270)
        return invert;
    return false;
}

/*
 * A property value: missing or empty gives dflt, anything that is not a
 * whole decimal number in lo..hi gives bad.
 */
static inline int openui_stereo_parse_int(const char *s, int lo, int hi, int dflt, int bad)
{
    char *end = NULL;
    long v;

    if (s == NULL || s[0] == '\0')
        return dflt;
    errno = 0;
    v = strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < lo || v > hi)
        return bad;
    return (int)v;
}

/* Out of range or unparsable: the quietest. */
static inline int openui_stereo_parse_trim(const char *s)
{
    return openui_stereo_parse_int(s, 0, OPENUI_STEREO_TRIM_MAX_DB,
                                   OPENUI_STEREO_TRIM_DEFAULT_DB,
                                   OPENUI_STEREO_TRIM_MAX_DB);
}

/* Out of range or unparsable: no delay. */
static inline int openui_stereo_parse_delay(const char *s)
{
    return openui_stereo_parse_int(s, -OPENUI_STEREO_DELAY_MAX_MS,
                                   OPENUI_STEREO_DELAY_MAX_MS, 0, 0);
}

/* One biquad section, transposed direct form II in double precision. */
struct openui_stereo_biquad {
    double b0, b1, b2, a1, a2;
    double s1, s2;
};

struct openui_stereo_dsp {
    struct openui_stereo_biquad hpf[2];
    struct openui_stereo_biquad spk_eq[3]; /* low shelf, mid presence, high shelf */
    struct openui_stereo_biquad ear_eq[2]; /* mid presence, high shelf */
    struct openui_stereo_biquad exc_hp[2]; /* Hi-Res harmonic exciter pre/post HPF (spk, ear) */
    bool eq_enabled;
    bool hires_upscale;     /* clean-room high-frequency harmonic restoration */
    int eq_fade;            /* how much of the EQ is in, 0..OPENUI_STEREO_FADE */
    int hires_fade;         /* the same for the exciter */
    bool running;           /* has processed since the last reset: toggles fade */
    int32_t trim_q15;       /* earpiece gain, 32768 = 0 dB */
    int delay;              /* frames: > 0 the earpiece later, < 0 the speaker later */
    int ring_len;
    int ring_pos;
    bool mono;
    bool swap;
    int32_t ring[OPENUI_STEREO_RING];
};

/* RBJ Audio EQ Cookbook: peaking EQ biquad, normalised by a0. */
static inline void openui_stereo_peaking_design(struct openui_stereo_biquad *bq,
                                                double fs, double fc, double q, double gain_db)
{
    const double A = pow(10.0, gain_db / 40.0);
    const double w0 = 2.0 * OPENUI_STEREO_PI * fc / fs;
    const double c = cos(w0);
    const double alpha = sin(w0) / (2.0 * q);
    const double a0 = 1.0 + alpha / A;

    bq->b0 = (1.0 + alpha * A) / a0;
    bq->b1 = (-2.0 * c) / a0;
    bq->b2 = (1.0 - alpha * A) / a0;
    bq->a1 = (-2.0 * c) / a0;
    bq->a2 = (1.0 - alpha / A) / a0;
    bq->s1 = 0.0;
    bq->s2 = 0.0;
}

/* RBJ Audio EQ Cookbook: low-shelf biquad (slope S = q), normalised by a0. */
static inline void openui_stereo_lowshelf_design(struct openui_stereo_biquad *bq,
                                                 double fs, double fc, double q, double gain_db)
{
    const double A = pow(10.0, gain_db / 40.0);
    const double w0 = 2.0 * OPENUI_STEREO_PI * fc / fs;
    const double c = cos(w0);
    const double alpha = sin(w0) / (2.0 * q);
    const double two_sqrtA_alpha = 2.0 * sqrt(A) * alpha;
    const double a0 = (A + 1.0) + (A - 1.0) * c + two_sqrtA_alpha;

    bq->b0 = (A * ((A + 1.0) - (A - 1.0) * c + two_sqrtA_alpha)) / a0;
    bq->b1 = (2.0 * A * ((A - 1.0) - (A + 1.0) * c)) / a0;
    bq->b2 = (A * ((A + 1.0) - (A - 1.0) * c - two_sqrtA_alpha)) / a0;
    bq->a1 = (-2.0 * ((A - 1.0) + (A + 1.0) * c)) / a0;
    bq->a2 = ((A + 1.0) + (A - 1.0) * c - two_sqrtA_alpha) / a0;
    bq->s1 = 0.0;
    bq->s2 = 0.0;
}

/* RBJ Audio EQ Cookbook: high-shelf biquad, normalised by a0. */
static inline void openui_stereo_highshelf_design(struct openui_stereo_biquad *bq,
                                                  double fs, double fc, double q, double gain_db)
{
    const double A = pow(10.0, gain_db / 40.0);
    const double w0 = 2.0 * OPENUI_STEREO_PI * fc / fs;
    const double c = cos(w0);
    const double alpha = sin(w0) / (2.0 * q);
    const double two_sqrtA_alpha = 2.0 * sqrt(A) * alpha;
    const double a0 = (A + 1.0) - (A - 1.0) * c + two_sqrtA_alpha;

    bq->b0 = (A * ((A + 1.0) + (A - 1.0) * c + two_sqrtA_alpha)) / a0;
    bq->b1 = (-2.0 * A * ((A - 1.0) + (A + 1.0) * c)) / a0;
    bq->b2 = (A * ((A + 1.0) + (A - 1.0) * c - two_sqrtA_alpha)) / a0;
    bq->a1 = (2.0 * ((A - 1.0) - (A + 1.0) * c)) / a0;
    bq->a2 = ((A + 1.0) - (A - 1.0) * c - two_sqrtA_alpha) / a0;
    bq->s1 = 0.0;
    bq->s2 = 0.0;
}

/* High-pass section (bilinear, prewarped at fc), normalised by a0. */
static inline void openui_stereo_hpf_design(struct openui_stereo_biquad *bq,
                                            double fs, double fc, double q)
{
    const double w0 = 2.0 * OPENUI_STEREO_PI * fc / fs;
    const double c = cos(w0);
    const double alpha = sin(w0) / (2.0 * q);
    const double a0 = 1.0 + alpha;

    bq->b0 = (1.0 + c) / 2.0 / a0;
    bq->b1 = -(1.0 + c) / a0;
    bq->b2 = bq->b0;
    bq->a1 = -2.0 * c / a0;
    bq->a2 = (1.0 - alpha) / a0;
    bq->s1 = 0.0;
    bq->s2 = 0.0;
}

static inline double openui_stereo_biquad_run(struct openui_stereo_biquad *bq, double x)
{
    const double y = bq->b0 * x + bq->s1;

    bq->s1 = bq->b1 * x - bq->a1 * y + bq->s2;
    bq->s2 = bq->b2 * x - bq->a2 * y;
    return y;
}

/* 4th order Butterworth: Q = 1/(2cos(pi/8)) then 1/(2cos(3pi/8)). */
static inline double openui_stereo_hpf_run(struct openui_stereo_dsp *d, double x)
{
    return openui_stereo_biquad_run(&d->hpf[1], openui_stereo_biquad_run(&d->hpf[0], x));
}

/* Clears the filter state and the delay line; the settings stay. */
static inline void openui_stereo_dsp_reset(struct openui_stereo_dsp *d)
{
    int i;

    for (i = 0; i < 2; i++) {
        d->hpf[i].s1 = 0.0;
        d->hpf[i].s2 = 0.0;
        d->ear_eq[i].s1 = 0.0;
        d->ear_eq[i].s2 = 0.0;
        d->exc_hp[i].s1 = 0.0;
        d->exc_hp[i].s2 = 0.0;
    }
    for (i = 0; i < 3; i++) {
        d->spk_eq[i].s1 = 0.0;
        d->spk_eq[i].s2 = 0.0;
    }
    d->eq_fade = d->eq_enabled ? OPENUI_STEREO_FADE : 0;
    d->hires_fade = d->hires_upscale ? OPENUI_STEREO_FADE : 0;
    d->running = false;
    d->ring_pos = 0;
    memset(d->ring, 0, sizeof(d->ring));
}

static inline void openui_stereo_dsp_init(struct openui_stereo_dsp *d, bool mono,
                                          bool swap, int trim_db, int delay_ms)
{
    if (trim_db < 0 || trim_db > OPENUI_STEREO_TRIM_MAX_DB)
        trim_db = OPENUI_STEREO_TRIM_MAX_DB;
    if (delay_ms < -OPENUI_STEREO_DELAY_MAX_MS || delay_ms > OPENUI_STEREO_DELAY_MAX_MS)
        delay_ms = 0;
    /* Gentle 30 Hz sub-sonic DC blocker on earpiece (full musical range preserved). */
    openui_stereo_hpf_design(&d->hpf[0], OPENUI_STEREO_RATE, OPENUI_STEREO_HPF_HZ,
                             1.0 / (2.0 * cos(OPENUI_STEREO_PI / 8.0)));
    openui_stereo_hpf_design(&d->hpf[1], OPENUI_STEREO_RATE, OPENUI_STEREO_HPF_HZ,
                             1.0 / (2.0 * cos(3.0 * OPENUI_STEREO_PI / 8.0)));
    /* Flagship-style 3-band richness EQ: warm bass body, vocal clarity, crisp air. */
    openui_stereo_lowshelf_design(&d->spk_eq[0], OPENUI_STEREO_RATE, 110.0, 0.707, 2.2);
    openui_stereo_peaking_design(&d->spk_eq[1], OPENUI_STEREO_RATE, 2800.0, 1.0, 1.5);
    openui_stereo_highshelf_design(&d->spk_eq[2], OPENUI_STEREO_RATE, 9500.0, 0.707, 2.0);
    openui_stereo_peaking_design(&d->ear_eq[0], OPENUI_STEREO_RATE, 2800.0, 1.0, 1.2);
    openui_stereo_highshelf_design(&d->ear_eq[1], OPENUI_STEREO_RATE, 9500.0, 0.707, 1.8);
    /* Hi-Res harmonic exciter (clean-room DSEE-inspired air/detail restoration > 7.5 kHz). */
    openui_stereo_hpf_design(&d->exc_hp[0], OPENUI_STEREO_RATE, 7500.0, 0.707);
    openui_stereo_hpf_design(&d->exc_hp[1], OPENUI_STEREO_RATE, 7500.0, 0.707);
    d->eq_enabled = true;
    d->hires_upscale = false;
    d->trim_q15 = (int32_t)lround(32768.0 * pow(10.0, -(double)trim_db / 20.0));
    d->delay = delay_ms * (OPENUI_STEREO_RATE / 1000);
    d->ring_len = d->delay < 0 ? -d->delay : d->delay;
    d->mono = mono;
    d->swap = mono ? false : swap;
    openui_stereo_dsp_reset(d);
}

/*
 * Live toggles. A stage that is fully out starts from a clean state; the
 * change fades in or out over OPENUI_STEREO_FADE frames, or is immediate
 * when nothing has been processed yet.
 */
static inline void openui_stereo_set_eq(struct openui_stereo_dsp *d, bool enabled)
{
    int i;

    if (enabled && d->eq_fade == 0) {
        for (i = 0; i < 3; i++)
            d->spk_eq[i].s1 = d->spk_eq[i].s2 = 0.0;
        for (i = 0; i < 2; i++)
            d->ear_eq[i].s1 = d->ear_eq[i].s2 = 0.0;
    }
    d->eq_enabled = enabled;
    if (!d->running)
        d->eq_fade = enabled ? OPENUI_STEREO_FADE : 0;
}

static inline void openui_stereo_set_hires(struct openui_stereo_dsp *d, bool enabled)
{
    int i;

    if (enabled && d->hires_fade == 0) {
        for (i = 0; i < 2; i++)
            d->exc_hp[i].s1 = d->exc_hp[i].s2 = 0.0;
    }
    d->hires_upscale = enabled;
    if (!d->running)
        d->hires_fade = enabled ? OPENUI_STEREO_FADE : 0;
}

/* Once per frame, before its samples. */
static inline void openui_stereo_fade_step(struct openui_stereo_dsp *d)
{
    if (d->eq_enabled && d->eq_fade < OPENUI_STEREO_FADE)
        d->eq_fade++;
    else if (!d->eq_enabled && d->eq_fade > 0)
        d->eq_fade--;
    if (d->hires_upscale && d->hires_fade < OPENUI_STEREO_FADE)
        d->hires_fade++;
    else if (!d->hires_upscale && d->hires_fade > 0)
        d->hires_fade--;
    d->running = true;
}

/* dry with wet faded in; exactly one of them at the ends */
static inline double openui_stereo_fade_mix(double dry, double wet, int fade)
{
    if (fade >= OPENUI_STEREO_FADE)
        return wet;
    return dry + (wet - dry) * ((double)fade / OPENUI_STEREO_FADE);
}

/*
 * Harmonic exciter, off by default: tanh() at 48 kHz without oversampling, so
 * the third harmonic of anything above 8 kHz folds back into the audible band.
 */
static inline double openui_stereo_exciter_run_scale(struct openui_stereo_biquad *hp,
                                                     double y, double scale)
{
    const double hi = openui_stereo_biquad_run(hp, y) / scale;
    const double harm = tanh(hi * 2.4) - hi;
    return y + harm * (scale * 0.14);
}

static inline int16_t openui_stereo_sat16(double v)
{
    if (v >= 32767.0)
        return 32767;
    if (v <= -32768.0)
        return -32768;
    return (int16_t)(v >= 0.0 ? v + 0.5 : v - 0.5);
}

static inline int32_t openui_stereo_sat24(double v)
{
    if (v >= 8388607.0)
        return 8388607;
    if (v <= -8388608.0)
        return -8388608;
    return (int32_t)(v >= 0.0 ? v + 0.5 : v - 0.5);
}

static inline int32_t openui_stereo_read_s24(const uint8_t *p)
{
    int32_t v = (int32_t)p[0] | ((int32_t)p[1] << 8) | ((int32_t)p[2] << 16);
    if (v & 0x800000)
        v |= ~0xFFFFFF;
    return v;
}

static inline void openui_stereo_write_s24(uint8_t *p, int32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
}

/* A delay of exactly ring_len frames (none when ring_len is 0). */
static inline int32_t openui_stereo_delay_run(struct openui_stereo_dsp *d, int32_t x)
{
    int32_t y;

    if (d->ring_len <= 0)
        return x;
    y = d->ring[d->ring_pos];
    d->ring[d->ring_pos] = x;
    if (++d->ring_pos >= d->ring_len)
        d->ring_pos = 0;
    return y;
}

/* Soft-knee limiter above -1.5 dBFS to keep EQ punchy without harsh digital clipping. */
static inline int16_t openui_stereo_softclip16(double v)
{
    const double knee = 27500.0;
    const double maxv = 32767.0;
    double av = fabs(v);

    if (av > knee) {
        double over = (av - knee) / (maxv - knee);
        av = knee + (maxv - knee) * tanh(over);
        v = v >= 0.0 ? av : -av;
    }
    return openui_stereo_sat16(v);
}

static inline int32_t openui_stereo_softclip24(double v)
{
    const double knee = 7040000.0;
    const double maxv = 8388607.0;
    double av = fabs(v);

    if (av > knee) {
        double over = (av - knee) / (maxv - knee);
        av = knee + (maxv - knee) * tanh(over);
        v = v >= 0.0 ? av : -av;
    }
    return openui_stereo_sat24(v);
}

/*
 * The optional stages of one channel: -1.5 dB pre-trim, n EQ sections and the
 * exciter, for samples whose full scale is scale. Not called with both out.
 */
static inline double openui_stereo_stages(struct openui_stereo_dsp *d,
                                          struct openui_stereo_biquad *eq, int n,
                                          struct openui_stereo_biquad *exc,
                                          double x, double scale)
{
    const int in = d->eq_fade > d->hires_fade ? d->eq_fade : d->hires_fade;
    double y = openui_stereo_fade_mix(x, x * 0.841395, in);
    int i;

    if (d->eq_fade > 0) {
        double w = y;

        for (i = 0; i < n; i++)
            w = openui_stereo_biquad_run(&eq[i], w);
        y = openui_stereo_fade_mix(y, w, d->eq_fade);
    }
    if (d->hires_fade > 0)
        y = openui_stereo_fade_mix(y, openui_stereo_exciter_run_scale(exc, y, scale),
                                   d->hires_fade);
    return y;
}

/* The speaker sample: optional 3-band EQ + harmonic exciter + soft limiter. */
static inline int16_t openui_stereo_spk(struct openui_stereo_dsp *d, int16_t x)
{
    const int in = d->eq_fade > d->hires_fade ? d->eq_fade : d->hires_fade;
    double y;

    if (in == 0)
        return x;
    y = openui_stereo_stages(d, d->spk_eq, 3, &d->exc_hp[0], (double)x, 32768.0);
    /* without the stages the sample is not limited either */
    return openui_stereo_sat16(openui_stereo_fade_mix(y, (double)openui_stereo_softclip16(y), in));
}

/* The earpiece sample: high-pass, optional matching EQ + exciter, trim, soft-limited. */
static inline int16_t openui_stereo_ear(struct openui_stereo_dsp *d, int16_t x)
{
    double y = openui_stereo_hpf_run(d, (double)x);

    if (d->eq_fade > 0 || d->hires_fade > 0)
        y = openui_stereo_stages(d, d->ear_eq, 2, &d->exc_hp[1], y, 32768.0);
    return openui_stereo_softclip16(y * (double)d->trim_q15 / 32768.0);
}

/* Long silence would leave the filter state subnormal. */
static inline void openui_stereo_flush_tiny(struct openui_stereo_dsp *d)
{
    int i;

    for (i = 0; i < 2; i++) {
        if (fabs(d->hpf[i].s1) < 1e-20)
            d->hpf[i].s1 = 0.0;
        if (fabs(d->hpf[i].s2) < 1e-20)
            d->hpf[i].s2 = 0.0;
        if (fabs(d->ear_eq[i].s1) < 1e-20)
            d->ear_eq[i].s1 = 0.0;
        if (fabs(d->ear_eq[i].s2) < 1e-20)
            d->ear_eq[i].s2 = 0.0;
        if (fabs(d->exc_hp[i].s1) < 1e-20)
            d->exc_hp[i].s1 = 0.0;
        if (fabs(d->exc_hp[i].s2) < 1e-20)
            d->exc_hp[i].s2 = 0.0;
    }
    for (i = 0; i < 3; i++) {
        if (fabs(d->spk_eq[i].s1) < 1e-20)
            d->spk_eq[i].s1 = 0.0;
        if (fabs(d->spk_eq[i].s2) < 1e-20)
            d->spk_eq[i].s2 = 0.0;
    }
}

/* 16 bit stereo, in place, whole frames. */
static inline void openui_stereo_process(struct openui_stereo_dsp *d, int16_t *p, size_t frames)
{
    size_t i;

    if (p == NULL)
        return;
    for (i = 0; i < frames; i++, p += 2) {
        int16_t spk_in, ear_in;

        openui_stereo_fade_step(d);
        if (d->mono) {
            /* -65536..65534 before the division, -32768..32767 after */
            const int16_t m = (int16_t)(((int32_t)p[0] + (int32_t)p[1]) / 2);
            spk_in = m;
            ear_in = m;
        } else {
            spk_in = d->swap ? p[1] : p[0];
            ear_in = d->swap ? p[0] : p[1];
        }
        int16_t spk = openui_stereo_spk(d, spk_in);
        int16_t ear = openui_stereo_ear(d, ear_in);

        if (d->delay > 0)
            ear = (int16_t)openui_stereo_delay_run(d, ear);
        else if (d->delay < 0)
            spk = (int16_t)openui_stereo_delay_run(d, spk);
        p[0] = spk;
        p[1] = ear;
    }
    openui_stereo_flush_tiny(d);
}

/* Fail safe: channel 1 high-passed and trimmed, channel 0 left as it is. */
static inline void openui_stereo_filter_only(struct openui_stereo_dsp *d, int16_t *p, size_t frames)
{
    size_t i;

    if (p == NULL)
        return;
    for (i = 0; i < frames; i++, p += 2) {
        openui_stereo_fade_step(d);
        p[1] = openui_stereo_ear(d, p[1]);
    }
    openui_stereo_flush_tiny(d);
}

/* 24-bit packed (S24_3LE) speaker + earpiece DSP in 64-bit double precision. */
static inline int32_t openui_stereo_spk24(struct openui_stereo_dsp *d, int32_t x)
{
    const int in = d->eq_fade > d->hires_fade ? d->eq_fade : d->hires_fade;
    double y;

    if (in == 0)
        return x;
    y = openui_stereo_stages(d, d->spk_eq, 3, &d->exc_hp[0], (double)x, 8388608.0);
    return openui_stereo_sat24(openui_stereo_fade_mix(y, (double)openui_stereo_softclip24(y), in));
}

static inline int32_t openui_stereo_ear24(struct openui_stereo_dsp *d, int32_t x)
{
    double y = openui_stereo_hpf_run(d, (double)x);

    if (d->eq_fade > 0 || d->hires_fade > 0)
        y = openui_stereo_stages(d, d->ear_eq, 2, &d->exc_hp[1], y, 8388608.0);
    return openui_stereo_softclip24(y * (double)d->trim_q15 / 32768.0);
}

static inline void openui_stereo_process_s24(struct openui_stereo_dsp *d, uint8_t *p, size_t frames)
{
    size_t i;

    if (p == NULL)
        return;
    for (i = 0; i < frames; i++, p += 6) {
        const int32_t ch0 = openui_stereo_read_s24(p);
        const int32_t ch1 = openui_stereo_read_s24(p + 3);
        int32_t spk_in, ear_in;

        openui_stereo_fade_step(d);
        if (d->mono) {
            const int32_t m = (ch0 + ch1) / 2;
            spk_in = m;
            ear_in = m;
        } else {
            spk_in = d->swap ? ch1 : ch0;
            ear_in = d->swap ? ch0 : ch1;
        }
        int32_t spk = openui_stereo_spk24(d, spk_in);
        int32_t ear = openui_stereo_ear24(d, ear_in);

        if (d->delay > 0)
            ear = openui_stereo_delay_run(d, ear);
        else if (d->delay < 0)
            spk = openui_stereo_delay_run(d, spk);
        openui_stereo_write_s24(p, spk);
        openui_stereo_write_s24(p + 3, ear);
    }
    openui_stereo_flush_tiny(d);
}

static inline void openui_stereo_filter_only_s24(struct openui_stereo_dsp *d, uint8_t *p, size_t frames)
{
    size_t i;

    if (p == NULL)
        return;
    for (i = 0; i < frames; i++, p += 6) {
        openui_stereo_fade_step(d);
        openui_stereo_write_s24(p + 3, openui_stereo_ear24(d, openui_stereo_read_s24(p + 3)));
    }
    openui_stereo_flush_tiny(d);
}

#endif /* OPENUI_STEREO_DSP_H */
