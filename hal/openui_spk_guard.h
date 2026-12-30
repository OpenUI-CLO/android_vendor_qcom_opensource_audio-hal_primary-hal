/*
 * OpenUI: the pure parts of the speaker guard of audio_hw.c, with no HAL
 * state, so that they can also be built and tested on a host.
 */
#ifndef OPENUI_SPK_GUARD_H
#define OPENUI_SPK_GUARD_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define SPK_GUARD_UNITY 32768
/*
 * The highest kernel cap under which the figure asked for counts without the
 * protection of the ADSP. Measured on tucana: the gain follows
 * 20*log10(N/11) within 0.2 dB, so 31 is +9 dB over 11; with a full scale
 * sine there is no electrical clipping up to +12 dB (CLIPS 0, VDDP 4.6 V,
 * the rail is not reached before) and the speaker itself compresses 0.86 dB
 * at +9 dB. Music reaches about -9 dBFS RMS after the volume of Android; the
 * EQ of the stereo mode runs after the guard and changes that a little, but
 * never goes past full scale. Boost off (DCA 0) whatever the cap, without
 * the ACDB. Anything above 31 keeps the fail safe. The default of the module
 * is 11; the device sets its own in /vendor/lib/modules/modules.options.
 */
#define SPK_GUARD_CAP_MAX 31
/*
 * With ACDB full calibration and live PRI_MI2S_TX VI feedback active,
 * TFADSP protects the speaker (excursion + thermal limiting), allowing
 * ampgain_cap up to 255 (stock container gain + boost). Without ACDB,
 * without full cut, or if VI feedback fails to start (openui_vi_refcnt == 0),
 * any cap above SPK_GUARD_CAP_MAX (31) falls back to fail-safe attenuation.
 */
#define SPK_GUARD_CAP_MAX_ACDB 255

/* floor(32768 * 10^(-dB/20)), at most unity */
static inline int32_t spk_guard_gain(int32_t db)
{
    int32_t q15 = (int32_t)((double)SPK_GUARD_UNITY * pow(10.0, -(double)db / 20.0));

    return q15 > SPK_GUARD_UNITY ? SPK_GUARD_UNITY : q15;
}

/*
 * A figure in dB as init copied it: one or two decimal digits and nothing
 * else, within lo..hi. Anything else is -1.
 */
static inline int spk_guard_parse_db(const char *s, int lo, int hi)
{
    int v;

    if (s == NULL || s[0] < '0' || s[0] > '9')
        return -1;
    v = s[0] - '0';
    if (s[1] != '\0') {
        if (s[1] < '0' || s[1] > '9' || s[2] != '\0')
            return -1;
        v = v * 10 + (s[1] - '0');
    }
    return (v < lo || v > hi) ? -1 : v;
}

/*
 * The limit of the kernel cap: SPK_GUARD_CAP_MAX_ACDB only with the ACDB
 * asked for, its result good (cut_state 1: cut in force and calibration
 * initialised), the whole cut, and VI feedback enabled.
 */
static inline int spk_guard_cap_limit_for(bool acdb, int cut_state, const char *cut, bool vi)
{
    if (acdb && cut_state > 0 && strcmp(cut, "full") == 0 && vi)
        return SPK_GUARD_CAP_MAX_ACDB;
    return SPK_GUARD_CAP_MAX;
}

/*
 * Whether nothing keeps the speaker safe: cap (-1 when it could not be read)
 * is not within SPK_GUARD_CAP_MAX, and the protection of the ADSP does not
 * run: its limit is not in force, or nothing holds the VI feedback.
 */
static inline bool spk_guard_unprotected(int cap, int cap_limit, int vi_refcnt)
{
    if (cap >= 0 && cap <= SPK_GUARD_CAP_MAX)
        return false;
    return cap_limit != SPK_GUARD_CAP_MAX_ACDB || vi_refcnt <= 0;
}

#endif /* OPENUI_SPK_GUARD_H */
