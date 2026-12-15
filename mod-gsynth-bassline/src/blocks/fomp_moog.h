/*
 * MOD GSynth Creator - block library: Fons Adriaensen's Moog filters
 * Copyright (C) 2003-2008 Fons Adriaensen <fons@kokkinizita.net>
 * Copyright (C) 2026 MOD Audio
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation; either version 3 of the License, or (at your option)
 * any later version. See LICENSE.
 */

/* MCP plugins by Fons Adriaensen (GPLv2+), LV2 port "fomp" by David Robillard:
 * src/mvclpf24.cc (Ladspa_Moogvcf4, "Moog Low-Pass Filter 4", output at 24 dB/oct)
 * and src/mvchpf24.cc (Ladspa_Mvchpf1, "Moog High-Pass Filter 1"), src/exp2ap.h.
 *
 * The sample loops are Fons's, unchanged. What differs is the shell: the LADSPA
 * ports become arguments (cutoff in Hz, resonance 0..1, input and output gain in
 * dB), read once per 16 samples exactly where the plugin reads its ports, and
 * interpolated across them as the plugin does. The audio-rate FM inputs are left
 * out (the engines compute the cutoff themselves). */

#ifndef GSYNTH_BLOCKS_FOMP_MOOG_H
#define GSYNTH_BLOCKS_FOMP_MOOG_H

#include "common.h"

namespace gsynth {

namespace fomp {
static inline float exp2ap(float x)
{
    const int i = (int)(floorf(x));
    x -= i;
    return ldexpf(1 + x * (0.6930f + x * (0.2416f + x * (0.0517f + x * 0.0137f))), i);
}
static const float lg2midc = log2f(261.63f);
}

/* ------------------------------------------------------------------------ */
/* Moog Low-Pass Filter 4 at 24 dB/oct (= variant 3): five non-linear elements,
 * Stilson/Smith constant-Q extension, two passes per sample (internal 2x rate). */
struct MoogLowPass {
    float c1 = 0, c2 = 0, c3 = 0, c4 = 0, c5 = 0, w = 0, r = 0;
    float dw = 0, dr = 0, g0 = .25f, g1 = 4.f, fsam = 48000.f;
    int k = 0;

    void setup(float sr) { fsam = sr; clear(); }
    void clear() { c1 = c2 = c3 = c4 = c5 = w = r = 0; dw = dr = 0; k = 0; }

    inline float process(float in, float hz, float reso, float inDb = 0.f, float outDb = 0.f)
    {
        if (k == 0) {
            k = 16;
            c1 += 1e-6f;
            g0 = fomp::exp2ap(0.1661f * inDb) / 4;
            g1 = fomp::exp2ap(0.1661f * outDb) * 4;
            float t = fomp::exp2ap(log2f(hz) - fomp::lg2midc + 9.70f) / fsam;
            if (t < 0.75f) t *= 1.005f - t * (0.624f - t * (0.65f - t * 0.54f));
            else {
                t *= 0.6748f;
                if (t > 0.82f) t = 0.82f;
            }
            dw = (t - w) / k;
            t = reso;
            if (t > 1) t = 1;
            if (t < 0) t = 0;
            dr = (t - r) / k;
        }
        --k;
        w += dw;
        r += dr;

        float x, d;
        x = in * g0 - (4.3f - 0.2f * w) * r * c5 + 1e-10f;
        x /= sqrtf(1 + x * x);
        d = w * (x - c1) / (1 + c1 * c1); x = c1 + 0.77f * d; c1 = x + 0.23f * d;
        d = w * (x - c2) / (1 + c2 * c2); x = c2 + 0.77f * d; c2 = x + 0.23f * d;
        d = w * (x - c3) / (1 + c3 * c3); x = c3 + 0.77f * d; c3 = x + 0.23f * d;
        d = w * (x - c4);                 x = c4 + 0.77f * d; c4 = x + 0.23f * d;
        c5 += 0.85f * (c4 - c5);

        x = in * g0 - (4.3f - 0.2f * w) * r * c5;
        x /= sqrtf(1 + x * x);
        d = w * (x - c1) / (1 + c1 * c1); x = c1 + 0.77f * d; c1 = x + 0.23f * d;
        d = w * (x - c2) / (1 + c2 * c2); x = c2 + 0.77f * d; c2 = x + 0.23f * d;
        d = w * (x - c3) / (1 + c3 * c3); x = c3 + 0.77f * d; c3 = x + 0.23f * d;
        d = w * (x - c4);                 x = c4 + 0.77f * d; c4 = x + 0.23f * d;
        c5 += 0.85f * (c4 - c5);

        return g1 * c4;
    }
};

/* ------------------------------------------------------------------------ */
/* Moog High-Pass Filter 1: four non-linear sections. Driven harder (inDb up),
 * the sections charge faster and the cutoff rises. No resonance control. */
struct MoogHighPass {
    float c1 = 0, c2 = 0, c3 = 0, c4 = 0, w = 1e5f, x = 0;
    float dw = 0, g0 = .25f, g1 = 4.f, fsam = 48000.f;
    int k = 0;

    void setup(float sr) { fsam = sr; clear(); }
    void clear() { c1 = c2 = c3 = c4 = x = 0; w = 1e5f; dw = 0; k = 0; }

    inline float process(float in, float hz, float inDb = 0.f, float outDb = 0.f)
    {
        if (k == 0) {
            k = 16;
            g0 = fomp::exp2ap(0.1661f * inDb) / 4;
            g1 = fomp::exp2ap(0.1661f * outDb) * 4;
            float t = fsam / fomp::exp2ap(log2f(hz) - fomp::lg2midc + 9.2f);
            if (t < 2) t = 2;
            dw = (t - w) / k;
        }
        --k;
        w += dw;

        float y, d, t;
        x = y = in * g0 - 0.3f * x;
        d = x - c1 + 1e-10f; t = d * d; d *= (1 + t) / (w + t); c1 += d; x -= c1; c1 += d;
        d = x - c2 + 1e-10f; t = d * d; d *= (1 + t) / (w + t); c2 += d; x -= c2; c2 += d;
        d = x - c3 + 1e-10f; t = d * d; d *= (1 + t) / (w + t); c3 += d; x -= c3; c3 += d;
        d = x - c4 + 1e-10f; t = d * d; d *= (1 + t) / (w + t); c4 += d; x -= c4; c4 += d;
        const float out = g1 * x;
        x -= y;
        return out;
    }
};

}  // namespace gsynth

#endif
