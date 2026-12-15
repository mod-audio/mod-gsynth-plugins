/*
 * MOD GSynth Creator - engine: Guitar to CV
 * Copyright (C) 2026 MOD Audio
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation; either version 3 of the License, or (at your option)
 * any later version. See LICENSE.
 */

/* The tracking half of the GSYNTH pedalboards on its own: a guitar (or bass) in,
 * control voltages out, for any CV synth on the pedalboard. On the boards this
 * part is AudioToCV Pitch plus a handful of CV utilities behind it (input
 * filters, a range, slews, a gate, an envelope follower made of a compressor,
 * Audio to CV and Abs); here it is one block with four outputs:
 *
 *   in -+- fil4 HP / LP (per Tracking) - tracker -+- note logic -+- transpose - glide ----- Pitch  (1 V/oct)
 *       |                                         |              +- gate, dipped on a new note - Gate (0 / 10 V)
 *       +- onset detector (a new pick) -----------+              +- dynamics at the note's start - Velocity (0..10 V)
 *       +- compressor (Compress) - x10 - |x| - slew (5 ms / Release) - gain -------------------- Dynamics (0..10 V)
 *       +-------------------------------------------------------------------------------------- Thru (audio)
 *
 * Pitch is on the scale of AudioToCV Pitch: 0 V = C0 (16.35 Hz), so with Octave 0 the
 * AMS oscillators play the note that was played. The dynamic chain is GSYNTH:Flexible's
 * ("DYN"), so Dynamics drives a VCA or a filter as DYN>VCA / DYN>VCF do there; a firm
 * pick gives about 6 V.
 *
 * What it adds to the boards, which a CV source on its own needs:
 *  - the gate holds through a missed analysis or two instead of chattering at the end
 *    of a note, and pitch and gate change together;
 *  - a new note while the gate is up (picked, hammered on, or the same note picked
 *    again) dips the gate for 2 ms, as MOD's MIDI to CV does with Retrigger, so
 *    envelopes start again; the dip comes when the tracker reports the new note, so
 *    the envelope and the new pitch start together;
 *  - a new pitch (a note from silence, or a jump to another note) is taken only once two
 *    analyses in a row agree on it: the first one after a pick still hears the old sound
 *    and is often most of a semitone off, and a lone octave error never reaches the output.
 *    This costs one hop (7 ms on guitar);
 *  - Velocity holds the highest Dynamics value since the pick, taken when the note starts. */

#ifndef GSYNTH_ENGINE_GUITAR_TO_CV_H
#define GSYNTH_ENGINE_GUITAR_TO_CV_H

#include "../blocks/extras.h"
#include "../blocks/invada_compressor.h"
#include "../blocks/mod_cv.h"
#include "../blocks/pitch_tracker.h"
#include "../blocks/x42_fil4.h"

namespace gsynth {
namespace guitar_to_cv {

namespace fixed {
    /* tracker set-ups (GSynth Bassline's): input filter, rate the analysis runs at, window and
     * hop in analysis samples. yinfast reaches down to rate / (window / 2). */
    struct Tracking { float hp, lp, lpQ, analysisRate; uint32_t window, hop; float lowHz, highHz; };   // lowHz..highHz: estimates outside are no note
    constexpr Tracking kTracking[3] = {
        { 70.f, 1000.f, 1.0f, 24000.f,  704, 176, 60.f, 1600.f },   // guitar: 29 ms window, every 7.3 ms, to 68 Hz
        { 35.f,  600.f, 0.7f, 12000.f,  768,  96, 34.f,  800.f },   // 4-string bass: 64 ms window, every 8 ms, to 31 Hz; from drop D (36.7 Hz)
        { 25.f,  500.f, 0.7f, 12000.f, 1024, 128, 22.f,  800.f },   // 5-string bass: 85 ms window, every 10.7 ms, to 23 Hz
    };
    constexpr float kTolerancePct = 10.f;                           // as the pedalboards

    // dynamic chain, as GSYNTH:Flexible
    constexpr InvadaCompressor::Settings kComp = { 0.5f, 0.005992f, 0.0010000000475f, -22.5f, 9.90625f, 3.84375f, true };
    constexpr float kAudioToCvLevel = 10.f, kEnvRiseMs = 5.f, kEnvBoost = 3.9130430221557617f;

    constexpr float kJumpVolts = 0.6f / 12.f;       // a pitch change this large is another note
    constexpr float kConfirmVolts = 0.3f / 12.f;    // a new pitch counts once two analyses in a row agree this closely
    constexpr float kGateHoldHops = 2.5f;           // the gate falls after this many hops without a note (not during a pick)
    constexpr uint32_t kRepickHops = 2;             // the same note picked again: retrigger once the window has this many hops after the pick
    constexpr float kDipMs = 2.f;                   // the gate dip on a new note
    constexpr float kLockoutMs = 30.f;              // no second retrigger this soon after one
}

/* every field is a control of the plugin */
struct Params {
    int   tracking = 0;             // 0 guitar, 1 four-string bass, 2 five-string bass
    float sensitivity = 50.f;       // %, as AudioToCV Pitch: gain into the tracker
    float confidence = 12.5f;       // %, as AudioToCV Pitch
    int   octave = 0;
    int   transpose = 0;            // semitones
    float glideMs = 0.f;            // 0 = none
    bool  holdPitch = true;         // after a note ends, Pitch stays on it
    bool  retrigger = true;         // a new note without a gap dips the gate
    bool  compDyn = true;           // CMP DYN
    float dynGainDb = 0.f;
    float dynReleaseMs = 50.f;
};

class Engine {
public:
    bool init(float sampleRate)
    {
        sr = sampleRate;
        bool ok = true;
        for (int m = 0; m < 3; ++m) {
            const fixed::Tracking& t = fixed::kTracking[m];
            const uint32_t d = (uint32_t)std::lrint(sr / t.analysisRate);
            ok = tracker[m].init(sr, t.window, t.hop, d < 1 ? 1 : d) && ok;
        }
        if (!ok)
            return false;
        reset();
        return true;
    }

    void destroy() { for (auto& t : tracker) t.destroy(); }

    void reset()
    {
        mode = -1;
        primed = false;
        comp.setup(sr, fixed::kComp);
        onset.setup(sr);
        envSlew = Slew();
        glide = Slew();
        sComp.setup(sr, 10.f, 1.f);
        sGain.setup(sr, 10.f, 1.f);
        resetNote();
    }

    float detectedHz() const { return note ? noteHz : 0.f; }

    void process(const float* in, float* thru, float* pitchOut, float* gateOut, float* velocityOut, float* dynOut,
                 uint32_t n, const Params& p)
    {
        const int wantMode = p.tracking < 0 ? 0 : (p.tracking > 2 ? 2 : p.tracking);
        if (wantMode != mode) {
            mode = wantMode;
            const fixed::Tracking& t = fixed::kTracking[mode];
            trackHp.setup(sr, t.hp, 0.7f);
            trackLp.setup(sr, t.lp, t.lpQ, false);
            tracker[mode].reset();
            tracker[mode].setTolerance(fixed::kTolerancePct);
            seen = tracker[mode].analyses;
            const float hopSamples = (float)(t.hop * tracker[mode].decimation);
            gateHold = (uint32_t)(fixed::kGateHoldHops * hopSamples);
            pendingSamples = (t.window + fixed::kRepickHops * t.hop) * tracker[mode].decimation;
            if (note) endNote();
        }
        PitchTracker& trk = tracker[mode];
        const fixed::Tracking& range = fixed::kTracking[mode];
        trk.setTolerance(fixed::kTolerancePct);

        const float gainTarget = std::pow(10.f, 0.05f * std::fmax(-24.f, std::fmin(24.f, p.dynGainDb)));
        const float compTarget = p.compDyn ? 1.f : 0.f;
        const float envBoost = boosterCoef(fixed::kEnvBoost);
        const float offset = (float)p.octave + p.transpose * (1.f / 12.f);
        const float onsetFloor = 0.01f * 50.f / std::fmax(0.1f, p.sensitivity);
        const uint32_t dipSamples = (uint32_t)(0.001f * fixed::kDipMs * sr);
        const uint32_t lockoutSamples = (uint32_t)(0.001f * fixed::kLockoutMs * sr);
        const bool glideOn = p.glideMs > 0.5f;
        envSlew.setTimes(fixed::kEnvRiseMs, std::fmax(1.f, p.dynReleaseMs), sr);
        if (glideOn) glide.setTimes(p.glideMs, p.glideMs, sr);

        // the first block after activation starts from the controls as they are, not from the defaults
        if (!primed) {
            primed = true;
            sComp.z = compTarget;
            sGain.z = gainTarget;
        }

        for (uint32_t i = 0; i < n; ++i) {
            const float x = in[i];

            // dynamics: the pedalboards' dynamic chain; both paths always run, so switching is smooth
            const float c = sComp.process(compTarget);
            const float y = comp.process(x);
            float dyn = std::fabs((c * y + (1.f - c) * x) * fixed::kAudioToCvLevel);
            dyn = envSlew.process(dyn) * envBoost * sGain.process(gainTarget);
            dyn = std::fmin(10.f, dyn);
            if (dyn > peak) peak = dyn;

            // a new pick: while a note sounds, the next note it brings is a new note even at the same pitch
            if (onset.process(x, onsetFloor)) {
                peak = dyn;
                pending = note ? pendingSamples : 0;
                picked = pendingSamples;
            }
            if (picked > 0) --picked;
            if (lockout > 0) --lockout;
            if (dip > 0) --dip;
            ++sinceValid;

            // pitch
            // the tracker's own octave and clamp are not used: the note is kept as played (volts above C0),
            // Octave and Transpose are added at the output, so they also move a note that is sounding
            trk.process(trackLp.process(trackHp.process(x)) * p.sensitivity, 0, p.confidence, false);
            if (trk.analyses != seen) {
                seen = trk.analyses;
                const bool valid = trk.cvGate > 0.f && trk.pitchHz >= range.lowHz && trk.pitchHz <= range.highHz;
                if (!valid) {
                    candidate = false;
                } else if (note && std::fabs(v(trk) - notePitch) < fixed::kJumpVolts) {
                    // the same note, maybe bent: follow it
                    sinceValid = 0;
                    candidate = false;
                    notePitch = v(trk); noteHz = trk.pitchHz;
                } else if (candidate && std::fabs(v(trk) - candidatePitch) < fixed::kConfirmVolts) {
                    // a new pitch, confirmed: a note from silence, or another note
                    sinceValid = 0;
                    candidate = false;
                    if (!note) {
                        startNote(v(trk), trk.pitchHz, !p.holdPitch || !everPlayed || !glideOn);
                    } else {
                        notePitch = v(trk); noteHz = trk.pitchHz;
                        newNote(p.retrigger, dipSamples, lockoutSamples);
                    }
                } else {
                    // a new pitch, heard once: wait for the next analysis (a sounding note keeps its gate meanwhile)
                    if (note) sinceValid = 0;
                    candidate = true;
                    candidatePitch = v(trk);
                }
            }
            if (note && sinceValid > gateHold && picked == 0)
                endNote();

            // the same note picked again: once the tracker has had time to hear only the new pick
            if (pending > 0 && --pending == 0 && note)
                newNote(p.retrigger, dipSamples, lockoutSamples);

            // outputs
            float target = notePitch + offset;
            if (!note && !p.holdPitch) target = 0.f;
            target = std::fmax(0.f, std::fmin(10.f, target));
            if (jumpPitch || !glideOn) { glide.out = target; jumpPitch = false; }
            const float pitch = glide.process(target);

            if (thru != in) thru[i] = x;
            pitchOut[i] = std::fmax(0.f, std::fmin(10.f, pitch));
            gateOut[i] = note && dip == 0 ? 10.f : 0.f;
            velocityOut[i] = velocity;
            dynOut[i] = dyn;
        }

        trackHp.endBlock(); trackLp.endBlock();
        comp.endBlock();
    }

private:
    /* the note as played, in volts above C0 (16.35 Hz); the tracker's cvPitch is the same, clamped */
    static float v(const PitchTracker& trk) { return std::log2(trk.pitchHz * (1.f / 16.351597831287414f)); }

    void resetNote()
    {
        note = candidate = everPlayed = jumpPitch = false;
        notePitch = noteHz = candidatePitch = velocity = peak = 0.f;
        sinceValid = pending = picked = lockout = dip = 0;
    }

    void startNote(float v, float hz, bool jump)
    {
        note = true;
        everPlayed = true;
        candidate = false;
        notePitch = v; noteHz = hz;
        jumpPitch = jump;
        pending = 0;
        lockout = 0;
        velocity = peak;
    }

    void newNote(bool retrigger, uint32_t dipSamples, uint32_t lockoutSamples)
    {
        pending = 0;
        if (lockout > 0)
            return;
        lockout = lockoutSamples;
        velocity = peak;
        if (retrigger) dip = dipSamples;
    }

    void endNote()
    {
        note = false;
        candidate = false;
        pending = 0;
        peak = 0.f;
    }

    float sr = 48000.f;
    int mode = -1;
    bool primed = false;
    Fil4HighPass trackHp;
    Fil4LowPass trackLp;
    PitchTracker tracker[3];
    InvadaCompressor comp;
    OnsetDetector onset;
    Slew envSlew, glide;
    Smooth sComp, sGain;

    uint32_t seen = 0, gateHold = 0, pendingSamples = 0;
    bool note = false, candidate = false, everPlayed = false, jumpPitch = false;
    float notePitch = 0.f, noteHz = 0.f, candidatePitch = 0.f, velocity = 0.f, peak = 0.f;
    uint32_t sinceValid = 0, pending = 0, picked = 0, lockout = 0, dip = 0;
};

} // namespace guitar_to_cv
} // namespace gsynth

#endif
