/*
 * MOD GSynth - offline test host for the CV sources ("io": "cv")
 * Copyright (C) 2026 MOD Audio
 * GPL-3.0-or-later, see LICENSE.
 *
 * Loads a built CV source the way a host does, plays synthetic plucked notes
 * into it in 128-frame blocks and checks its CV outputs:
 *
 *   cv_test <plugin.so> <controls.txt> [symbol=value ...]
 *
 * Port layout as src/lv2_cv_plugin.cpp: in, thru, pitch, gate, velocity,
 * dynamics, the controls, detected pitch. Pitch is expected on AudioToCV
 * Pitch's scale (0 V = C0 = 16.352 Hz, plus Octave and Transpose).
 *
 * Exit status is the number of failed checks.
 */

#include <lv2/core/lv2.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <fstream>
#include <string>
#include <vector>

namespace {

constexpr double kRate = 48000.0;
constexpr uint32_t kBlock = 128;
constexpr double kC0 = 16.351597831287414;

enum { kIn, kThru, kPitch, kGate, kVelocity, kDynamics, kFirstControl };

struct Control { std::string symbol; float def, min, max; };

int failures = 0;

void check(bool ok, const char* what)
{
    std::printf("  [%s] %s\n", ok ? " ok " : "FAIL", what);
    if (!ok) ++failures;
}

/* a plucked-string stand-in: harmonic series with faster decay up the series */
void pluck(std::vector<float>& buf, size_t start, size_t len, double hz, double amp, double fundamental = 1.0)
{
    for (size_t i = 0; i < len && start + i < buf.size(); ++i) {
        const double t = i / kRate;
        double s = 0;
        for (int h = 1; h <= 8; ++h)
            s += (h == 1 ? fundamental : 1.0) * std::sin(2 * M_PI * hz * h * t) * std::exp(-t * (1.5 + 1.2 * h)) / h;
        buf[start + i] += (float)(amp * std::fmin(1.0, t / 0.002) * s);
    }
}

/* a held note whose pitch changes with no new attack (a hammer-on): phase-continuous, one decay */
void hammer(std::vector<float>& buf, size_t start, size_t len, double hz1, double hz2, size_t at, double amp)
{
    double ph[9] = {};
    for (size_t i = 0; i < len && start + i < buf.size(); ++i) {
        const double t = i / kRate, hz = i < at ? hz1 : hz2;
        double s = 0;
        for (int h = 1; h <= 8; ++h) {
            ph[h] += 2 * M_PI * hz * h / kRate;
            s += std::sin(ph[h]) * std::exp(-t * (0.8 + 0.6 * h)) / h;
        }
        buf[start + i] += (float)(amp * std::fmin(1.0, t / 0.002) * s);
    }
}

struct Out { std::vector<float> thru, pitch, gate, velocity, dynamics; std::vector<float> blockUs; };

struct Host {
    const LV2_Descriptor* d = nullptr;
    std::vector<Control> controls;

    int find(const char* symbol) const
    {
        for (size_t i = 0; i < controls.size(); ++i) if (controls[i].symbol == symbol) return (int)i;
        return -1;
    }

    float value(const std::vector<std::pair<std::string, float>>& set, const char* symbol) const
    {
        for (auto& s : set) if (s.first == symbol) return s.second;
        const int i = find(symbol);
        return i < 0 ? 0.f : controls[i].def;
    }

    /* runs in fresh instance; the input buffer is also the thru buffer when inPlace */
    Out run(const std::vector<float>& x, const std::vector<std::pair<std::string, float>>& set, bool inPlace = false) const
    {
        const uint32_t nctl = (uint32_t)controls.size();
        const LV2_Feature* const features[] = { nullptr };
        LV2_Handle h = d->instantiate(d, kRate, "", features);
        std::vector<float> ctl(nctl + 1, 0.f);
        for (uint32_t i = 0; i < nctl; ++i) {
            ctl[i] = value(set, controls[i].symbol.c_str());
            d->connect_port(h, kFirstControl + i, &ctl[i]);
        }
        d->connect_port(h, kFirstControl + nctl, &ctl[nctl]);
        const size_t n = (x.size() / kBlock) * kBlock;
        Out o;
        o.thru.assign(n, 0.f); o.pitch.assign(n, 0.f); o.gate.assign(n, 0.f); o.velocity.assign(n, 0.f); o.dynamics.assign(n, 0.f);
        std::vector<float> in(x.begin(), x.begin() + n);
        if (d->activate) d->activate(h);
        for (size_t pos = 0; pos < n; pos += kBlock) {
            if (inPlace) {
                std::memcpy(&o.thru[pos], &in[pos], kBlock * sizeof(float));
                d->connect_port(h, kIn, &o.thru[pos]);
            } else {
                d->connect_port(h, kIn, &in[pos]);
            }
            d->connect_port(h, kThru, &o.thru[pos]);
            d->connect_port(h, kPitch, &o.pitch[pos]);
            d->connect_port(h, kGate, &o.gate[pos]);
            d->connect_port(h, kVelocity, &o.velocity[pos]);
            d->connect_port(h, kDynamics, &o.dynamics[pos]);
            const auto b0 = std::chrono::steady_clock::now();
            d->run(h, kBlock);
            o.blockUs.push_back((float)std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - b0).count());
        }
        d->cleanup(h);
        return o;
    }
};

/* gate starts (rising edges) in [a, b) */
int gateStarts(const Out& o, size_t a, size_t b)
{
    int count = 0;
    for (size_t i = std::max<size_t>(a, 1); i < b && i < o.gate.size(); ++i)
        if (o.gate[i] > 5.f && o.gate[i - 1] <= 5.f) ++count;
    return count;
}

double median(std::vector<float> v)
{
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

/* the pitch CV a note should give, in volts */
double expectVolts(double hz, float octave, float transpose)
{
    return std::log2(hz / kC0) + octave + transpose / 12.0;
}

/* one run of separate plucks (each rings into the next, as on a guitar), then a held note, then silence */
void noteRun(const Host& host, const char* what, const double* notes, size_t nNotes, double fundamental,
             const std::vector<std::pair<std::string, float>>& set, double maxLatencyMs, std::vector<float>* blockUs)
{
    const size_t sec = (size_t)kRate;
    const float octave = host.value(set, "octave"), transpose = host.value(set, "transpose");
    const bool hold = host.value(set, "hold_pitch") > 0.5f;
    const bool retrig = host.value(set, "retrigger") > 0.5f, glide = host.value(set, "glide") > 0.5f;
    std::vector<float> x((nNotes + 3 + 3) * sec, 0.f);
    for (size_t i = 0; i < nNotes; ++i)
        pluck(x, i * sec, sec, notes[i], 0.25, fundamental);
    pluck(x, nNotes * sec, 3 * sec, notes[1], 0.25, fundamental);
    const Out o = host.run(x, set, true);
    if (blockUs) blockUs->insert(blockUs->end(), o.blockUs.begin(), o.blockUs.end());

    std::printf("\n%s:\n", what);
    char msg[240];
    for (size_t i = 0; i <= nNotes; ++i) {
        const double hz = i < nNotes ? notes[i] : notes[1];
        const size_t a = i * sec;
        const double want = std::fmax(0.0, std::fmin(10.0, expectVolts(hz, octave, transpose)));   // the outputs stop at 0 and 10 V
        const double got = median(std::vector<float>(o.pitch.begin() + a + sec * 3 / 10, o.pitch.begin() + a + sec * 8 / 10));
        const double cents = 1200 * (got - want);
        double latency = -1;
        // how long after the pick the gate is up on the right note (with Glide, the pitch is still on its way: gate only;
        // with Retrigger off, a note picked while the last one rings brings no gate start, only its pitch)
        for (size_t k = a; k < a + sec; ++k)
            if (o.gate[k] > 5.f && (glide || std::fabs(o.pitch[k] - want) < 0.025)
                && (glide || retrig || i == 0 || k == a || std::fabs(o.pitch[k] - o.pitch[a]) > 0.025)) { latency = 1000.0 * (k - a) / kRate; break; }
        const int starts = gateStarts(o, a, a + sec), wantStarts = (retrig || i == 0) ? 1 : 0;
        std::snprintf(msg, sizeof msg, "%7.2f Hz: pitch %6.3f V (want %6.3f, %+5.1f c), right note + gate after %3.0f ms, %d gate start(s)",
                      hz, got, want, cents, latency, starts);
        check(std::fabs(cents) < 10 && latency >= 0 && latency <= (glide ? 1000 : maxLatencyMs) && starts == wantStarts, msg);
    }
    const size_t end = o.gate.size();
    float lastGate = 0; size_t gateOffAt = end;
    for (size_t k = (nNotes + 1) * sec; k < end; ++k) if (o.gate[k] > 5.f) { lastGate = (float)k; }
    gateOffAt = (size_t)lastGate;
    std::snprintf(msg, sizeof msg, "gate falls as the held note dies (last high %.2f s after its pick), stays low; no stray starts",
                  (gateOffAt - nNotes * sec) / kRate);
    check(gateOffAt < end - sec && gateStarts(o, (nNotes + 1) * sec, end) == 0, msg);
    const double wantHeld = std::fmax(0.0, std::fmin(10.0, expectVolts(notes[1], octave, transpose)));
    std::snprintf(msg, sizeof msg, "after the note: pitch %s (%.3f V)", hold ? "held on it" : "back to 0 V", o.pitch[end - 1]);
    check(hold ? std::fabs(o.pitch[end - 1] - wantHeld) < 0.025 : o.pitch[end - 1] == 0.f, msg);
}

} // namespace

int main(int argc, char** argv)
{
    std::vector<const char*> args;
    std::vector<std::pair<std::string, float>> set;
    for (int i = 1; i < argc; ++i) {
        const char* eq = std::strchr(argv[i], '=');
        if (eq != nullptr && i > 2) set.emplace_back(std::string(argv[i], (size_t)(eq - argv[i])), (float)std::atof(eq + 1));
        else args.push_back(argv[i]);
    }
    if (args.size() < 2) {
        std::fprintf(stderr, "usage: %s <plugin.so> <controls.txt> [symbol=value ...]\n", argv[0]);
        return 99;
    }

    Host host;
    {
        std::ifstream f(args[1]);
        Control c;
        while (f >> c.symbol >> c.def >> c.min >> c.max) host.controls.push_back(c);
    }
    if (host.controls.empty()) { std::fprintf(stderr, "no controls in %s\n", args[1]); return 99; }
    for (auto& s : set)
        if (host.find(s.first.c_str()) < 0) { std::fprintf(stderr, "no control named %s\n", s.first.c_str()); return 99; }

    void* const lib = dlopen(args[0], RTLD_NOW | RTLD_LOCAL);
    if (!lib) { std::fprintf(stderr, "dlopen: %s\n", dlerror()); return 99; }
    const auto entry = (const LV2_Descriptor* (*)(uint32_t))dlsym(lib, "lv2_descriptor");
    host.d = entry ? entry(0) : nullptr;
    if (!host.d) { std::fprintf(stderr, "no descriptor\n"); return 99; }
    std::printf("plugin: %s, %zu controls\n", host.d->URI, host.controls.size());

    auto with = [&](std::vector<std::pair<std::string, float>> extra) { auto s = set; s.insert(s.end(), extra.begin(), extra.end()); return s; };
    const size_t sec = (size_t)kRate;
    char msg[240];
    std::vector<float> blockUs;

    // guitar: E2 A2 D3 G3 B3 E4, then up the neck to E5 (the 24th fret of the high E string is E6, rarely played)
    const double guitar[] = { 82.41, 110.0, 146.83, 196.0, 246.94, 329.63, 440.0, 659.26 };
    const double bass[] = { 30.87, 41.20, 55.0, 73.42, 98.0, 146.83 };
    const bool userTracking = host.value(set, "tracking") != host.controls[std::max(0, host.find("tracking"))].def;
    if (!userTracking) {
        noteRun(host, "guitar (Tracking: Guitar)", guitar, 8, 1.0, set, 60, &blockUs);
        noteRun(host, "4-string bass, E1 up (Tracking: 4-String Bass)", bass + 1, 5, 0.35, with({{"tracking", 1}}), 110, nullptr);
        noteRun(host, "5-string bass, B0 up (Tracking: 5-String Bass)", bass, 6, 0.35, with({{"tracking", 2}}), 140, nullptr);
    } else {
        const int t = (int)host.value(set, "tracking");
        if (t == 0) noteRun(host, "guitar", guitar, 8, 1.0, set, 60, &blockUs);
        else if (t == 1) noteRun(host, "4-string bass, E1 up", bass + 1, 5, 0.35, set, 110, &blockUs);
        else noteRun(host, "5-string bass, B0 up", bass, 6, 0.35, set, 140, &blockUs);
    }

    std::printf("\nnew notes while the gate is up (Retrigger %s):\n", host.value(set, "retrigger") > 0.5f ? "on" : "off");
    const bool retrig = host.value(set, "retrigger") > 0.5f;
    {
        // the same note picked twice, 0.6 s apart: the second pick must restart the envelopes
        std::vector<float> x(2 * sec, 0.f);
        pluck(x, 0, 2 * sec, 110.0, 0.25);
        pluck(x, sec * 6 / 10, 2 * sec, 110.0, 0.25);
        const Out o = host.run(x, set);
        const int starts = gateStarts(o, 0, 2 * sec);
        size_t at = 0;
        for (size_t k = sec * 6 / 10; k < 2 * sec; ++k) if (o.gate[k] > 5.f && o.gate[k - 1] <= 5.f) { at = k; break; }
        std::snprintf(msg, sizeof msg, "A2 picked again: %d gate start(s)%s", starts,
                      at ? (std::string(", the second ") + std::to_string((int)(1000.0 * (at - sec * 6 / 10) / kRate)) + " ms after the pick").c_str() : "");
        check(starts == (retrig ? 2 : 1), msg);
    }
    {
        // a hammer-on: A2 to C3 with no new attack
        std::vector<float> x(2 * sec, 0.f);
        hammer(x, 0, 2 * sec, 110.0, 130.81, sec / 2, 0.25);
        const Out o = host.run(x, set);
        const int starts = gateStarts(o, 0, 2 * sec);
        const float oct = host.value(set, "octave"), tr = host.value(set, "transpose");
        const double got = median(std::vector<float>(o.pitch.begin() + sec, o.pitch.begin() + sec * 3 / 2));
        std::snprintf(msg, sizeof msg, "hammer-on A2 to C3: %d gate start(s), pitch %+.1f c from C3", starts, 1200 * (got - expectVolts(130.81, oct, tr)));
        check(starts == (retrig ? 2 : 1) && std::fabs(1200 * (got - expectVolts(130.81, oct, tr))) < 10, msg);
    }

    std::printf("\ndynamics:\n");
    {
        // three picks, soft to hard, on separate notes with gaps
        const double amps[] = { 0.03, 0.1, 0.35 };
        std::vector<float> x(6 * sec, 0.f);
        for (int k = 0; k < 3; ++k) pluck(x, k * sec, sec * 7 / 10, 110.0, amps[k]);
        const Out o = host.run(x, set);
        float vel[3], dynPeak[3];
        for (int k = 0; k < 3; ++k) {
            vel[k] = o.velocity[k * sec + sec / 2];
            dynPeak[k] = *std::max_element(o.dynamics.begin() + k * sec, o.dynamics.begin() + k * sec + sec / 2);
        }
        std::snprintf(msg, sizeof msg, "velocity rises with picking strength: %.2f, %.2f, %.2f V (dynamics peaks %.2f, %.2f, %.2f V)",
                      vel[0], vel[1], vel[2], dynPeak[0], dynPeak[1], dynPeak[2]);
        check(vel[0] > 0.05f && vel[0] < vel[1] && vel[1] < vel[2], msg);
        float quiet = *std::max_element(o.dynamics.end() - sec / 2, o.dynamics.end());
        std::snprintf(msg, sizeof msg, "dynamics falls to nothing in silence (last 0.5 s max %.4f V)", quiet);
        check(quiet < 0.01f, msg);
    }

    std::printf("\nsignal:\n");
    {
        std::vector<float> x(3 * sec, 0.f);
        for (int k = 0; k < 3; ++k) pluck(x, k * sec, sec, guitar[k], 0.9);
        for (size_t i = 0; i < x.size(); ++i) x[i] += 0.002f * (float)std::sin(i * 0.37);     // and some hum
        const Out a = host.run(x, set), b = host.run(x, set, true);
        bool thruExact = true, finite = true, inRange = true;
        for (size_t i = 0; i < a.thru.size(); ++i) {
            if (a.thru[i] != x[i] || b.thru[i] != x[i]) thruExact = false;
            for (const std::vector<float>* v : { &a.pitch, &a.gate, &a.velocity, &a.dynamics }) {
                const float s = (*v)[i];
                if (!std::isfinite(s)) finite = false;
                if (s < 0.f || s > 10.f) inRange = false;
            }
        }
        check(thruExact, "thru is the input, bit for bit (separate and in-place buffers)");
        check(finite, "no NaN or Inf on any output");
        check(inRange, "every CV output within 0..10 V, at full-scale input");
        bool same = true;
        for (size_t i = 0; i < a.pitch.size(); ++i)
            if (a.pitch[i] != b.pitch[i] || a.gate[i] != b.gate[i] || a.dynamics[i] != b.dynamics[i]) same = false;
        check(same, "in-place processing gives the same CV");
    }

    {
        const double budget = 1e6 * kBlock / kRate;
        std::vector<float> sorted(blockUs);
        std::sort(sorted.begin(), sorted.end());
        auto pct = [&](double p) { return sorted[(size_t)(p * (sorted.size() - 1))]; };
        double sum = 0; for (float us : blockUs) sum += us;
        std::printf("\ncost on this machine: %.2f%% of realtime; block times median %.0f us, p99 %.0f, max %.0f of %.0f us\n",
                    100.0 * sum / (blockUs.size() * budget), pct(.5), pct(.99), sorted.back(), budget);
    }

    dlclose(lib);
    std::printf("\n%d check(s) failed\n", failures);
    return failures;
}
