#pragma once

// Shared helpers of the engine tests: test signals, block-wise rendering and a few measurements.

#include "tfw.h"

#include "ejder/Basics.h"
#include "ejder/Engine.h"

#include <cstdint>
#include <initializer_list>
#include <vector>

namespace et
{
using namespace ejder;

using Buffer = std::vector<std::vector<float>>; // [channel][sample]

/** Small deterministic generator (xorshift), uniform in 0 .. 1. */
struct Random
{
    std::uint64_t state;

    explicit Random (std::uint64_t seed) : state (seed * 0x9E3779B97F4A7C15ull + 0x1234567ull) {}

    double next() noexcept
    {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        return (double) (state >> 11) * (1.0 / 9007199254740992.0);
    }
    double range (double lo, double hi) noexcept { return lo + (hi - lo) * next(); }
    int integer (int lo, int hi) noexcept { return lo + (int) (next() * (double) (hi - lo + 1)); } // inclusive
};

inline Buffer silence (int channels, int n) { return Buffer ((size_t) channels, std::vector<float> ((size_t) n, 0.0f)); }

/** White noise, different in every channel. */
inline Buffer noise (int channels, int n, std::uint64_t seed, float amplitude = 0.25f)
{
    Buffer b = silence (channels, n);
    Random r (seed);
    for (auto& ch : b)
        for (auto& v : ch)
            v = amplitude * (float) r.range (-1.0, 1.0);
    return b;
}

/** A sine, the same in every channel unless a phase offset per channel is given. */
inline Buffer sine (int channels, int n, double freqHz, double sampleRate, float amplitude, double phasePerChannel = 0.0)
{
    Buffer b = silence (channels, n);
    for (int ch = 0; ch < channels; ++ch)
        for (int i = 0; i < n; ++i)
            b[(size_t) ch][(size_t) i] = amplitude * (float) std::sin (kTwoPi * freqHz * i / sampleRate + phasePerChannel * ch);
    return b;
}

/** Renders samples from .. to of the buffer in place, in blocks of blockSize. */
inline void render (Engine& e, Buffer& b, int from, int to, int blockSize = 512)
{
    float* io[2] = { nullptr, nullptr };
    for (int pos = from; pos < to;)
    {
        const int n = std::min (blockSize, to - pos);
        for (size_t ch = 0; ch < b.size(); ++ch)
            io[ch] = b[ch].data() + pos;
        e.process (io, (int) b.size(), n);
        pos += n;
    }
}

inline void render (Engine& e, Buffer& b, int blockSize = 512) { render (e, b, 0, (int) b[0].size(), blockSize); }

inline double peak (const Buffer& b, int from = 0, int to = -1)
{
    double p = 0.0;
    for (const auto& ch : b)
        for (int i = from; i < (to < 0 ? (int) ch.size() : to); ++i)
            p = std::max (p, (double) std::abs (ch[(size_t) i]));
    return p;
}

inline double rms (const std::vector<float>& x, int from, int to)
{
    double sum = 0.0;
    for (int i = from; i < to; ++i)
        sum += (double) x[(size_t) i] * x[(size_t) i];
    return std::sqrt (sum / std::max (1, to - from));
}

inline bool allFinite (const Buffer& b)
{
    for (const auto& ch : b)
        for (float v : ch)
            if (! std::isfinite (v))
                return false;
    return true;
}

/** Largest |out[n] - reference[n - delay]| for n in from .. to, in dB relative to the peak of
    the reference (-400 for an exact match). */
inline double residualDb (const Buffer& out, const Buffer& reference, int delay, int from, int to = -1)
{
    double worst = 0.0;
    for (size_t ch = 0; ch < out.size(); ++ch)
        for (int i = std::max (from, delay); i < (to < 0 ? (int) out[ch].size() : to); ++i)
            worst = std::max (worst, (double) std::abs (out[ch][(size_t) i] - reference[ch][(size_t) (i - delay)]));
    return gainToDb (worst / std::max (1.0e-30, peak (reference)), -400.0);
}

/** Largest difference between consecutive samples in from .. to (from >= 1). */
inline double maxStep (const Buffer& b, int from, int to)
{
    double step = 0.0;
    for (const auto& ch : b)
        for (int i = std::max (1, from); i < to; ++i)
            step = std::max (step, (double) std::abs (ch[(size_t) i] - ch[(size_t) (i - 1)]));
    return step;
}

/** Magnitude of the discrete-time Fourier transform of x at a frequency. */
inline double magnitudeAt (const std::vector<float>& x, double freqHz, double sampleRate)
{
    double re = 0.0, im = 0.0;
    const double w = kTwoPi * freqHz / sampleRate;
    for (size_t i = 0; i < x.size(); ++i)
    {
        re += x[i] * std::cos (w * (double) i);
        im -= x[i] * std::sin (w * (double) i);
    }
    return std::sqrt (re * re + im * im);
}

/** Parameters with n bands at the default crossover frequencies. */
inline EngineParams paramsWithBands (int numBands, CrossoverMode mode = CrossoverMode::MinimumPhase, Quality quality = Quality::x2)
{
    EngineParams p;
    p.global.numBands = numBands;
    p.global.crossoverMode = mode;
    p.global.quality = quality;
    return p;
}

inline const char* modeName (CrossoverMode m) { return m == CrossoverMode::LinearPhase ? "linear" : "minimum"; }

} // namespace et
