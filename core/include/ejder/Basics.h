#pragma once

// Small shared building blocks used across the core: dB helpers, smoothers, a cookbook biquad
// and an integer delay line. Header-only, allocation-free after prepare(), safe on the audio
// thread. Everything is double precision unless stated otherwise.

#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <vector>

namespace ejder
{

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kTwoPi = 2.0 * kPi;

inline double dbToGain (double db) noexcept { return std::pow (10.0, db * 0.05); }

inline double gainToDb (double gain, double floorDb = -200.0) noexcept
{
    return gain > 0.0 ? std::max (floorDb, 20.0 * std::log10 (gain)) : floorDb;
}

template <typename T>
constexpr T clampTo (T v, T lo, T hi) noexcept
{
    return v < lo ? lo : (v > hi ? hi : v);
}

//======================================================================================
/** Linear ramp towards a target over a fixed time. */
class LinearSmoother
{
public:
    void reset (double sampleRate, double rampSeconds) noexcept
    {
        rampSamples = std::max (1, (int) std::lround (sampleRate * rampSeconds));
        remaining = 0;
        value = target;
    }

    void setCurrentAndTarget (double v) noexcept
    {
        value = target = v;
        remaining = 0;
    }

    void setTarget (double v) noexcept
    {
        if (v == target)
            return;
        target = v;
        remaining = rampSamples;
        step = (target - value) / (double) remaining;
    }

    double next() noexcept
    {
        if (remaining > 0)
        {
            value += step;
            if (--remaining == 0)
                value = target;
        }
        return value;
    }

    /** Advances by n samples and returns the value reached. */
    double skip (int n) noexcept
    {
        if (remaining > 0)
        {
            const int k = std::min (n, remaining);
            value += step * (double) k;
            remaining -= k;
            if (remaining == 0)
                value = target;
        }
        return value;
    }

    bool isSmoothing() const noexcept { return remaining > 0; }
    double current() const noexcept { return value; }
    double getTarget() const noexcept { return target; }

private:
    double value = 0.0, target = 0.0, step = 0.0;
    int rampSamples = 1, remaining = 0;
};

//======================================================================================
/** One-pole exponential smoother: y += a * (x - y). */
class OnePoleSmoother
{
public:
    void reset (double sampleRate, double timeConstantSeconds) noexcept
    {
        coeff = timeConstantSeconds <= 0.0 ? 1.0 : 1.0 - std::exp (-1.0 / (sampleRate * timeConstantSeconds));
    }

    void setCurrent (double v) noexcept { value = v; }
    double current() const noexcept { return value; }

    double process (double targetValue) noexcept
    {
        value += coeff * (targetValue - value);
        return value;
    }

private:
    double value = 0.0, coeff = 1.0;
};

//======================================================================================
/** Normalised biquad coefficients (a0 == 1):  H(z) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2).
    The static designers are the classic bilinear-transform "Audio EQ Cookbook" formulas. They are
    meant for utility filters (detectors, tone controls, crossovers); the EQ's own bands use the
    analog-matched designs of the filters module instead. */
struct BiquadCoeffs
{
    double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;

    std::complex<double> response (double radiansPerSample) const noexcept
    {
        const std::complex<double> z1 = std::polar (1.0, -radiansPerSample);
        const std::complex<double> z2 = z1 * z1;
        return (b0 + b1 * z1 + b2 * z2) / (1.0 + a1 * z1 + a2 * z2);
    }

    static BiquadCoeffs fromRaw (double b0, double b1, double b2, double a0, double a1, double a2) noexcept
    {
        const double inv = 1.0 / a0;
        return { b0 * inv, b1 * inv, b2 * inv, a1 * inv, a2 * inv };
    }

    static double limitFreq (double sampleRate, double freqHz) noexcept
    {
        return clampTo (freqHz, 1.0e-3, sampleRate * 0.4995);
    }

    static BiquadCoeffs lowpass (double sampleRate, double freqHz, double q) noexcept
    {
        const double w0 = kTwoPi * limitFreq (sampleRate, freqHz) / sampleRate;
        const double c = std::cos (w0), alpha = std::sin (w0) / (2.0 * q);
        return fromRaw ((1.0 - c) * 0.5, 1.0 - c, (1.0 - c) * 0.5, 1.0 + alpha, -2.0 * c, 1.0 - alpha);
    }

    static BiquadCoeffs highpass (double sampleRate, double freqHz, double q) noexcept
    {
        const double w0 = kTwoPi * limitFreq (sampleRate, freqHz) / sampleRate;
        const double c = std::cos (w0), alpha = std::sin (w0) / (2.0 * q);
        return fromRaw ((1.0 + c) * 0.5, -(1.0 + c), (1.0 + c) * 0.5, 1.0 + alpha, -2.0 * c, 1.0 - alpha);
    }

    /** Band-pass with 0 dB peak gain. */
    static BiquadCoeffs bandpass (double sampleRate, double freqHz, double q) noexcept
    {
        const double w0 = kTwoPi * limitFreq (sampleRate, freqHz) / sampleRate;
        const double c = std::cos (w0), alpha = std::sin (w0) / (2.0 * q);
        return fromRaw (alpha, 0.0, -alpha, 1.0 + alpha, -2.0 * c, 1.0 - alpha);
    }

    static BiquadCoeffs notch (double sampleRate, double freqHz, double q) noexcept
    {
        const double w0 = kTwoPi * limitFreq (sampleRate, freqHz) / sampleRate;
        const double c = std::cos (w0), alpha = std::sin (w0) / (2.0 * q);
        return fromRaw (1.0, -2.0 * c, 1.0, 1.0 + alpha, -2.0 * c, 1.0 - alpha);
    }

    static BiquadCoeffs allpass (double sampleRate, double freqHz, double q) noexcept
    {
        const double w0 = kTwoPi * limitFreq (sampleRate, freqHz) / sampleRate;
        const double c = std::cos (w0), alpha = std::sin (w0) / (2.0 * q);
        return fromRaw (1.0 - alpha, -2.0 * c, 1.0 + alpha, 1.0 + alpha, -2.0 * c, 1.0 - alpha);
    }

    static BiquadCoeffs peak (double sampleRate, double freqHz, double q, double gainDb) noexcept
    {
        const double a = std::pow (10.0, gainDb / 40.0);
        const double w0 = kTwoPi * limitFreq (sampleRate, freqHz) / sampleRate;
        const double c = std::cos (w0), alpha = std::sin (w0) / (2.0 * q);
        return fromRaw (1.0 + alpha * a, -2.0 * c, 1.0 - alpha * a, 1.0 + alpha / a, -2.0 * c, 1.0 - alpha / a);
    }

    static BiquadCoeffs lowShelf (double sampleRate, double freqHz, double q, double gainDb) noexcept
    {
        const double a = std::pow (10.0, gainDb / 40.0);
        const double w0 = kTwoPi * limitFreq (sampleRate, freqHz) / sampleRate;
        const double c = std::cos (w0), alpha = std::sin (w0) / (2.0 * q), s = 2.0 * std::sqrt (a) * alpha;
        return fromRaw (a * ((a + 1.0) - (a - 1.0) * c + s),
                        2.0 * a * ((a - 1.0) - (a + 1.0) * c),
                        a * ((a + 1.0) - (a - 1.0) * c - s),
                        (a + 1.0) + (a - 1.0) * c + s,
                        -2.0 * ((a - 1.0) + (a + 1.0) * c),
                        (a + 1.0) + (a - 1.0) * c - s);
    }

    static BiquadCoeffs highShelf (double sampleRate, double freqHz, double q, double gainDb) noexcept
    {
        const double a = std::pow (10.0, gainDb / 40.0);
        const double w0 = kTwoPi * limitFreq (sampleRate, freqHz) / sampleRate;
        const double c = std::cos (w0), alpha = std::sin (w0) / (2.0 * q), s = 2.0 * std::sqrt (a) * alpha;
        return fromRaw (a * ((a + 1.0) + (a - 1.0) * c + s),
                        -2.0 * a * ((a - 1.0) + (a + 1.0) * c),
                        a * ((a + 1.0) + (a - 1.0) * c - s),
                        (a + 1.0) - (a - 1.0) * c + s,
                        2.0 * ((a - 1.0) - (a + 1.0) * c),
                        (a + 1.0) - (a - 1.0) * c - s);
    }

    static BiquadCoeffs onePoleLowpass (double sampleRate, double freqHz) noexcept
    {
        const double k = std::tan (kPi * limitFreq (sampleRate, freqHz) / sampleRate);
        return { k / (1.0 + k), k / (1.0 + k), 0.0, (k - 1.0) / (k + 1.0), 0.0 };
    }

    static BiquadCoeffs onePoleHighpass (double sampleRate, double freqHz) noexcept
    {
        const double k = std::tan (kPi * limitFreq (sampleRate, freqHz) / sampleRate);
        return { 1.0 / (1.0 + k), -1.0 / (1.0 + k), 0.0, (k - 1.0) / (k + 1.0), 0.0 };
    }

    /** First-order all-pass with 90 degrees of phase shift at freqHz. */
    static BiquadCoeffs firstOrderAllpass (double sampleRate, double freqHz) noexcept
    {
        const double k = std::tan (kPi * limitFreq (sampleRate, freqHz) / sampleRate);
        const double a = (k - 1.0) / (k + 1.0);
        return { a, 1.0, 0.0, a, 0.0 };
    }
};

/** Transposed direct form II state for one channel. */
struct BiquadState
{
    double z1 = 0.0, z2 = 0.0;

    void reset() noexcept { z1 = z2 = 0.0; }

    double process (const BiquadCoeffs& c, double x) noexcept
    {
        const double y = c.b0 * x + z1;
        z1 = c.b1 * x - c.a1 * y + z2;
        z2 = c.b2 * x - c.a2 * y;
        return y;
    }
};

//======================================================================================
/** Integer-sample delay line. prepare() allocates; everything else is real-time safe. */
template <typename T>
class DelayLine
{
public:
    void prepare (int maxDelaySamples)
    {
        int size = 1;
        while (size < maxDelaySamples + 1)
            size <<= 1;
        buffer.assign ((size_t) size, T {});
        mask = size - 1;
        writePos = 0;
        delay = std::min (delay, maxDelaySamples);
    }

    void reset() noexcept
    {
        std::fill (buffer.begin(), buffer.end(), T {});
        writePos = 0;
    }

    void setDelay (int samples) noexcept
    {
        assert (samples >= 0 && samples <= mask);
        delay = samples;
    }

    int getDelay() const noexcept { return delay; }

    T process (T x) noexcept
    {
        buffer[(size_t) writePos] = x;
        const T y = buffer[(size_t) ((writePos - delay) & mask)];
        writePos = (writePos + 1) & mask;
        return y;
    }

    void processBlock (T* io, int numSamples) noexcept
    {
        for (int i = 0; i < numSamples; ++i)
            io[i] = process (io[i]);
    }

private:
    std::vector<T> buffer { T {} };
    int mask = 0, writePos = 0, delay = 0;
};

} // namespace ejder
