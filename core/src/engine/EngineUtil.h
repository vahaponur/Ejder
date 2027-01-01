#pragma once

// Private building blocks of the engine module: the control-rate ramp that every smoothed value
// of the engine is made of, the block operations that apply such ramps to audio, and a small
// block-wise delay line. Header-only; nothing here allocates outside prepare().
//
// THE CONTROL BLOCK
//   The engine cuts the stream into control blocks of kControlBlock base-rate samples, counted
//   from an absolute sample counter (never from host block boundaries). At the start of each one
//   ("tick") every smoothed value decides where it will be at the end of the block; inside the
//   block it moves there on a straight line, sample by sample. A host block boundary that falls
//   inside a control block only splits the line in two: the value of sample k of the block is
//   always computed from k itself, so the audio does not depend on the host's block sizes.

#include "ejder/Basics.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace ejder::engine
{

inline constexpr int kControlBlock = 32;
inline constexpr int kMaxChannels = 2;
inline constexpr int kMaxFactor = 8;
inline constexpr int kMaxHighBlock = kControlBlock * kMaxFactor; // one control block at 8x

// Time constant of the parameter smoothing (gains, mix, drive, level / pan / width) while the
// parameter is NOT a modulation target: what arrives is the knob or the host's automation, in
// steps of a whole host block, and the one-pole turns the staircase into a curve.
inline constexpr double kSmoothingSeconds = 0.005;

// A parameter that IS a modulation target is treated differently (see ModFollower): its value
// arrives 1500 times a second as a curve that is already smooth, except where a square, saw or
// sample-and-hold LFO jumps. The one-pole above would take 4 dB off the depth of a 40 Hz LFO.
inline constexpr double kFollowSlewSeconds = 0.006;   // a jump across the parameter's whole range becomes a ramp of this length
inline constexpr double kFollowSmoothSeconds = 0.0015; // one-pole behind the ramp: rounds its corners (-0.6 dB at 40 Hz)

//======================================================================================
/** A value that is steered at control rate and interpolated per sample (see above).
    Two ways of moving towards the target are offered per tick: an exponential approach for
    parameters (gains, mix, drive), and a constant-rate fade for switches (0 <-> 1). */
struct ControlRamp
{
    double start = 0.0, end = 0.0; // value at the first sample of this control block / of the next one
    double target = 0.0;

    void snap (double v) noexcept { start = end = target = v; }
    void snapToTarget() noexcept { start = end = target; }

    /** One-pole smoothing: covers the fraction `coeff` of the remaining distance per tick, and
        lands exactly on the target once the rest is below -140 dB of unity, so that a settled
        value is a constant again and the cheap code paths apply. */
    void tickSmooth (double coeff) noexcept
    {
        start = end;
        const double distance = target - end;
        end = std::abs (distance) > 1.0e-7 ? end + coeff * distance : target;
    }

    /** Linear fade: moves by at most `step` per tick and lands exactly on the target. */
    void tickLinear (double step) noexcept
    {
        start = end;
        const double distance = target - end;
        end = std::abs (distance) <= step ? target : end + (distance > 0.0 ? step : -step);
    }

    /** No movement inside the current control block. */
    bool isConstant() const noexcept { return start == end; }

    /** Constant at v for the whole control block. */
    bool isAt (double v) const noexcept { return start == v && end == v; }

    /** Value at sample k (0 .. kControlBlock) of the control block. */
    double at (int k) const noexcept { return start + (end - start) * ((double) k * (1.0 / kControlBlock)); }
};

/** 1 - exp (-controlBlock / (rate * seconds)): the tickSmooth() coefficient of a time constant. */
inline double smoothingCoeff (double sampleRate, double seconds) noexcept
{
    return 1.0 - std::exp (-(double) kControlBlock / (sampleRate * seconds));
}

/** The tickLinear() step of a fade that takes `seconds` from 0 to 1. */
inline double fadeStep (double sampleRate, double seconds) noexcept
{
    return std::min (1.0, (double) kControlBlock / (sampleRate * seconds));
}

/** Smoothing of a parameter under modulation, one step per control tick: a slew limiter followed
    by a short one-pole.
    The slew limit is the parameter's whole range in kFollowSlewSeconds, 167 ranges per second.
    A sine LFO at 40 Hz that sweeps the whole range (depth 0.5: at most pi 40 = 126 ranges per
    second) stays below it and passes untouched; a jump is turned into a straight ramp, a few
    milliseconds long for a big one, like the engine's other fades. The one-pole takes the
    corners off the ramps and off the control-rate polygon. Its 1.5 ms cost a 40 Hz LFO 0.6 dB
    of depth. */
struct ModFollower
{
    double slewed = 0.0, value = 0.0;

    void snap (double v) noexcept { slewed = value = v; }

    double next (double target, double maxStep, double coeff) noexcept
    {
        slewed += clampTo (target - slewed, -maxStep, maxStep);
        const double distance = slewed - value;
        value = std::abs (distance) > 1.0e-7 ? value + coeff * distance : slewed;
        return value;
    }
};

/** The two per-tick constants of ModFollower at a sample rate. */
struct FollowRate
{
    double step = 1.0;  // fraction of the range per tick
    double coeff = 1.0;

    static FollowRate at (double sampleRate) noexcept
    {
        return { std::min (1.0, (double) kControlBlock / (sampleRate * kFollowSlewSeconds)), smoothingCoeff (sampleRate, kFollowSmoothSeconds) };
    }
};

/** One control tick of a ramp whose target is in the ramp's own units and spans `range`. */
inline void tickParameter (ControlRamp& ramp, ModFollower& follower, bool modulated, double smoothCoeff, const FollowRate& rate, double range) noexcept
{
    if (! modulated)
    {
        ramp.tickSmooth (smoothCoeff);
        follower.snap (ramp.end); // ready to take over from here
        return;
    }
    ramp.start = ramp.end;
    ramp.end = follower.next (ramp.target, range * rate.step, rate.coeff);
}

//======================================================================================
// Block operations. x covers samples k0 .. k0 + n - 1 of the current control block. Each has a
// branch for a constant ramp that leaves the audio untouched (bit for bit) at the neutral value.

/** x *= g */
inline void applyGain (float* x, int n, const ControlRamp& g, int k0) noexcept
{
    if (g.isConstant())
    {
        const float gain = (float) g.end;
        if (gain != 1.0f)
            for (int i = 0; i < n; ++i)
                x[i] *= gain;
        return;
    }

    const double slope = (g.end - g.start) * (1.0 / kControlBlock);
    for (int i = 0; i < n; ++i)
        x[i] *= (float) (g.start + slope * (double) (k0 + i));
}

/** x += f * (to - x): f = 0 leaves x alone, f = 1 replaces it by `to`. */
inline void fadeTowards (float* x, const float* to, int n, const ControlRamp& f, int k0) noexcept
{
    if (f.isConstant())
    {
        const float amount = (float) f.end;
        if (amount == 1.0f)
            std::memcpy (x, to, (size_t) n * sizeof (float));
        else if (amount != 0.0f)
            for (int i = 0; i < n; ++i)
                x[i] += amount * (to[i] - x[i]);
        return;
    }

    const double slope = (f.end - f.start) * (1.0 / kControlBlock);
    for (int i = 0; i < n; ++i)
        x[i] += (float) (f.start + slope * (double) (k0 + i)) * (to[i] - x[i]);
}

/** x = from + f * (x - from): f = 1 leaves x alone, f = 0 replaces it by `from`. */
inline void fadeFrom (float* x, const float* from, int n, const ControlRamp& f, int k0) noexcept
{
    if (f.isConstant())
    {
        const float amount = (float) f.end;
        if (amount == 0.0f)
            std::memcpy (x, from, (size_t) n * sizeof (float));
        else if (amount != 1.0f)
            for (int i = 0; i < n; ++i)
                x[i] = from[i] + amount * (x[i] - from[i]);
        return;
    }

    const double slope = (f.end - f.start) * (1.0 / kControlBlock);
    for (int i = 0; i < n; ++i)
        x[i] = from[i] + (float) (f.start + slope * (double) (k0 + i)) * (x[i] - from[i]);
}

/** sum += g * x */
inline void accumulate (float* sum, const float* x, int n, const ControlRamp& g, int k0) noexcept
{
    if (g.isConstant())
    {
        const float gain = (float) g.end;
        if (gain == 1.0f)
            for (int i = 0; i < n; ++i)
                sum[i] += x[i];
        else if (gain != 0.0f)
            for (int i = 0; i < n; ++i)
                sum[i] += gain * x[i];
        return;
    }

    const double slope = (g.end - g.start) * (1.0 / kControlBlock);
    for (int i = 0; i < n; ++i)
        sum[i] += (float) (g.start + slope * (double) (k0 + i)) * x[i];
}

/** Largest magnitude of a buffer of finite samples. */
inline float peakOf (const float* x, int n) noexcept
{
    float peak = 0.0f;
    for (int i = 0; i < n; ++i)
        peak = std::max (peak, std::abs (x[i]));
    return peak;
}

//======================================================================================
/** Delay line that is written and read a block at a time (blocks of at most kControlBlock
    samples). The delay may change between calls; the history is kept. */
class BlockDelay
{
public:
    void prepare (int maxDelaySamples)
    {
        int size = 2 * kControlBlock;
        while (size < maxDelaySamples + kControlBlock + 1)
            size <<= 1;
        buffer.assign ((size_t) size, 0.0f);
        mask = size - 1;
        writePos = 0;
    }

    void clear() noexcept { std::fill (buffer.begin(), buffer.end(), 0.0f); }

    /** Stores n samples of `in` and writes to `out` the n samples that entered `delay` samples
        before them (delay 0: the same samples). in and out may be the same buffer. */
    void process (const float* in, float* out, int n, int delay) noexcept
    {
        const int size = mask + 1;
        const int toEnd = std::min (n, size - writePos);
        std::memcpy (buffer.data() + writePos, in, (size_t) toEnd * sizeof (float));
        std::memcpy (buffer.data(), in + toEnd, (size_t) (n - toEnd) * sizeof (float));

        const int readPos = (writePos - delay) & mask;
        const int fromEnd = std::min (n, size - readPos);
        std::memcpy (out, buffer.data() + readPos, (size_t) fromEnd * sizeof (float));
        std::memcpy (out + fromEnd, buffer.data(), (size_t) (n - fromEnd) * sizeof (float));

        writePos = (writePos + n) & mask;
    }

private:
    std::vector<float> buffer { 0.0f };
    int mask = 0, writePos = 0;
};

} // namespace ejder::engine
