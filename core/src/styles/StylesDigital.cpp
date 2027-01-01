// Digital styles: Bit Crush, Decimate.

#include "ejder/Styles.h"

#include <Accelerate/Accelerate.h>

namespace ejder::styles
{

namespace
{
//======================================================================================
// Bit Crush: the word length shrinks continuously from 10 bits to 3.25 as the drive rises, quickly
// at first: 8 bits at a tenth of the travel (audible on a -12 dBFS source), 5.5 at a third, 4 at
// two thirds. 3.25 bits is where a tone at -18 dBFS is still above the first step, so a quiet
// band is torn to pulses at the top of the knob, not silenced. Over the first eighth of the
// travel the quantised signal is blended in from the clean one (onsetOf, Styles.h).
//
// A word of b bits spans -1 .. +1 in steps of q = 2^(1 - b); b need not be an integer, so the
// step grows smoothly and a moving drive cannot click. The quantiser is mid-tread (zero stays
// zero: silence in, silence out) and saturates at full scale like fixed-point arithmetic; its
// staircase has slightly sloped risers (see quantise() in Styles.h).
//======================================================================================
constexpr double kCrushBitsAt0 = 10.0, kCrushBitsAt1 = 3.25;
constexpr double kCrushBitsRate = 3.0; // the word length approaches its final value like exp (-3 drive)
constexpr float kCrushRiser = 1.0f / 16.0f; // each riser takes an eighth of a step
constexpr double kLn2 = 0.6931471805599453;

/** Word length along the knob. */
double crushBits (double drive) noexcept
{
    const double end = std::exp (-kCrushBitsRate);
    return kCrushBitsAt1 + (kCrushBitsAt0 - kCrushBitsAt1) * (std::exp (-kCrushBitsRate * drive) - end) / (1.0 - end);
}

/** Quantiser steps per unit: 2^(bits - 1). */
float crushStepsPerUnit (double drive) noexcept
{
    return (float) std::exp (kLn2 * (crushBits (drive) - 1.0));
}

/** Fills out with the number of quantiser steps per unit for every sample of the chunk. */
void fillStepsPerUnit (const Chunk& chunk, float* out) noexcept
{
    const int n = chunk.numSamples;
    if (chunk.driveIsConstant)
    {
        const float steps = crushStepsPerUnit (chunk.drive[0]);
        vDSP_vfill (&steps, out, 1, (vDSP_Length) n);
        return;
    }
    double* const wide = chunk.wide;
    for (int i = 0; i < n; ++i)
        wide[i] = kLn2 * (crushBits (chunk.drive[i]) - 1.0);
    vvexp (wide, wide, &n);
    for (int i = 0; i < n; ++i)
        out[i] = (float) wide[i];
}

class BitCrushKernel final : public Kernel
{
public:
    void prepare (const Rates&, const BandRange&) noexcept override {}
    void reset() noexcept override {}

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const steps = chunk.control[0];
        float* const input = chunk.scratch[0];
        fillStepsPerUnit (chunk, steps);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            float* const io = chunk.io[ch];
            const float* const feedback = chunk.feedback[ch];
            for (int i = 0; i < n; ++i)
                input[i] = feedback != nullptr ? io[i] + feedback[i] : io[i];
            for (int i = 0; i < n; ++i)
                io[i] = quantise (input[i], steps[i], kCrushRiser);

            if (chunk.drive[0] < kOnsetEnd || chunk.drive[n - 1] < kOnsetEnd)
                for (int i = 0; i < n; ++i)
                    io[i] = input[i] + (float) onsetOf (chunk.drive[i]) * (io[i] - input[i]);

            chunk.meter (input, io);
        }
    }
};

//======================================================================================
// Decimate: a sample-and-hold running at a rate that falls from 28 kHz (or the host rate, if that
// is lower) to 250 Hz, with all the images and aliases that implies. The rate falls slowly at
// first and ever faster: 26 kHz at a tenth of the travel, 19 kHz at a third, 5.6 kHz at two
// thirds (for a 1 kHz tone the images then make up 0.5 %, 7 % and 32 % of the output), 250 Hz at
// the top. Over the first eighth of the travel the held signal is blended in from the clean one
// (onsetOf, Styles.h): the octave from 48 kHz down, which nobody hears, is not on the knob.
//
// The hold clock is defined in Hz, not in samples, and its ticks fall between the samples of the
// processing rate: the value captured at a tick is interpolated at the exact instant, and the
// output sample in which a tick falls is the average of the old and the new level over that
// sample's duration. The staircase is therefore the same at every oversampling factor (and the
// same knob position gives the same rate at every host sample rate), and it depends continuously
// on the clock, so a moving drive glides instead of jittering.
// A side effect of observing the staircase through a one-sample window: the output is one
// processing-rate sample late, even at drive 0.
//
// A tone at a multiple of the hold rate aliases to 0 Hz, and whatever lands near such a multiple
// to a few Hz, so the hold is followed by a second-order high-pass at 14 Hz (-0.2 dB at 30 Hz).
//
// Heat: the deviation of the held signal from its input says little here (it mostly measures the
// hold's delay), so the meter is told how far down the knob's rate range the clock has come
// instead: 0 while the hold is no slower than the host rate, 1 at 250 Hz, whenever there is signal.
//======================================================================================
constexpr double kDecimateTopHz = 28000.0;
constexpr double kDecimateBottomHz = 250.0;
constexpr double kDecimateLowCutHz = 14.0;
constexpr double kDecimateLinearShare = 0.138; // octaves below the top rate = span * (share * drive + (1 - share) * drive^3)

/** How far the hold rate has fallen along the knob, 0 .. 1 on a logarithmic frequency axis. */
double decimateTravel (double drive) noexcept
{
    return drive * (kDecimateLinearShare + (1.0 - kDecimateLinearShare) * drive * drive);
}

class DecimateKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        processingRate = rates.processing;
        topRate = std::min (kDecimateTopHz, rates.base);
        lowCut = BiquadCoeffs::highpass (rates.processing, kDecimateLowCutHz, 0.7071);
    }

    void reset() noexcept override
    {
        for (auto& c : channels)
            c = {};
    }

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        double* const increment = chunk.wide; // clock ticks per sample, at most 1
        float* const input = chunk.scratch[0];
        float* const blend = chunk.control[0];
        fillIncrement (chunk, increment);

        for (int i = 0; i < n; ++i)
            blend[i] = (float) onsetOf (chunk.drive[i]);

        // Heat h = how far the hold rate has fallen from the top rate towards the bottom rate, on a
        // logarithmic scale; the meter maps a deviation-to-signal ratio of 10^(5 (h - 1)) to exactly h.
        const double holdRate = increment[0] * processingRate;
        const double travelled = clampTo (std::log (topRate / holdRate) / std::log (topRate / kDecimateBottomHz), 0.0, 1.0);
        const double deviationPerSignal = std::pow (10.0, 5.0 * (travelled - 1.0));

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            float* const io = chunk.io[ch];
            const float* const feedback = chunk.feedback[ch];
            for (int i = 0; i < n; ++i)
                input[i] = feedback != nullptr ? io[i] + feedback[i] : io[i];

            double phase = state.phase;
            float held = state.held, previous = state.previous;
            for (int i = 0; i < n; ++i)
            {
                const float x = input[i];
                const double inc = increment[i];
                const double advanced = phase + inc;
                const bool tick = advanced >= 1.0;
                // The tick falls a fraction tau of the way from the previous sample to this one.
                const float tau = (float) ((1.0 - phase) / inc);
                const float captured = previous + tau * (x - previous);
                const float stair = tick ? captured + tau * (held - captured) : held;
                io[i] = previous + blend[i] * (stair - previous); // the staircase is one sample late: so is the clean signal
                held = tick ? captured : held;
                phase = tick ? advanced - 1.0 : advanced;
                previous = x;
            }
            state.phase = phase;
            state.held = std::abs (held) > 1.0e-15f ? held : 0.0f;
            state.previous = previous;

            chunk.meterAs (input, deviationPerSignal);
            runFilter (lowCut, state.lowCut, io, io, n);
        }
    }

private:
    void fillIncrement (const Chunk& chunk, double* out) const noexcept
    {
        // The clock is integrated sample by sample, so an error in the increments accumulates:
        // everything here stays in double precision.
        const int n = chunk.numSamples;
        const double top = kDecimateTopHz / processingRate, lnSpan = std::log (kDecimateBottomHz / kDecimateTopHz);
        const double ceiling = topRate / processingRate;

        if (chunk.driveIsConstant)
        {
            const double inc = std::min (ceiling, top * std::exp (lnSpan * decimateTravel (chunk.drive[0])));

            for (int i = 0; i < n; ++i)
                out[i] = inc;

            return;
        }

        for (int i = 0; i < n; ++i)
            out[i] = lnSpan * decimateTravel (chunk.drive[i]);
        vvexp (out, out, &n);
        for (int i = 0; i < n; ++i)
            out[i] = std::min (top * out[i], ceiling);
    }

    struct Channel
    {
        double phase = 0.0;
        float held = 0.0f, previous = 0.0f;
        FilterMemory lowCut;
    };

    double processingRate = 48000.0, topRate = 48000.0;
    BiquadCoeffs lowCut;
    Channel channels[kMaxChannels];
};
} // namespace

//======================================================================================
std::unique_ptr<Kernel> makeDigitalKernel (Style style)
{
    if (style == Style::BitCrush)
        return std::make_unique<BitCrushKernel>();
    return std::make_unique<DecimateKernel>();
}

float transferDigital (Style style, float drive, float x) noexcept
{
    if (style == Style::BitCrush)
        return x + (float) onsetOf ((double) drive) * (quantise (x, crushStepsPerUnit (drive), kCrushRiser) - x);
    return x; // a hold has no static curve
}

} // namespace ejder::styles
