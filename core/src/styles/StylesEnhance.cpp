// Enhance styles: Exciter, Warmth.
//
// Both leave the signal itself untouched and add harmonics made from one part of the band:
//
//   y = x + amount * post ( R (drive * pre (x)) )
//
//   pre    Exciter: second-order high-pass - only the top of the band feeds the generator.
//          Warmth:  second-order low-pass  - only the bottom does.
//   R      a harmonic generator WITHOUT a linear term (see below): what it puts out is harmonics
//          only, so the level and phase of the original are not disturbed.
//   post   Exciter: the same high-pass again. It removes the DC and the difference tones that any
//                   even-order generator makes, which would otherwise land below the source.
//          Warmth:  a band-pass from half the corner to five times the corner: no DC or rumble,
//                   and only the low-order harmonics (2nd to about 5th) get through.
//
// "Top" and "bottom" are relative to the band the processor sits in (StyleProcessor::setBandRange):
// the corner lies 75 % (Exciter) or 30 % (Warmth) of the way up the band on a logarithmic
// frequency axis, which for a full-range band is 3.6 kHz and 160 Hz.

#include "ejder/Styles.h"

namespace ejder::styles
{

namespace
{
struct EnhanceVoicing
{
    DriveGain drive;       // gain into the generator
    DriveGain amount;      // level at which the harmonics are added (nearly the same at every drive setting, see below)
    bool top;              // true: the top of the band (Exciter); false: the bottom (Warmth)
    double position;       // corner = low * (high / low)^position
    double minHz, maxHz;   // limits for the corner
    float bias;            // asymmetry of the generator
};

// The amount is all but constant along the knob; the drive decides how much the generator makes.
// For a quiet source its output grows with the square of its input, so the harmonics rise by
// 48 dB over the knob's travel (from -20 dB to +28 dB relative to "source squared"); for a loud
// one the generator saturates and the harmonics stay where they are. They must never FALL as the
// knob is turned up: an amount that came down while the drive rose (-4 .. -18 dB, as this style
// was first voiced) took 12 dB off the harmonics of a full-scale source between half and full
// drive.
// amount * drive * |R'| stays below 1 (0.25 * 10 * 0.2 at full drive), so the static curve
// x + amount * R (drive * x) never turns back on itself (|R'| <= 0.2 for these bias values).
// For a loud source the harmonics have stopped growing by two thirds of the travel, and what is
// left of the generator's output turns from second harmonic to a square wave; measured against
// the source they then even fell a little towards the top (10.1 % -> 9.3 % for a -6 dBFS tone).
// The amount therefore rises over the knob, by 4 dB with the square of the drive (-12 + 4 d^2 dB):
// next to nothing below the middle, enough at the top to keep the harmonics rising at any level.
// amount * drive * |R'| still stays below 1 (0.4 * 10 * 0.2 at full drive).
constexpr EnhanceVoicing kExciter { { -4.0f, 20.0f }, { -12.0f, -8.0f, -1.0f }, true, 0.75, 200.0, 8000.0, 0.5f };
constexpr EnhanceVoicing kWarmth { { -4.0f, 20.0f }, { -12.0f, -8.0f, -1.0f }, false, 0.30, 40.0, 2000.0, 0.4f };

const EnhanceVoicing& voicingOf (Style style) noexcept
{
    return style == Style::Exciter ? kExciter : kWarmth;
}

/** Harmonic generator: a biased tanh minus its own linear part, the latter bounded by tanh as well:
        R (e) = tanh (e + b) - tanh (b) - sech^2 (b) tanh (e).
    R (0) = 0 and R'(0) = 0, so there is no fundamental in it at low level: its series starts
    with -tanh (b) sech^2 (b) e^2 (second harmonic), then the cubic term. It stays bounded for
    any input, where a plain "shaper minus input" would grow without limit.
    By the addition theorem of tanh, with t = tanh (b) and T = tanh (e), this is
        R (e) = -t (1 - t^2) T^2 / (1 + t T),
    which needs a single tanh and is exactly 0 for e = 0. */
float generatorFrom (float tanhOfInput, float tanhOfBias) noexcept
{
    return -tanhOfBias * (1.0f - tanhOfBias * tanhOfBias) * tanhOfInput * tanhOfInput / (1.0f + tanhOfBias * tanhOfInput);
}

float generator (float e, float bias) noexcept
{
    return generatorFrom (std::tanh (e), std::tanh (bias));
}

//======================================================================================
class EnhanceKernel final : public Kernel
{
public:
    explicit EnhanceKernel (const EnhanceVoicing& voicingToUse) : voicing (voicingToUse) {}

    bool usesBandRange() const noexcept override { return true; }

    void prepare (const Rates& rates, const BandRange& band) noexcept override
    {
        const double fs = rates.processing;
        const double low = std::max (band.lowHz, 10.0), high = std::max (band.highHz, low);
        const double corner = clampTo (low * std::pow (high / low, voicing.position), voicing.minHz,
                                       std::min (voicing.maxHz, 0.2 * fs));
        constexpr double butterworth = 0.7071067811865476;

        if (voicing.top)
        {
            pre = BiquadCoeffs::highpass (fs, corner, butterworth);
            postA = pre;
            postB = BiquadCoeffs {}; // identity
        }
        else
        {
            pre = BiquadCoeffs::lowpass (fs, corner, butterworth);
            postA = BiquadCoeffs::highpass (fs, 0.5 * corner, butterworth);
            postB = BiquadCoeffs::lowpass (fs, belowNyquist (fs, 5.0 * corner), butterworth);
        }
    }

    void reset() noexcept override
    {
        for (auto& c : channels)
            c = {};
    }

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const gain = chunk.control[0];
        float* const amount = chunk.control[1];
        float* const source = chunk.scratch[0];
        float* const harmonics = chunk.scratch[1];
        float* const dry = chunk.scratch[2];
        voicing.drive.fill (chunk, gain);
        voicing.amount.fill (chunk, amount);
        const float tanhOfBias = std::tanh (voicing.bias);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            float* const io = chunk.io[ch];
            std::copy (io, io + n, dry);

            runFilter (pre, state.pre, io, source, n);
            applyDrive (source, gain, chunk.feedback[ch], source, n);

            tanhBlock (source, harmonics, n);
            for (int i = 0; i < n; ++i)
                harmonics[i] = generatorFrom (harmonics[i], tanhOfBias);

            runFilter (postA, state.postA, harmonics, harmonics, n);
            if (! voicing.top)
                runFilter (postB, state.postB, harmonics, harmonics, n);

            for (int i = 0; i < n; ++i)
                io[i] = dry[i] + amount[i] * harmonics[i];
            chunk.meter (dry, io);
        }
    }

private:
    struct Channel
    {
        FilterMemory pre, postA, postB;
    };

    const EnhanceVoicing voicing;
    BiquadCoeffs pre, postA, postB;
    Channel channels[kMaxChannels];
};
} // namespace

//======================================================================================
std::unique_ptr<Kernel> makeEnhanceKernel (Style style)
{
    return std::make_unique<EnhanceKernel> (voicingOf (style));
}

float transferEnhance (Style style, float drive, float x) noexcept
{
    const auto& v = voicingOf (style);
    return x + v.amount.at (drive) * generator (v.drive.at (drive) * x, v.bias);
}

} // namespace ejder::styles
