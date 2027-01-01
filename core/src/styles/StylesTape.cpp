// Tape styles: Smooth Tape, Hot Tape, Worn Tape.
//
// One signal chain with three voicings:
//
//   drive -> pre-emphasis -> [modulation noise] -> [under-bias kink] -> [hysteresis] -> magnetisation curve
//         -> de-emphasis -> head bump -> gap loss -> [worn top end] -> [low cut]
//
// Pre-emphasis lifts the top before the curve and de-emphasis, its exact inverse, takes it out
// again: the small-signal response stays flat, but the high end reaches the curve several dB
// hotter than the rest and therefore compresses first - and the distortion it makes is turned
// down again on the way out. That is the "soft, silky" top of tape.

#include "ejder/Styles.h"

#include <cstdint>

namespace ejder::styles
{

namespace
{
struct TapeVoicing
{
    DriveGain drive;
    double emphasisZeroHz, emphasisPoleHz; // pre-emphasis: boost of pole / zero above the zero
    bool firmCurve;                        // tanh instead of the gentler w / sqrt (1 + w^2)
    float bias;                            // rest point on the curve: 0 = symmetric, > 0 adds even harmonics
    float kinkDepth, kinkWidth;            // under-biased tape: the gain dips by kinkDepth for |w| < kinkWidth
    float hysteresisWidth;                 // half width of the play operator, 0 = none
    float hysteresisAt0, hysteresisAt1;    // how far the loop opens
    double bumpHz;                         // head bump, 0 = none
    float bumpAt0, bumpAt1;                // amount of band-passed signal added (0.4 = +3 dB at the centre)
    double gapHz;                          // head gap loss: second-order low-pass
    double dullHz;                         // worn top end: one-pole low-pass, 0 = none
    float dullAt0, dullAt1;                // how much of the signal goes through it
    float grainAt0, grainAt1;              // modulation noise (RMS, as a fraction of the signal)
    float wobbleAt0, wobbleAt1;            // slow level instability (RMS, as a fraction of the signal)
    double lowCutHz;                       // 0 = none
};

// A well-kept machine: gentle curve, moderate levels, a touch of head bump when pushed.
constexpr TapeVoicing kSmoothTape {
    { -4.0f, 26.0f }, 2000.0, 5000.0, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    70.0, 0.0f, 0.2f, 21000.0, 0.0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0
};

// Into the red: firmer curve, more pre-emphasis (the top gives up early: rounded transients),
// a hysteresis loop that opens with the level, and a clear head bump.
constexpr TapeVoicing kHotTape {
    { -4.0f, 28.0f }, 1500.0, 5000.0, true, 0.0f, 0.0f, 0.0f, 0.4f, 0.3f, 0.9f,
    65.0, 0.1f, 0.5f, 16000.0, 0.0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0
};

// A tired cassette: bias off-centre and too low (even harmonics, and a gain dip around zero that
// makes quiet passages grainy), level that will not hold still, hiss riding on the signal, and
// a top end that falls further the harder it is pushed.
constexpr TapeVoicing kWornTape {
    { -8.0f, 34.0f }, 2000.0, 5000.0, false, 0.2f, 0.25f, 0.07f, 0.0f, 0.0f, 0.0f,
    0.0, 0.0f, 0.0f, 11000.0, 3200.0, 0.2f, 0.8f, 0.01f, 0.05f, 0.02f, 0.08f, 30.0
};

constexpr double kGrainHz = 3000.0; // bandwidth of the modulation noise
constexpr double kWobbleHz = 3.0;   // bandwidth of the level instability

/** onset: onsetOf (drive). The kink is a feature at a fixed, low level; inside the onset (Styles.h),
    where the kernel is handed a turned-down signal, it moves down with it and flattens out. */
float tapeKink (float w, const TapeVoicing& v, float onset) noexcept
{
    const float r = w / (v.kinkWidth * onset);
    return w * (1.0f - v.kinkDepth * onset / (1.0f + r * r));
}

float tapeCurve (float w, const TapeVoicing& v) noexcept
{
    if (v.firmCurve)
        return std::tanh (w);
    if (v.bias == 0.0f)
        return softSigmoid (w);
    const float s = 1.0f / std::sqrt (1.0f + v.bias * v.bias);
    return (softSigmoid (w + v.bias) - softSigmoid (v.bias)) / (s * s * s);
}

/** White noise in -1 .. +1 (xorshift32): deterministic, so a reset processor always repeats itself. */
struct NoiseSource
{
    uint32_t state = 1;

    float next() noexcept
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (float) (int32_t) state * (1.0f / 2147483648.0f);
    }
};

/** One-pole low-passed white noise with unit RMS, whatever the sample rate. */
struct SlowNoise
{
    double coeff = 1.0, norm = 1.0;

    void set (double sampleRate, double bandwidthHz) noexcept
    {
        coeff = 1.0 - std::exp (-kTwoPi * bandwidthHz / sampleRate);
        // Uniform white noise has a variance of 1/3; the one-pole keeps coeff / (2 - coeff) of it.
        norm = std::sqrt (3.0 * (2.0 - coeff) / coeff);
    }

    /** Multiplies out[i] by (1 + depth[i] * noise). */
    void modulate (NoiseSource& source, double& state, const float* depth, float* out, int numSamples) const noexcept
    {
        double y = state;
        for (int i = 0; i < numSamples; ++i)
        {
            y += coeff * ((double) source.next() - y);
            out[i] *= 1.0f + depth[i] * (float) (y * norm);
        }
        state = y; // never silent, so there is nothing to tidy
    }
};

//======================================================================================
class TapeKernel final : public Kernel
{
public:
    explicit TapeKernel (const TapeVoicing& voicingToUse) : voicing (voicingToUse) {}

    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        const double fs = rates.processing;
        emphasis = firstOrderShelf (fs, voicing.emphasisZeroHz, voicing.emphasisPoleHz);
        deEmphasis = inverseOf (emphasis);
        if (voicing.bumpHz > 0.0)
            bump = BiquadCoeffs::bandpass (fs, voicing.bumpHz, 0.9);
        gap = BiquadCoeffs::lowpass (fs, belowNyquist (fs, voicing.gapHz), 0.7071);
        if (voicing.dullHz > 0.0)
            dull = BiquadCoeffs::onePoleLowpass (fs, belowNyquist (fs, voicing.dullHz));
        if (voicing.lowCutHz > 0.0)
            lowCut = dcBlocker (fs, voicing.lowCutHz);
        grain.set (fs, kGrainHz);
        wobble.set (fs, kWobbleHz);
    }

    void reset() noexcept override
    {
        for (int ch = 0; ch < kMaxChannels; ++ch)
        {
            channels[ch] = {};
            channels[ch].grainSource.state = 0x9E3779B9u + 0x51ED270Bu * (uint32_t) ch;
        }
        wobbleSource.state = 0x2545F491u;
        wobbleState = 0.0;
    }

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const gain = chunk.control[0];
        float* const mixA = chunk.control[1]; // head bump, or the worn top end
        float* const mixB = chunk.control[2]; // hysteresis depth, or grain depth
        float* const level = chunk.control[3]; // the level wobble, shared by both channels
        float* const signal = chunk.scratch[0];
        float* const shaped = chunk.scratch[1];
        float* const work = chunk.scratch[2];

        voicing.drive.fill (chunk, gain);
        const bool hasBump = voicing.bumpHz > 0.0, hasDull = voicing.dullHz > 0.0;
        const bool hasNoise = voicing.grainAt1 > 0.0f, hasHysteresis = voicing.hysteresisWidth > 0.0f;

        if (hasBump)
            fillLinear (chunk, voicing.bumpAt0, voicing.bumpAt1, mixA);
        else if (hasDull)
            fillLinear (chunk, voicing.dullAt0, voicing.dullAt1, mixA);

        if (hasHysteresis)
            fillLinear (chunk, voicing.hysteresisAt0, voicing.hysteresisAt1, mixB);

        if (hasNoise)
        {
            // Both channels share the slow wobble (a tape that drags does so for both tracks); the
            // grain below is separate for each track.
            fillLinear (chunk, voicing.wobbleAt0, voicing.wobbleAt1, mixB);
            for (int i = 0; i < n; ++i)
                level[i] = 1.0f;
            wobble.modulate (wobbleSource, wobbleState, mixB, level, n);
            fillLinear (chunk, voicing.grainAt0, voicing.grainAt1, mixB);
        }

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], signal, n);
            runFilter (emphasis, state.emphasis, signal, signal, n);

            if (hasNoise)
            {
                grain.modulate (state.grainSource, state.grain, mixB, signal, n);
                for (int i = 0; i < n; ++i)
                    signal[i] *= level[i];
            }

            if (voicing.kinkDepth > 0.0f)
                for (int i = 0; i < n; ++i)
                    signal[i] = tapeKink (signal[i], voicing, (float) onsetOf (chunk.drive[i]));

            if (hasHysteresis)
                state.play = applyHysteresis (state.play, mixB, signal, n);

            shape (signal, shaped, n);
            chunk.meter (signal, shaped);

            runFilter (deEmphasis, state.deEmphasis, shaped, shaped, n);
            if (hasBump)
            {
                runFilter (bump, state.bump, shaped, work, n);
                for (int i = 0; i < n; ++i)
                    shaped[i] += mixA[i] * work[i];
            }
            runFilter (gap, state.gap, shaped, shaped, n);
            if (hasDull)
            {
                runFilter (dull, state.dull, shaped, work, n);
                for (int i = 0; i < n; ++i)
                    shaped[i] += mixA[i] * (work[i] - shaped[i]);
            }
            if (voicing.lowCutHz > 0.0)
                runFilter (lowCut, state.lowCut, shaped, shaped, n);

            std::copy (shaped, shaped + n, chunk.io[ch]);
        }
    }

private:
    /** Rate-independent hysteresis from a play (backlash) operator: p trails the signal by up to
        the operator's half width, so h = p - w is negative on the way up and positive on the way
        down. Feeding h back into the curve's input makes the output lag: an open loop. The
        weight w^2 / (1 + w^2) closes the loop around zero, where a real, biased tape is clean,
        and lets it open in the saturating region. Returns the new operator state. */
    float applyHysteresis (float play, const float* depth, float* signal, int n) const noexcept
    {
        const float width = voicing.hysteresisWidth;
        for (int i = 0; i < n; ++i)
        {
            const float w = signal[i];
            play = std::min (std::max (play, w - width), w + width);
            const float w2 = w * w;
            signal[i] = w + depth[i] * (play - w) * w2 / (1.0f + w2);
        }
        return std::abs (play) > 1.0e-15f ? play : 0.0f;
    }

    void shape (const float* in, float* out, int n) const noexcept
    {
        if (voicing.firmCurve)
        {
            tanhBlock (in, out, n);
        }
        else if (voicing.bias == 0.0f)
        {
            softSigmoidBlock (in, out, n);
        }
        else
        {
            const float b = voicing.bias, rest = softSigmoid (b);
            const float s = 1.0f / std::sqrt (1.0f + b * b), norm = 1.0f / (s * s * s);
            for (int i = 0; i < n; ++i)
                out[i] = (softSigmoid (in[i] + b) - rest) * norm;
        }
    }

    struct Channel
    {
        FilterMemory emphasis, deEmphasis, bump, gap, dull, lowCut;
        float play = 0.0f;
        NoiseSource grainSource;
        double grain = 0.0;
    };

    const TapeVoicing voicing;
    BiquadCoeffs emphasis, deEmphasis, bump, gap, dull, lowCut;
    SlowNoise grain, wobble;
    NoiseSource wobbleSource;
    double wobbleState = 0.0;
    Channel channels[kMaxChannels];
};

const TapeVoicing& voicingOf (Style style) noexcept
{
    switch (style)
    {
        case Style::SmoothTape: return kSmoothTape;
        case Style::HotTape:    return kHotTape;
        default:                return kWornTape;
    }
}
} // namespace

//======================================================================================
std::unique_ptr<Kernel> makeTapeKernel (Style style)
{
    return std::make_unique<TapeKernel> (voicingOf (style));
}

float transferTape (Style style, float drive, float x) noexcept
{
    const auto& v = voicingOf (style);
    float w = v.drive.at (drive) * x;
    if (v.kinkDepth > 0.0f)
        w = tapeKink (w, v, (float) onsetOf ((double) drive));
    return tapeCurve (w, v);
}

} // namespace ejder::styles
