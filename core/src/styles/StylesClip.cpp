// Clip styles: Soft Clip, Hard Clip, Diode, Fuzz.

#include "ejder/Styles.h"

#include <Accelerate/Accelerate.h>

namespace ejder::styles
{

namespace
{
//======================================================================================
// Soft Clip: exactly linear up to half the ceiling, then a cubic knee that lands on the ceiling
// with zero slope. Whatever stays below the threshold is not touched at all, which is what makes
// it the most transparent way to shave peaks; the knee starts with zero curvature, so the
// harmonics it adds fall off quickly.
//======================================================================================
// The gain starts at +7.5 dB: a -12 dBFS tone meets the threshold just below a tenth of the travel.
constexpr DriveGain kSoftClipDrive { 7.5f, 30.0f, -2.0f };
constexpr float kSoftClipThreshold = 0.5f;
constexpr float kSoftClipKnee = 1.5f * (1.0f - kSoftClipThreshold); // knee z - z^3/3 rises 2/3 of its width

float softClipCurve (float u) noexcept
{
    const float a = std::abs (u);
    const float z = std::min (std::max ((a - kSoftClipThreshold) * (1.0f / kSoftClipKnee), 0.0f), 1.0f);
    return std::copysign (std::min (a, kSoftClipThreshold) + kSoftClipKnee * (z - z * z * z * (1.0f / 3.0f)), u);
}

void softClipBlock (const float* in, float* out, int numSamples) noexcept
{
    for (int i = 0; i < numSamples; ++i)
        out[i] = softClipCurve (in[i]);
}

//======================================================================================
// Hard Clip: flat tops. From 60 % of the travel on the corner is rounded over +/-0.08 only, enough
// to make the slope continuous (the harmonics then fall 6 dB/oct faster far up, which is where
// aliasing comes from) without softening the sound. Below that the knee is wider (KneeLaw), and
// the gain starts at +8 dB, so the clipper is reached early and gradually instead of not at all
// for a third of the knob and all at once after it.
//======================================================================================
constexpr DriveGain kHardClipDrive { 8.0f, 30.0f, -2.7f };
constexpr KneeLaw kHardClipKnee { 0.45f, 0.08f, 0.6f };

float hardClipCurve (float u, float knee) noexcept
{
    return kneeClip (u, -1.0f, 1.0f, knee);
}

void hardClipBlock (const float* in, const float* knee, float* out, int numSamples) noexcept
{
    for (int i = 0; i < numSamples; ++i)
        out[i] = hardClipCurve (in[i], knee[i]);
}

//======================================================================================
// Diode: the clipping stage of an overdrive pedal.
//
// The stage's gain is 1 + G: the clean signal passes at unity, and next to it runs a gain path
// G whose low end is cut before it is amplified and clipped by two different diode strings (two
// diodes one way, one the other), and whose top is rolled off afterwards. The lows therefore stay
// clean and tight under the distortion, the two unequal thresholds give even as well as odd
// harmonics. G is faded in with the onset (onsetOf, Styles.h), so towards drive 0 nothing is added
// at all.
//
// The clipper is  D (v) = v - a+ softplus ((v - L+) / a+) + a- softplus ((-v - L-) / a-)  (softplus (z) =
// ln (1 + e^z)): a hard limit at +L+ / -L- whose knee is exponential, like the diode equation -
// effectively clean below the knee, quickly flat above it.
//======================================================================================
constexpr DriveGain kDiodeDrive { -1.0f, 30.0f, -2.0f }; // G
constexpr float kDiodeLimitHigh = 1.0f, kDiodeKneeHigh = 0.16f; // two diodes in series
constexpr float kDiodeLimitLow = 0.55f, kDiodeKneeLow = 0.09f;  // a single diode
constexpr double kDiodeBassCutHz = 180.0;
constexpr double kDiodeToneHz = 6000.0;

constexpr float kDiodeExpLimit = 30.0f; // exp (30) is 1e13: far beyond where the knee has become a straight line

/** One side of the clipper, relative to its value at rest:
        knee * (softplus ((w * knee - limit) / knee) - softplus (-limit / knee))  =  knee * log1p (s * expm1 (w)),
    with s = 1 / (1 + exp (limit / knee)) and w = v / knee. This form is exactly 0 at w = 0 and
    keeps full precision around it, where the direct difference of two softplus values would
    leave the rounding error of terms a thousand times larger. Beyond w = 30 the argument of
    expm1 is held and the remainder added linearly, which is what log1p (s * expm1 (w)) has turned
    into by then. */
struct DiodeSide
{
    float limit, knee;

    float restConduction() const noexcept { return 1.0f / (1.0f + std::exp (limit / knee)); }

    float operator() (float v) const noexcept
    {
        const float w = v / knee, held = std::min (w, kDiodeExpLimit);
        return knee * (std::log1p (restConduction() * std::expm1 (held)) + (w - held));
    }

    /** out = this side's excess for sign * in. */
    void run (const float* in, float sign, float* out, float* work, int n) const noexcept
    {
        const float scale = sign / knee, s = restConduction();
        for (int i = 0; i < n; ++i)
        {
            const float w = in[i] * scale;
            out[i] = std::min (w, kDiodeExpLimit);
            work[i] = w - out[i];
        }
        vvexpm1f (out, out, &n);
        for (int i = 0; i < n; ++i)
            out[i] *= s;
        vvlog1pf (out, out, &n);
        for (int i = 0; i < n; ++i)
            out[i] = knee * (out[i] + work[i]);
    }
};

constexpr DiodeSide kDiodeHigh { kDiodeLimitHigh, kDiodeKneeHigh };
constexpr DiodeSide kDiodeLow { kDiodeLimitLow, kDiodeKneeLow };

/** The clipper, shifted so that D (0) = 0 (the two knees do not quite cancel at zero otherwise). */
float diodeCurve (float v) noexcept
{
    return v - kDiodeHigh (v) + kDiodeLow (-v);
}

class DiodeKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        bassCut = BiquadCoeffs::onePoleHighpass (rates.processing, kDiodeBassCutHz);
        tone = BiquadCoeffs::onePoleLowpass (rates.processing, belowNyquist (rates.processing, kDiodeToneHz));
        dc = dcBlocker (rates.processing);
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
        float* const driven = chunk.scratch[0];
        float* const shaped = chunk.scratch[1];
        float* const high = chunk.scratch[2];
        float* const low = chunk.scratch[3];
        float* const work = chunk.scratch[4];
        float* const added = chunk.control[1];
        kDiodeDrive.fill (chunk, gain);

        for (int i = 0; i < n; ++i)
            added[i] = (float) onsetOf (chunk.drive[i]); // how much of the gain path is added to the clean signal

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            float* const io = chunk.io[ch];

            runFilter (bassCut, state.bassCut, io, driven, n);
            applyDrive (driven, gain, chunk.feedback[ch], driven, n);

            kDiodeHigh.run (driven, 1.0f, high, work, n);
            kDiodeLow.run (driven, -1.0f, low, work, n);
            for (int i = 0; i < n; ++i)
                shaped[i] = driven[i] - high[i] + low[i];
            chunk.meter (driven, shaped);

            runFilter (dc, state.dc, shaped, shaped, n);
            runFilter (tone, state.tone, shaped, shaped, n);
            for (int i = 0; i < n; ++i)
                io[i] += added[i] * shaped[i];
        }
    }

private:
    struct Channel
    {
        FilterMemory bassCut, tone, dc;
    };

    BiquadCoeffs bassCut, tone, dc;
    Channel channels[kMaxChannels];
};

//======================================================================================
// Fuzz: a transistor stage starved of bias.
//
// The device curve is tanh on the conducting side (limit 1) and a smaller tanh on the other (the
// "short side"): asymmetric. Its rest point does not sit at the origin but down on the short side,
// at -theta, where the curve flattens: a quiet signal finds less gain and is gated, a loud one
// breaks through into the conducting side and comes out as a train of one-sided pulses - the
// splat. theta has a fixed part (the starved bias) and a part that follows the signal's envelope
// (the coupling capacitor charging up on peaks), so the harder a note is hit the further the stage
// is pushed off-centre, and as the note dies it falls back under the threshold and cuts off.
//
// The knob raises the gain AND starves the stage, the latter with the cube of the drive: at the
// bottom the stage is properly biased (a symmetric tanh at the origin: mild overdrive), in the
// middle it is lopsided, and at the top the short side has shrunk to 0.1, the rest point lies four
// of its knees deep and the envelope pushes it most of the way to the peaks, so that only their
// tips conduct. The pulses therefore get narrower all the way up and the distortion never stops
// rising. (With a fixed starvation, as first voiced, a hard-driven stage ended as a plain square
// wave: 65 % THD a third of the way up, 44 % at the top.)
//======================================================================================
constexpr DriveGain kFuzzDrive { -2.0f, 38.0f, -6.0f };
constexpr float kFuzzShortSideAt1 = 0.1f; // limit of the saturated side at full drive (1 = symmetric, at drive 0)
constexpr float kFuzzRestBiasAt1 = 0.4f;  // theta at rest, at full drive (0 at drive 0)
constexpr float kFuzzStarveAt1 = 0.8f;    // theta = rest + starve * envelope, at full drive (0 at drive 0)
constexpr double kFuzzToneHz = 6500.0;
constexpr double kFuzzLowCutHz = 10.0; // a DC blocker like the other styles' (20 Hz took 1.5 dB off a 30 Hz tone)

/** How far the stage is starved: 0 .. 1 with the cube of the drive. */
float fuzzStarvation (double drive) noexcept
{
    return (float) (drive * drive * drive);
}

float fuzzShortSide (float starvation) noexcept
{
    return 1.0f + (kFuzzShortSideAt1 - 1.0f) * starvation;
}

float fuzzCurve (float w, float shortSide) noexcept
{
    const float side = w >= 0.0f ? 1.0f : shortSide;
    return side * std::tanh (w / side);
}

class FuzzKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        follower.set (rates.processing, 0.003, 0.060);
        tone = BiquadCoeffs::onePoleLowpass (rates.processing, belowNyquist (rates.processing, kFuzzToneHz));
        dc = dcBlocker (rates.processing, kFuzzLowCutHz);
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
        float* const driven = chunk.scratch[0];
        float* const theta = chunk.scratch[1];
        float* const shaped = chunk.scratch[2];
        float* const rest = chunk.scratch[3];
        float* const restBias = chunk.control[1];
        float* const starve = chunk.control[2];
        float* const side = chunk.control[3];
        kFuzzDrive.fill (chunk, gain);

        for (int i = 0; i < n; ++i)
        {
            const float starvation = fuzzStarvation (chunk.drive[i]);
            restBias[i] = kFuzzRestBiasAt1 * starvation;
            starve[i] = kFuzzStarveAt1 * starvation;
            side[i] = fuzzShortSide (starvation);
        }

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], driven, n);

            follower.run (state.envelope, driven, theta, n);
            for (int i = 0; i < n; ++i)
            {
                theta[i] = restBias[i] + starve[i] * theta[i];
                const float w = driven[i] - theta[i];
                shaped[i] = w >= 0.0f ? w : w / side[i];
                rest[i] = theta[i] / side[i];
            }
            vvtanhf (shaped, shaped, &n);
            vvtanhf (rest, rest, &n);
            // y = F (u - theta) - F (-theta): centred on the rest point, so a moving theta does not
            // thump. On the short side both terms carry the same factor; written as one product
            // their difference is exactly 0 for u = 0, so silence stays silence.
            for (int i = 0; i < n; ++i)
                shaped[i] = driven[i] - theta[i] >= 0.0f ? shaped[i] + side[i] * rest[i]
                                                         : side[i] * (shaped[i] + rest[i]);
            chunk.meter (driven, shaped);

            runFilter (dc, state.dc, shaped, shaped, n);
            runFilter (tone, state.tone, shaped, chunk.io[ch], n);
        }
    }

private:
    struct Channel
    {
        double envelope = 0.0;
        FilterMemory dc, tone;
    };

    Follower follower;
    BiquadCoeffs dc, tone;
    Channel channels[kMaxChannels];
};
} // namespace

//======================================================================================
std::unique_ptr<Kernel> makeClipKernel (Style style)
{
    switch (style)
    {
        case Style::SoftClip: return makeMemorylessKernel (kSoftClipDrive, softClipBlock);
        case Style::HardClip: return makeMemorylessKernel (kHardClipDrive, kHardClipKnee, hardClipBlock);
        case Style::Diode:    return std::make_unique<DiodeKernel>();
        default:              return std::make_unique<FuzzKernel>();
    }
}

float transferClip (Style style, float drive, float x) noexcept
{
    switch (style)
    {
        case Style::SoftClip: return softClipCurve (kSoftClipDrive.at (drive) * x);
        case Style::HardClip: return hardClipCurve (kHardClipDrive.at (drive) * x, kHardClipKnee.at (drive));
        case Style::Diode:    return x + (float) onsetOf ((double) drive) * diodeCurve (kDiodeDrive.at (drive) * x);
        default:
        {
            const float starvation = fuzzStarvation ((double) drive), side = fuzzShortSide (starvation);
            const float theta = kFuzzRestBiasAt1 * starvation;
            return fuzzCurve (kFuzzDrive.at (drive) * x - theta, side) - fuzzCurve (-theta, side);
        }
    }
}

} // namespace ejder::styles
