// Fold styles: Foldback, Sine Fold, Rectify.

#include "ejder/Styles.h"

#include <Accelerate/Accelerate.h>

namespace ejder::styles
{

namespace
{
//======================================================================================
// Foldback: whatever exceeds the ceiling is reflected back down, and reflected again at the
// floor, as often as it takes - a triangle wave as a function of the input. The first fold dents
// the top of the wave (hollow: the fundamental loses level while odd harmonics appear); many
// folds turn a tone into a dense, clangorous spectrum. The corners are rounded so the slope is
// continuous: very slightly from 60 % of the travel on, more widely below (KneeLaw).
//
// How deep the wave folds is on the knob as well, not only in the level: what lies beyond the
// ceiling is  (1 - depth) * ceiling + depth * reflection,  with depth = drive^4. At the bottom of
// the knob the style therefore clips, softly; the dent in the top of the wave opens gradually
// through the middle, and the full reflection described above is reached at the top. A plain
// reflection has no such transition - it does nothing until the driven signal reaches the
// ceiling and is in full cry 6 dB later, wherever on the knob that happens to be for the
// programme at hand.
//======================================================================================
constexpr DriveGain kFoldbackDrive { 9.0f, 30.0f, -5.5f };
constexpr KneeLaw kFoldbackKnee { 0.45f, 0.08f, 0.6f };

float foldbackDepth (double drive) noexcept
{
    const double squared = drive * drive;
    return (float) (squared * squared);
}

/** The triangle with rounded corners: each is a parabola reaching knee to either side of it. */
float roundedFold (float u, float knee) noexcept
{
    const float triangle = triangleFold (u);
    const float intoCorner = std::max (std::abs (triangle) - (1.0f - knee), 0.0f);
    return triangle - std::copysign (intoCorner * intoCorner * (0.5f / knee), triangle);
}

float foldbackCurve (float u, float knee, float depth) noexcept
{
    // Up to the first corner's summit (|u| = 1) there is only one curve; beyond it the summit is held.
    const float held = roundedFold (std::min (std::max (u, -1.0f), 1.0f), knee);
    return held + depth * (roundedFold (u, knee) - held);
}

class FoldbackKernel final : public Kernel
{
public:
    void prepare (const Rates&, const BandRange&) noexcept override {}
    void reset() noexcept override {}

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const gain = chunk.control[0];
        float* const knee = chunk.control[1];
        float* const depth = chunk.control[2];
        float* const driven = chunk.scratch[0];
        kFoldbackDrive.fill (chunk, gain);
        kFoldbackKnee.fill (chunk, knee);

        for (int i = 0; i < n; ++i)
            depth[i] = foldbackDepth (chunk.drive[i]);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            float* const io = chunk.io[ch];
            applyDrive (io, gain, chunk.feedback[ch], driven, n);

            for (int i = 0; i < n; ++i)
                io[i] = foldbackCurve (driven[i], knee[i], depth[i]);

            chunk.meter (driven, io);
        }
    }
};

//======================================================================================
// Sine Fold: y = sin (u). For a sine input this is exactly phase modulation of a carrier at 0 Hz,
// sin (beta sin wt), whose harmonics are Bessel functions of the drive: smooth, bell-like,
// and each harmonic rises and falls in turn as the drive moves.
//======================================================================================
// A -12 dBFS tone reaches a modulation index of 4 at the top of the knob: just past the point
// (3.83) where its fundamental has vanished for the first time.
constexpr DriveGain kSineFoldDrive { -1.5f, 24.0f };

void sineFoldBlock (const float* in, float* out, int numSamples) noexcept
{
    vvsinf (out, in, &numSamples);
}

//======================================================================================
// Rectify: y = u + m (|u| - u). The negative half-wave is scaled by 1 - 2m: untouched at m = 0,
// gone at m = 0.5 (half-wave rectifier), mirrored at m = 1 (full wave, the octave up). The corner
// of |u| is rounded on a scale of -50 dBFS, |u| ~ sqrt (u^2 + e^2) - e. A second-order high-pass
// removes the DC the rectifier creates.
//======================================================================================
constexpr float kRectifyCorner = 0.003f;
constexpr double kRectifyLowCutHz = 14.0; // second order: -0.2 dB at 30 Hz (20 Hz cost 0.8 dB there)

/** How far the knob has blended towards the rectified signal: with its square, so slowly at first
    and all the way at the top. The distortion is 0.435 m / (1 - m) whatever the level:
    0.4 % at a tenth of the travel, 5 % at a third, 34 % at two thirds. */
float rectifyBlend (float drive) noexcept
{
    return drive * drive;
}

float rectifyCurve (float u, float blend) noexcept
{
    const float rectified = std::sqrt (u * u + kRectifyCorner * kRectifyCorner) - kRectifyCorner;
    return u + blend * (rectified - u);
}

class RectifyKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        lowCut = BiquadCoeffs::highpass (rates.processing, kRectifyLowCutHz, 0.7071);
    }

    void reset() noexcept override
    {
        for (auto& m : memory)
            m.reset();
    }

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const blend = chunk.control[0];
        float* const input = chunk.scratch[0];
        float* const shaped = chunk.scratch[1];
        for (int i = 0; i < n; ++i)
            blend[i] = rectifyBlend ((float) chunk.drive[i]);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            const float* const io = chunk.io[ch];
            const float* const feedback = chunk.feedback[ch];
            for (int i = 0; i < n; ++i)
                input[i] = feedback != nullptr ? io[i] + feedback[i] : io[i];

            for (int i = 0; i < n; ++i)
                shaped[i] = rectifyCurve (input[i], blend[i]);
            chunk.meter (input, shaped);
            runFilter (lowCut, memory[ch], shaped, chunk.io[ch], n);
        }
    }

private:
    BiquadCoeffs lowCut;
    FilterMemory memory[kMaxChannels];
};
} // namespace

//======================================================================================
std::unique_ptr<Kernel> makeFoldKernel (Style style)
{
    switch (style)
    {
        case Style::Foldback: return std::make_unique<FoldbackKernel>();
        case Style::SineFold: return makeMemorylessKernel (kSineFoldDrive, sineFoldBlock);
        default:              return std::make_unique<RectifyKernel>();
    }
}

float transferFold (Style style, float drive, float x) noexcept
{
    switch (style)
    {
        case Style::Foldback: return foldbackCurve (kFoldbackDrive.at (drive) * x, kFoldbackKnee.at (drive), foldbackDepth ((double) drive));
        case Style::SineFold: return std::sin (kSineFoldDrive.at (drive) * x);
        default:              return rectifyCurve (x, rectifyBlend (drive));
    }
}

} // namespace ejder::styles
