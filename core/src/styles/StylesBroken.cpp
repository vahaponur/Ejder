// Broken styles: Sputter, Shred.

#include "ejder/Styles.h"

#include <Accelerate/Accelerate.h>

namespace ejder::styles
{

namespace
{
//======================================================================================
// Sputter: a circuit whose battery is dying.
//
//   dead zone   D (u) = u - theta tanh (u / theta): no gain at all around zero (crossover
//               distortion), slope 1 once |u| is well past theta. The zone is 1.6 times wider on
//               the negative side, so the result is lopsided as well.
//   gate        the signal's envelope has to stay above a threshold tied to theta, or the output
//               chokes: decays do not fade out, they break off.
//   supply      what is left clips softly at a low ceiling.
//
// The drive raises the level, but it widens the dead zone (and raises the gate with it) with the
// power 2.7 of the knob: narrow for most of the travel, then overtaking the signal, so that more
// and more of the wave falls into it. Zone and gate are thresholds on the signal as it arrives; inside
// the onset (Styles.h), where the kernel is handed a turned-down signal, they are turned down
// with it and once more, so that they too vanish towards drive 0.
//======================================================================================
constexpr DriveGain kSputterDrive { 0.0f, 14.0f };
constexpr float kSputterZoneAt0 = 0.003f, kSputterZoneAt1 = 0.66f; // theta
constexpr float kSputterLopsided = 1.6f;
constexpr float kSputterGateRatio = 2.5f;  // the gate is fully open at 2.5 theta and shut at 0.5 theta
constexpr float kSputterGateFloor = 0.5f;
constexpr float kSputterCeiling = 0.7f;

float sputterTheta (float drive) noexcept
{
    return kSputterZoneAt0 + (kSputterZoneAt1 - kSputterZoneAt0) * std::pow (drive, 2.7f);
}

float sputterZone (float u, float theta) noexcept
{
    const float width = u >= 0.0f ? theta : theta * kSputterLopsided;
    return u - width * std::tanh (u / width);
}

float sputterSupply (float v) noexcept
{
    return kSputterCeiling * softSigmoid (v * (1.0f / kSputterCeiling));
}

class SputterKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        follower.set (rates.processing, 0.002, 0.040);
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
        float* const theta = chunk.control[1];
        float* const driven = chunk.scratch[0];
        float* const envelope = chunk.scratch[1];
        float* const shaped = chunk.scratch[2];
        float* const width = chunk.scratch[3];
        kSputterDrive.fill (chunk, gain);
        for (int i = 0; i < n; ++i)
        {
            const float onset = (float) onsetOf (chunk.drive[i]);
            theta[i] = sputterTheta ((float) chunk.drive[i]) * onset * onset;
        }

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], driven, n);
            follower.run (state.envelope, driven, envelope, n);

            for (int i = 0; i < n; ++i)
            {
                width[i] = driven[i] >= 0.0f ? theta[i] : theta[i] * kSputterLopsided;
                shaped[i] = driven[i] / width[i];
            }
            vvtanhf (shaped, shaped, &n);

            constexpr float gateSpan = 1.0f / (kSputterGateRatio - kSputterGateFloor);
            for (int i = 0; i < n; ++i)
            {
                const float open = std::min (std::max ((envelope[i] / theta[i] - kSputterGateFloor) * gateSpan, 0.0f), 1.0f);
                const float gate = open * open * (3.0f - 2.0f * open); // smoothstep: no corner at either end
                shaped[i] = sputterSupply (gate * (driven[i] - width[i] * shaped[i]));
            }
            chunk.meter (driven, shaped);
            runFilter (dc, state.dc, shaped, chunk.io[ch], n);
        }
    }

private:
    struct Channel
    {
        double envelope = 0.0;
        FilterMemory dc;
    };

    Follower follower;
    BiquadCoeffs dc;
    Channel channels[kMaxChannels];
};

//======================================================================================
// Shred: three kinds of damage in series.
//
//   fold    the triangle wavefolder (reflect at +/-1)
//   clip    the folded wave is amplified, pushed off-centre and clipped at unequal limits
//           (then scaled back, so that small signals pass at unity)
//   crush   the result is quantised; the word length falls from 16 bits to 3 with the drive,
//           quickly at first
//======================================================================================
constexpr DriveGain kShredDrive { 3.0f, 24.0f, -4.5f };
constexpr float kShredClipGain = 1.5f, kShredClipOffset = 0.3f;
constexpr float kShredClipLow = -0.5f, kShredClipHigh = 1.0f;
constexpr KneeLaw kShredClipKnee { 0.35f, 0.05f, 0.5f }; // the clipper's corners harden along the first half of the knob
constexpr float kShredBitsAt0 = 16.0f, kShredBitsAt1 = 3.0f;
constexpr double kLn2 = 0.6931471805599453;
constexpr float kShredRiser = 1.0f / 8.0f; // wide risers: the quantiser sits behind a wavefolder with up to 24 dB of gain

/** The offset lies on the straight part of the clipper for every knee of kShredClipKnee, so it is what comes out at rest. */
float shredClip (float folded, float knee) noexcept
{
    return (kneeClip (kShredClipGain * folded + kShredClipOffset, kShredClipLow, kShredClipHigh, knee) - kShredClipOffset) * (1.0f / kShredClipGain);
}

/** Word length along the knob: 11 bits a quarter of the way up, 7.5 at half, 4 at 85 %. */
double shredBits (double drive) noexcept
{
    return (double) kShredBitsAt0 + (double) (kShredBitsAt1 - kShredBitsAt0) * drive * (1.6 - 0.6 * drive);
}

/** Quantiser steps per unit: 2^(bits - 1). */
float shredStepsPerUnit (double drive) noexcept
{
    return (float) std::exp (kLn2 * (shredBits (drive) - 1.0));
}

class ShredKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        dc = dcBlocker (rates.processing);
    }

    void reset() noexcept override
    {
        for (auto& m : memory)
            m.reset();
    }

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const gain = chunk.control[0];
        float* const steps = chunk.control[1];
        float* const knee = chunk.control[2];
        float* const driven = chunk.scratch[0];
        float* const shaped = chunk.scratch[1];
        kShredDrive.fill (chunk, gain);
        kShredClipKnee.fill (chunk, knee);

        if (chunk.driveIsConstant)
        {
            const float s = shredStepsPerUnit (chunk.drive[0]);
            vDSP_vfill (&s, steps, 1, (vDSP_Length) n);
        }
        else
        {
            double* const wide = chunk.wide;
            for (int i = 0; i < n; ++i)
                wide[i] = kLn2 * (shredBits (chunk.drive[i]) - 1.0);
            vvexp (wide, wide, &n);
            for (int i = 0; i < n; ++i)
                steps[i] = (float) wide[i];
        }

        // The quantiser's grid belongs to the signal as it arrives: inside the onset (Styles.h), where
        // the kernel is handed a turned-down signal, the steps shrink with it.
        if (chunk.drive[0] < kOnsetEnd || chunk.drive[n - 1] < kOnsetEnd)
            for (int i = 0; i < n; ++i)
                steps[i] = (float) ((double) steps[i] / onsetOf (chunk.drive[i]));

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], driven, n);
            for (int i = 0; i < n; ++i)
                shaped[i] = quantise (shredClip (triangleFold (driven[i]), knee[i]), steps[i], kShredRiser);
            chunk.meter (driven, shaped);
            runFilter (dc, memory[ch], shaped, chunk.io[ch], n);
        }
    }

private:
    BiquadCoeffs dc;
    FilterMemory memory[kMaxChannels];
};
} // namespace

//======================================================================================
std::unique_ptr<Kernel> makeBrokenKernel (Style style)
{
    if (style == Style::Sputter)
        return std::make_unique<SputterKernel>();
    return std::make_unique<ShredKernel>();
}

float transferBroken (Style style, float drive, float x) noexcept
{
    if (style == Style::Sputter)
    {
        const float onset = (float) onsetOf ((double) drive);
        return sputterSupply (sputterZone (kSputterDrive.at (drive) * x, sputterTheta (drive) * onset * onset)); // with the gate open
    }
    const float steps = (float) ((double) shredStepsPerUnit (drive) / onsetOf ((double) drive));
    return quantise (shredClip (triangleFold (kShredDrive.at (drive) * x), kShredClipKnee.at (drive)), steps, kShredRiser);
}

} // namespace ejder::styles
