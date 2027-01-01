// Tube styles: Soft Triode, Warm Pentode, Hot Stack.
//
// All three are built from two devices (see Styles.h):
//   valveStage  a single-ended stage working around a bias point on an asymmetric curve. The bias
//               puts the rest point on the curved part of the gentle (grid) side, which gives a true
//               quadratic term: second harmonic that grows in proportion to the level.
//   PushPull    two tanh halves in anti-phase: even harmonics cancel, compression is symmetric.

#include "ejder/Styles.h"

namespace ejder::styles
{

namespace
{
//======================================================================================
// Soft Triode: one stage, second harmonic dominant at every drive.
//
// At the rest bias of 0.5 the curve's third derivative is exactly zero (S''' = (12 b^2 - 3) /
// (1 + b^2)^3.5), so at low levels the distortion is second harmonic and almost nothing else.
// A fixed bias would lose that at high drive: a hard-driven stage flips between its two limits
// around u = -bias, which approaches a 50 % duty cycle - a square wave, odd harmonics only - as
// the level grows. So the bias follows the level (as a cathode-biased stage does when its average
// current rises): the switching point stays at a fixed fraction of the amplitude, the duty cycle
// stays near one third, and the second harmonic stays in front all the way up.
//======================================================================================
constexpr DriveGain kTriodeDrive { -16.0f, 18.0f };
constexpr float kTriodeRestBias = 0.5f;
constexpr float kTriodeBiasShift = 0.7f; // bias = rest + shift * mean |u|
constexpr double kTriodeTopHz = 20000.0; // plate / Miller capacitance: takes the edge off

class SoftTriodeKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        follower.set (rates.processing, 0.030, 0.120);
        dc = dcBlocker (rates.processing);
        top = BiquadCoeffs::onePoleLowpass (rates.processing, belowNyquist (rates.processing, kTriodeTopHz));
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
        float* const bias = chunk.scratch[1];
        float* const shaped = chunk.scratch[2];
        kTriodeDrive.fill (chunk, gain);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], driven, n);

            follower.run (state.envelope, driven, bias, n);
            for (int i = 0; i < n; ++i)
                bias[i] = kTriodeRestBias + kTriodeBiasShift * bias[i];

            valveStageBlock (driven, bias, kTriodeRestBias, shaped, n);
            chunk.meter (driven, shaped);

            runFilter (dc, state.dc, shaped, shaped, n);
            runFilter (top, state.top, shaped, chunk.io[ch], n);
        }
    }

private:
    struct Channel
    {
        double envelope = 0.0;
        FilterMemory dc, top;
    };

    Follower follower;
    BiquadCoeffs dc, top;
    Channel channels[kMaxChannels];
};

//======================================================================================
// Warm Pentode: a push-pull output stage.
//
// The pair is biased a little cooler than the point where its cubic term vanishes, so there is a
// wide, nearly clean region that runs into soft, symmetric (third-harmonic) compression; a slight
// mismatch between the halves leaves a trace of second harmonic. Three things make it "fuller and
// rounder":
//   - a low shelf lifts the bottom into the stage and the inverse shelf takes it out again, so the
//     lows are pushed harder than the rest while the small-signal response stays flat;
//   - supply sag: the envelope of the signal lowers the rails (by up to 3 dB), so sustained level
//     is squeezed more than the attack that started it;
//   - the output transformer's falling top end is blended in as the drive rises.
//======================================================================================
constexpr DriveGain kPentodeDrive { -3.0f, 28.0f };
constexpr PushPull kPentodePair { 0.55f, 0.08f };
constexpr double kPentodeShelfZeroHz = 300.0, kPentodeShelfPoleHz = 200.0; // +3.5 dB below about 250 Hz
constexpr float kPentodeSag = 0.3f;                                       // rails = 1 - sag * e / (1 + e), e = mean |u|
constexpr double kPentodeTopHz = 6000.0;
constexpr float kPentodeTopAt0 = 0.08f, kPentodeTopAt1 = 0.60f; // how much of the signal goes through the low-pass

class WarmPentodeKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        // (1 + s/wz) / (1 + s/wp) with zero above pole is a high cut with unity gain at DC; scaled
        // by zero / pole it becomes a low boost with unity gain at the top.
        const auto shelf = firstOrderShelf (rates.processing, kPentodeShelfZeroHz, kPentodeShelfPoleHz);
        lift = scaledBy (shelf, kPentodeShelfZeroHz / kPentodeShelfPoleHz);
        unlift = inverseOf (lift);
        follower.set (rates.processing, 0.015, 0.150);
        dc = dcBlocker (rates.processing);
        top = BiquadCoeffs::onePoleLowpass (rates.processing, belowNyquist (rates.processing, kPentodeTopHz));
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
        float* const topMix = chunk.control[1];
        float* const driven = chunk.scratch[0];
        float* const rails = chunk.scratch[1];
        float* const shaped = chunk.scratch[2];
        float* const work = chunk.scratch[3];
        kPentodeDrive.fill (chunk, gain);
        fillLinear (chunk, kPentodeTopAt0, kPentodeTopAt1, topMix);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], driven, n);
            runFilter (lift, state.lift, driven, driven, n);

            // y = rails * P (u / rails): the sagging supply lowers the ceiling and, seen from the
            // signal, raises the drive by the same factor.
            follower.run (state.envelope, driven, rails, n);
            for (int i = 0; i < n; ++i)
            {
                rails[i] = 1.0f - kPentodeSag * rails[i] / (1.0f + rails[i]);
                shaped[i] = driven[i] / rails[i];
            }
            kPentodePair.run (shaped, shaped, n);
            for (int i = 0; i < n; ++i)
                shaped[i] *= rails[i];
            chunk.meter (driven, shaped);

            runFilter (unlift, state.unlift, shaped, shaped, n);
            runFilter (dc, state.dc, shaped, shaped, n);
            runFilter (top, state.top, shaped, work, n);
            float* const out = chunk.io[ch];
            for (int i = 0; i < n; ++i)
                out[i] = shaped[i] + topMix[i] * (work[i] - shaped[i]);
        }
    }

private:
    struct Channel
    {
        double envelope = 0.0;
        FilterMemory lift, unlift, dc, top;
    };

    Follower follower;
    BiquadCoeffs lift, unlift, dc, top;
    Channel channels[kMaxChannels];
};

//======================================================================================
// Hot Stack: three triode stages in a row.
//
// Each stage inverts, so the asymmetry alternates from stage to stage and the result is dense in
// both even and odd harmonics. Between the stages the signal is amplified and its top is rolled
// off a little, so each stage clips a rounder wave than the one before produced. The second stage
// works on shelved-down lows (the shelf is undone in front of the third stage, so the small-signal
// response stays flat): the bottom passes the middle of the stack with less distortion than the
// rest and stays tight instead of turning to mud. The second and third stage shift their bias with
// the level they see ("sag"), which keeps the duty cycle moving with the playing dynamics. Behind
// the last stage the top end is rolled off further the more the stack is driven: thick, not fizzy.
//======================================================================================
constexpr DriveGain kStackDrive { -24.0f, 22.0f };
constexpr int kStackStages = 3;
constexpr float kStackRestBias[kStackStages] = { 0.35f, 0.30f, 0.25f };
constexpr float kStackBiasShift[kStackStages] = { 0.0f, 0.30f, 0.30f };
constexpr float kStackInterstageGain = 2.2f;
constexpr double kStackTightZeroHz = 110.0, kStackTightPoleHz = 220.0; // -6 dB below about 150 Hz into the second stage
// Coupling capacitors: one stage's DC must not shift the next one's bias. Two of them and the DC
// blocker at the output are three high-passes in a row: at 10 Hz each they took 1.3 dB off a
// 30 Hz tone. With these corners the three together cost 0.3 dB there.
constexpr double kStackCouplingHz = 4.0;
constexpr double kStackDcBlockHz = 6.0;
constexpr double kStackInterstageTopHz = 18000.0;
constexpr double kStackOutputTopHz = 5500.0;
constexpr float kStackTopAt0 = 0.10f, kStackTopAt1 = 0.65f; // how much of the output goes through the low-pass

class HotStackKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        // Zero below pole: unity at DC, pole / zero at the top. Scaled so the top is unity and the lows are cut.
        const auto shelf = firstOrderShelf (rates.processing, kStackTightZeroHz, kStackTightPoleHz);
        tighten = scaledBy (shelf, kStackTightZeroHz / kStackTightPoleHz);
        loosen = inverseOf (tighten);
        coupling = dcBlocker (rates.processing, kStackCouplingHz);
        interstageTop = BiquadCoeffs::onePoleLowpass (rates.processing, belowNyquist (rates.processing, kStackInterstageTopHz));
        outputTop = BiquadCoeffs::lowpass (rates.processing, belowNyquist (rates.processing, kStackOutputTopHz), 0.7071);
        follower.set (rates.processing, 0.010, 0.100);
        dc = dcBlocker (rates.processing, kStackDcBlockHz);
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
        float* const topMix = chunk.control[1];
        float* const signal = chunk.scratch[0];
        float* const bias = chunk.scratch[1];
        float* const shaped = chunk.scratch[2];
        kStackDrive.fill (chunk, gain);
        fillLinear (chunk, kStackTopAt0, kStackTopAt1, topMix);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], signal, n);

            for (int stage = 0; stage < kStackStages; ++stage)
            {
                if (kStackBiasShift[stage] > 0.0f)
                {
                    follower.run (state.envelope[stage], signal, bias, n);
                    for (int i = 0; i < n; ++i)
                        bias[i] = kStackRestBias[stage] + kStackBiasShift[stage] * bias[i];
                    valveStageBlock (signal, bias, kStackRestBias[stage], shaped, n);
                }
                else
                {
                    valveStageBlock (signal, kStackRestBias[stage], shaped, n);
                }
                chunk.meter (signal, shaped);

                if (stage == kStackStages - 1)
                    break;

                // Coupling network into the next stage: inversion, gain, no DC, shelved lows, softened top.
                for (int i = 0; i < n; ++i)
                    signal[i] = -kStackInterstageGain * shaped[i];
                runFilter (coupling, state.coupling[stage], signal, signal, n);
                runFilter (stage == 0 ? tighten : loosen, stage == 0 ? state.tighten : state.loosen, signal, signal, n);
                runFilter (interstageTop, state.interstageTop[stage], signal, signal, n);
            }

            constexpr float makeUp = 1.0f / (kStackInterstageGain * kStackInterstageGain); // two inversions cancel
            for (int i = 0; i < n; ++i)
                shaped[i] *= makeUp;
            runFilter (dc, state.dc, shaped, shaped, n);
            runFilter (outputTop, state.outputTop, shaped, signal, n);
            float* const out = chunk.io[ch];
            for (int i = 0; i < n; ++i)
                out[i] = shaped[i] + topMix[i] * (signal[i] - shaped[i]);
        }
    }

private:
    struct Channel
    {
        double envelope[kStackStages] {};
        FilterMemory tighten, loosen, dc, outputTop, coupling[kStackStages - 1], interstageTop[kStackStages - 1];
    };

    Follower follower;
    BiquadCoeffs tighten, loosen, coupling, interstageTop, outputTop, dc;
    Channel channels[kMaxChannels];
};
} // namespace

//======================================================================================
std::unique_ptr<Kernel> makeTubeKernel (Style style)
{
    switch (style)
    {
        case Style::SoftTriode:  return std::make_unique<SoftTriodeKernel>();
        case Style::WarmPentode: return std::make_unique<WarmPentodeKernel>();
        default:                 return std::make_unique<HotStackKernel>();
    }
}

float transferTube (Style style, float drive, float x) noexcept
{
    switch (style)
    {
        case Style::SoftTriode:
            return valveStage (kTriodeDrive.at (drive) * x, kTriodeRestBias, kTriodeRestBias);

        case Style::WarmPentode:
            return kPentodePair (kPentodeDrive.at (drive) * x);

        default:
        {
            float v = kStackDrive.at (drive) * x;
            for (int stage = 0; stage < kStackStages; ++stage)
            {
                v = valveStage (v, kStackRestBias[stage], kStackRestBias[stage]);
                if (stage < kStackStages - 1)
                    v *= -kStackInterstageGain;
            }
            return v;
        }
    }
}

} // namespace ejder::styles
