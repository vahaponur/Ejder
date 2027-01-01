// Amp styles: Clean Amp, Crunch Amp, Lead Amp.
//
// One amplifier with three voicings:
//
//   input voicing -> preamp (1 .. 3 triode stages with coupling filters) -> tone stack
//                 -> push-pull power amp -> low-end restoration -> speaker
//
// What an amplifier distorts is decided by the filters in front of each clipping stage, and what
// is left of the fizz by the filters behind it. The three voicings therefore differ in their
// filters at least as much as in their gain:
//   Clean   full lows, a bright shelf in front, one cool-biased stage, scooped mids, an open speaker.
//   Crunch  lows shelved down before the gain, a broad mid push, two stages, a darker speaker.
//   Lead    lows shelved down hard before any gain (tight), an upper-mid push, three stages with
//           more gain between them (sustain), fizz filtered between the stages and by the
//           darkest speaker.
// The low shelf in front is undone behind the power amp, so the bottom is kept out of the
// clipping stages without being lost: tight, not thin.
//
// THE LOW END. A band of a multiband processor may be the bottom band, so an amp style must not
// take the bass away: its small-signal response stays within 6 dB of 1 kHz down to 40 Hz and
// within 12 dB at 20 Hz. Everything that keeps the lows out of the DISTORTION is therefore in the
// one shelf in front, whose exact inverse follows the power amp; the coupling capacitors between
// the stages only block DC (10 Hz), and the cabinet contributes its thump as a small resonance
// on a 20 Hz high-pass instead of cutting everything below it. (As first voiced - 60 Hz couplings
// and a second-order cabinet high-pass at 80 .. 105 Hz - the three amps were 22, 39 and 45 dB
// down at 30 Hz.)

#include "ejder/Styles.h"

namespace ejder::styles
{

namespace
{
constexpr int kMaxAmpStages = 3;

struct AmpVoicing
{
    DriveGain drive;
    double tightZeroHz, tightPoleHz;     // low shelf in front: lows cut by pole / zero below the zero (0 = none)
    double brightHz, brightDb;           // high shelf in front of the first stage (0 dB = none)
    double pushHz, pushDb, pushQ;        // peak in front of the first stage (0 dB = none)
    int numStages;                       // triode stages in the preamp
    float stageBias;                     // their rest point: further from 0 = more second harmonic
    float stageGain;                     // gain of the coupling between two stages
    double couplingLowpassHz;            // fizz control between the stages
    double stackHz, stackDb, stackQ;     // tone stack: one peak filter, negative gain = scoop (0 dB = none)
    double speakerResonanceHz, speakerResonanceQ; // the cabinet's low-end thump: the resonance a high-pass of this Q would have
    double speakerPresenceHz, speakerPresenceDb;  // cone break-up peak
    double speakerCutoffHz, speakerCutoffQ;       // fourth-order roll-off
};

// The front shelves of Crunch and Lead are 2.4 and 2.7 dB deeper than first voiced (poles at 250 and
// 550 Hz): that is what the 60 Hz couplings used to take off an 80 Hz note on its way through the
// stages. Crunch's tone stack takes back 2.5 dB of its 6 dB mid push behind the preamp.
constexpr AmpVoicing kCleanAmp {
    { -12.0f, 16.0f }, 0.0, 0.0, 1800.0, 6.0, 0.0, 0.0, 1.0, 1, 0.2f, 1.0f, 0.0,
    450.0, -5.0, 0.6, 80.0, 0.9, 3000.0, 2.0, 7000.0, 0.75
};
constexpr AmpVoicing kCrunchAmp {
    { -30.0f, 18.0f, -2.0f }, 100.0, 330.0, 0.0, 0.0, 750.0, 6.0, 0.7, 2, 0.35f, 4.0f, 7000.0,
    750.0, -2.5, 0.7, 95.0, 1.0, 2400.0, 3.0, 4600.0, 0.9
};
constexpr AmpVoicing kLeadAmp {
    { -44.0f, 14.0f, -7.8f }, 110.0, 750.0, 0.0, 0.0, 1300.0, 5.0, 0.8, 3, 0.4f, 5.0f, 6000.0,
    650.0, -3.0, 0.8, 105.0, 1.1, 2800.0, 2.5, 4000.0, 0.9
};
constexpr PushPull kAmpPowerStage { 0.6f, 0.05f };
constexpr double kAmpCouplingHighpassHz = 10.0;  // coupling capacitors: each stage's DC stays out of the next
constexpr double kSpeakerLowCutHz = 20.0;        // second-order: below the cabinet there is nothing
constexpr double kSpeakerThumpQ = 1.2;           // width of the cabinet resonance
constexpr double kSpeakerSecondPoleRatio = 1.25; // the roll-off's second biquad sits a little higher, with a low Q
constexpr double kSpeakerSecondPoleQ = 0.6;

const AmpVoicing& voicingOf (Style style) noexcept
{
    switch (style)
    {
        case Style::CleanAmp:  return kCleanAmp;
        case Style::CrunchAmp: return kCrunchAmp;
        default:               return kLeadAmp;
    }
}

/** Gain that brings the chain's small-signal gain back to +1: the couplings amplify and every
    one of them inverts. */
float makeUpOf (const AmpVoicing& v) noexcept
{
    float m = 1.0f;
    for (int i = 1; i < v.numStages; ++i)
        m /= -v.stageGain;
    return m;
}

//======================================================================================
class AmpKernel final : public Kernel
{
public:
    explicit AmpKernel (const AmpVoicing& voicingToUse) : voicing (voicingToUse) {}

    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        const double fs = rates.processing;
        const auto& v = voicing;
        numFront = numBack = 0;

        if (v.tightZeroHz > 0.0)
        {
            // Zero below pole: unity at DC, pole / zero at the top. Scaled to unity at the top, it cuts the lows.
            const auto tighten = scaledBy (firstOrderShelf (fs, v.tightZeroHz, v.tightPoleHz), v.tightZeroHz / v.tightPoleHz);
            front[numFront++] = tighten;
            back[numBack++] = inverseOf (tighten);
        }
        if (v.brightDb != 0.0)
            front[numFront++] = BiquadCoeffs::highShelf (fs, v.brightHz, 0.7071, v.brightDb);
        if (v.pushDb != 0.0)
            front[numFront++] = BiquadCoeffs::peak (fs, v.pushHz, v.pushQ, v.pushDb);

        couplingHighpass = BiquadCoeffs::onePoleHighpass (fs, kAmpCouplingHighpassHz);
        if (v.numStages > 1)
            couplingLowpass = BiquadCoeffs::onePoleLowpass (fs, belowNyquist (fs, v.couplingLowpassHz));

        if (v.stackDb != 0.0)
            stack = BiquadCoeffs::peak (fs, v.stackHz, v.stackQ, v.stackDb);

        // The cabinet: the peak a second-order high-pass of the voicing's Q has at its resonance
        // (0.7 .. 1.8 dB), without that high-pass's cut below it.
        const double q = v.speakerResonanceQ, thumpDb = gainToDb (q / std::sqrt (1.0 - 0.25 / (q * q)), -100.0);
        back[numBack++] = BiquadCoeffs::highpass (fs, kSpeakerLowCutHz, 0.7071);
        back[numBack++] = BiquadCoeffs::peak (fs, v.speakerResonanceHz, kSpeakerThumpQ, thumpDb);
        back[numBack++] = BiquadCoeffs::peak (fs, v.speakerPresenceHz, 1.2, v.speakerPresenceDb);
        back[numBack++] = BiquadCoeffs::lowpass (fs, belowNyquist (fs, v.speakerCutoffHz), v.speakerCutoffQ);
        back[numBack++] = BiquadCoeffs::lowpass (fs, belowNyquist (fs, v.speakerCutoffHz * kSpeakerSecondPoleRatio), kSpeakerSecondPoleQ);
    }

    void reset() noexcept override
    {
        for (auto& c : channels)
            c = {};
    }

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        const auto& v = voicing;
        float* const gain = chunk.control[0];
        float* const signal = chunk.scratch[0];
        float* const shaped = chunk.scratch[1];
        v.drive.fill (chunk, gain);
        const float makeUp = makeUpOf (v);
        const float polarity = makeUp < 0.0f ? -1.0f : 1.0f, level = std::abs (makeUp);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], signal, n);
            for (int f = 0; f < numFront; ++f)
                runFilter (front[f], state.front[f], signal, signal, n);

            for (int stage = 0; stage < v.numStages; ++stage)
            {
                valveStageBlock (signal, v.stageBias, shaped, n);
                chunk.meter (signal, shaped);

                if (stage < v.numStages - 1)
                {
                    for (int i = 0; i < n; ++i)
                        signal[i] = -v.stageGain * shaped[i];
                    runFilter (couplingHighpass, state.couplingHighpass[stage], signal, signal, n);
                    runFilter (couplingLowpass, state.couplingLowpass[stage], signal, signal, n);
                }
            }

            // Into the power amp, in the input's polarity and without the DC of the last (asymmetric)
            // stage. The preamp's output swings about +/-2 at most: enough to push the power stage
            // (knee near 1) into compression once the preamp itself is clipping, not before.
            runFilter (couplingHighpass, state.couplingHighpass[v.numStages - 1], shaped, shaped, n);
            if (v.stackDb != 0.0)
                runFilter (stack, state.stack, shaped, shaped, n);
            for (int i = 0; i < n; ++i)
                signal[i] = polarity * shaped[i];
            kAmpPowerStage.run (signal, shaped, n);
            chunk.meter (signal, shaped);

            for (int i = 0; i < n; ++i)
                shaped[i] *= level;
            for (int f = 0; f < numBack; ++f)
                runFilter (back[f], state.back[f], shaped, shaped, n);
            std::copy (shaped, shaped + n, chunk.io[ch]);
        }
    }

private:
    struct Channel
    {
        FilterMemory front[3], couplingHighpass[kMaxAmpStages], couplingLowpass[kMaxAmpStages - 1], stack, back[6];
    };

    const AmpVoicing voicing;
    BiquadCoeffs front[3], couplingHighpass, couplingLowpass, stack, back[6];
    int numFront = 0, numBack = 0;
    Channel channels[kMaxChannels];
};
} // namespace

//======================================================================================
std::unique_ptr<Kernel> makeAmpKernel (Style style)
{
    return std::make_unique<AmpKernel> (voicingOf (style));
}

float transferAmp (Style style, float drive, float x) noexcept
{
    const auto& v = voicingOf (style);
    float s = v.drive.at (drive) * x;
    for (int stage = 0; stage < v.numStages; ++stage)
    {
        s = valveStage (s, v.stageBias, v.stageBias);
        if (stage < v.numStages - 1)
            s *= -v.stageGain;
    }
    return kAmpPowerStage (makeUpOf (v) < 0.0f ? -s : s);
}

} // namespace ejder::styles
