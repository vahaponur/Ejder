#pragma once

// One band of the multiband distortion, from the crossover output to the mix busses
// (ARCHITECTURE.md 4.1). Private to the engine module.
//
//   band input x --+--> delay L ------------------------------------------> dry tap d
//                  |
//                  +--> input gain --> dynamics --+--> delay L --------------------+--> "clean"
//                                                 |                               (1 - a)
//                                                 +--> up --> style (+ feedback) --> down --> (a)
//                                                                                     |
//      section = clean + a (nonlinear - clean) --> tone --> mix with (input gain * d) --> level,
//      width, pan --> enable fade against d --> mute fade --> wet bus            d --> dry bus
//
// L is the round-trip latency of the oversampler at the selected quality. Both delays have that
// length, so the dry tap, the clean path and the nonlinear path are sample-aligned and every
// blend between them is free of comb filtering.
//
// a is the nonlinear section's share: 0 whenever drive and feedback are both 0. Then the
// section is not even computed, and a band with neutral settings hands its dry tap to the wet
// bus bit for bit. When the section is needed again it restarts from silence, runs unheard until
// the resamplers have filled (the "warm-up"), and is faded in.
//
// All smoothed values are ControlRamps (see EngineUtil.h): the owner calls tick() once per
// control block and process() for the pieces of that block.

#include "EngineUtil.h"
#include "LoopTuning.h"

#include "ejder/BandDynamics.h"
#include "ejder/FeedbackPath.h"
#include "ejder/Oversampler.h"
#include "ejder/Params.h"
#include "ejder/Styles.h"
#include "ejder/ToneStack.h"

#include <array>
#include <atomic>

namespace ejder::engine
{

/** Where a band is heading: its parameters after modulation, in natural units and inside their
    ranges, plus what the engine derives for it. */
struct BandTargets
{
    Style style = Style::WarmPentode;
    double drive = 0.0, mix = 1.0, levelDb = 0.0, pan = 0.0, width = 1.0;
    double feedback = 0.0, feedbackFreqHz = 250.0, dynamics = 0.0;
    double toneDb[ToneStack::kNumFilters] = { 0.0, 0.0, 0.0, 0.0 };
    double lowHz = 20.0, highHz = 20000.0; // the band's frequency range
    bool enabled = true;                   // false: the band is its dry tap
    bool audible = true;                   // false: muted, or another band is soloed
    // Which of the values above are modulation targets right now (they are smoothed differently,
    // see ModFollower), and whether the nonlinear section must stay in the path at drive 0.
    bool driveModulated = false, mixModulated = false, matrixModulated = false;
    bool keepNonlinear = false;
};

/** Working memory shared by all bands (they are processed one after the other). */
struct Scratch
{
    alignas (16) float dry[kMaxChannels][kControlBlock];
    alignas (16) float wet[kMaxChannels][kControlBlock];
    alignas (16) float clean[kMaxChannels][kControlBlock];
    alignas (16) float high[kMaxChannels][kMaxHighBlock];     // the oversampled section
    alignas (16) float incoming[kMaxChannels][kMaxHighBlock]; // the second style during a style change
    alignas (16) float feedback[kMaxChannels][kMaxHighBlock];
};

/** The busses a band adds to. dry is only written when wantDry is set. */
struct MixBus
{
    float* wet[kMaxChannels] {};
    float* dry[kMaxChannels] {};
    bool wantDry = false;
};

class BandChain
{
public:
    /** Allocates for every quality. */
    void prepare (double sampleRate, int numChannels);

    /** Selects the oversampling factor. Only between restart()s: it does not preserve state. */
    void setQuality (Quality) noexcept;

    /** New targets; takes effect from the next tick() on. */
    void setTargets (const BandTargets&) noexcept;

    /** Clears all signal state and jumps to the targets: the band continues as if it had been
        running with them for ever (except that its delay lines and filters are empty). */
    void restart() noexcept;

    /** Marks the band as unused: empties its meters. */
    void retire() noexcept;

    /** Start of a control block. */
    void tick() noexcept;

    /** Samples k0 .. k0 + n - 1 of the current control block. in holds one pointer per channel. */
    void process (const float* const* in, int k0, int n, const ControlRamp& inputGain, const MixBus&, Scratch&) noexcept;

    /** Peak of the band input (before the input gain) since the last call. */
    float takeInputPeak() noexcept
    {
        const float p = inputPeak;
        inputPeak = 0.0f;
        return p;
    }

    /** Publishes the meters. inputPeak is what takeInputPeak() returned for the control block
        that has just ended, inputGain the gain that was applied to it. */
    void publishMeters (float inputPeakOfBlock, double inputGain) noexcept;

    // UI side, lock-free
    float inputDb() const noexcept { return meterInputDb.load (std::memory_order_relaxed); }
    float outputDb() const noexcept { return meterOutputDb.load (std::memory_order_relaxed); }
    float dynamicsGainDb() const noexcept { return meterDynamicsDb.load (std::memory_order_relaxed); }
    float heat() const noexcept { return meterHeat.load (std::memory_order_relaxed); }

private:
    /** Everything that depends on the processing rate, once per quality, so that a quality
        change never has to design or allocate anything on the audio thread. */
    struct NonlinearSet
    {
        StyleProcessor style[2]; // two, for click-free style changes
        FeedbackPath feedback;
    };

    bool wetPathActive() const noexcept { return ! enable.isAt (0.0); }
    // While drive or feedback is a modulation target the section stays in the path although both
    // may sit at 0 for a while: an LFO that swings the drive down to 0 would otherwise switch the
    // section out and back in (warm-up plus fade) on every cycle and soften each onset.
    bool nonlinearNeeded() const noexcept { return targets.drive > 0.0 || targets.feedback > 0.0 || targets.keepNonlinear; }
    void restartWetPath() noexcept;
    void startNonlinear (bool withWarmUp) noexcept;
    void tickNonlinear() noexcept;
    void runNonlinear (Scratch&, int k0, int n) noexcept;
    double feedbackScaleFor (double driveValue, double fade) const noexcept;
    double feedbackPathHz() const noexcept
    {
        return loopTuning->pathFrequencyFor (targets.style, targets.drive, targets.feedbackFreqHz, sampleRate * (double) factor);
    }
    void updateMatrixTargets() noexcept;
    void matrixFor (double levelDb, double pan, double width, double* m) const noexcept;
    void applyMatrix (float* const* io, int n, int k0) const noexcept;

    double sampleRate = 48000.0;
    int channels = 2;
    double smoothCoeff = 1.0, fadeStepPerTick = 1.0, styleFadeStepPerTick = 1.0, meterDecayPerTick = 0.0;
    FollowRate followRate;
    const LoopTuning* loopTuning = nullptr; // set in prepare()

    BandTargets targets;
    double appliedLowHz = 0.0, appliedHighHz = 0.0;
    double appliedLevelDb = 1.0e9, appliedPan = 0.0, appliedWidth = 0.0; // what the matrix targets were made from

    // modules
    BandDynamics dynamics;
    ToneStack tone;
    Oversampler oversampler[kMaxChannels];
    std::array<NonlinearSet, kNumQualities> sets;
    BlockDelay dryDelay[kMaxChannels], cleanDelay[kMaxChannels];

    int quality = 0, factor = 1, latency = 0;

    // smoothed values
    ControlRamp drive, mix;
    ControlRamp matrix[4];  // output = [0] L + [1] R (left), [2] L + [3] R (right); mono uses [0]
    ModFollower driveFollower, mixFollower, levelFollower, panFollower, widthFollower;
    ControlRamp enable;     // 0: the band is its dry tap ... 1: the processed band
    ControlRamp mute;       // gain on the way to the wet bus
    ControlRamp nonlinearMix; // "a" in the picture above
    ControlRamp styleFade;  // 0: the current style ... 1: the incoming one
    ControlRamp feedbackScale; // gain on the fed-back signal that takes the level compensation out of the loop

    bool nonlinearRunning = false;
    int warmUpTicks = 0;
    int currentStyle = 0; // index into NonlinearSet::style

    // meters
    float inputPeak = 0.0f, outputPeak = 0.0f;
    float inputLevel = 0.0f, outputLevel = 0.0f; // with the release applied
    std::atomic<float> meterInputDb { -100.0f }, meterOutputDb { -100.0f }, meterDynamicsDb { 0.0f }, meterHeat { 0.0f };
};

} // namespace ejder::engine
