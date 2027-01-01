#pragma once

// The modulation system: four LFOs, two envelope followers and the 16-slot routing matrix
// (ARCHITECTURE.md 4.6). It produces control-rate values; the engine calls advance() once per
// control block, reads the modulated parameter values with apply() and smooths them itself.
//
// Clock
//   The object counts samples: 0 after prepare() / reset(), advanced by advance(). Source values
//   always describe that position, with the parameters and transport in force. The LFO phase is
//   a closed-form function of the position between events, so the trajectory does not depend on
//   how advance() is chopped up: one call over 32 samples and 32 calls over one sample end in
//   the same state.
//
// LFOs (bipolar, -1 .. +1), as a function of the position x in cycles (integer part = cycle
// number, fraction = phase; the phase offset parameter, 0 .. 1, is added to x, so an offset of
// 1 is the same curve one whole cycle ahead: no change for the periodic shapes, the next value
// for the random ones):
//   Sine        sin (2 pi x)
//   Triangle    in phase with the sine: 0 at x = 0, +1 at 1/4, 0 at 1/2, -1 at 3/4
//   Saw Up      -1 at the start of the cycle rising to +1 at its end, then the jump back
//   Saw Down    the mirror image: +1 falling to -1
//   Square      +1 during the first half of the cycle, -1 during the second
//   S&H         one random value per cycle, held for the whole cycle
//   Drift       a smooth curve through the same random values: at the start of cycle k it is
//               the S&H value of cycle k, in between a monotone cubic (continuous slope, never
//               overshooting the two values it connects)
//   Sine, triangle and drift are continuous; saw, square and S&H jump (the engine smooths).
//   The random values are a pure function of the LFO index and the cycle number (see
//   randomValue()), not of a running generator: two renders are identical, and a tempo-synced
//   random LFO plays the same pattern every time the song passes the same bars.
//
//   Free running: rateHz cycles per second, phase continuous across rate changes.
//   Tempo sync: one cycle per kSyncDivisions[i].quarterNotes. While the transport plays, the
//   position is the song position, x = ppq / quarterNotes: locked to the bars, following loops
//   and jumps of the play head at once. While it is stopped the LFO runs on from where it is at
//   the tempo given. Tempo changes never move the phase by themselves.
//
// Envelope followers (unipolar, 0 .. 1)
//   Input: the peak of |x| of the control block (linear, 1.0 = 0 dBFS; for a stereo source the
//   larger of the two channels), one value per EnvSource, passed to advance(). The follower
//   only sees that number, so another level measure works too; the window below is meant for
//   peaks: a full-scale sine reads 1. The level plus the sensitivity, in dB, is mapped linearly
//   from kEnvelopeFloorDb .. kEnvelopeCeilingDb (-48 .. 0 dB) to 0 .. 1 and clamped; that value
//   is followed by a one-pole detector with separate attack and release. Time-constant
//   convention: after a step, the remaining distance to the new value shrinks by the factor e
//   per attack time (rising) or release time (falling), i.e. 63.2 % of a step is covered after
//   one time constant. The output moves on exponential segments without steps or ripple of its
//   own; for a level that stays the same it does not depend on the block length (one block of
//   n samples and n blocks of one sample give the same result, up to rounding).
//
// Matrix
//   A slot is active if its source is not None, its target is not none and its depth is not 0.
//   For a target with active slots
//       modulated = denormalise (clamp (normalise (base) + sum (depth * source), 0, 1))
//   over the target's range (ejder::target::rangeOf: linear, or logarithmic for the frequency
//   targets, where a depth of 1 spans the whole range in octaves). For a target without active
//   slots apply() returns the base value untouched.
//
// Parameters are sanitised (clamped to the ranges of Params.h, non-finite values replaced by
// the defaults; an LFO phase offset outside 0 .. 1 is wrapped into [0, 1) instead of clamped);
// no input can make an output non-finite or leave its range, and no call can overflow the
// sample arithmetic: the clock stops counting at 2^62 samples, and see setTransport().
//
// Threading: prepare() must not run concurrently with anything else. Everything else is
// real-time safe (no allocation at all, no locks, bounded work) and belongs to one thread, the
// audio thread; values for the UI have to be published by the caller.

#include "ejder/Params.h"

#include <cstdint>

namespace ejder
{

class ModulationEngine
{
public:
    /** The envelope followers map this range of levels (after the sensitivity gain) to 0 .. 1. */
    static constexpr double kEnvelopeFloorDb = -48.0;
    static constexpr double kEnvelopeCeilingDb = 0.0;

    ModulationEngine() noexcept;

    //==================================================================================
    /** Sets the sample rate (1 kHz .. 4 MHz; 48 kHz if the value is unusable) and resets.
        Does not allocate (nothing here ever does). */
    void prepare (double sampleRate);

    /** Back to the initial state without touching the parameters: sample position 0, LFOs at
        the start of cycle 0, envelopes at 0, transport stopped at 120 bpm, nothing pending.
        Whoever feeds setTransport() has to restart its sample counter along with this. */
    void reset() noexcept;

    /** Takes effect at the current sample position. Cheap when nothing changed. Changing an
        LFO's rate, division or sync switch keeps its phase, except that a synced LFO snaps to
        the song position while the transport plays. */
    void setParams (const ModParams&) noexcept;

    /** Host tempo and position, valid from the given engine sample on: the song is at
        ppqPosition at samplePositionOfBlockStart and, if playing, advances at bpm from there.
        The position is on this object's clock (see getSamplePosition()). It may lie behind the
        current position (the transport then takes effect as if it had been known in time) or
        ahead of it (it takes effect when advance() gets there; if another call arrives before
        that, the earlier one is put into effect first, at its own sample). Unusable numbers are
        replaced: 120 bpm for a tempo that is not positive and finite (tempos are limited to
        1 .. 2000 bpm), 0 for a song position that is not finite. A sample position more than
        2^40 samples away from the clock is treated as being 2^40 samples away: any 64-bit value
        is safe to pass, but only a caller whose counter is in step with this clock gets LFOs
        that are in step with the song. */
    void setTransport (const Transport&, std::int64_t samplePositionOfBlockStart) noexcept;

    /** Linear peak level of every envelope source over the samples being advanced over,
        indexed by EnvSource. Sources that do not exist (no side-chain, unused bands) are 0. */
    struct Levels
    {
        float value[kNumEnvSources] {};
    };

    /** Advances all sources by numSamples (one control block, normally 32 base-rate samples;
        any positive number works, others are ignored) and updates the matrix. */
    void advance (const Levels&, int numSamples) noexcept;

    //==================================================================================
    /** Current value of a source: LFOs -1 .. +1, envelopes 0 .. 1, None 0. */
    float sourceValue (ModSource) const noexcept;

    /** True if an active slot points at the target (ejder::target numbering). */
    bool isTargetModulated (int target) const noexcept;

    /** The base value of a target, in its natural units, with the current modulation applied
        (result in natural units, inside the target's range). Returns baseValue itself, exactly,
        if the target is not modulated. */
    double apply (int target, double baseValue) const noexcept;

    //==================================================================================
    // Extras

    /** Samples advanced since prepare() / reset(): the clock setTransport() refers to. */
    std::int64_t getSamplePosition() const noexcept { return position; }

    /** Sum of depth * source over the target's active slots, in units of its normalised range
        (not clamped); 0 for a target that is not modulated. */
    double getModulationOffset (int target) const noexcept;

    /** An LFO waveform as a pure function: the value of `shape` at cyclePosition (in cycles;
        the integer part selects the random values of S&H and Drift for LFO lfoIndex, 0 .. 3).
        This is what the LFOs evaluate; the UI can draw shapes with it. */
    static double lfoWaveform (LfoShape shape, int lfoIndex, double cyclePosition) noexcept;

    /** The random value (-1 .. +1) that S&H and Drift of LFO lfoIndex use in a cycle: output
        number `cycle` of the SplitMix64 generator seeded with kLfoSeeds[lfoIndex] (the state is
        seed + cycle * 0x9E3779B97F4A7C15, mixed by the usual SplitMix64 finaliser), its top 53
        bits scaled to [-1, 1). */
    static double randomValue (int lfoIndex, std::int64_t cycle) noexcept;

    /** Part of the sound of existing projects: never change. */
    static constexpr std::uint64_t kLfoSeeds[kNumLfos] = { 0x243F6A8885A308D3ull, 0x13198A2E03707344ull,
                                                           0xA4093822299F31D0ull, 0x082EFA98EC4E6C89ull };

    /** The mapping between a target's natural range and 0 .. 1 that the matrix works in
        (clamped to the range; linear, or logarithmic for the frequency targets). */
    static double toNormalised (int target, double naturalValue) noexcept;
    static double fromNormalised (int target, double normalisedValue) noexcept;

private:
    // An LFO's position is anchorCycles + (sample - anchorSample) * cyclesPerSample; every
    // event that changes its speed or relocates it writes a new anchor.
    struct Lfo
    {
        double anchorCycles = 0.0, cyclesPerSample = 0.0;
        std::int64_t anchorSample = 0;
    };

    struct Envelope
    {
        double value = 0.0;
        double attackCoeff = 0.0, releaseCoeff = 0.0; // per block of coeffSamples samples
        int coeffSamples = 0;                         // 0: the coefficients have to be recomputed
    };

    struct Route
    {
        int source, target;
        double depth;
    };

    struct ModulatedTarget
    {
        int target;
        double span; // max - min, or ln (max / min) for logarithmic targets
        bool logarithmic;
    };

    double lfoCyclesAt (int index, std::int64_t sample) const noexcept;
    double syncedCyclesPerSample (const Transport&, int division) const noexcept;
    void retimeLfo (int index, const LfoParams& newParams) noexcept;
    void applyTransport (const Transport&, std::int64_t atSample) noexcept;
    void evaluateLfos() noexcept;
    void advanceEnvelopes (const Levels&, int numSamples) noexcept;
    void rebuildRoutes() noexcept;
    void updateOffsets() noexcept;

    ModParams params {}; // sanitised
    double sampleRate = 48000.0;
    std::int64_t position = 0;

    Transport transport {}; // in force since transportAnchor
    std::int64_t transportAnchor = 0;
    Transport pendingTransport {}; // takes over when the position reaches pendingAnchor
    std::int64_t pendingAnchor = 0;
    bool hasPendingTransport = false;

    Lfo lfos[kNumLfos];
    Envelope envelopes[kNumEnvelopes];
    double sources[kNumModSources] {}; // indexed by ModSource

    Route routes[kNumModSlots] {};                   // the active slots
    ModulatedTarget modulatedTargets[kNumModSlots] {}; // the distinct targets they point at
    int numRoutes = 0, numModulatedTargets = 0;
    double offsets[target::count] {}; // sum of depth * source per target
    double applied[target::count] {}; // the same, ready to use: an addend (linear) or a factor (logarithmic)
    bool modulated[target::count] {};
};

} // namespace ejder
