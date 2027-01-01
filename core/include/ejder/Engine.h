#pragma once

// The complete multiband distortion DSP behind one small interface. The plugin layer only ever
// talks to this class (plus ejder/Styles.h for drawing transfer curves and ejder/Analyzer.h for
// the spectrum).
//
// Threading contract
//   prepare() / reset()                       any thread, while audio is NOT running. May allocate.
//   setParams() / setTransport() / process()  the audio thread. Never allocate, lock, or block.
//   setNonRealtime()                          the audio thread (or while audio is stopped).
//   get*() const                              any thread, lock-free (UI metering).
// The engine may own a background thread for expensive filter design (linear-phase crossover).
// That thread is an implementation detail; it must be joined in the destructor.

#include "ejder/Params.h"

#include <memory>

namespace ejder
{

class Engine
{
public:
    Engine();
    ~Engine();

    Engine (const Engine&) = delete;
    Engine& operator= (const Engine&) = delete;

    /** Allocates all state for the given configuration. numChannels is 1 or 2.
        maxBlockSize is a hint for buffer sizing; process() must accept any numSamples >= 0,
        including values larger than maxBlockSize (by processing in chunks internally). */
    void prepare (double sampleRate, int maxBlockSize, int numChannels);

    /** Clears all signal state without changing parameters. */
    void reset();

    /** Hands the engine the newest parameter snapshot. Cheap; call once per block before process(). */
    void setParams (const EngineParams& params) noexcept;

    /** Host tempo / position for tempo-synced LFOs. Call once per block before process();
        ppqPosition refers to the first sample of the block. */
    void setTransport (const Transport& transport) noexcept;

    /** Offline-render hint: background filter redesigns complete synchronously inside process(). */
    void setNonRealtime (bool isNonRealtime) noexcept;

    /** Processes numSamples in place. io holds numChannels pointers (the count given to prepare()).
        sidechain may be null; if present it holds numSidechainChannels (1 or 2) pointers and feeds
        envelope followers whose source is EnvSource::Sidechain. */
    void process (float* const* io, int numChannels, int numSamples,
                  const float* const* sidechain = nullptr, int numSidechainChannels = 0) noexcept;

    /** Latency in samples of the configuration selected by the last setParams(). Equal to
        latencyFor (crossoverMode, quality, sampleRate). */
    int getLatencySamples() const noexcept;

    /** Latency of a configuration. It depends only on the crossover mode, the quality and the
        sample rate, never on band settings. MinimumPhase with Quality::x1 is 0. */
    static int latencyFor (CrossoverMode mode, Quality quality, double sampleRate) noexcept;

    //----------------------------------------------------------------------------------
    // UI metering. Levels are peak-ish with a fast attack and ~300 ms release, in dBFS (floor -100).
    struct BandMeters
    {
        float inputDb = -100.0f;      // level entering the band (after input gain)
        float outputDb = -100.0f;     // level leaving the band
        float dynamicsGainDb = 0.0f;  // gain applied by the dynamics stage (negative: reduction)
        float heat = 0.0f;            // 0 .. 1: how hard the nonlinearity is working (0 = clean)
    };

    BandMeters getBandMeters (int bandIndex) const noexcept;

    /** Current output of a modulation source: LFOs -1 .. +1, envelopes 0 .. 1 (None gives 0). */
    float getModSourceValue (ModSource source) const noexcept;

    /** Current effective value of a modulation target (see ejder::target) in its natural units,
        i.e. the base parameter with all modulation applied. For animated control read-outs. */
    float getModulatedValue (int target) const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

} // namespace ejder
