// The multiband distortion engine: crossover, six BandChains, the mix busses, bypass and the
// control-rate machinery that steers them (ARCHITECTURE.md 4.1 and 4.7).
//
// TIME
//   Everything is scheduled on one absolute sample counter. Every kControlBlock (32) samples a
//   control tick adopts new parameters, advances the modulation sources, works out where every
//   modulation target is heading and moves the smoothed values one step; the audio in between is
//   processed in pieces that never straddle a tick. Host block boundaries only cut such a piece
//   in two, so the output does not depend on the host's block sizes.
//
// PARAMETER CHANGES
//   Ordinary parameters glide (see ControlRamp; the band modules smooth their own). Four things
//   cannot glide, because they re-wire the signal path: the number of bands, the crossover slope
//   and mode, and the quality (which also changes the latency). They form the "structure". A
//   structural change fades the processed signal out (5 ms), re-wires in silence, lets the new
//   path settle unheard for a moment and fades back in. The parameter snapshot that carried the
//   change is adopted as a whole at the re-wiring, so edits that move band settings from slot to
//   slot together with the band count (split, merge) are never heard half-way.
//
// LATENCY
//   crossover latency + oversampler latency, reported for the newest snapshot as soon as
//   setParams() has seen it. The dry taps, the clean paths and the bypass signal are delayed to
//   match, so every blend the engine makes is between sample-aligned signals.

#include "ejder/Engine.h"

#include "BandChain.h"
#include "EngineUtil.h"

#include "ejder/Crossover.h"
#include "ejder/Modulation.h"
#include "ejder/Oversampler.h"

#include <atomic>
#include <cstdint>

namespace ejder
{

using namespace engine;

namespace
{
constexpr double kSwitchFadeSeconds = 0.005; // each side of a structural change
constexpr double kBypassFadeSeconds = 0.010;

// Input samples are limited to this magnitude (+42 dBFS, far beyond any real signal) and
// non-finite ones are replaced by silence, so that the output is bounded for every input.
constexpr float kInputLimit = 128.0f;

template <typename Enum>
Enum saneEnum (Enum value, int count, Enum fallback) noexcept
{
    return (int) value >= 0 && (int) value < count ? value : fallback;
}

double sane (double value, const target::Range& range, double fallback) noexcept
{
    return value == value ? clampTo (value, range.min, range.max) : fallback;
}

/** The part of a parameter snapshot that cannot be changed by gliding (see the top of the file). */
struct Structure
{
    int numBands = 1;
    CrossoverSlope slope = CrossoverSlope::dB24;
    CrossoverMode mode = CrossoverMode::MinimumPhase;
    Quality quality = Quality::x2;

    bool operator== (const Structure&) const = default;

    static Structure of (const GlobalParams& g) noexcept
    {
        Structure s;
        s.numBands = clampTo (g.numBands, 1, kMaxBands);
        // A single band has no crossover: its slope is not worth a fade.
        s.slope = s.numBands > 1 ? saneEnum (g.crossoverSlope, kNumCrossoverSlopes, CrossoverSlope::dB24) : CrossoverSlope::dB24;
        s.mode = saneEnum (g.crossoverMode, kNumCrossoverModes, CrossoverMode::MinimumPhase);
        s.quality = saneEnum (g.quality, kNumQualities, Quality::x2);
        return s;
    }
};

/** Copies src to dst with non-finite samples silenced and the rest limited; returns the peak. */
float sanitiseInto (float* dst, const float* src, int n) noexcept
{
    float peak = 0.0f;
    for (int i = 0; i < n; ++i)
    {
        float v = src[i];
        const float magnitude = std::abs (v);
        if (! (magnitude <= kInputLimit))
            v = magnitude > kInputLimit && magnitude <= 3.0e38f ? std::copysign (kInputLimit, v) : 0.0f;
        dst[i] = v;
        peak = std::max (peak, std::abs (v));
    }
    return peak;
}

/** Peak of a buffer that may hold anything: non-finite samples are ignored. */
float peakOfUntrusted (const float* x, int n) noexcept
{
    float peak = 0.0f;
    for (int i = 0; i < n; ++i)
    {
        const float magnitude = std::abs (x[i]);
        if (magnitude <= 3.0e38f)
            peak = std::max (peak, magnitude);
    }
    return std::min (peak, kInputLimit);
}

bool allFinite (const float* x, int n) noexcept
{
    float probe = 0.0f;
    for (int i = 0; i < n; ++i)
        probe += x[i] * 0.0f; // 0 for a finite sample, NaN for anything else
    return probe == 0.0f;
}
} // namespace

//======================================================================================
struct Engine::Impl
{
    void restartStream() noexcept;
    void controlTick() noexcept;
    void applyAll (bool hard) noexcept;
    void adoptModulation() noexcept;
    void retarget() noexcept;
    void processPiece (float* const* io, int ioChannels, int offset, int n, const float* const* sidechain, int numSidechain) noexcept;

    int latencyOf (const Structure& s) const noexcept
    {
        return Crossover::latencyFor (s.mode, sampleRate) + Oversampler::latencyFor (oversamplingFactor (s.quality));
    }

    // configuration
    double sampleRate = 48000.0;
    int channels = 2;
    bool prepared = false;
    double smoothCoeff = 1.0, switchStep = 1.0, bypassStep = 1.0;

    // parameters: the newest snapshot, and the one in force
    EngineParams incoming {}, live {};
    bool paramsDirty = false;
    bool snapNext = true;       // nothing has been heard yet: a new snapshot is adopted without transitions
    bool switchPending = false; // incoming differs structurally from live: fading out towards the re-wiring

    // what is wired up right now
    Structure structure;
    int totalLatency = 0;
    Crossover::Settings crossoverSettings;
    bool crossoverSettingsValid = false;
    std::array<double, kMaxCrossovers> effectiveCrossovers {};

    // modules
    Crossover crossover;
    ModulationEngine modulation;
    std::array<BandChain, kMaxBands> bands;
    BlockDelay bypassDelay[kMaxChannels];

    // control state
    std::int64_t sampleCounter = 0;
    int blockPos = 0; // position inside the current control block
    ModulationEngine::Levels levels; // peaks of the envelope sources over the current control block
    bool modulationActive = false;
    bool targetModulated[target::count] {}; // an active slot points at this target
    FollowRate followRate;
    ModFollower inputGainFollower, outputGainFollower, globalMixFollower; // the gains are followed in dB
    ControlRamp inputGain, outputGain, globalMix;
    double inputGainDb = 1.0e9, outputGainDb = 1.0e9; // what the two gain targets were made from
    ControlRamp bypassFade;  // 0: processed ... 1: the delayed input
    ControlRamp switchGain;  // on the processed signal, around a structural change
    ControlRamp latencyGain; // on the bypass signal, around a structural change that moves the latency
    int holdTicks = 0;       // control blocks of silence left after a re-wiring
    bool bypassFrozen = false; // fully bypassed: the bands stop working (they pass their dry taps)

    // published for other threads
    std::atomic<int> latency { 0 };
    std::atomic<float> modulated[target::count] {};
    std::atomic<float> sources[kNumModSources] {};

    // working memory
    Scratch scratch;
    alignas (16) float input[kMaxChannels][kControlBlock];
    alignas (16) float delayed[kMaxChannels][kControlBlock];
    alignas (16) float wetSum[kMaxChannels][kControlBlock];
    alignas (16) float drySum[kMaxChannels][kControlBlock];
    alignas (16) float bandBuffer[kMaxBands][kMaxChannels][kControlBlock];
};

//======================================================================================
// Clears every signal state and starts the stream again with the newest snapshot fully in force.
void Engine::Impl::restartStream() noexcept
{
    modulation.reset();
    for (auto& delay : bypassDelay)
        delay.clear();
    sampleCounter = 0;
    blockPos = 0;
    levels = {};

    live = incoming;
    paramsDirty = false;
    switchPending = false;
    applyAll (true);
    snapNext = true;

    for (int i = 0; i < kNumModSources; ++i)
        sources[i].store (modulation.sourceValue ((ModSource) i), std::memory_order_relaxed);
}

void Engine::Impl::adoptModulation() noexcept
{
    modulation.setParams (live.mod);
    modulationActive = false;
    std::fill (std::begin (targetModulated), std::end (targetModulated), false);
    for (const auto& slot : live.mod.slots)
    {
        if (! slot.isActive())
            continue;
        modulationActive = true;
        if (slot.target > target::none && slot.target < target::count)
            targetModulated[slot.target] = true;
    }
}

// Puts `live` in force without any transition: re-wires the structure, jumps every smoothed
// value to its target and restarts the bands. `hard` is for a stream that starts (or has been
// thrown away after a fault); otherwise this is the silent middle of a structural change.
void Engine::Impl::applyAll (bool hard) noexcept
{
    structure = Structure::of (live.global);
    totalLatency = latencyOf (structure);
    adoptModulation();

    if (hard)
    {
        bypassFade.snap (live.global.bypass ? 1.0 : 0.0);
        bypassFrozen = live.global.bypass;
    }

    for (auto& band : bands)
        band.setQuality (structure.quality);

    crossoverSettingsValid = false;
    retarget();
    if (hard)
        crossover.reset();

    inputGain.snapToTarget();
    outputGain.snapToTarget();
    globalMix.snapToTarget();
    inputGainFollower.snap (inputGainDb);
    outputGainFollower.snap (outputGainDb);
    globalMixFollower.snap (globalMix.end);

    for (int b = 0; b < kMaxBands; ++b)
    {
        if (b < structure.numBands)
            bands[(size_t) b].restart();
        else
            bands[(size_t) b].retire();
    }

    if (hard)
    {
        switchGain.snap (1.0);
        latencyGain.snap (1.0);
        holdTicks = 0;
    }
    else
    {
        // Stay silent until the restarted resamplers have filled and the first, abrupt samples
        // of the re-wired path have left them.
        switchGain.snap (0.0);
        const int oversamplingLatency = Oversampler::latencyFor (oversamplingFactor (structure.quality));
        holdTicks = (oversamplingLatency + 2 * kControlBlock) / kControlBlock + 1;
    }
}

// Works out where every modulation target is heading (base value plus modulation, in natural
// units), publishes it and hands it to whoever smooths it.
void Engine::Impl::retarget() noexcept
{
    const GlobalParams& g = live.global;
    const GlobalParams defaults;

    auto value = [this] (int t, double base, double fallback) noexcept
    {
        const double v = modulation.apply (t, sane (base, target::rangeOf (t), fallback));
        modulated[t].store ((float) v, std::memory_order_relaxed);
        return v;
    };
    auto setGain = [] (ControlRamp& gain, double& appliedDb, double db) noexcept
    {
        if (db != appliedDb)
        {
            appliedDb = db;
            gain.target = dbToGain (db);
        }
    };

    globalMix.target = value (target::globalMix, g.mix, defaults.mix);
    setGain (inputGain, inputGainDb, value (target::inputGain, g.inputGainDb, 0.0));
    setGain (outputGain, outputGainDb, value (target::outputGain, g.outputGainDb, 0.0));

    Crossover::Settings settings;
    settings.numBands = structure.numBands;
    settings.slope = structure.slope;
    settings.mode = structure.mode;
    for (int i = 0; i < kMaxCrossovers; ++i)
        settings.crossoverHz[(size_t) i] = value (target::crossover (i), g.crossoverHz[(size_t) i], defaults.crossoverHz[(size_t) i]);

    if (! crossoverSettingsValid || ! (settings == crossoverSettings))
    {
        crossoverSettings = settings;
        crossoverSettingsValid = true;
        crossover.setSettings (settings);
        effectiveCrossovers = crossover.getEffectiveCrossovers();
    }

    bool anySolo = false;
    for (int b = 0; b < structure.numBands; ++b)
        anySolo = anySolo || live.bands[(size_t) b].solo;

    const BandParams bandDefaults;
    for (int b = 0; b < kMaxBands; ++b)
    {
        const BandParams& p = live.bands[(size_t) b];
        auto bandValue = [&] (BandTarget t, double base, double fallback) noexcept { return value (target::band (b, t), base, fallback); };

        BandTargets t;
        t.style = saneEnum (p.style, kNumStyles, Style::WarmPentode);
        t.drive = bandValue (BandTarget::Drive, p.drive, bandDefaults.drive);
        t.mix = bandValue (BandTarget::Mix, p.mix, bandDefaults.mix);
        t.levelDb = bandValue (BandTarget::Level, p.levelDb, bandDefaults.levelDb);
        t.pan = bandValue (BandTarget::Pan, p.pan, bandDefaults.pan);
        t.width = bandValue (BandTarget::Width, p.width, bandDefaults.width);
        t.feedback = bandValue (BandTarget::Feedback, p.feedback, bandDefaults.feedback);
        t.feedbackFreqHz = bandValue (BandTarget::FeedbackFreq, p.feedbackFreqHz, bandDefaults.feedbackFreqHz);
        t.dynamics = bandValue (BandTarget::Dynamics, p.dynamics, bandDefaults.dynamics);
        t.toneDb[ToneStack::Bass] = bandValue (BandTarget::ToneBass, p.toneBassDb, 0.0);
        t.toneDb[ToneStack::Mid] = bandValue (BandTarget::ToneMid, p.toneMidDb, 0.0);
        t.toneDb[ToneStack::Treble] = bandValue (BandTarget::ToneTreble, p.toneTrebleDb, 0.0);
        t.toneDb[ToneStack::Presence] = bandValue (BandTarget::TonePresence, p.tonePresenceDb, 0.0);

        if (b >= structure.numBands)
            continue; // an unused slot: its values are published for the read-outs, nothing more

        t.lowHz = b == 0 ? 20.0 : effectiveCrossovers[(size_t) (b - 1)];
        t.highHz = b == structure.numBands - 1 ? 20000.0 : effectiveCrossovers[(size_t) b];
        auto isModulated = [this, b] (BandTarget bt) noexcept { return targetModulated[target::band (b, bt)]; };
        t.driveModulated = isModulated (BandTarget::Drive);
        t.mixModulated = isModulated (BandTarget::Mix);
        t.matrixModulated = isModulated (BandTarget::Level) || isModulated (BandTarget::Pan) || isModulated (BandTarget::Width);
        t.keepNonlinear = t.driveModulated || isModulated (BandTarget::Feedback);
        t.enabled = p.enabled && ! bypassFrozen;
        t.audible = ! p.mute && (! anySolo || p.solo);
        bands[(size_t) b].setTargets (t);
    }
}

//======================================================================================
void Engine::Impl::controlTick() noexcept
{
    // The control block that has just ended: its levels feed the envelope followers and the meters.
    for (int b = 0; b < structure.numBands; ++b)
    {
        const float peak = bands[(size_t) b].takeInputPeak();
        levels.value[(int) EnvSource::Band1 + b] = peak;
        bands[(size_t) b].publishMeters (peak, inputGain.end);
    }
    if (sampleCounter > 0)
        modulation.advance (levels, kControlBlock);
    levels = {};

    // New parameters.
    bool retargetNeeded = modulationActive;
    if (paramsDirty)
    {
        paramsDirty = false;
        if (snapNext)
        {
            live = incoming;
            applyAll (true);
        }
        else if (Structure::of (incoming.global) == structure)
        {
            live = incoming;
            switchPending = false;
            adoptModulation();
            retargetNeeded = true;
        }
        else
        {
            switchPending = true;
        }
    }
    snapNext = false;

    // Structural change: fade out, re-wire in silence, hold, fade in. The bypass signal takes
    // part only if its delay (the latency) is about to change.
    if (switchPending)
    {
        const bool latencyChanges = latencyOf (Structure::of (incoming.global)) != totalLatency;
        if (switchGain.end == 0.0 && (! latencyChanges || latencyGain.end == 0.0))
        {
            live = incoming;
            applyAll (false);
            switchPending = false;
            retargetNeeded = false;
        }
        else
        {
            switchGain.target = 0.0;
            latencyGain.target = latencyChanges ? 0.0 : 1.0;
        }
    }
    else if (holdTicks > 0)
    {
        --holdTicks;
    }
    else
    {
        switchGain.target = 1.0;
        latencyGain.target = 1.0;
    }
    switchGain.tickLinear (switchStep);
    latencyGain.tickLinear (switchStep);

    // Bypass. Once the processed signal is completely out, the bands are told to rest; they
    // come back through their own enable fades when the bypass is released.
    bypassFade.target = live.global.bypass ? 1.0 : 0.0;
    bypassFade.tickLinear (bypassStep);
    if (bypassFade.isAt (1.0) != bypassFrozen)
    {
        bypassFrozen = ! bypassFrozen;
        retargetNeeded = true;
    }

    if (retargetNeeded)
        retarget();

    // A gain under modulation is followed in dB, where its range is the modulation's own scale.
    auto tickGain = [this] (ControlRamp& gain, ModFollower& follower, double db, int t) noexcept
    {
        if (targetModulated[t])
        {
            gain.start = gain.end;
            gain.end = dbToGain (follower.next (db, 48.0 * followRate.step, followRate.coeff));
            return;
        }
        gain.tickSmooth (smoothCoeff);
        follower.snap (gainToDb (gain.end));
    };
    tickGain (inputGain, inputGainFollower, inputGainDb, target::inputGain);
    tickGain (outputGain, outputGainFollower, outputGainDb, target::outputGain);
    tickParameter (globalMix, globalMixFollower, targetModulated[target::globalMix], smoothCoeff, followRate, 1.0);
    for (int b = 0; b < structure.numBands; ++b)
        bands[(size_t) b].tick();

    for (int i = 0; i < kNumModSources; ++i)
        sources[i].store (modulation.sourceValue ((ModSource) i), std::memory_order_relaxed);
}

// Samples blockPos .. blockPos + n - 1 of the current control block, in place in io at `offset`.
void Engine::Impl::processPiece (float* const* io, int ioChannels, int offset, int n,
                                 const float* const* sidechain, int numSidechain) noexcept
{
    const int k0 = blockPos;
    const size_t bytes = (size_t) n * sizeof (float);

    // Input, and the delayed copy of it for the bypass.
    float inputPeak = 0.0f;
    for (int ch = 0; ch < channels; ++ch)
    {
        if (ch < ioChannels)
            inputPeak = std::max (inputPeak, sanitiseInto (input[ch], io[ch] + offset, n));
        else
            std::memset (input[ch], 0, bytes);
        bypassDelay[ch].process (input[ch], delayed[ch], n, totalLatency);
    }
    float& inputLevel = levels.value[(int) EnvSource::Input];
    inputLevel = std::max (inputLevel, inputPeak);

    if (sidechain != nullptr)
    {
        float& sidechainLevel = levels.value[(int) EnvSource::Sidechain];
        for (int ch = 0; ch < std::min (numSidechain, kMaxChannels); ++ch)
            if (sidechain[ch] != nullptr)
                sidechainLevel = std::max (sidechainLevel, peakOfUntrusted (sidechain[ch] + offset, n));
    }

    // Split.
    const float* in[kMaxChannels] = { input[0], input[1] };
    float* bandIo[kMaxBands * kMaxChannels];
    for (int b = 0; b < kMaxBands; ++b)
        for (int ch = 0; ch < channels; ++ch)
            bandIo[b * channels + ch] = bandBuffer[b][ch];
    crossover.process (in, channels, n, bandIo);

    // Bands.
    MixBus bus;
    bus.wantDry = ! globalMix.isAt (1.0);
    for (int ch = 0; ch < channels; ++ch)
    {
        bus.wet[ch] = wetSum[ch];
        bus.dry[ch] = drySum[ch];
        std::memset (wetSum[ch], 0, bytes);
        if (bus.wantDry)
            std::memset (drySum[ch], 0, bytes);
    }
    for (int b = 0; b < structure.numBands; ++b)
        bands[(size_t) b].process (bandIo + b * channels, k0, n, inputGain, bus, scratch);

    // Output: global mix against the sum of the dry taps, output gain, bypass.
    const bool bypassAudible = ! bypassFade.isAt (0.0);
    bool finite = true;
    for (int ch = 0; ch < channels; ++ch)
    {
        float* out = wetSum[ch];
        if (bus.wantDry)
            fadeFrom (out, drySum[ch], n, globalMix, k0);
        applyGain (out, n, outputGain, k0);
        applyGain (out, n, switchGain, k0);
        if (bypassAudible)
        {
            applyGain (delayed[ch], n, latencyGain, k0);
            fadeTowards (out, delayed[ch], n, bypassFade, k0);
        }
        finite = finite && allFinite (out, n);
    }

    // Safety net. Every module keeps its own state finite, so this should never trigger; if a
    // non-finite value gets through all the same, it must not reach the host or stay in a state.
    if (! finite)
    {
        for (int ch = 0; ch < channels; ++ch)
            std::memset (wetSum[ch], 0, bytes);
        applyAll (true);
    }

    for (int ch = 0; ch < ioChannels; ++ch)
        std::memcpy (io[ch] + offset, wetSum[ch], bytes);
}

//======================================================================================
Engine::Engine() : impl (std::make_unique<Impl>()) {}
Engine::~Engine() = default;

void Engine::prepare (double sampleRate, int /*maxBlockSize*/, int numChannels)
{
    // The block size plays no part: the engine works in control blocks of its own.
    auto& s = *impl;
    s.sampleRate = sampleRate >= 1000.0 && sampleRate <= 4.0e6 ? sampleRate : 48000.0;
    s.channels = clampTo (numChannels, 1, kMaxChannels);

    s.crossover.prepare (s.sampleRate, kControlBlock, s.channels);
    s.modulation.prepare (s.sampleRate);
    for (auto& band : s.bands)
        band.prepare (s.sampleRate, s.channels);

    const int maxLatency = Crossover::latencyFor (CrossoverMode::LinearPhase, s.sampleRate) + Oversampler::latencyFor (kMaxFactor);
    for (auto& delay : s.bypassDelay)
        delay.prepare (maxLatency);

    s.smoothCoeff = smoothingCoeff (s.sampleRate, kSmoothingSeconds);
    s.followRate = FollowRate::at (s.sampleRate);
    s.switchStep = fadeStep (s.sampleRate, kSwitchFadeSeconds);
    s.bypassStep = fadeStep (s.sampleRate, kBypassFadeSeconds);

    s.prepared = true;
    s.latency.store (latencyFor (s.incoming.global.crossoverMode, s.incoming.global.quality, s.sampleRate), std::memory_order_relaxed);
    s.restartStream();
}

void Engine::reset()
{
    if (impl->prepared)
        impl->restartStream();
}

void Engine::setParams (const EngineParams& params) noexcept
{
    auto& s = *impl;
    if (params == s.incoming)
        return;
    s.incoming = params;
    s.paramsDirty = true;
    s.latency.store (latencyFor (params.global.crossoverMode, params.global.quality, s.sampleRate), std::memory_order_relaxed);
}

void Engine::setTransport (const Transport& transport) noexcept
{
    // The modulation clock and the sample counter start together and count the same samples.
    impl->modulation.setTransport (transport, impl->sampleCounter);
}

void Engine::setNonRealtime (bool isNonRealtime) noexcept
{
    impl->crossover.setNonRealtime (isNonRealtime);
}

void Engine::process (float* const* io, int numChannels, int numSamples, const float* const* sidechain, int numSidechainChannels) noexcept
{
    auto& s = *impl;
    if (! s.prepared || io == nullptr || numChannels <= 0)
        return;

    // Channels beyond the prepared count are left alone; missing ones are treated as silence.
    const int ioChannels = std::min (numChannels, s.channels);

    for (int done = 0; done < numSamples;)
    {
        if (s.blockPos == 0)
            s.controlTick();

        const int n = std::min (numSamples - done, kControlBlock - s.blockPos);
        s.processPiece (io, ioChannels, done, n, sidechain, numSidechainChannels);

        done += n;
        s.blockPos = (s.blockPos + n) % kControlBlock;
        s.sampleCounter += n;
    }
}

int Engine::getLatencySamples() const noexcept { return impl->latency.load (std::memory_order_relaxed); }

int Engine::latencyFor (CrossoverMode mode, Quality quality, double sampleRate) noexcept
{
    return Crossover::latencyFor (saneEnum (mode, kNumCrossoverModes, CrossoverMode::MinimumPhase), sampleRate)
         + Oversampler::latencyFor (oversamplingFactor (saneEnum (quality, kNumQualities, Quality::x2)));
}

Engine::BandMeters Engine::getBandMeters (int bandIndex) const noexcept
{
    BandMeters m;
    if (bandIndex >= 0 && bandIndex < kMaxBands)
    {
        const BandChain& band = impl->bands[(size_t) bandIndex];
        m.inputDb = band.inputDb();
        m.outputDb = band.outputDb();
        m.dynamicsGainDb = band.dynamicsGainDb();
        m.heat = band.heat();
    }
    return m;
}

float Engine::getModSourceValue (ModSource source) const noexcept
{
    const int index = (int) source;
    return index > 0 && index < kNumModSources ? impl->sources[index].load (std::memory_order_relaxed) : 0.0f;
}

float Engine::getModulatedValue (int t) const noexcept
{
    return t > target::none && t < target::count ? impl->modulated[t].load (std::memory_order_relaxed) : 0.0f;
}

} // namespace ejder
