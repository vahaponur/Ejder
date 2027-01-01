// Pass-through stand-in for the real engine (core/src/engine). Built only when the project is
// configured with -DEJDER_STUB_ENGINE=ON, so the plugin layer and the UI can be developed and
// built before / while the real engine is being written. It honours the interface, applies the
// output gain and the bypass flag, reports plausible latencies and animates the meters a little
// so the UI has something to draw, nothing more.

#include "ejder/Engine.h"

#include <atomic>
#include <cmath>

namespace ejder
{

struct Engine::Impl
{
    EngineParams params;
    Transport transport;
    double sampleRate = 48000.0;
    double time = 0.0;
    std::atomic<int> latency { 0 };
    std::atomic<float> level { -100.0f };
    std::atomic<float> lfoPhase { 0.0f };
};

Engine::Engine() : impl (std::make_unique<Impl>()) {}
Engine::~Engine() = default;

void Engine::prepare (double sampleRate, int, int)
{
    impl->sampleRate = sampleRate;
    impl->latency = latencyFor (impl->params.global.crossoverMode, impl->params.global.quality, sampleRate);
}

void Engine::reset() {}

void Engine::setParams (const EngineParams& params) noexcept
{
    impl->params = params;
    impl->latency = latencyFor (params.global.crossoverMode, params.global.quality, impl->sampleRate);
}

void Engine::setTransport (const Transport& transport) noexcept { impl->transport = transport; }
void Engine::setNonRealtime (bool) noexcept {}

void Engine::process (float* const* io, int numChannels, int numSamples, const float* const*, int) noexcept
{
    const auto& g = impl->params.global;
    float peak = 0.0f;
    for (int ch = 0; ch < numChannels; ++ch)
        for (int i = 0; i < numSamples; ++i)
            peak = std::max (peak, std::abs (io[ch][i]));
    impl->level = 20.0f * std::log10 (std::max (peak, 1.0e-5f));
    impl->time += numSamples / impl->sampleRate;
    impl->lfoPhase = (float) std::fmod (impl->time, 1.0);

    if (g.bypass)
        return;
    const float gain = (float) std::pow (10.0, g.outputGainDb * 0.05);
    for (int ch = 0; ch < numChannels; ++ch)
        for (int i = 0; i < numSamples; ++i)
            io[ch][i] *= gain;
}

int Engine::getLatencySamples() const noexcept { return impl->latency.load(); }

int Engine::latencyFor (CrossoverMode mode, Quality quality, double sampleRate) noexcept
{
    const int rateFactor = sampleRate > 100000.0 ? 4 : (sampleRate > 50000.0 ? 2 : 1);
    const int crossover = mode == CrossoverMode::LinearPhase ? 2048 * rateFactor : 0;
    const int oversampling = quality == Quality::x1 ? 0 : 48;
    return crossover + oversampling;
}

Engine::BandMeters Engine::getBandMeters (int bandIndex) const noexcept
{
    BandMeters m;
    if (bandIndex < 0 || bandIndex >= impl->params.global.numBands)
        return m;
    const auto& b = impl->params.bands[(size_t) bandIndex];
    m.inputDb = impl->level.load() - 3.0f * (float) bandIndex;
    m.outputDb = m.inputDb + (float) b.levelDb;
    m.dynamicsGainDb = (float) (-6.0 * std::max (0.0, b.dynamics));
    m.heat = (float) b.drive;
    return m;
}

float Engine::getModSourceValue (ModSource source) const noexcept
{
    if (source == ModSource::None)
        return 0.0f;
    const float phase = impl->lfoPhase.load() * (float) (int) source;
    const float s = std::sin (6.2831853f * phase);
    return (source == ModSource::Env1 || source == ModSource::Env2) ? 0.5f + 0.5f * s : s;
}

float Engine::getModulatedValue (int t) const noexcept
{
    const auto& p = impl->params;
    if (t == target::globalMix) return (float) p.global.mix;
    if (t == target::inputGain) return (float) p.global.inputGainDb;
    if (t == target::outputGain) return (float) p.global.outputGainDb;
    if (target::isCrossover (t)) return (float) p.global.crossoverHz[(size_t) (t - target::firstCrossover)];
    if (target::isBand (t))
    {
        const auto& b = p.bands[(size_t) target::bandIndexOf (t)];
        switch (target::bandTargetOf (t))
        {
            case BandTarget::Drive:        return (float) b.drive;
            case BandTarget::Mix:          return (float) b.mix;
            case BandTarget::Level:        return (float) b.levelDb;
            case BandTarget::Pan:          return (float) b.pan;
            case BandTarget::Width:        return (float) b.width;
            case BandTarget::Feedback:     return (float) b.feedback;
            case BandTarget::FeedbackFreq: return (float) b.feedbackFreqHz;
            case BandTarget::Dynamics:     return (float) b.dynamics;
            case BandTarget::ToneBass:     return (float) b.toneBassDb;
            case BandTarget::ToneMid:      return (float) b.toneMidDb;
            case BandTarget::ToneTreble:   return (float) b.toneTrebleDb;
            case BandTarget::TonePresence: return (float) b.tonePresenceDb;
        }
    }
    return 0.0f;
}

} // namespace ejder
