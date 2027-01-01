// Audit: the code paths added or changed by the audit (feedback loop scaling, modulation
// followers, safety stage) under the engine's standing requirements: output independent of the
// host's block sizes, and finite, bounded output at every sample rate and channel count.

#include "audit_util.h"

using namespace audit;

namespace
{
EngineParams busy (int numBands, CrossoverMode mode, Quality quality)
{
    EngineParams p = paramsWithBands (numBands, mode, quality);
    const Style styles[kMaxBands] = { Style::HotStack, Style::Decimate, Style::Fuzz, Style::Exciter, Style::CrunchAmp, Style::BitCrush };
    for (int b = 0; b < kMaxBands; ++b)
    {
        auto& band = p.bands[(size_t) b];
        band.style = styles[b];
        band.drive = 0.6;
        band.feedback = 0.8;
        band.feedbackFreqHz = 90.0 * (1 << b);
        band.dynamics = b % 2 == 0 ? 0.5 : -0.5;
        band.mix = 0.9;
    }
    const LfoShape shapes[kNumLfos] = { LfoShape::Sine, LfoShape::Square, LfoShape::SampleAndHold, LfoShape::SawUp };
    const double rates[kNumLfos] = { 9.0, 3.0, 20.0, 40.0 };
    for (int i = 0; i < kNumLfos; ++i)
    {
        p.mod.lfos[(size_t) i].shape = shapes[i];
        p.mod.lfos[(size_t) i].rateHz = rates[i];
    }
    int slot = 0;
    auto route = [&] (ModSource source, int target, double depth) { p.mod.slots[(size_t) slot++] = { source, target, depth }; };
    route (ModSource::Lfo1, target::band (0, BandTarget::Drive), 0.7); // down to 0 and up to 1
    route (ModSource::Lfo2, target::band (1, BandTarget::Feedback), 0.9);
    route (ModSource::Lfo3, target::band (2, BandTarget::Level), 0.2);
    route (ModSource::Lfo4, target::band (0, BandTarget::Pan), 0.5);
    route (ModSource::Lfo4, target::band (1, BandTarget::Mix), 0.4);
    route (ModSource::Lfo2, target::outputGain, 0.1);
    route (ModSource::Lfo3, target::inputGain, 0.15);
    route (ModSource::Lfo1, target::globalMix, 0.3);
    route (ModSource::Lfo4, target::band (2, BandTarget::Width), 0.5);
    route (ModSource::Lfo1, target::band (1, BandTarget::Drive), -0.6);
    route (ModSource::Env1, target::band (2, BandTarget::Drive), 0.5);
    return p;
}

Buffer renderIrregular (const EngineParams& p, double rate, const Buffer& in, std::uint64_t seed, bool oneBlock)
{
    Engine engine;
    engine.prepare (rate, 512, (int) in.size());
    engine.setParams (p);
    Buffer b = in;
    const int total = (int) b[0].size();
    Random random (seed);
    for (int pos = 0; pos < total;)
    {
        const int choice = random.integer (0, 5);
        const int wanted = oneBlock ? total : (choice == 0 ? 1 : choice == 1 ? 8192 : choice == 2 ? 7 : random.integer (1, 700));
        const int n = std::min (wanted, total - pos);
        float* io[2] = { b[0].data() + pos, b.size() > 1 ? b[1].data() + pos : nullptr };
        engine.process (io, (int) b.size(), n);
        pos += n;
    }
    return b;
}
} // namespace

TEST_CASE ("block sizes 1 .. 8192 give the same output with feedback and modulation at work")
{
    for (CrossoverMode mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        for (Quality quality : { Quality::x1, Quality::x4 })
        {
            const EngineParams p = busy (3, mode, quality);
            const Buffer in = noise (2, 60000, 21, 1.5f); // loud enough to reach the safety stage now and then
            const Buffer whole = renderIrregular (p, 48000.0, in, 1, true);
            const Buffer chopped = renderIrregular (p, 48000.0, in, 2, false);
            const double residual = residualDb (chopped, whole, 0, 0);
            CHECK (allFinite (whole));
            CHECK_MSG (residual <= -100.0, "%s phase, %dx: %.1f dB", modeName (mode), oversamplingFactor (quality), residual);
        }
}

TEST_CASE ("22.05 .. 384 kHz, mono and stereo: finite and bounded with everything at work, silent after the input stops")
{
    for (double rate : { 22050.0, 44100.0, 96000.0, 192000.0, 384000.0 })
        for (int channels : { 1, 2 })
        {
            const int total = (int) (1.2 * rate), burst = (int) (0.4 * rate);
            Buffer in = noise (channels, total, 33, 4.0f); // +12 dBFS
            for (auto& ch : in)
                std::fill (ch.begin() + burst, ch.end(), 0.0f);

            EngineParams p = busy (kMaxBands, CrossoverMode::MinimumPhase, Quality::x8);
            for (auto& band : p.bands)
                band.feedback = 1.0;
            const Buffer out = renderIrregular (p, rate, in, 5, false);
            CHECK_MSG (allFinite (out), "%.0f Hz, %d ch: not finite", rate, channels);
            // Six bands, each held at +12 dBFS by the safety stage, the dry share on top, +4.8 dB
            // of output gain modulation and the pan law's +3 dB: far below this in practice.
            CHECK_MSG (peak (out) < 64.0, "%.0f Hz, %d ch: peak %.1f dBFS", rate, channels, gainToDb (peak (out)));

            // The same band set without feedback is silent 0.5 s after its input.
            for (auto& band : p.bands)
                band.feedback = 0.0;
            p.mod.slots[1] = {};
            const Buffer dry = renderIrregular (p, rate, in, 6, false);
            CHECK_MSG (peak (dry, total - (int) (0.2 * rate)) < 1.0e-4, "%.0f Hz, %d ch: %.1f dBFS left", rate, channels,
                       gainToDb (peak (dry, total - (int) (0.2 * rate)), -300.0));
        }
}

TFW_MAIN()
