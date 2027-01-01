// Acceptance criteria f (modulation) and g (block-size independence).

#include "engine/test_engine_util.h"

using namespace et;

namespace
{
constexpr double kSampleRate = 48000.0;

/** A patch that uses every stage: four bands, four different styles, feedback, dynamics, tone. */
EngineParams busyPatch (CrossoverMode mode, Quality quality)
{
    EngineParams p = paramsWithBands (4, mode, quality);
    p.global.mix = 0.8;
    p.global.inputGainDb = 3.0;
    p.bands[0] = { .style = Style::SoftTriode, .drive = 0.5, .dynamics = 0.5, .toneBassDb = 4.0 };
    p.bands[1] = { .style = Style::Decimate, .drive = 0.5, .mix = 0.7, .pan = -0.3 };
    p.bands[2] = { .style = Style::SineFold, .drive = 0.6, .width = 1.5, .feedback = 0.4, .feedbackFreqHz = 700.0 };
    p.bands[3] = { .style = Style::CrunchAmp, .drive = 0.7, .levelDb = -3.0, .dynamics = -0.4, .tonePresenceDb = -5.0 };
    return p;
}

/** Renders the whole buffer in one process() call, or in the given irregular blocks. */
Buffer renderIn (const EngineParams& p, const Buffer& in, const std::vector<int>& blocks)
{
    Engine e;
    e.prepare (kSampleRate, 512, (int) in.size());
    e.setParams (p);
    Buffer out = in;
    const int total = (int) in[0].size();
    size_t next = 0;
    for (int pos = 0; pos < total;)
    {
        const int n = std::min (total - pos, blocks.empty() ? total : blocks[next++ % blocks.size()]);
        float* io[2] = { out[0].data() + pos, out[1].data() + pos };
        e.process (io, 2, n);
        pos += n;
    }
    return out;
}

std::vector<int> irregularBlocks()
{
    std::vector<int> blocks { 1, 8192, 3, 31, 33, 1, 1, 4096, 17, 512 };
    Random r (99);
    for (int i = 0; i < 400; ++i)
    {
        const double kind = r.next();
        blocks.push_back (kind < 0.5 ? r.integer (1, 64) : (kind < 0.85 ? r.integer (65, 1024) : r.integer (1025, 8192)));
    }
    return blocks;
}
} // namespace

TEST_CASE ("f: an LFO moves drive, a crossover frequency and the global mix over the right range")
{
    EngineParams p = paramsWithBands (2);
    p.global.crossoverHz[0] = 1000.0;
    p.global.mix = 0.5;
    p.bands[0].drive = 0.5;
    p.bands[1].drive = 0.3;
    EngineParams still = p;
    p.mod.lfos[0].rateHz = 2.0;
    p.mod.slots[0] = { ModSource::Lfo1, target::band (0, BandTarget::Drive), 0.5 };
    p.mod.slots[1] = { ModSource::Lfo1, target::crossover (0), 0.25 };
    p.mod.slots[2] = { ModSource::Lfo1, target::globalMix, -0.3 };

    Engine e, reference;
    e.prepare (kSampleRate, 256, 2);
    reference.prepare (kSampleRate, 256, 2);
    e.setParams (p);
    reference.setParams (still);

    const Buffer in = noise (2, 48000, 21);
    Buffer out = in, plain = in;
    double lo[4] = { 9e9, 9e9, 9e9, 9e9 }, hi[4] = { -9e9, -9e9, -9e9, -9e9 };
    const int targets[3] = { target::band (0, BandTarget::Drive), target::crossover (0), target::globalMix };
    for (int pos = 0; pos < 48000; pos += 96)
    {
        render (e, out, pos, pos + 96, 96);
        for (int i = 0; i < 4; ++i)
        {
            const double v = i < 3 ? e.getModulatedValue (targets[i]) : e.getModSourceValue (ModSource::Lfo1);
            lo[i] = std::min (lo[i], v);
            hi[i] = std::max (hi[i], v);
        }
    }
    render (reference, plain);

    // Expected: drive 0.5 +/- 0.5; mix 0.5 -/+ 0.3; the crossover moves a quarter of its
    // logarithmic range (30 Hz .. 18 kHz, 9.23 octaves) either way from 1 kHz.
    const double octaves = 0.25 * std::log2 (kMaxCrossoverHz / kMinCrossoverHz);
    std::printf ("    LFO %.3f .. %.3f; drive %.3f .. %.3f; crossover %.1f .. %.1f Hz (expected %.1f .. %.1f); mix %.3f .. %.3f\n", lo[3], hi[3],
                 lo[0], hi[0], lo[1], hi[1], 1000.0 * std::exp2 (-octaves), 1000.0 * std::exp2 (octaves), lo[2], hi[2]);
    CHECK_NEAR (lo[3], -1.0, 0.01);
    CHECK_NEAR (hi[3], 1.0, 0.01);
    CHECK_NEAR (lo[0], 0.0, 0.01);
    CHECK_NEAR (hi[0], 1.0, 0.01);
    CHECK_NEAR (lo[1] / (1000.0 * std::exp2 (-octaves)), 1.0, 0.02);
    CHECK_NEAR (hi[1] / (1000.0 * std::exp2 (octaves)), 1.0, 0.02);
    CHECK_NEAR (lo[2], 0.2, 0.01);
    CHECK_NEAR (hi[2], 0.8, 0.01);
    CHECK_NEAR (e.getModulatedValue (target::band (1, BandTarget::Drive)), 0.3, 1.0e-6); // not modulated: the base value
    CHECK (e.getModulatedValue (target::none) == 0.0f && e.getModSourceValue (ModSource::None) == 0.0f);

    const double difference = residualDb (out, plain, 0, 0);
    std::printf ("    the modulated output differs from the unmodulated one by %.1f dB\n", difference);
    CHECK (difference > -30.0);
}

TEST_CASE ("f: routings with depth 0 leave the output bit-identical")
{
    EngineParams plain = busyPatch (CrossoverMode::MinimumPhase, Quality::x2), routed = plain;
    routed.mod.lfos[0].rateHz = 7.0;
    routed.mod.slots[0] = { ModSource::Lfo1, target::band (0, BandTarget::Drive), 0.0 };
    routed.mod.slots[1] = { ModSource::Lfo2, target::crossover (1), 0.0 };
    routed.mod.slots[2] = { ModSource::Env1, target::globalMix, 0.0 };
    routed.mod.slots[3] = { ModSource::Env2, target::band (2, BandTarget::FeedbackFreq), 0.0 };

    const Buffer in = noise (2, 24000, 22);
    CHECK (residualDb (renderIn (routed, in, {}), renderIn (plain, in, {}), 0, 0) == -400.0);
}

TEST_CASE ("f: a tempo-synced LFO follows the transport; envelopes follow input and side-chain")
{
    EngineParams p = paramsWithBands (1);
    p.mod.lfos[0] = { LfoShape::SawUp, true, 1.0, 8, 0.0 }; // one cycle per quarter note
    p.mod.envs[0].source = EnvSource::Input;
    p.mod.envs[1].source = EnvSource::Sidechain;
    p.mod.slots[0] = { ModSource::Lfo1, target::band (0, BandTarget::Level), 0.1 };

    Engine e;
    e.prepare (kSampleRate, 512, 2);
    e.setParams (p);

    // Song positions that jump around, as in a looping host. The value read after a block
    // belongs to the last control tick inside it, 480 samples after its start.
    Buffer quiet = silence (2, 512), loud = sine (2, 512, 1000.0, kSampleRate, 0.9f);
    double worst = 0.0;
    for (double ppq : { 0.0, 0.25, 16.7, 3.1, 1000.5, 2.99 })
    {
        e.setTransport ({ 120.0, ppq, true });
        Buffer block = quiet;
        float* io[2] = { block[0].data(), block[1].data() };
        const float* sc[2] = { loud[0].data(), loud[1].data() };
        e.process (io, 2, 512, sc, 2);

        const double position = ppq + 480.0 / kSampleRate * (120.0 / 60.0);
        const double expected = -1.0 + 2.0 * (position - std::floor (position));
        worst = std::max (worst, std::abs (e.getModSourceValue (ModSource::Lfo1) - expected));
    }
    std::printf ("    synced saw vs song position: worst error %.5f; quiet input: ENV1 %.3f, loud side-chain: ENV2 %.3f\n", worst,
                 e.getModSourceValue (ModSource::Env1), e.getModSourceValue (ModSource::Env2));
    CHECK (worst < 0.001);
    CHECK (e.getModSourceValue (ModSource::Env1) == 0.0f);
    CHECK (e.getModSourceValue (ModSource::Env2) > 0.9f);
    CHECK_NEAR (e.getModulatedValue (target::band (0, BandTarget::Level)), 4.8 * e.getModSourceValue (ModSource::Lfo1), 0.01);
}

TEST_CASE ("g: irregular block sizes from 1 to 8192 give the output of one big block")
{
    const Buffer in = noise (2, 60000, 23);
    const auto blocks = irregularBlocks();

    for (auto mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
    {
        const EngineParams p = busyPatch (mode, mode == CrossoverMode::LinearPhase ? Quality::x2 : Quality::x4);
        const Buffer whole = renderIn (p, in, {});
        const double db = residualDb (renderIn (p, in, blocks), whole, 0, 0);
        std::printf ("    static settings, %-7s phase: %.1f dB (target -100)\n", modeName (mode), db);
        CHECK (db <= -100.0);
        CHECK (peak (whole) > 0.1);
    }

    EngineParams p = busyPatch (CrossoverMode::MinimumPhase, Quality::x2);
    p.mod.lfos[0].rateHz = 3.1;
    p.mod.lfos[1] = { LfoShape::Triangle, false, 0.7, 8, 0.25 };
    p.mod.slots[0] = { ModSource::Lfo1, target::band (0, BandTarget::Drive), 0.4 };
    p.mod.slots[1] = { ModSource::Lfo2, target::band (1, BandTarget::Drive), -0.5 };
    p.mod.slots[2] = { ModSource::Lfo1, target::band (3, BandTarget::Drive), 0.3 };
    const double db = residualDb (renderIn (p, in, blocks), renderIn (p, in, {}), 0, 0);
    std::printf ("    free-running LFOs on the drive of three bands: %.1f dB (target -100)\n", db);
    CHECK (db <= -100.0);
}

TFW_MAIN()
