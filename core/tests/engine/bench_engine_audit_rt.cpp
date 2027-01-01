// Audit: the worst single callback of the engine while everything that can happen on the audio
// thread happens (structure changes, style changes, linear-phase redesigns under modulation,
// restarts), and the cost of the callbacks after the input has stopped (denormals).
// 48 kHz stereo, 512-sample blocks: one callback may take 10.67 ms.
//
//   bench_engine_audit_rt [sampleRate]

#include "audit_util.h"

#include <chrono>

using namespace audit;

namespace
{
constexpr int kBlock = 512;

EngineParams heavy (CrossoverMode mode, Quality quality)
{
    EngineParams p = paramsWithBands (kMaxBands, mode, quality);
    const Style styles[kMaxBands] = { Style::Transformer, Style::HotTape, Style::HotStack, Style::LeadAmp, Style::Fuzz, Style::Decimate };
    for (int b = 0; b < kMaxBands; ++b)
    {
        auto& band = p.bands[(size_t) b];
        band.style = styles[b];
        band.drive = 0.7;
        band.feedback = 0.9;
        band.feedbackFreqHz = 60.0 * (1 << b);
        band.dynamics = b % 2 == 0 ? 0.6 : -0.6;
        band.toneTrebleDb = 4.0;
        band.toneBassDb = -3.0;
        band.mix = 0.8;
    }
    return p;
}

struct Timing
{
    double meanUs = 0.0, worstUs = 0.0;
};

/** Runs `blocks` callbacks; before each one `edit (index, params)` may change the parameters. */
template <typename Edit>
Timing run (Engine& engine, EngineParams p, int blocks, double inputLevel, Edit edit, std::uint64_t seed = 1)
{
    Random random (seed);
    std::vector<float> left ((size_t) kBlock), right ((size_t) kBlock);
    Timing t;
    for (int i = 0; i < blocks; ++i)
    {
        for (int k = 0; k < kBlock; ++k)
        {
            left[(size_t) k] = (float) (inputLevel * random.range (-1.0, 1.0));
            right[(size_t) k] = (float) (inputLevel * random.range (-1.0, 1.0));
        }
        float* io[2] = { left.data(), right.data() };
        edit (i, p);
        const auto start = std::chrono::steady_clock::now();
        engine.setParams (p);
        engine.process (io, 2, kBlock);
        const double us = std::chrono::duration<double, std::micro> (std::chrono::steady_clock::now() - start).count();
        t.meanUs += us / blocks;
        t.worstUs = std::max (t.worstUs, us);
    }
    return t;
}

void report (const char* name, const Timing& t, double budgetUs)
{
    std::printf ("  %-62s mean %7.1f us (%5.2f %%)   worst %7.1f us (%5.2f %%)\n", name, t.meanUs, 100.0 * t.meanUs / budgetUs, t.worstUs,
                 100.0 * t.worstUs / budgetUs);
}
} // namespace

int main (int argc, char** argv)
{
    const double rate = argc > 1 ? std::atof (argv[1]) : 48000.0;
    const double budgetUs = 1.0e6 * kBlock / rate;
    std::printf ("WORST CALLBACK  %.0f Hz stereo, %d-sample blocks, 6 bands with feedback, dynamics and tone (budget %.0f us)\n", rate, kBlock, budgetUs);

    {
        const auto start = std::chrono::steady_clock::now();
        Engine first;
        first.prepare (rate, kBlock, 2);
        const auto middle = std::chrono::steady_clock::now();
        Engine second;
        second.prepare (rate, kBlock, 2);
        std::printf (" prepare(): first engine of the process %.1f ms (includes the loop tuning measurement), every further one %.1f ms\n",
                     std::chrono::duration<double, std::milli> (middle - start).count(),
                     std::chrono::duration<double, std::milli> (std::chrono::steady_clock::now() - middle).count());
    }

    auto nothing = [] (int, EngineParams&) {};
    for (CrossoverMode mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
    {
        std::printf (" %s phase\n", modeName (mode));
        Engine engine;
        engine.prepare (rate, kBlock, 2);
        const EngineParams base = heavy (mode, Quality::x8);

        report ("8x, steady", run (engine, base, 1500, 0.25, nothing), budgetUs);

        EngineParams modulated = base;
        for (int i = 0; i < kNumLfos; ++i)
            modulated.mod.lfos[(size_t) i].rateHz = 0.7 + 9.0 * i;
        for (int i = 0; i < kMaxCrossovers; ++i)
            modulated.mod.slots[(size_t) i] = { (ModSource) (1 + i % kNumLfos), target::crossover (i), 0.08 };
        for (int b = 0; b < kMaxBands; ++b)
            modulated.mod.slots[(size_t) (kMaxCrossovers + b)] = { (ModSource) (1 + b % kNumLfos), target::band (b, BandTarget::Drive), 0.3 };
        for (int b = 0; b < 5; ++b)
            modulated.mod.slots[(size_t) (kMaxCrossovers + kMaxBands + b)] = { ModSource::Lfo4, target::band (b, BandTarget::FeedbackFreq), 0.2 };
        report ("8x, LFOs on all crossovers, drives and feedback tunings", run (engine, modulated, 1500, 0.25, nothing), budgetUs);

        report ("8x, every style changed every 3rd callback", run (engine, base, 1500, 0.25, [] (int i, EngineParams& p)
        {
            if (i % 3 == 0)
                for (int b = 0; b < kMaxBands; ++b)
                    p.bands[(size_t) b].style = (Style) ((i / 3 * 7 + b * 5) % kNumStyles);
        }), budgetUs);

        report ("structure changed every 2nd callback (bands, slope, mode, quality)", run (engine, base, 1500, 0.25, [] (int i, EngineParams& p)
        {
            if (i % 2 == 0)
            {
                const int k = i / 2;
                p.global.numBands = 1 + (k * 5) % kMaxBands;
                p.global.crossoverSlope = (CrossoverSlope) (k % kNumCrossoverSlopes);
                p.global.crossoverMode = (CrossoverMode) ((k / 3) % 2);
                p.global.quality = (Quality) (3 - (k / 2) % 2); // 8x and 4x
            }
        }), budgetUs);

        report ("8x, drive and feedback of every band toggled to 0 and back", run (engine, base, 1500, 0.25, [] (int i, EngineParams& p)
        {
            for (int b = 0; b < kMaxBands; ++b)
            {
                p.bands[(size_t) b].drive = (i / 4 + b) % 2 == 0 ? 0.0 : 0.7;
                p.bands[(size_t) b].feedback = (i / 4 + b) % 2 == 0 ? 0.0 : 0.9;
            }
        }), budgetUs);

        engine.reset();
        report ("8x, first 4 callbacks after reset()", run (engine, base, 4, 0.25, nothing), budgetUs);
    }

    std::printf ("\nDENORMALS  6 bands, 8x, feedback 90 %% everywhere: cost of a callback with signal, then while the input is silent\n");
    Engine engine;
    engine.prepare (rate, kBlock, 2);
    const EngineParams p = heavy (CrossoverMode::MinimumPhase, Quality::x8);
    const int perWindow = (int) (2.0 * rate / kBlock);
    report ("noise at -12 dBFS, 2 s", run (engine, p, perWindow, 0.25, nothing), budgetUs);
    for (int window = 0; window < 8; ++window)
    {
        char name[64];
        std::snprintf (name, sizeof (name), "silence, second %d .. %d", 2 * window, 2 * window + 2);
        report (name, run (engine, p, perWindow, 0.0, nothing), budgetUs);
    }
    report ("input of 1e-30 (below every tidy threshold), 2 s", run (engine, p, perWindow, 1.0e-30, nothing), budgetUs);
    return 0;
}
