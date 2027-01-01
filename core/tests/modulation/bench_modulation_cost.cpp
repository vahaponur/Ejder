// Cost of the modulation system per control block: one advance() over 32 samples followed by
// apply() for all 81 targets, which is what the engine does at every control tick. The brief
// asks for "negligible: well under a microsecond per control block".
//
// Three loads: nothing routed (the default), a typical patch, and the worst case (four Drift
// LFOs, sixteen slots, every logarithmic target modulated, levels changing every block). The
// per-host-block calls (setParams with unchanged parameters, setTransport) are timed separately.
//
// Build in Release. Run without arguments.

#include "ejder/Modulation.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace ejder;

namespace
{
constexpr int kBlock = 32;
using Clock = std::chrono::steady_clock;

struct Scenario
{
    const char* name;
    ModParams params;
    bool playing;
};

ModParams typicalPatch()
{
    ModParams p;
    p.lfos[0] = { LfoShape::Sine, false, 0.8, 8, 0.0 };
    p.lfos[1] = { LfoShape::Triangle, true, 1.0, 8, 0.25 };
    p.envs[0] = { EnvSource::Input, 10.0, 200.0, 0.0 };
    p.envs[1] = { EnvSource::Band2, 2.0, 80.0, 6.0 };
    p.slots[0] = { ModSource::Lfo1, target::band (0, BandTarget::Drive), 0.3 };
    p.slots[1] = { ModSource::Lfo2, target::band (1, BandTarget::Pan), 0.5 };
    p.slots[2] = { ModSource::Env1, target::band (1, BandTarget::Drive), 0.4 };
    p.slots[3] = { ModSource::Env2, target::band (2, BandTarget::Level), -0.2 };
    p.slots[4] = { ModSource::Lfo1, target::crossover (0), 0.1 };
    p.slots[5] = { ModSource::Lfo2, target::band (0, BandTarget::FeedbackFreq), 0.2 };
    return p;
}

ModParams worstCase()
{
    ModParams p;
    for (int l = 0; l < kNumLfos; ++l)
        p.lfos[(size_t) l] = { LfoShape::SmoothRandom, l % 2 == 1, 40.0, 16, 0.1 * l };
    p.envs[0] = { EnvSource::Input, 0.1, 5.0, 12.0 };
    p.envs[1] = { EnvSource::Sidechain, 0.1, 5.0, -12.0 };
    // All eleven logarithmic targets, then five more slots on top of them.
    for (int i = 0; i < kNumModSlots; ++i)
    {
        const int k = i % 11;
        const int t = k < kMaxCrossovers ? target::crossover (k) : target::band (k - kMaxCrossovers, BandTarget::FeedbackFreq);
        p.slots[(size_t) i] = { (ModSource) (1 + i % 6), t, 0.05 + 0.01 * i };
    }
    return p;
}

struct Result
{
    double advance = 0.0, apply = 0.0, both = 0.0; // ns per control block
};

Result measure (const Scenario& scenario)
{
    ModulationEngine mod;
    mod.prepare (48000.0);
    mod.setParams (scenario.params);
    mod.setTransport (Transport { 128.0, 0.0, scenario.playing }, 0);

    // Levels that change every block, so that the followers never rest.
    std::vector<ModulationEngine::Levels> levels (64);
    for (size_t i = 0; i < levels.size(); ++i)
        for (int s = 0; s < kNumEnvSources; ++s)
            levels[i].value[s] = (float) (0.02 + 0.9 * std::abs (std::sin (0.37 * (double) (i + 3 * (size_t) s))));

    // Base values in the middle of each range.
    double bases[target::count] {};
    for (int t = 1; t < target::count; ++t)
        bases[t] = ModulationEngine::fromNormalised (t, 0.4);

    const int reps = 200000;
    Result best { 1.0e30, 1.0e30, 1.0e30 };
    double checksum = 0.0;
    const auto nsPerBlock = [] (Clock::time_point a, Clock::time_point b)
    {
        return std::chrono::duration<double, std::nano> (b - a).count() / reps;
    };

    for (int trial = 0; trial < 9; ++trial)
    {
        auto t0 = Clock::now();
        for (int r = 0; r < reps; ++r)
        {
            mod.advance (levels[(size_t) r & 63], kBlock);
            checksum += mod.sourceValue (ModSource::Lfo1);
        }
        auto t1 = Clock::now();
        best.advance = std::min (best.advance, nsPerBlock (t0, t1));

        t0 = Clock::now();
        for (int r = 0; r < reps; ++r)
        {
            bases[1 + r % 80] += 1.0e-9; // keeps the compiler from hoisting the loop below
            for (int t = 0; t < target::count; ++t)
                checksum += mod.apply (t, bases[t]);
        }
        t1 = Clock::now();
        best.apply = std::min (best.apply, nsPerBlock (t0, t1));

        t0 = Clock::now();
        for (int r = 0; r < reps; ++r)
        {
            mod.advance (levels[(size_t) r & 63], kBlock);
            for (int t = 0; t < target::count; ++t)
                checksum += mod.apply (t, bases[t]);
        }
        t1 = Clock::now();
        best.both = std::min (best.both, nsPerBlock (t0, t1));
    }
    if (! std::isfinite (checksum))
        std::printf ("non-finite result\n");
    return best;
}
} // namespace

int main()
{
    const Scenario scenarios[] = {
        { "nothing routed (default)", ModParams {}, false },
        { "typical patch, 6 slots", typicalPatch(), true },
        { "worst case, 16 slots", worstCase(), true },
    };

    std::printf ("ns per control block of 32 samples (best of 9 runs of 200000 blocks)\n");
    std::printf ("  load                        advance()   81 x apply()   advance + 81 x apply   share of real time at 48 kHz\n");
    for (const Scenario& s : scenarios)
    {
        const Result r = measure (s);
        std::printf ("  %-26s  %8.1f     %8.1f        %8.1f              %.4f %%\n", s.name, r.advance, r.apply, r.both,
                     r.both * 1.0e-9 / (kBlock / 48000.0) * 100.0);
    }

    // Once per host block: setParams with unchanged parameters and setTransport.
    ModulationEngine mod;
    mod.prepare (48000.0);
    const ModParams params = worstCase();
    mod.setParams (params);
    const int reps = 200000;
    double bestParams = 1.0e30, bestTransport = 1.0e30, checksum = 0.0;
    for (int trial = 0; trial < 9; ++trial)
    {
        auto t0 = Clock::now();
        for (int r = 0; r < reps; ++r)
        {
            mod.setParams (params);
            checksum += mod.sourceValue (ModSource::Lfo2);
        }
        auto t1 = Clock::now();
        bestParams = std::min (bestParams, std::chrono::duration<double, std::nano> (t1 - t0).count() / reps);

        t0 = Clock::now();
        for (int r = 0; r < reps; ++r)
        {
            mod.setTransport (Transport { 128.0, r * 0.01, true }, mod.getSamplePosition());
            checksum += mod.sourceValue (ModSource::Lfo2);
        }
        t1 = Clock::now();
        bestTransport = std::min (bestTransport, std::chrono::duration<double, std::nano> (t1 - t0).count() / reps);
    }
    std::printf ("\nns per call, once per host block (worst-case patch): setParams with unchanged parameters %.1f, setTransport %.1f\n",
                 bestParams, bestTransport);
    return std::isfinite (checksum) ? 0 : 1;
}
