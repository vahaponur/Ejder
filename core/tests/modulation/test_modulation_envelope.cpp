// The envelope followers: the time-constant convention of attack and release, the dB window
// and the sensitivity in front of it, source selection, and the smoothness of the output.
//
// Convention under test (see Modulation.h): the level (peak of the control block, linear) plus
// the sensitivity is mapped from -48 .. 0 dB to 0 .. 1; that value is followed by a one-pole
// detector, so after a step the remaining distance shrinks by e per attack / release time.

#include "tfw.h"

#include "ejder/Modulation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr int kBlock = 32;

double dbToLinear (double db) { return std::pow (10.0, db / 20.0); }

ModulationEngine::Levels levelOn (EnvSource source, double linear)
{
    ModulationEngine::Levels levels;
    levels.value[(int) source] = (float) linear;
    return levels;
}

ModParams envelope1 (double attackMs, double releaseMs, double sensitivityDb = 0.0, EnvSource source = EnvSource::Input)
{
    ModParams p;
    p.envs[0].attackMs = attackMs;
    p.envs[0].releaseMs = releaseMs;
    p.envs[0].sensitivityDb = sensitivityDb;
    p.envs[0].source = source;
    return p;
}

ModulationEngine makeEngine (double sampleRate, const ModParams& params)
{
    ModulationEngine mod;
    mod.prepare (sampleRate);
    mod.setParams (params);
    return mod;
}

double env1 (const ModulationEngine& mod) { return (double) mod.sourceValue (ModSource::Env1); }

/** The value an input level settles at, read after a long hold with fast time constants. */
double settledValue (double levelLinear, double sensitivityDb)
{
    ModulationEngine mod = makeEngine (48000.0, envelope1 (0.1, 5.0, sensitivityDb));
    for (int i = 0; i < 3000; ++i)
        mod.advance (levelOn (EnvSource::Input, levelLinear), kBlock);
    return env1 (mod);
}
} // namespace

//======================================================================================
TEST_CASE ("attack and release are one-pole time constants: 63.2 % of a step per time constant")
{
    // 48 kHz, attack 10 ms = 480 samples = 15 control blocks, release 200 ms = 300 blocks.
    const double sampleRate = 48000.0, attackMs = 10.0, releaseMs = 200.0;
    ModulationEngine mod = makeEngine (sampleRate, envelope1 (attackMs, releaseMs));
    CHECK (env1 (mod) == 0.0);

    // Silence -> 0 dBFS: the mapped level steps from 0 to 1.
    double worst = 0.0;
    for (int block = 1; block <= 150; ++block)
    {
        mod.advance (levelOn (EnvSource::Input, 1.0), kBlock);
        const double t = block * kBlock / sampleRate;
        worst = std::max (worst, std::abs (env1 (mod) - (1.0 - std::exp (-t / (attackMs * 0.001)))));
        if (block == 15)
            CHECK_NEAR (env1 (mod), 1.0 - std::exp (-1.0), 1.0e-6); // 0.632121 after one attack time
        if (block == 30)
            CHECK_NEAR (env1 (mod), 1.0 - std::exp (-2.0), 1.0e-6); // 0.864665 after two
    }
    CHECK_MSG (worst <= 1.0e-6, "attack curve off by %.3g", worst);

    for (int block = 0; block < 2000; ++block)
        mod.advance (levelOn (EnvSource::Input, 1.0), kBlock);
    CHECK (env1 (mod) == 1.0); // settled, exactly

    // 0 dBFS -> silence.
    worst = 0.0;
    for (int block = 1; block <= 900; ++block)
    {
        mod.advance (levelOn (EnvSource::Input, 0.0), kBlock);
        const double t = block * kBlock / sampleRate;
        worst = std::max (worst, std::abs (env1 (mod) - std::exp (-t / (releaseMs * 0.001))));
        if (block == 300)
            CHECK_NEAR (env1 (mod), std::exp (-1.0), 1.0e-6); // 0.367879 after one release time
        if (block == 600)
            CHECK_NEAR (env1 (mod), std::exp (-2.0), 1.0e-6);
    }
    CHECK_MSG (worst <= 1.0e-6, "release curve off by %.3g", worst);

    // Steps between levels inside the window: -36 dB (0.25) -> -12 dB (0.75) -> -24 dB (0.5).
    ModulationEngine steps = makeEngine (sampleRate, envelope1 (attackMs, releaseMs));
    for (int block = 0; block < 5000; ++block)
        steps.advance (levelOn (EnvSource::Input, dbToLinear (-36.0)), kBlock);
    CHECK_NEAR (env1 (steps), 0.25, 1.0e-6);
    for (int block = 0; block < 15; ++block)
        steps.advance (levelOn (EnvSource::Input, dbToLinear (-12.0)), kBlock);
    const double afterAttack = 0.75 - 0.5 * std::exp (-1.0);
    CHECK_NEAR (env1 (steps), afterAttack, 1.0e-6);
    for (int block = 0; block < 300; ++block)
        steps.advance (levelOn (EnvSource::Input, dbToLinear (-24.0)), kBlock);
    CHECK_NEAR (env1 (steps), 0.5 + (afterAttack - 0.5) * std::exp (-1.0), 1.0e-6);

    // Times are times: the same curve at every sample rate and for every block length.
    for (double rate : { 8000.0, 44100.0, 96000.0, 192000.0, 384000.0 })
    {
        ModulationEngine other = makeEngine (rate, envelope1 (attackMs, releaseMs));
        other.advance (levelOn (EnvSource::Input, 1.0), (int) std::lround (rate * 0.010)); // one attack time in one go
        CHECK_NEAR (env1 (other), 1.0 - std::exp (-1.0), 1.0e-6);
        const int releaseSamples = (int) std::lround (rate * 0.200);
        for (int done = 0; done < releaseSamples;)
        {
            const int n = std::min (releaseSamples - done, 100);
            other.advance (levelOn (EnvSource::Input, 0.0), n);
            done += n;
        }
        CHECK_NEAR (env1 (other), (1.0 - std::exp (-1.0)) * std::exp (-1.0), 1.0e-6);
    }
}

TEST_CASE ("the whole range of attack and release times, and values outside it")
{
    const double sampleRate = 48000.0;
    struct Case
    {
        double attackMs, releaseMs, effectiveAttackMs, effectiveReleaseMs;
    };
    const Case cases[] = {
        { 0.1, 5.0, 0.1, 5.0 },            // the shortest
        { 500.0, 5000.0, 500.0, 5000.0 },  // the longest
        { 0.0, 1.0, 0.1, 5.0 },            // below the range: clamped
        { 1.0e9, 1.0e9, 500.0, 5000.0 },   // above the range: clamped
        { std::nan (""), std::nan (""), 10.0, 200.0 }, // unusable: the defaults
    };
    for (const Case& c : cases)
    {
        ModulationEngine mod = makeEngine (sampleRate, envelope1 (c.attackMs, c.releaseMs));
        const int attackBlocks = 40;
        for (int block = 0; block < attackBlocks; ++block)
            mod.advance (levelOn (EnvSource::Input, 1.0), kBlock);
        const double risen = 1.0 - std::exp (-attackBlocks * kBlock / (sampleRate * c.effectiveAttackMs * 0.001));
        CHECK_NEAR (env1 (mod), risen, 1.0e-6);

        const int releaseBlocks = 200;
        for (int block = 0; block < releaseBlocks; ++block)
            mod.advance (levelOn (EnvSource::Input, 0.0), kBlock);
        CHECK_NEAR (env1 (mod), risen * std::exp (-releaseBlocks * kBlock / (sampleRate * c.effectiveReleaseMs * 0.001)), 1.0e-6);
    }
}

//======================================================================================
TEST_CASE ("dB window: -48 dBFS -> 0, 0 dBFS -> 1, linear in dB, clamped; sensitivity shifts the window")
{
    CHECK (ModulationEngine::kEnvelopeFloorDb == -48.0);
    CHECK (ModulationEngine::kEnvelopeCeilingDb == 0.0);

    struct Point
    {
        double levelDb, sensitivityDb, expected;
    };
    const Point points[] = {
        { 0.0, 0.0, 1.0 },     { -6.0, 0.0, 0.875 },  { -12.0, 0.0, 0.75 },   { -24.0, 0.0, 0.5 },
        { -36.0, 0.0, 0.25 },  { -47.0, 0.0, 1.0 / 48.0 }, { -48.0, 0.0, 0.0 }, { -60.0, 0.0, 0.0 },
        { 6.0, 0.0, 1.0 },     { 40.0, 0.0, 1.0 },    // above full scale: clamped at 1
        { -30.0, 12.0, 0.625 },  // sensitivity is a gain in front: -30 dBFS + 12 dB = -18 dB
        { 0.0, -24.0, 0.5 },   { -60.0, 24.0, 0.25 }, { -72.0, 24.0, 0.0 },
        { -30.0, 100.0, 0.875 }, // a sensitivity above its range counts as +24 dB: -6 dB
    };
    std::printf ("    level (dBFS)   sensitivity (dB)   output\n");
    for (const Point& p : points)
    {
        const double value = settledValue (dbToLinear (p.levelDb), p.sensitivityDb);
        std::printf ("    %8.1f       %8.1f           %.6f\n", p.levelDb, p.sensitivityDb, value);
        CHECK_NEAR (value, p.expected, 1.0e-6);
    }
    CHECK (settledValue (0.0, 0.0) == 0.0);
    CHECK (settledValue (0.0, 24.0) == 0.0); // silence stays silence at any sensitivity

    // Levels that make no sense are harmless: NaN counts as silence, infinity as "very loud",
    // a negative level by its magnitude.
    CHECK (settledValue (std::nan (""), 0.0) == 0.0);
    CHECK (settledValue (std::numeric_limits<double>::infinity(), 0.0) == 1.0);
    CHECK_NEAR (settledValue (-dbToLinear (-12.0), 0.0), 0.75, 1.0e-6);
}

TEST_CASE ("each follower listens to the source it is given")
{
    for (int listenTo = 0; listenTo < kNumEnvSources; ++listenTo)
    {
        ModParams params = envelope1 (0.1, 5.0, 0.0, (EnvSource) listenTo);
        params.envs[1].source = (EnvSource) ((listenTo + 3) % kNumEnvSources);
        params.envs[1].attackMs = 0.1;
        ModulationEngine mod = makeEngine (48000.0, params);

        for (int active = 0; active < kNumEnvSources; ++active)
        {
            mod.reset();
            for (int block = 0; block < 400; ++block)
                mod.advance (levelOn ((EnvSource) active, dbToLinear (-12.0)), kBlock);
            CHECK_NEAR (mod.sourceValue (ModSource::Env1), active == listenTo ? 0.75 : 0.0, 1.0e-6);
            CHECK_NEAR (mod.sourceValue (ModSource::Env2), active == (listenTo + 3) % kNumEnvSources ? 0.75 : 0.0, 1.0e-6);
        }
    }

    // An out-of-range source index is clamped to the nearest valid one.
    ModParams params = envelope1 (0.1, 5.0, 0.0, (EnvSource) 99);
    ModulationEngine mod = makeEngine (48000.0, params);
    for (int block = 0; block < 400; ++block)
        mod.advance (levelOn (EnvSource::Band6, 1.0), kBlock);
    CHECK_NEAR (mod.sourceValue (ModSource::Env1), 1.0, 1.0e-6);
}

//======================================================================================
TEST_CASE ("no zipper: steady input gives a steady output, and block-wise peak detection adds no ripple of its own")
{
    const double sampleRate = 48000.0;

    // A constant level: monotone approach, then exactly constant.
    {
        ModulationEngine mod = makeEngine (sampleRate, envelope1 (10.0, 200.0));
        double previous = 0.0;
        int reversals = 0, changesAfterSettling = 0;
        for (int block = 0; block < 6000; ++block)
        {
            mod.advance (levelOn (EnvSource::Input, dbToLinear (-9.0)), kBlock);
            reversals += env1 (mod) < previous;
            changesAfterSettling += block > 3000 && env1 (mod) != previous;
            previous = env1 (mod);
        }
        CHECK (reversals == 0);
        CHECK (changesAfterSettling == 0);
        CHECK_NEAR (previous, (48.0 - 9.0) / 48.0, 1.0e-6);
    }

    // Real signals: the peak of every 32-sample block of a sine. The follower sees a level that
    // dips between the peaks of the waveform; what is left of that after the release smoothing
    // is the ripple any envelope follower with this release time has, at most
    // 1 - exp (-half period / release) of the range.
    struct Case
    {
        double frequency, levelDb, releaseMs;
    };
    const Case cases[] = { { 1000.0, -6.0, 200.0 }, { 200.0, -6.0, 200.0 }, { 60.0, 0.0, 200.0 }, { 60.0, 0.0, 2000.0 }, { 30.0, -12.0, 50.0 } };
    std::printf ("    sine (Hz)   level (dBFS)   release (ms)   mean output   ripple (peak to peak)   one-pole bound\n");
    for (const Case& c : cases)
    {
        ModulationEngine mod = makeEngine (sampleRate, envelope1 (1.0, c.releaseMs));
        double lowest = 2.0, highest = -1.0, sum = 0.0;
        int count = 0;
        const int totalBlocks = (int) (sampleRate * 12.0 / kBlock);
        for (int block = 0; block < totalBlocks; ++block)
        {
            double peak = 0.0;
            for (int i = 0; i < kBlock; ++i)
                peak = std::max (peak, std::abs (dbToLinear (c.levelDb) * std::sin (2.0 * kPi * c.frequency * (block * kBlock + i) / sampleRate)));
            mod.advance (levelOn (EnvSource::Input, peak), kBlock);
            if (block > totalBlocks * 3 / 4)
            {
                lowest = std::min (lowest, env1 (mod));
                highest = std::max (highest, env1 (mod));
                sum += env1 (mod);
                ++count;
            }
        }
        const double ripple = highest - lowest;
        const double bound = 1.0 - std::exp (-0.5 / c.frequency / (c.releaseMs * 0.001));
        std::printf ("    %7.0f     %6.1f         %6.0f         %.5f       %.5f                 %.5f\n", c.frequency, c.levelDb,
                     c.releaseMs, sum / count, ripple, bound);
        CHECK_MSG (ripple <= bound, "%.0f Hz, release %.0f ms: ripple %.5f above the bound %.5f", c.frequency, c.releaseMs, ripple, bound);
        // The peaks of the output reach the true level of the sine.
        CHECK_NEAR (highest, (48.0 + c.levelDb) / 48.0, 0.002);
    }

    // Parameter changes never make the output jump: it only ever moves by the fraction of the
    // remaining distance that the attack / release coefficient allows per block.
    ModParams params = envelope1 (10.0, 200.0);
    ModulationEngine mod = makeEngine (sampleRate, params);
    for (int block = 0; block < 100; ++block)
        mod.advance (levelOn (EnvSource::Input, dbToLinear (-24.0)), kBlock);
    const double before = env1 (mod);
    params.envs[0].sensitivityDb = 12.0;
    params.envs[0].attackMs = 50.0;
    params.envs[0].source = EnvSource::Band2;
    mod.setParams (params);
    CHECK (env1 (mod) == before);
    mod.advance (levelOn (EnvSource::Band2, dbToLinear (-24.0)), kBlock);
    const double target = 0.75; // -24 dBFS + 12 dB
    CHECK_NEAR (env1 (mod), target + (before - target) * std::exp (-kBlock / (sampleRate * 0.050)), 1.0e-6);
}

TEST_CASE ("the trajectory does not depend on how the control block is subdivided")
{
    // A new random level between -70 dBFS and +3 dBFS every 300 control blocks; within a block
    // the same level is given for every part of it.
    std::mt19937 rng (77);
    std::uniform_real_distribution<double> levelDb (-70.0, 3.0);
    std::vector<double> levels (6000);
    for (size_t i = 0; i < levels.size(); ++i)
        levels[i] = i % 300 == 0 ? dbToLinear (levelDb (rng)) : levels[i - 1];

    for (double sampleRate : { 44100.0, 192000.0 })
    {
        ModParams params = envelope1 (3.0, 80.0, 6.0);
        params.envs[1].attackMs = 0.1;
        params.envs[1].releaseMs = 5000.0;
        const std::vector<std::vector<int>> subdivisions = { { 32 }, { 16, 16 }, { 5, 27 }, { 1, 30, 1 }, std::vector<int> (32, 1) };

        std::vector<std::vector<float>> runs;
        for (const auto& parts : subdivisions)
        {
            ModulationEngine mod = makeEngine (sampleRate, params);
            std::vector<float> run;
            for (double level : levels)
            {
                for (int n : parts)
                    mod.advance (levelOn (EnvSource::Input, level), n);
                run.push_back (mod.sourceValue (ModSource::Env1));
                run.push_back (mod.sourceValue (ModSource::Env2));
            }
            runs.push_back (run);
        }
        for (size_t r = 1; r < runs.size(); ++r)
        {
            double worst = 0.0;
            for (size_t i = 0; i < runs[0].size(); ++i)
                worst = std::max (worst, (double) std::abs (runs[r][i] - runs[0][i]));
            CHECK_MSG (worst <= 2.0e-7, "subdivision %d at %.0f Hz: differs by %.3g", (int) r, sampleRate, worst);
        }
        // The first follower really was moving: it covers a good part of its range.
        float lowest = 1.0f, highest = 0.0f;
        for (size_t i = 2000; i < runs[0].size(); i += 2)
        {
            lowest = std::min (lowest, runs[0][i]);
            highest = std::max (highest, runs[0][i]);
        }
        CHECK (highest - lowest > 0.3f);
    }
}

TEST_CASE ("silence: the output reaches exactly 0 and stays there")
{
    ModulationEngine mod = makeEngine (48000.0, envelope1 (10.0, 200.0));
    for (int block = 0; block < 200; ++block)
        mod.advance (levelOn (EnvSource::Input, 1.0), kBlock);
    CHECK (mod.sourceValue (ModSource::Env1) > 0.99f);

    int blocksUntilZero = -1;
    for (int block = 0; block < 20000 && blocksUntilZero < 0; ++block)
    {
        mod.advance (levelOn (EnvSource::Input, 0.0), kBlock);
        if (mod.sourceValue (ModSource::Env1) == 0.0f)
            blocksUntilZero = block + 1;
    }
    // exp (-t / 0.2 s) falls below the 1e-9 at which the state is snapped after 4.14 s.
    CHECK_MSG (blocksUntilZero > 0 && std::abs (blocksUntilZero * kBlock / 48000.0 - 4.145) < 0.01, "zero after %d blocks", blocksUntilZero);
    for (int block = 0; block < 100; ++block)
    {
        mod.advance (levelOn (EnvSource::Input, 0.0), kBlock);
        CHECK (mod.sourceValue (ModSource::Env1) == 0.0f);
    }
    CHECK (mod.sourceValue (ModSource::Env2) == 0.0f);
}

TFW_MAIN()
