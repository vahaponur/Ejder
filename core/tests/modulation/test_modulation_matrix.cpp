// The routing matrix and the engine as a whole: the modulation rule of ARCHITECTURE.md 4.6
//
//     modulated = denormalise (clamp (normalise (base) + sum (depth * source), 0, 1))
//
// for linear and logarithmic targets, slot activity, exact pass-through of unmodulated targets,
// independence from the way advance() is chopped up, robustness against unusable input, and
// the absence of allocations.

#include "tfw.h"

#include "ejder/Modulation.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <random>
#include <vector>

using namespace ejder;

//======================================================================================
// Every allocation of this executable is counted, so a test can prove that code does not allocate.
namespace
{
std::atomic<long> allocationCount { 0 };
std::vector<int> allocationProbe; // a global, so that its allocation cannot be optimised away
}

void* operator new (std::size_t size)
{
    ++allocationCount;
    if (void* p = std::malloc (size == 0 ? 1 : size))
        return p;
    throw std::bad_alloc();
}

void operator delete (void* p) noexcept { std::free (p); }
void operator delete (void* p, std::size_t) noexcept { std::free (p); }

namespace
{
constexpr int kBlock = 32;
const ModulationEngine::Levels kSilence {};

bool sameBits (double a, double b) { return std::memcmp (&a, &b, sizeof (double)) == 0; }

//======================================================================================
// The rule, written down from the specification with ejder::target::rangeOf.
double normalise (int t, double value)
{
    const target::Range r = target::rangeOf (t);
    return r.logarithmic ? std::log (value / r.min) / std::log (r.max / r.min) : (value - r.min) / (r.max - r.min);
}

double denormalise (int t, double normalised)
{
    const target::Range r = target::rangeOf (t);
    return r.logarithmic ? r.min * std::pow (r.max / r.min, normalised) : r.min + normalised * (r.max - r.min);
}

double expectedValue (int t, double base, double sumOfDepthTimesSource)
{
    return denormalise (t, std::clamp (normalise (t, base) + sumOfDepthTimesSource, 0.0, 1.0));
}

//======================================================================================
/** Parameters that hold LFO `index` at a chosen value while the clock stands at 0 (and nearly
    there for a long time): a 0.01 Hz saw whose phase offset puts it at that value. +1 itself is
    not on a rising saw, so that one is a square in its first half cycle. */
void holdLfoAt (ModParams& p, int index, double value)
{
    LfoParams& l = p.lfos[(size_t) index];
    l.rateHz = 0.01;
    l.tempoSync = false;
    if (value >= 1.0)
    {
        l.shape = LfoShape::Square;
        l.phase = 0.0;
    }
    else
    {
        l.shape = LfoShape::SawUp;
        l.phase = (value + 1.0) * 0.5;
    }
}

ModSlot slot (ModSource source, int targetIndex, double depth) { return ModSlot { source, targetIndex, depth }; }

ModulationEngine makeEngine (const ModParams& params, double sampleRate = 48000.0)
{
    ModulationEngine mod;
    mod.prepare (sampleRate);
    mod.setParams (params);
    return mod;
}
} // namespace

//======================================================================================
TEST_CASE ("without an active slot every target returns the base value exactly")
{
    const double bases[] = { 0.0, -0.0, 0.3, -17.25, 1.0e-300, 1.0e12, -1.0e12, 123.456, std::numeric_limits<double>::infinity() };

    ModParams inactive;
    for (int l = 0; l < kNumLfos; ++l)
        holdLfoAt (inactive, l, 0.5);
    inactive.slots[0] = slot (ModSource::Lfo1, target::band (0, BandTarget::Drive), 0.0);    // depth 0
    inactive.slots[1] = slot (ModSource::None, target::band (0, BandTarget::Drive), 0.7);    // no source
    inactive.slots[2] = slot (ModSource::Lfo2, target::none, 0.7);                           // no target
    inactive.slots[3] = slot (ModSource::Lfo3, -1, 0.7);                                     // targets that do not exist
    inactive.slots[4] = slot (ModSource::Lfo3, target::count, 0.7);
    inactive.slots[5] = slot (ModSource::Lfo3, 100000, 0.7);
    inactive.slots[6] = slot ((ModSource) 7, target::globalMix, 0.7);                        // sources that do not exist
    inactive.slots[7] = slot ((ModSource) -1, target::globalMix, 0.7);
    inactive.slots[8] = slot (ModSource::Lfo1, target::globalMix, std::nan (""));            // unusable depth

    for (const ModParams& params : { ModParams {}, inactive })
    {
        ModulationEngine mod = makeEngine (params);
        for (int round = 0; round < 2; ++round)
        {
            for (int t = -3; t < target::count + 3; ++t)
            {
                CHECK (! mod.isTargetModulated (t));
                CHECK (mod.getModulationOffset (t) == 0.0);
                for (double base : bases)
                    CHECK (sameBits (mod.apply (t, base), base));
                CHECK (std::isnan (mod.apply (t, std::nan (""))));
            }
            for (int i = 0; i < 50; ++i)
                mod.advance (kSilence, kBlock); // the same after the sources have moved
        }
    }
    CHECK (target::count == 81);
}

TEST_CASE ("linear targets: depth is a fraction of the target's full range, the result is clamped to it")
{
    struct Case
    {
        int targetIndex;
        double base, lfoValue, depth, expected;
    };
    const Case cases[] = {
        { target::globalMix, 0.5, 1.0, 0.25, 0.75 },
        { target::globalMix, 0.5, -1.0, 0.25, 0.25 },
        { target::inputGain, 0.0, 1.0, 0.25, 12.0 },               // a quarter of -24 .. +24 dB
        { target::outputGain, 3.0, -1.0, 0.5, -21.0 },
        { target::band (2, BandTarget::Drive), 0.3, 0.5, 0.4, 0.5 },
        { target::band (0, BandTarget::Mix), 0.2, -1.0, 1.0, 0.0 },   // clamped at the bottom
        { target::band (0, BandTarget::Level), -6.0, 1.0, -0.5, -24.0 }, // -6 - 24 = -30: clamped
        { target::band (5, BandTarget::Pan), 0.0, -1.0, 0.3, -0.6 },  // 0.3 of -1 .. +1
        { target::band (1, BandTarget::Width), 1.0, 1.0, 0.25, 1.5 }, // a quarter of 0 .. 2
        { target::band (4, BandTarget::Feedback), 0.9, 1.0, 0.5, 1.0 }, // clamped at the top
        { target::band (3, BandTarget::Dynamics), -0.5, 0.5, 1.0, 0.5 },
        { target::band (4, BandTarget::ToneBass), -3.0, 0.25, -1.0, -9.0 },
        { target::band (4, BandTarget::ToneMid), 0.0, 0.5, 0.5, 6.0 },
        { target::band (4, BandTarget::ToneTreble), 3.0, 0.5, 0.5, 9.0 },
        { target::band (5, BandTarget::TonePresence), 11.0, 1.0, 1.0, 12.0 },
        { target::band (5, BandTarget::Drive), 0.0, 1.0, 1.0, 1.0 }, // a full-depth LFO sweeps the whole range
        { target::band (5, BandTarget::Drive), 1.0, -1.0, 1.0, 0.0 },
    };
    for (const Case& c : cases)
    {
        ModParams params;
        holdLfoAt (params, 1, c.lfoValue);
        params.slots[9] = slot (ModSource::Lfo2, c.targetIndex, c.depth);
        const ModulationEngine mod = makeEngine (params);

        CHECK_NEAR (mod.sourceValue (ModSource::Lfo2), c.lfoValue, 1.0e-7);
        CHECK (mod.isTargetModulated (c.targetIndex));
        CHECK_MSG (std::abs (mod.apply (c.targetIndex, c.base) - c.expected) <= 1.0e-12, "target %d: %.15g, expected %.15g",
                   c.targetIndex, mod.apply (c.targetIndex, c.base), c.expected);
        CHECK_NEAR (mod.apply (c.targetIndex, c.base), expectedValue (c.targetIndex, c.base, c.depth * c.lfoValue), 1.0e-12);
        CHECK_NEAR (mod.getModulationOffset (c.targetIndex), c.depth * c.lfoValue, 1.0e-12);

        // Only that target is touched.
        int modulatedTargets = 0;
        for (int t = 0; t < target::count; ++t)
            modulatedTargets += mod.isTargetModulated (t);
        CHECK (modulatedTargets == 1);
    }

    // A depth outside -1 .. +1 counts as -1 or +1 (the range of the parameter in Params.h).
    ModParams params;
    holdLfoAt (params, 0, 0.25);
    params.slots[0] = slot (ModSource::Lfo1, target::globalMix, 7.0);
    params.slots[1] = slot (ModSource::Lfo1, target::band (0, BandTarget::Pan), -7.0);
    const ModulationEngine mod = makeEngine (params);
    CHECK_NEAR (mod.getModulationOffset (target::globalMix), 0.25, 1.0e-12);
    CHECK_NEAR (mod.apply (target::globalMix, 0.2), 0.45, 1.0e-12);
    CHECK_NEAR (mod.apply (target::band (0, BandTarget::Pan), 0.0), -0.5, 1.0e-12);
}

TEST_CASE ("frequency targets move logarithmically: depth is a fraction of the range in octaves")
{
    const int crossover = target::crossover (1), feedbackFreq = target::band (2, BandTarget::FeedbackFreq);
    CHECK (target::rangeOf (crossover).logarithmic && target::rangeOf (feedbackFreq).logarithmic);

    struct Case
    {
        int targetIndex;
        double base, lfoValue, depth, expected;
    };
    const double octaveOfCrossoverRange = std::log (2.0) / std::log (18000.0 / 30.0); // 9.23 octaves in all
    const Case cases[] = {
        { crossover, 1000.0, 1.0, 0.25, 1000.0 * std::pow (600.0, 0.25) },  // 4949.2 Hz
        { crossover, 1000.0, -1.0, 0.25, 1000.0 / std::pow (600.0, 0.25) }, // 202.05 Hz
        { crossover, 1000.0, 1.0, octaveOfCrossoverRange, 2000.0 },         // exactly one octave up
        { crossover, 1000.0, -0.5, 2.0 * octaveOfCrossoverRange, 500.0 },   // and one down
        { crossover, 1000.0, 1.0, 0.5, 18000.0 },                           // would be 24.5 kHz: clamped
        { crossover, 100.0, -1.0, 0.5, 30.0 },                              // clamped at the bottom
        { crossover, 30.0, 1.0, 1.0, 18000.0 },                             // full depth spans the range
        { crossover, 30.0, 0.5, 1.0, std::sqrt (30.0 * 18000.0) },          // half way is the geometric mean
        { feedbackFreq, 250.0, 1.0, 1.0 / 3.0, 2500.0 },                    // a third of 20 Hz .. 20 kHz is a decade
        { feedbackFreq, 250.0, -1.0, 1.0 / 3.0, 25.0 },
        { feedbackFreq, 250.0, -1.0, 1.0, 20.0 },
    };
    for (const Case& c : cases)
    {
        ModParams params;
        holdLfoAt (params, 3, c.lfoValue);
        params.slots[15] = slot (ModSource::Lfo4, c.targetIndex, c.depth);
        const ModulationEngine mod = makeEngine (params);
        const double value = mod.apply (c.targetIndex, c.base);
        CHECK_MSG (std::abs (value / c.expected - 1.0) <= 1.0e-12, "target %d: %.12g Hz, expected %.12g Hz", c.targetIndex, value, c.expected);
        CHECK (std::abs (value / expectedValue (c.targetIndex, c.base, c.depth * c.lfoValue) - 1.0) <= 1.0e-12);
    }

    // Logarithmic means: the same modulation shifts every base frequency by the same interval.
    ModParams params;
    holdLfoAt (params, 0, 0.37);
    params.slots[0] = slot (ModSource::Lfo1, crossover, 0.2);
    const ModulationEngine mod = makeEngine (params);
    const double ratio = mod.apply (crossover, 100.0) / 100.0;
    CHECK_NEAR (ratio, std::pow (600.0, 0.2 * 0.37), 1.0e-12);
    for (double base : { 40.0, 250.0, 1234.5, 5000.0 })
        CHECK_NEAR (mod.apply (crossover, base) / base, ratio, 1.0e-12);

    // All five crossovers and all six feedback frequencies are logarithmic, nothing else is.
    int numLogarithmic = 0;
    for (int t = 1; t < target::count; ++t)
        numLogarithmic += target::rangeOf (t).logarithmic;
    CHECK (numLogarithmic == kMaxCrossovers + kMaxBands);
}

TEST_CASE ("several slots on one target add; all 16 slots work; envelopes are unipolar sources")
{
    // LFO 1 = +1 and LFO 2 = -1 (squares), ENV 1 = 0.5 (-24 dBFS), ENV 2 = 0.25 (-36 dBFS).
    ModParams params;
    params.lfos[0].shape = params.lfos[1].shape = LfoShape::Square;
    params.lfos[0].rateHz = params.lfos[1].rateHz = 0.01;
    params.lfos[1].phase = 0.5;
    params.envs[0].attackMs = params.envs[1].attackMs = 0.1;
    params.envs[1].source = EnvSource::Sidechain;
    ModulationEngine::Levels levels;
    levels.value[(int) EnvSource::Input] = (float) std::pow (10.0, -24.0 / 20.0);
    levels.value[(int) EnvSource::Sidechain] = (float) std::pow (10.0, -36.0 / 20.0);

    const int drive = target::band (0, BandTarget::Drive);
    params.slots[0] = slot (ModSource::Lfo1, drive, 0.2);
    params.slots[3] = slot (ModSource::Lfo2, drive, 0.1);
    params.slots[4] = slot (ModSource::Env1, drive, 0.6);
    params.slots[7] = slot (ModSource::Lfo1, drive, -0.3);
    params.slots[12] = slot (ModSource::Env2, drive, 0.4);
    ModulationEngine mod = makeEngine (params);
    for (int i = 0; i < 1000; ++i)
        mod.advance (levels, kBlock);

    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), 1.0, 0.0);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo2), -1.0, 0.0);
    CHECK_NEAR (mod.sourceValue (ModSource::Env1), 0.5, 1.0e-6);
    CHECK_NEAR (mod.sourceValue (ModSource::Env2), 0.25, 1.0e-6);
    // 0.2 * 1 + 0.1 * -1 + 0.6 * 0.5 - 0.3 * 1 + 0.4 * 0.25 = 0.2
    CHECK_NEAR (mod.getModulationOffset (drive), 0.2, 1.0e-6);
    CHECK_NEAR (mod.apply (drive, 0.2), 0.4, 1.0e-6);
    CHECK_NEAR (mod.apply (drive, 0.95), 1.0, 0.0);

    // An envelope with negative depth pulls a control down as the level rises ("ducking").
    const int level = target::band (3, BandTarget::Level);
    params.slots[1] = slot (ModSource::Env1, level, -0.25);
    mod.setParams (params);
    CHECK_NEAR (mod.apply (level, 0.0), -0.25 * 0.5 * 48.0, 1.0e-4);

    // All sixteen slots in use: eight on targets of their own, eight sharing one.
    ModParams full = params;
    const int shared = target::band (5, BandTarget::Width);
    for (int i = 0; i < 8; ++i)
    {
        full.slots[(size_t) i] = slot (ModSource::Lfo1, target::band (i % kMaxBands, (BandTarget) i), 0.1);
        full.slots[(size_t) (8 + i)] = slot (i % 2 == 0 ? ModSource::Lfo1 : ModSource::Lfo2, shared, 0.01 * (i + 1));
    }
    mod.setParams (full);
    int modulatedTargets = 0;
    for (int t = 0; t < target::count; ++t)
        modulatedTargets += mod.isTargetModulated (t);
    CHECK (modulatedTargets == 9);
    for (int i = 0; i < 8; ++i)
        CHECK_NEAR (mod.getModulationOffset (target::band (i % kMaxBands, (BandTarget) i)), 0.1, 1.0e-12);
    // +0.01 - 0.02 + 0.03 - 0.04 + 0.05 - 0.06 + 0.07 - 0.08 = -0.04 of the 0 .. 2 range
    CHECK_NEAR (mod.apply (shared, 1.0), 1.0 - 0.04 * 2.0, 1.0e-12);
    CHECK (! mod.isTargetModulated (level)); // the slot that pointed there is gone
    CHECK (sameBits (mod.apply (level, -3.3), -3.3));
}

TEST_CASE ("slot changes act at once; with the sources at zero a modulated target still returns its base exactly")
{
    ModParams params;
    holdLfoAt (params, 0, 0.5);
    ModulationEngine mod = makeEngine (params);
    const int pan = target::band (2, BandTarget::Pan), freq = target::crossover (0);

    params.slots[2] = slot (ModSource::Lfo1, pan, 0.2);
    mod.setParams (params); // no advance() in between
    CHECK (mod.isTargetModulated (pan));
    CHECK_NEAR (mod.apply (pan, 0.1), 0.1 + 0.2 * 0.5 * 2.0, 1.0e-12);

    params.slots[2].depth = -0.4;
    mod.setParams (params);
    CHECK_NEAR (mod.apply (pan, 0.1), 0.1 - 0.4 * 0.5 * 2.0, 1.0e-12);

    params.slots[2].target = freq;
    mod.setParams (params);
    CHECK (! mod.isTargetModulated (pan));
    CHECK (sameBits (mod.apply (pan, 0.1), 0.1));
    CHECK_NEAR (mod.apply (freq, 300.0), 300.0 * std::pow (600.0, -0.2), 1.0e-9);

    params.slots[2] = ModSlot {};
    mod.setParams (params);
    CHECK (! mod.isTargetModulated (freq));
    CHECK (sameBits (mod.apply (freq, 300.0), 300.0));

    // Envelope followers at rest are exactly 0: targets they drive sit exactly on their base.
    ModParams envOnly;
    size_t numSlots = 0;
    for (int t : { target::globalMix, target::outputGain, target::crossover (4), target::band (1, BandTarget::Drive),
                   target::band (1, BandTarget::FeedbackFreq), target::band (5, BandTarget::TonePresence) })
    {
        envOnly.slots[numSlots] = slot (numSlots % 2 == 0 ? ModSource::Env1 : ModSource::Env2, t, 0.9);
        ++numSlots;
    }
    ModulationEngine quiet = makeEngine (envOnly);
    for (int round = 0; round < 3; ++round)
    {
        for (const ModSlot& s : envOnly.slots)
        {
            if (! s.isActive())
                continue;
            CHECK (quiet.isTargetModulated (s.target));
            const target::Range r = target::rangeOf (s.target);
            for (double position : { 0.0, 0.123, 0.5, 0.77, 1.0 })
            {
                const double base = r.min + position * (r.max - r.min);
                CHECK_MSG (sameBits (quiet.apply (s.target, base), base), "target %d, base %.17g", s.target, base);
            }
        }
        for (int i = 0; i < 100; ++i)
            quiet.advance (kSilence, kBlock);
    }
}

TEST_CASE ("the rule holds for every target, any base, any combination of slots")
{
    std::mt19937 rng (4242);
    std::uniform_real_distribution<double> unit (0.0, 1.0), bipolar (-1.0, 1.0);
    std::uniform_int_distribution<int> anyTarget (1, target::count - 1), anyLfo (0, kNumLfos - 1);

    double worstRelative = 0.0;
    int clampedLow = 0, clampedHigh = 0, inside = 0;
    for (int trial = 0; trial < 300; ++trial)
    {
        ModParams params;
        double lfoValues[kNumLfos];
        for (int l = 0; l < kNumLfos; ++l)
        {
            lfoValues[l] = std::round (bipolar (rng) * 1000.0) / 1024.0; // exactly representable phases
            holdLfoAt (params, l, lfoValues[l]);
        }
        double sums[target::count] {};
        int slotsOn[target::count] {};
        for (ModSlot& s : params.slots)
        {
            if (unit (rng) < 0.2)
                continue; // leave some slots empty
            const int l = anyLfo (rng);
            // Half of the slots crowd onto a few targets, so that sums of several slots occur.
            const bool crowded = unit (rng) < 0.5;
            const int t = crowded ? 1 + (trial + (int) (unit (rng) * 3.0)) % (target::count - 1) : anyTarget (rng);
            const double depth = bipolar (rng);
            s = slot ((ModSource) ((int) ModSource::Lfo1 + l), t, depth);
            sums[t] += depth * lfoValues[l];
            ++slotsOn[t];
        }
        const ModulationEngine mod = makeEngine (params);

        for (int t = 1; t < target::count; ++t)
        {
            const target::Range r = target::rangeOf (t);
            for (int i = 0; i < 4; ++i)
            {
                // Bases across the range and a little outside of it (those count as the nearest end).
                const double position = -0.1 + 1.2 * unit (rng);
                const double base = r.logarithmic ? r.min * std::pow (r.max / r.min, position) : r.min + position * (r.max - r.min);
                const double value = mod.apply (t, base);
                CHECK (mod.isTargetModulated (t) == (slotsOn[t] > 0));
                if (slotsOn[t] == 0)
                {
                    CHECK (sameBits (value, base));
                    continue;
                }
                const double expected = expectedValue (t, base, sums[t]);
                worstRelative = std::max (worstRelative, std::abs (value - expected) / (r.max - r.min));
                CHECK (value >= r.min && value <= r.max);
                clampedLow += value == r.min;
                clampedHigh += value == r.max;
                inside += value > r.min && value < r.max;
            }
        }
    }
    CHECK_MSG (worstRelative <= 1.0e-12, "largest deviation from the rule: %.3g of the range", worstRelative);
    std::printf ("    %d values inside the range, %d clamped at the bottom, %d at the top; largest deviation %.2e of the range\n",
                 inside, clampedLow, clampedHigh, worstRelative);
    CHECK (clampedLow > 300 && clampedHigh > 300 && inside > 3000); // all three regimes were exercised
}

TEST_CASE ("toNormalised / fromNormalised are the matrix's mapping")
{
    for (int t = 1; t < target::count; ++t)
    {
        const target::Range r = target::rangeOf (t);
        CHECK_NEAR (ModulationEngine::toNormalised (t, r.min), 0.0, 1.0e-15);
        CHECK_NEAR (ModulationEngine::toNormalised (t, r.max), 1.0, 1.0e-15);
        CHECK_NEAR (ModulationEngine::fromNormalised (t, 0.0), r.min, 1.0e-12);
        CHECK_NEAR (ModulationEngine::fromNormalised (t, 1.0), r.max, 1.0e-9);
        CHECK_NEAR (ModulationEngine::fromNormalised (t, 0.5), r.logarithmic ? std::sqrt (r.min * r.max) : 0.5 * (r.min + r.max), 1.0e-9);
        for (double n : { 0.1, 0.33, 0.9 })
        {
            CHECK_NEAR (ModulationEngine::toNormalised (t, ModulationEngine::fromNormalised (t, n)), n, 1.0e-12);
            CHECK_NEAR (ModulationEngine::fromNormalised (t, n), denormalise (t, n), 1.0e-9);
        }
        // Outside the range: clamped.
        CHECK_NEAR (ModulationEngine::toNormalised (t, r.max * 4.0 + 100.0), 1.0, 1.0e-15);
        CHECK_NEAR (ModulationEngine::toNormalised (t, r.min - 1.0e6), 0.0, 1.0e-15);
        CHECK_NEAR (ModulationEngine::fromNormalised (t, 7.0), r.max, 1.0e-9);
        CHECK_NEAR (ModulationEngine::fromNormalised (t, -7.0), r.min, 1.0e-12);
    }
}

//======================================================================================
namespace
{
/** A session with everything going on: all source types, parameter changes, transport changes
    with block starts before, on and after the control ticks, and moving levels. It is driven
    in control blocks of 32 samples, each of which is advanced in the pieces `parts` asks for;
    after every block all source values and a few modulated parameters are recorded. */
template <typename Parts>
std::vector<double> runSession (double sampleRate, Parts&& parts)
{
    ModParams params;
    params.lfos[0] = { LfoShape::Sine, false, 3.3, 8, 0.1 };
    params.lfos[1] = { LfoShape::SampleAndHold, true, 1.0, 11, 0.37 };
    params.lfos[2] = { LfoShape::SmoothRandom, false, 11.0, 14, 0.0 };
    params.lfos[3] = { LfoShape::SawUp, true, 1.0, 6, 0.3 };
    params.envs[0] = { EnvSource::Input, 5.0, 60.0, 0.0 };
    params.envs[1] = { EnvSource::Band2, 0.5, 300.0, 6.0 };
    params.slots[0] = slot (ModSource::Lfo1, target::band (0, BandTarget::Drive), 0.3);
    params.slots[1] = slot (ModSource::Env1, target::band (0, BandTarget::Drive), 0.5);
    params.slots[2] = slot (ModSource::Lfo2, target::crossover (0), 0.2);
    params.slots[3] = slot (ModSource::Lfo3, target::band (1, BandTarget::Pan), 0.8);
    params.slots[4] = slot (ModSource::Lfo4, target::band (2, BandTarget::FeedbackFreq), -0.4);
    params.slots[5] = slot (ModSource::Env2, target::outputGain, -0.3);

    ModulationEngine mod;
    mod.prepare (sampleRate);
    mod.setParams (params);

    std::mt19937 rng (31337);
    std::uniform_real_distribution<double> levelDb (-60.0, 0.0);
    ModulationEngine::Levels levels;
    std::vector<double> record;

    for (int block = 0; block < 3200; ++block)
    {
        const std::int64_t blockStart = (std::int64_t) block * kBlock;
        switch (block)
        {
            case 300:  mod.setTransport (Transport { 120.0, 4.0, true }, blockStart + 11); break;    // starts inside this block
            case 500:  params.lfos[0].rateHz = 7.0; mod.setParams (params); break;
            case 900:  mod.setTransport (Transport { 97.0, 33.3, true }, blockStart - 5); break;     // its block began 5 samples ago
            case 1200: params.lfos[3].syncDivision = 9; mod.setParams (params); break;
            case 1500: mod.setTransport (Transport { 97.0, 50.0, false }, blockStart + 20); break;   // stops inside this block
            case 1700: mod.setTransport (Transport { 140.0, 50.0, false }, blockStart); break;       // tempo change while stopped
            case 2000: params.lfos[2].tempoSync = true; mod.setParams (params); break;
            case 2200: mod.setTransport (Transport { 140.0, 1.5, true }, blockStart); break;
            case 2600: params.slots[0].depth = -0.6; params.lfos[1].phase = 0.61; mod.setParams (params); break;
            case 2900: params.lfos[3].tempoSync = false; params.lfos[3].rateHz = 0.5; mod.setParams (params); break;
            default: break;
        }
        if (block % 40 == 0)
        {
            levels.value[(int) EnvSource::Input] = (float) std::pow (10.0, levelDb (rng) / 20.0);
            levels.value[(int) EnvSource::Band2] = (float) std::pow (10.0, levelDb (rng) / 20.0);
        }

        parts (block, [&] (int n) { mod.advance (levels, n); });

        for (int s = 1; s < kNumModSources; ++s)
            record.push_back ((double) mod.sourceValue ((ModSource) s));
        record.push_back (mod.apply (target::band (0, BandTarget::Drive), 0.4));
        record.push_back (mod.apply (target::crossover (0), 700.0) / 700.0);
        record.push_back (mod.apply (target::band (1, BandTarget::Pan), -0.2));
        record.push_back (mod.apply (target::band (2, BandTarget::FeedbackFreq), 900.0) / 900.0);
        record.push_back (mod.apply (target::outputGain, 1.5));
    }
    return record;
}
} // namespace

TEST_CASE ("advance() in different chunk sizes gives the same trajectory")
{
    for (double sampleRate : { 44100.0, 96000.0 })
    {
        const std::vector<double> reference = runSession (sampleRate, [] (int, auto&& advance) { advance (kBlock); });
        CHECK (reference.size() == 3200u * 11u);

        std::mt19937 rng (5);
        struct Variant
        {
            const char* name;
            std::vector<double> record;
        };
        const Variant variants[] = {
            { "32 x 1 sample", runSession (sampleRate, [] (int, auto&& advance) { for (int i = 0; i < kBlock; ++i) advance (1); }) },
            { "16 + 16", runSession (sampleRate, [] (int, auto&& advance) { advance (16); advance (16); }) },
            { "7 + 25", runSession (sampleRate, [] (int, auto&& advance) { advance (7); advance (25); }) },
            { "31 + 1", runSession (sampleRate, [] (int, auto&& advance) { advance (31); advance (1); }) },
            { "random pieces", runSession (sampleRate, [&rng] (int, auto&& advance)
                                           {
                                               for (int left = kBlock; left > 0;)
                                               {
                                                   const int n = std::uniform_int_distribution<int> (1, left) (rng);
                                                   advance (n);
                                                   left -= n;
                                               }
                                           }) },
        };
        for (const Variant& v : variants)
        {
            double worst = 0.0;
            for (size_t i = 0; i < reference.size(); ++i)
                worst = std::max (worst, std::abs (v.record[i] - reference[i]));
            CHECK_MSG (worst <= 2.0e-7, "%s at %.0f Hz: differs by %.3g", v.name, sampleRate, worst);
        }

        // The session did exercise everything: every recorded quantity moves.
        for (int column = 0; column < 11; ++column)
        {
            double lowest = 1.0e9, highest = -1.0e9;
            for (size_t i = (size_t) column; i < reference.size(); i += 11)
            {
                lowest = std::min (lowest, reference[i]);
                highest = std::max (highest, reference[i]);
            }
            CHECK_MSG (highest - lowest > 0.2, "column %d does not move", column);
        }
    }

    // Blocks that do not line up at all (50 against 1 against 7 samples), LFOs free and synced.
    ModParams params;
    params.lfos[0] = { LfoShape::Triangle, false, 17.0, 8, 0.2 };
    params.lfos[1] = { LfoShape::SmoothRandom, true, 1.0, 12, 0.0 };
    params.lfos[2] = { LfoShape::SampleAndHold, false, 4.1, 8, 0.123 };
    params.lfos[3] = { LfoShape::Sine, true, 1.0, 3, 0.9 };
    std::vector<float> runs[3];
    const int chunkSizes[] = { 50, 1, 7 };
    for (int r = 0; r < 3; ++r)
    {
        ModulationEngine mod;
        mod.prepare (48000.0);
        mod.setParams (params);
        for (std::int64_t pos = 0; pos < 350 * 400;)
        {
            if (pos % 35000 == 0)
                mod.setTransport (Transport { 100.0 + (double) (pos / 35000) * 13.0, (double) pos / 9000.0, (pos / 35000) % 2 == 0 }, pos + 17);
            mod.advance (kSilence, chunkSizes[r]);
            pos += chunkSizes[r];
            if (pos % 350 == 0)
                for (int l = 0; l < kNumLfos; ++l)
                    runs[r].push_back (mod.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l)));
        }
    }
    CHECK (runs[0].size() == 400u * 4u);
    CHECK (runs[1] == runs[0]);
    CHECK (runs[2] == runs[0]);
}

//======================================================================================
TEST_CASE ("unusable parameters, levels, tempo and sample rates: all outputs stay finite and in range")
{
    std::mt19937 rng (999);
    const double inf = std::numeric_limits<double>::infinity();
    const double weird[] = { std::nan (""), inf, -inf, 1.0e300, -1.0e300, 0.0, -1.0, 1.0e-320, 5.0e9 };
    std::uniform_real_distribution<double> ordinary (-50.0, 500.0);
    std::uniform_int_distribution<int> pick (0, 30), anyInt (-40, 120), samples (-5, 300);
    const auto value = [&] { const int i = pick (rng); return i < 9 ? weird[i] : ordinary (rng); };

    int checks = 0, failures = 0;
    for (double sampleRate : { 48000.0, 0.0, -1.0, std::nan (""), inf, 1.0e12, 22050.0, 384000.0 })
    {
        ModulationEngine mod;
        mod.prepare (sampleRate);
        for (int iteration = 0; iteration < 400; ++iteration)
        {
            ModParams params;
            for (auto& l : params.lfos)
                l = { (LfoShape) anyInt (rng), pick (rng) % 2 == 0, value(), anyInt (rng), value() };
            for (auto& e : params.envs)
                e = { (EnvSource) anyInt (rng), value(), value(), value() };
            for (auto& s : params.slots)
                s = { (ModSource) (anyInt (rng) % 9), anyInt (rng), pick (rng) < 20 ? ordinary (rng) / 250.0 : value() };
            mod.setParams (params);
            mod.setTransport (Transport { value(), value(), pick (rng) % 2 == 0 }, mod.getSamplePosition() + anyInt (rng));

            const float weirdLevels[] = { std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                                          -std::numeric_limits<float>::infinity(), 3.0e38f, -2.0f, 0.0f, 1.0e-42f, 0.25f, 1.0f };
            ModulationEngine::Levels levels;
            for (float& l : levels.value)
                l = weirdLevels[pick (rng) % 9];
            mod.advance (levels, samples (rng));

            for (int s = 0; s < kNumModSources; ++s)
            {
                const float v = mod.sourceValue ((ModSource) s);
                const bool isEnvelope = s >= (int) ModSource::Env1;
                failures += ! (std::isfinite (v) && v <= 1.0f && v >= (isEnvelope || s == 0 ? 0.0f : -1.0f));
                ++checks;
            }
            for (int t = 1; t < target::count; ++t)
            {
                const target::Range r = target::rangeOf (t);
                const double base = r.min + 0.5 * (r.max - r.min);
                const double v = mod.apply (t, base);
                failures += ! (std::isfinite (v) && v >= r.min && v <= r.max);
                // An unusable base on a modulated target still gives a value inside the range.
                if (mod.isTargetModulated (t))
                {
                    const double w = mod.apply (t, weird[iteration % 9]);
                    failures += ! (std::isfinite (w) && w >= r.min && w <= r.max);
                }
                ++checks;
            }
        }
    }
    CHECK_MSG (failures == 0, "%d of %d outputs not finite or out of range", failures, checks);
}

TEST_CASE ("nothing allocates, not even prepare")
{
    ModParams params;
    params.lfos[1] = { LfoShape::SmoothRandom, true, 2.0, 5, 0.2 };
    params.slots[0] = slot (ModSource::Lfo2, target::crossover (2), 0.5);
    params.slots[1] = slot (ModSource::Env1, target::band (4, BandTarget::Drive), 0.5);
    ModulationEngine::Levels levels;
    levels.value[0] = 0.3f;

    const long before = allocationCount.load();
    {
        ModulationEngine mod;
        mod.prepare (96000.0);
        double sum = 0.0;
        for (int block = 0; block < 2000; ++block)
        {
            if (block % 7 == 0)
            {
                params.slots[2] = slot (ModSource::Lfo1, 1 + block % 80, 0.1);
                params.lfos[0].rateHz = 1.0 + block % 5;
                mod.setParams (params);
            }
            mod.setTransport (Transport { 120.0 + block % 3, block * 0.01, block % 200 < 100 }, (std::int64_t) block * kBlock);
            mod.advance (levels, kBlock);
            for (int t = 0; t < target::count; ++t)
                sum += mod.apply (t, 0.5) + (mod.isTargetModulated (t) ? 1.0 : 0.0);
            sum += mod.sourceValue (ModSource::Lfo2);
        }
        mod.reset();
        CHECK (std::isfinite (sum));
    }
    CHECK (allocationCount.load() == before);

    // The counter does see allocations.
    allocationProbe.assign (100, 1);
    CHECK (allocationCount.load() > before);
}

TFW_MAIN()
