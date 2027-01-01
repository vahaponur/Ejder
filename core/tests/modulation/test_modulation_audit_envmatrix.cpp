// Audit: envelope followers and routing matrix, against references written from the
// specification and the header, in extended precision.
//
// Envelope followers (header): the level L of the advanced span, plus the sensitivity, is mapped
// linearly from -48 .. 0 dB to 0 .. 1 and clamped; that target is followed by a one-pole with
// separate attack and release time constants:
//
//     target = clamp ((20 log10 |L| + sensitivity + 48) / 48, 0, 1)        (0 for silence)
//     value  = target + (value - target) * exp (-n / (sampleRate * tau)),   tau = attack if rising, release if falling
//
// so the configured times can be measured directly: after a step the distance to the target is
// exp (-t / tau), which gives tau = -t / ln (distance) from a single read-out.
//
// Matrix (ARCHITECTURE.md 4.6): modulated = denormalise (clamp (normalise (base) + sum (depth * source), 0, 1)),
// depth clamped to -1 .. +1, normalisation linear or logarithmic per ejder::target::rangeOf.

#include "tfw.h"

#include "ejder/Modulation.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

using namespace ejder;

namespace
{
struct Rng
{
    std::uint64_t s;
    std::uint64_t bits()
    {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        return s * 0x2545F4914F6CDD1Dull;
    }
    double unit() { return (double) (bits() >> 11) * (1.0 / 9007199254740992.0); }
    int range (int lo, int hi) { return lo + (int) (bits() % (std::uint64_t) (hi - lo + 1)); }
};

double frac (double x) { return x - std::floor (x); }

ModulationEngine::Levels levelOnInput (double linear)
{
    ModulationEngine::Levels l;
    l.value[(int) EnvSource::Input] = (float) linear;
    return l;
}

/** The dB window, from the header. `level` is what the follower is handed: a float. */
long double windowed (float level, double sensitivityDb)
{
    const long double magnitude = std::abs ((long double) level);
    if (! (magnitude > 0.0L))
        return 0.0L;
    const long double db = 20.0L * std::log10 (magnitude) + (long double) sensitivityDb;
    return std::clamp ((db + 48.0L) / 48.0L, 0.0L, 1.0L);
}

/** One advance of the reference follower. */
void referenceStep (long double& value, long double target, int numSamples, double sampleRate, double attackMs, double releaseMs)
{
    const long double tau = (value < target ? attackMs : releaseMs) * 0.001L;
    value = target + (value - target) * std::exp (-(long double) numSamples / ((long double) sampleRate * tau));
}
} // namespace

//======================================================================================
TEST_CASE ("audit: attack and release times measured from step responses, 0.1 ms .. 5 s at 22.05 .. 192 kHz")
{
    const double attacks[] = { 0.1, 0.5, 2.0, 10.0, 50.0, 200.0, 500.0 };
    const double releases[] = { 5.0, 20.0, 100.0, 500.0, 2000.0, 5000.0 };
    std::printf ("    sample rate   chunk   worst attack-time error   worst release-time error   (relative, over %d x %d settings)\n",
                 (int) std::size (attacks), (int) std::size (releases));
    for (double sampleRate : { 22050.0, 44100.0, 48000.0, 96000.0, 192000.0 })
        for (int chunk : { 1, 32, 100 })
        {
            double worstAttack = 0.0, worstRelease = 0.0;
            int measuredAttacks = 0, measuredReleases = 0;
            for (double attackMs : attacks)
                for (double releaseMs : releases)
                {
                    ModParams p;
                    p.envs[0].attackMs = attackMs;
                    p.envs[0].releaseMs = releaseMs;
                    ModulationEngine mod;
                    mod.prepare (sampleRate);
                    mod.setParams (p);

                    // Step from silence to full scale: after about one attack time the distance left is
                    // exp (-t / attack). (Skipped where a chunk is so long against the time constant
                    // that a float cannot resolve the distance any more.)
                    const auto chunksFor = [&] (double ms) { return std::max (1, (int) std::lround (ms * 0.001 * sampleRate / chunk)); };
                    int numChunks = chunksFor (attackMs);
                    for (int i = 0; i < numChunks; ++i)
                        mod.advance (levelOnInput (1.0), chunk);
                    double t = (double) numChunks * chunk / sampleRate;
                    if (t / (attackMs * 0.001) < 5.0)
                    {
                        const double distance = 1.0 - (double) mod.sourceValue (ModSource::Env1);
                        const double measuredMs = -t / std::log (distance) * 1000.0;
                        worstAttack = std::max (worstAttack, std::abs (measuredMs / attackMs - 1.0));
                        ++measuredAttacks;
                    }

                    // Hold until it has settled on 1 exactly, then silence: the value is exp (-t / release).
                    for (int i = 0; i < 400 && mod.sourceValue (ModSource::Env1) < 1.0f; ++i)
                        mod.advance (levelOnInput (1.0), (int) (0.1 * sampleRate));
                    CHECK (mod.sourceValue (ModSource::Env1) == 1.0f);
                    numChunks = chunksFor (releaseMs);
                    for (int i = 0; i < numChunks; ++i)
                        mod.advance (levelOnInput (0.0), chunk);
                    t = (double) numChunks * chunk / sampleRate;
                    if (t / (releaseMs * 0.001) < 5.0)
                    {
                        const double measuredMs = -t / std::log ((double) mod.sourceValue (ModSource::Env1)) * 1000.0;
                        worstRelease = std::max (worstRelease, std::abs (measuredMs / releaseMs - 1.0));
                        ++measuredReleases;
                    }
                }
            std::printf ("    %8.0f      %3d     %.2e (%2d measured)     %.2e (%2d measured)\n", sampleRate, chunk, worstAttack, measuredAttacks,
                         worstRelease, measuredReleases);
            // The read-out is a float: 6e-8 on a distance of 0.37 after one time constant.
            CHECK_MSG (worstAttack <= 1.0e-5, "%.0f Hz, chunks of %d: attack time off by %.3g", sampleRate, chunk, worstAttack);
            CHECK_MSG (worstRelease <= 1.0e-5, "%.0f Hz, chunks of %d: release time off by %.3g", sampleRate, chunk, worstRelease);
            CHECK (measuredAttacks >= 24 && measuredReleases == 42);
        }

    // In plain numbers, the default follower (10 ms / 200 ms) at 48 kHz: 63.2 % after 480
    // samples of full-scale input, back down to 36.8 % of that 9600 samples into silence.
    ModulationEngine mod;
    mod.prepare (48000.0);
    mod.setParams (ModParams {});
    for (int i = 0; i < 15; ++i)
        mod.advance (levelOnInput (1.0), 32);
    CHECK_NEAR (mod.sourceValue (ModSource::Env1), 0.6321206, 1.0e-6);
    for (int i = 0; i < 300; ++i)
        mod.advance (levelOnInput (0.0), 32);
    CHECK_NEAR (mod.sourceValue (ModSource::Env1), 0.6321206 * 0.3678794, 1.0e-6);
}

TEST_CASE ("audit: a follower through random levels, times, sensitivities, chunk lengths and sample rates, against the recursion in long double")
{
    Rng rng { 20261128 };
    double worst = 0.0;
    long steps = 0;
    int risingSteps = 0, fallingSteps = 0;
    for (int session = 0; session < 40; ++session)
    {
        const double sampleRates[] = { 22050.0, 44100.0, 48000.0, 96000.0, 192000.0, 384000.0 };
        const double sampleRate = sampleRates[session % 6];
        ModParams p;
        ModulationEngine mod;
        mod.prepare (sampleRate);
        long double reference[kNumEnvelopes] { 0.0L, 0.0L };
        ModulationEngine::Levels levels;

        for (int step = 0; step < 3000; ++step)
        {
            if (step % 150 == 0)
            {
                // New settings for both followers; the outputs must not jump (checked through the recursion).
                for (int e = 0; e < kNumEnvelopes; ++e)
                {
                    p.envs[(size_t) e].attackMs = 0.1 * std::pow (5000.0, rng.unit());   // 0.1 .. 500 ms
                    p.envs[(size_t) e].releaseMs = 5.0 * std::pow (1000.0, rng.unit());  // 5 ms .. 5 s
                    p.envs[(size_t) e].sensitivityDb = 48.0 * rng.unit() - 24.0;
                    p.envs[(size_t) e].source = (EnvSource) rng.range (0, kNumEnvSources - 1);
                }
                mod.setParams (p);
            }
            if (step % 23 == 0)
                for (float& l : levels.value)
                {
                    const double db = -80.0 + 90.0 * rng.unit(); // -80 .. +10 dBFS
                    l = rng.range (0, 9) == 0 ? 0.0f : (float) std::pow (10.0, db / 20.0);
                }

            const int n = step % 3 == 0 ? 32 : rng.range (1, 200);
            mod.advance (levels, n);
            for (int e = 0; e < kNumEnvelopes; ++e)
            {
                const EnvParams& ep = p.envs[(size_t) e];
                const long double target = windowed (levels.value[(int) ep.source], ep.sensitivityDb);
                risingSteps += reference[e] < target;
                fallingSteps += reference[e] > target;
                referenceStep (reference[e], target, n, sampleRate, ep.attackMs, ep.releaseMs);
                const double value = (double) mod.sourceValue ((ModSource) ((int) ModSource::Env1 + e));
                worst = std::max (worst, std::abs (value - (double) reference[e]));
                CHECK (value >= 0.0 && value <= 1.0);
                ++steps;
            }
        }
    }
    std::printf ("    %ld steps (%d rising, %d falling): largest deviation from the reference recursion %.2e\n", steps, risingSteps, fallingSteps, worst);
    // 6e-8 from the float read-out, 1e-9 from the implementation's settling snap.
    CHECK_MSG (worst <= 1.5e-7, "follower deviates by %.3g", worst);
    CHECK (risingSteps > 20000 && fallingSteps > 20000);
}

TEST_CASE ("audit: times outside the range, negative and non-finite: clamped to 0.1 .. 500 ms / 5 .. 5000 ms or the defaults")
{
    struct Case
    {
        double attackMs, releaseMs, effectiveAttackMs, effectiveReleaseMs;
    };
    const double inf = std::numeric_limits<double>::infinity(), nan = std::nan ("");
    const Case cases[] = {
        { -10.0, -200.0, 0.1, 5.0 },  { 0.0, 0.0, 0.1, 5.0 },       { 1.0e-12, 4.999, 0.1, 5.0 },  { 0.1, 5.0, 0.1, 5.0 },
        { 500.0, 5000.0, 500.0, 5000.0 }, { 500.001, 1.0e12, 500.0, 5000.0 }, { inf, inf, 10.0, 200.0 }, { -inf, -inf, 10.0, 200.0 },
        { nan, nan, 10.0, 200.0 },    { -1.0e308, 1.0e308, 0.1, 5000.0 },
    };
    const double sampleRate = 96000.0;
    for (const Case& c : cases)
    {
        ModParams p;
        p.envs[1].attackMs = c.attackMs;
        p.envs[1].releaseMs = c.releaseMs;
        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (p);
        long double reference = 0.0L;
        double worst = 0.0;
        for (int i = 0; i < 4000; ++i)
        {
            const float level = (i / 400) % 2 == 0 ? 0.5f : 0.001f; // -6 dBFS and -60 dBFS in turn
            mod.advance (levelOnInput (level), 16);
            referenceStep (reference, windowed (level, 0.0), 16, sampleRate, c.effectiveAttackMs, c.effectiveReleaseMs);
            worst = std::max (worst, std::abs ((double) mod.sourceValue (ModSource::Env2) - (double) reference));
        }
        CHECK_MSG (worst <= 1.5e-7, "attack %g ms, release %g ms: not treated as %g / %g ms (off by %.3g)", c.attackMs, c.releaseMs,
                   c.effectiveAttackMs, c.effectiveReleaseMs, worst);
    }
}

//======================================================================================
namespace
{
/** The matrix rule in long double, from ejder::target::rangeOf alone. */
long double expectedModulated (int t, double base, long double sum)
{
    const target::Range r = target::rangeOf (t);
    const long double lo = r.min, hi = r.max, b = base;
    const long double normalised = r.logarithmic ? std::log (b / lo) / std::log (hi / lo) : (b - lo) / (hi - lo);
    const long double n = std::clamp (normalised + sum, 0.0L, 1.0L);
    return r.logarithmic ? lo * std::pow (hi / lo, n) : lo + n * (hi - lo);
}
} // namespace

TEST_CASE ("audit: the ranges the matrix works in are the ones the parameters have")
{
    // Pinned here in plain numbers (ARCHITECTURE.md section 5): a depth of 1 means this much.
    struct Expected
    {
        int t;
        double min, max;
        bool logarithmic;
    };
    const Expected expected[] = {
        { target::globalMix, 0.0, 1.0, false },   { target::inputGain, -24.0, 24.0, false }, { target::outputGain, -24.0, 24.0, false },
        { target::crossover (0), 30.0, 18000.0, true }, { target::crossover (4), 30.0, 18000.0, true },
        { target::band (0, BandTarget::Drive), 0.0, 1.0, false },   { target::band (5, BandTarget::Mix), 0.0, 1.0, false },
        { target::band (1, BandTarget::Level), -24.0, 24.0, false }, { target::band (2, BandTarget::Pan), -1.0, 1.0, false },
        { target::band (3, BandTarget::Width), 0.0, 2.0, false },   { target::band (4, BandTarget::Feedback), 0.0, 1.0, false },
        { target::band (5, BandTarget::FeedbackFreq), 20.0, 20000.0, true }, { target::band (0, BandTarget::Dynamics), -1.0, 1.0, false },
        { target::band (1, BandTarget::ToneBass), -12.0, 12.0, false },     { target::band (5, BandTarget::TonePresence), -12.0, 12.0, false },
    };
    for (const Expected& e : expected)
    {
        // A square LFO at +1 with depth +1 from the bottom of the range lands on the top, with
        // depth 1/2 in the middle (the geometric middle for frequencies), with depth -1 from
        // the top back on the bottom.
        ModParams p;
        p.lfos[0].shape = LfoShape::Square;
        p.lfos[0].rateHz = 0.01;
        p.slots[0] = { ModSource::Lfo1, e.t, 1.0 };
        ModulationEngine mod;
        mod.prepare (48000.0);
        mod.setParams (p);
        CHECK_NEAR (mod.apply (e.t, e.min), e.max, 1.0e-9 * (e.max - e.min));
        p.slots[0].depth = 0.5;
        mod.setParams (p);
        CHECK_NEAR (mod.apply (e.t, e.min), e.logarithmic ? std::sqrt (e.min * e.max) : 0.5 * (e.min + e.max), 1.0e-9 * (e.max - e.min));
        p.slots[0].depth = -1.0;
        mod.setParams (p);
        CHECK_NEAR (mod.apply (e.t, e.max), e.min, 1.0e-9 * (e.max - e.min));
    }
    CHECK (target::count == 81 && target::band (5, BandTarget::TonePresence) == 80);
}

TEST_CASE ("audit: the matrix rule for all 80 targets with random slots, LFO and envelope sources, depths beyond +-1")
{
    Rng rng { 99 };
    const double sampleRate = 48000.0;
    double worst = 0.0;
    long modulatedValues = 0, clampedValues = 0, untouchedValues = 0;
    int multiSlotTargets = 0;

    for (int trial = 0; trial < 400; ++trial)
    {
        ModParams p;
        // LFOs: slow saws parked on a known phase. Envelopes: fast, on known levels.
        double lfoPhase[kNumLfos];
        for (int l = 0; l < kNumLfos; ++l)
        {
            lfoPhase[l] = (double) rng.range (0, 1023) / 1024.0;
            p.lfos[(size_t) l] = { LfoShape::SawUp, false, 0.01, 8, lfoPhase[l] };
        }
        ModulationEngine::Levels levels;
        double envSensitivity[kNumEnvelopes];
        for (int e = 0; e < kNumEnvelopes; ++e)
        {
            envSensitivity[e] = 20.0 * rng.unit() - 10.0;
            p.envs[(size_t) e] = { e == 0 ? EnvSource::Band3 : EnvSource::Sidechain, 0.1, 5.0, envSensitivity[e] };
        }
        levels.value[(int) EnvSource::Band3] = (float) std::pow (10.0, (-50.0 + 55.0 * rng.unit()) / 20.0);
        levels.value[(int) EnvSource::Sidechain] = (float) std::pow (10.0, (-50.0 + 55.0 * rng.unit()) / 20.0);

        // Slots: some empty, some on shared targets, depths from -1.5 to +1.5 (clamped to +-1 by the rule).
        long double sums[target::count] {};
        int slotsOn[target::count] {};
        const int crowd = rng.range (1, target::count - 1);
        struct Planned
        {
            int source, t;
            double depth;
        };
        std::vector<Planned> planned;
        for (int i = 0; i < kNumModSlots; ++i)
        {
            if (rng.range (0, 4) == 0)
                continue;
            const int t = rng.range (0, 2) == 0 ? crowd : rng.range (1, target::count - 1);
            const double depth = 3.0 * rng.unit() - 1.5;
            const int source = rng.range (1, 6);
            p.slots[(size_t) i] = { (ModSource) source, t, depth };
            planned.push_back ({ source, t, depth });
        }

        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (p);
        const int numBlocks = 3000; // 2 s: the followers have long settled (release 5 ms)
        for (int b = 0; b < numBlocks; ++b)
            mod.advance (levels, 32);

        // Where the sources are now, by their definitions.
        long double sourceValue[kNumModSources] {};
        for (int l = 0; l < kNumLfos; ++l)
            sourceValue[1 + l] = 2.0L * frac (0.01 * (double) (numBlocks * 32) / sampleRate + lfoPhase[l]) - 1.0L;
        sourceValue[5] = windowed (levels.value[(int) EnvSource::Band3], envSensitivity[0]);
        sourceValue[6] = windowed (levels.value[(int) EnvSource::Sidechain], envSensitivity[1]);
        for (int s = 1; s < kNumModSources; ++s)
            CHECK_NEAR (mod.sourceValue ((ModSource) s), (double) sourceValue[s], 1.0e-7);

        for (const Planned& slot : planned)
        {
            sums[slot.t] += (long double) std::clamp (slot.depth, -1.0, 1.0) * sourceValue[slot.source];
            ++slotsOn[slot.t];
        }

        for (int t = 1; t < target::count; ++t)
        {
            const target::Range r = target::rangeOf (t);
            multiSlotTargets += slotsOn[t] > 1;
            CHECK (mod.isTargetModulated (t) == (slotsOn[t] > 0));
            CHECK_NEAR (mod.getModulationOffset (t), (double) sums[t], 1.0e-12);
            for (int i = 0; i < 3; ++i)
            {
                const double position = i == 0 ? 0.0 : (i == 1 ? 1.0 : rng.unit());
                const double base = r.logarithmic ? r.min * std::pow (r.max / r.min, position) : r.min + position * (r.max - r.min);
                const double value = mod.apply (t, base);
                if (slotsOn[t] == 0)
                {
                    untouchedValues += std::memcmp (&value, &base, sizeof (double)) == 0;
                    CHECK (std::memcmp (&value, &base, sizeof (double)) == 0);
                    continue;
                }
                const long double expected = expectedModulated (t, base, sums[t]);
                worst = std::max (worst, (double) (std::abs ((long double) value - expected) / (long double) (r.max - r.min)));
                CHECK (value >= r.min && value <= r.max);
                clampedValues += value == r.min || value == r.max;
                ++modulatedValues;
            }
        }
    }
    std::printf ("    %ld modulated values (%ld of them clamped at an end of the range, %d targets with several slots), %ld untouched;\n"
                 "    largest deviation from the rule: %.2e of the target's range\n",
                 modulatedValues, clampedValues, multiSlotTargets, untouchedValues, worst);
    CHECK_MSG (worst <= 1.0e-12, "the matrix deviates from the rule by %.3g of the range", worst);
    CHECK (modulatedValues > 8000 && clampedValues > 1000 && multiSlotTargets > 250 && untouchedValues > 50000);
}

TEST_CASE ("audit: slots add, cancel exactly, do not depend on their order; inactive slots are ignored")
{
    ModParams p;
    p.lfos[0] = { LfoShape::SawUp, false, 0.01, 8, 0.75 };  // +0.5
    p.lfos[1] = { LfoShape::SawUp, false, 0.01, 8, 0.125 }; // -0.75
    const int drive = target::band (2, BandTarget::Drive), freq = target::crossover (2);

    // Three slots whose contributions cancel exactly (all values are binary fractions):
    p.slots[0] = { ModSource::Lfo1, drive, 0.5 };    // +0.25
    p.slots[5] = { ModSource::Lfo2, drive, 0.25 };   // -0.1875
    p.slots[9] = { ModSource::Lfo1, drive, -0.125 }; // -0.0625
    ModulationEngine mod;
    mod.prepare (48000.0);
    mod.setParams (p);
    CHECK (mod.isTargetModulated (drive));
    CHECK (mod.getModulationOffset (drive) == 0.0);
    for (double base : { 0.0, 0.123456789, 0.5, 1.0 })
        CHECK (mod.apply (drive, base) == base); // sources that cancel leave the base untouched, bit for bit

    // The same three plus one more, in every position: the result does not depend on the slot numbers.
    p.slots[9].depth = 0.375; // +0.1875: the sum is now 0.25
    double first = 0.0;
    for (int rotation = 0; rotation < kNumModSlots; ++rotation)
    {
        ModParams q = p;
        for (int i = 0; i < kNumModSlots; ++i)
            q.slots[(size_t) ((i + rotation) % kNumModSlots)] = p.slots[(size_t) i];
        mod.setParams (q);
        const double value = mod.apply (drive, 0.3);
        if (rotation == 0)
            first = value;
        CHECK_NEAR (value, 0.55, 1.0e-15);
        CHECK (value == first);
    }

    // Frequencies: two slots of an octave each make two octaves (they add in the logarithm).
    const double octave = std::log (2.0) / std::log (18000.0 / 30.0);
    ModParams f;
    f.lfos[0].shape = LfoShape::Square; // +1
    f.lfos[0].rateHz = 0.01;
    f.slots[3] = { ModSource::Lfo1, freq, octave };
    f.slots[4] = { ModSource::Lfo1, freq, octave };
    mod.setParams (f);
    CHECK_NEAR (mod.apply (freq, 440.0), 1760.0, 1.0e-9);
    f.slots[4].depth = -octave; // up an octave and down again
    mod.setParams (f);
    CHECK_NEAR (mod.apply (freq, 440.0), 440.0, 1.0e-12);

    // What does not count as a routing: no source, no target, zero depth (also -0), indices out of range, NaN depth.
    ModParams inactive;
    inactive.lfos[0] = f.lfos[0];
    inactive.slots[0] = { ModSource::None, drive, 1.0 };
    inactive.slots[1] = { ModSource::Lfo1, target::none, 1.0 };
    inactive.slots[2] = { ModSource::Lfo1, drive, 0.0 };
    inactive.slots[3] = { ModSource::Lfo1, drive, -0.0 };
    inactive.slots[4] = { (ModSource) kNumModSources, drive, 1.0 };
    inactive.slots[5] = { (ModSource) -1, drive, 1.0 };
    inactive.slots[6] = { ModSource::Lfo1, target::count, 1.0 };
    inactive.slots[7] = { ModSource::Lfo1, -1, 1.0 };
    inactive.slots[8] = { ModSource::Lfo1, drive, std::nan ("") };
    inactive.slots[9] = { ModSource::Lfo1, std::numeric_limits<int>::max(), 1.0 };
    inactive.slots[10] = { (ModSource) std::numeric_limits<int>::min(), std::numeric_limits<int>::min(), 1.0 };
    mod.setParams (inactive);
    for (int t = -5; t < target::count + 5; ++t)
    {
        CHECK (! mod.isTargetModulated (t));
        CHECK (mod.apply (t, 0.31) == 0.31);
    }
    // A depth that is not a number of any size is no depth either (non-finite values fall back
    // to the default, which is 0), while an enormous finite one is clamped to +-1.
    inactive.slots[11] = { ModSource::Lfo1, drive, std::numeric_limits<double>::infinity() };
    mod.setParams (inactive);
    CHECK (! mod.isTargetModulated (drive));
    inactive.slots[11].depth = 1.0e308;
    mod.setParams (inactive);
    CHECK (mod.isTargetModulated (drive));
    CHECK (mod.apply (drive, 0.31) == 1.0);
    inactive.slots[11].depth = -1.0e308;
    mod.setParams (inactive);
    CHECK (mod.apply (drive, 0.31) == 0.0);
}

TFW_MAIN()
