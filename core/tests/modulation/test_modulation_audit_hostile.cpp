// Audit: the modulation engine under input that no well-behaved caller produces.
//
// Everything reachable from Engine::setParams / setTransport / process has to stay finite,
// bounded and free of undefined behaviour whatever it is handed (ARCHITECTURE.md section 2).
// The cases here go beyond unusable parameter values: sample positions at the ends of the
// 64-bit range, enormous advances, tempo and song positions at the limits of double precision,
// and enum values that do not exist. Run under -fsanitize=undefined with
// UBSAN_OPTIONS=halt_on_error=1 this file also proves the absence of signed overflow; without
// the sanitizer it checks the values that come out.

#include "tfw.h"

#include "ejder/Modulation.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

using namespace ejder;

namespace
{
constexpr std::int64_t kInt64Min = std::numeric_limits<std::int64_t>::min();
constexpr std::int64_t kInt64Max = std::numeric_limits<std::int64_t>::max();
const double kInf = std::numeric_limits<double>::infinity();
const double kNaN = std::numeric_limits<double>::quiet_NaN();

double frac (double x) { return x - std::floor (x); }

/** Shortest distance between two phases on the circle, in cycles. */
double phaseDistance (double a, double b)
{
    const double d = frac (a - b);
    return std::min (d, 1.0 - d);
}

ModParams allShapes (bool synced)
{
    ModParams p;
    const LfoShape shapes[kNumLfos] = { LfoShape::SawUp, LfoShape::Sine, LfoShape::SampleAndHold, LfoShape::SmoothRandom };
    for (int i = 0; i < kNumLfos; ++i)
    {
        p.lfos[(size_t) i].shape = shapes[i];
        p.lfos[(size_t) i].tempoSync = synced;
        p.lfos[(size_t) i].rateHz = 3.0 + i;
        p.lfos[(size_t) i].syncDivision = 8 + i;
    }
    p.envs[0].attackMs = 1.0;
    for (int i = 0; i < kNumModSlots; ++i)
        p.slots[(size_t) i] = { (ModSource) (1 + i % 6), 1 + (i * 7) % (target::count - 1), i % 2 == 0 ? 0.8 : -0.6 };
    return p;
}

/** Every observable output is finite and inside its documented range. Returns the number of violations. */
int countViolations (const ModulationEngine& mod)
{
    int violations = 0;
    for (int s = -2; s < kNumModSources + 2; ++s)
    {
        const float v = mod.sourceValue ((ModSource) s);
        const bool isLfo = s >= (int) ModSource::Lfo1 && s <= (int) ModSource::Lfo4;
        const float lowest = isLfo ? -1.0f : 0.0f;
        const float highest = s >= 1 && s < kNumModSources ? 1.0f : 0.0f;
        violations += ! (std::isfinite (v) && v >= lowest && v <= highest);
    }
    for (int t = -3; t < target::count + 3; ++t)
    {
        const target::Range r = target::rangeOf (t);
        const double mid = r.logarithmic ? std::sqrt (r.min * r.max) : 0.5 * (r.min + r.max);
        const double v = mod.apply (t, mid);
        violations += ! (std::isfinite (v) && v >= r.min && v <= r.max);
        violations += ! std::isfinite (mod.getModulationOffset (t));
        if (t <= target::none || t >= target::count)
            violations += mod.isTargetModulated (t) || mod.apply (t, 0.123) != 0.123;
    }
    return violations;
}

const ModulationEngine::Levels kHalfScale = [] {
    ModulationEngine::Levels l;
    for (float& v : l.value)
        v = 0.5f;
    return l;
}();
} // namespace

//======================================================================================
TEST_CASE ("audit: transport sample positions at the ends of the 64-bit range (no overflow, values stay sane)")
{
    const std::int64_t positions[] = { kInt64Min, kInt64Min + 1, -(std::int64_t (1) << 62), -1, 0, 1,
                                       std::int64_t (1) << 62, kInt64Max - 1, kInt64Max };
    for (bool synced : { true, false })
        for (bool playing : { true, false })
            for (std::int64_t first : positions)
                for (std::int64_t second : positions)
                {
                    ModulationEngine mod;
                    mod.prepare (48000.0);
                    mod.setParams (allShapes (synced));
                    for (int i = 0; i < 50; ++i)
                        mod.advance (kHalfScale, 32);

                    int violations = 0;
                    mod.setTransport (Transport { 133.0, 7.25, playing }, first);
                    violations += countViolations (mod);
                    mod.advance (kHalfScale, 32);
                    violations += countViolations (mod);
                    // A second announcement puts a waiting first one into effect at its own sample.
                    mod.setTransport (Transport { 99.0, -3.5, ! playing }, second);
                    violations += countViolations (mod);
                    for (int i = 0; i < 20; ++i)
                    {
                        mod.advance (kHalfScale, 1 + i * 13);
                        violations += countViolations (mod);
                    }
                    // Changing a division re-times the LFOs against the transport anchor.
                    ModParams other = allShapes (synced);
                    other.lfos[0].syncDivision = 2;
                    other.lfos[1].tempoSync = ! synced;
                    mod.setParams (other);
                    violations += countViolations (mod);
                    mod.advance (kHalfScale, 32);
                    violations += countViolations (mod);
                    CHECK_MSG (violations == 0, "synced %d playing %d positions %lld / %lld: %d values out of range", (int) synced,
                               (int) playing, (long long) first, (long long) second, violations);
                }
}

TEST_CASE ("audit: an absurd transport position does not wreck the phase of what follows")
{
    // A stopped, tempo-synced LFO "runs on from where it is". A transport announced for a sample
    // that is absurdly far away (a caller's clock that was never initialised, say) must not turn
    // that into noise: once the caller is back on the clock, a stopped LFO has to be where it
    // would have been (before the distance was limited it came back up to 0.19 cycles off, and
    // the 64-bit sample arithmetic overflowed), and a playing one exactly on the song position.
    const double sampleRate = 48000.0, bpm = 120.0;
    const int division = 11; // 1/8: half a beat per cycle, 4 cycles per second at 120 bpm
    const double cyclesPerSample = bpm / (60.0 * sampleRate * kSyncDivisions[division].quarterNotes);

    std::printf ("    absurd position            phase error of the stopped LFO afterwards (cycles)\n");
    for (std::int64_t absurd : { kInt64Min, kInt64Min / 2, -(std::int64_t (1) << 50), std::int64_t (1) << 50, kInt64Max / 2, kInt64Max })
    {
        ModParams params;
        params.lfos[0].shape = LfoShape::SawUp;
        params.lfos[0].tempoSync = true;
        params.lfos[0].syncDivision = division;

        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (params);
        // Stopped at 120 bpm from the start: the phase is cyclesPerSample * position.
        for (int i = 0; i < 1000; ++i)
            mod.advance (kHalfScale, 32);

        mod.setTransport (Transport { bpm, 0.0, false }, absurd);              // same tempo, still stopped
        mod.advance (kHalfScale, 32);
        mod.setTransport (Transport { bpm, 0.0, false }, mod.getSamplePosition()); // back on the clock
        for (int i = 0; i < 100; ++i)
            mod.advance (kHalfScale, 32);

        const double expected = frac (cyclesPerSample * (double) mod.getSamplePosition());
        const double actual = 0.5 * ((double) mod.sourceValue (ModSource::Lfo1) + 1.0);
        const double error = phaseDistance (actual, expected);
        std::printf ("    %+.3e                 %.3e\n", (double) absurd, error);
        CHECK_MSG (error <= 1.0e-6, "after a transport at sample %lld the stopped LFO is %.3g cycles off", (long long) absurd, error);

        // Playing again: exactly on the song position, whatever happened before.
        mod.setTransport (Transport { bpm, 10.3, true }, mod.getSamplePosition());
        mod.advance (kHalfScale, 64);
        const double beats = 10.3 + 64.0 * bpm / (60.0 * sampleRate);
        CHECK_NEAR (0.5 * ((double) mod.sourceValue (ModSource::Lfo1) + 1.0), frac (beats / kSyncDivisions[division].quarterNotes), 1.0e-6);
    }
}

TEST_CASE ("audit: enormous advances, tempo and song positions")
{
    const double tempos[] = { kNaN, kInf, -kInf, 0.0, -120.0, 1.0e-300, 4.9e-324, 1.0e-3, 1.0e300, 1.0e9, 20.0, 999.0 };
    const double songPositions[] = { kNaN, kInf, -kInf, 0.0, -1.0e300, 1.0e300, 1.0e15, -1.0e15, 1.0e12, 123456.789 };
    const int advances[] = { std::numeric_limits<int>::max(), 1 << 30, 1, 0, -1, std::numeric_limits<int>::min(), 31, 33 };

    int violations = 0, cases = 0;
    for (double sampleRate : { 1.0, 1000.0, 48000.0, 4.0e6, 1.0e30, kNaN, -44100.0 })
        for (double tempo : tempos)
            for (double songPosition : songPositions)
            {
                ModulationEngine mod;
                mod.prepare (sampleRate);
                mod.setParams (allShapes (true));
                for (int n : advances)
                {
                    mod.setTransport (Transport { tempo, songPosition, (cases & 1) == 0 }, mod.getSamplePosition() + (cases % 5) * 16 - 32);
                    mod.advance (kHalfScale, n);
                    violations += countViolations (mod);
                    ++cases;
                }
                CHECK (mod.getSamplePosition() >= 0);
            }
    CHECK_MSG (violations == 0, "%d values out of range in %d cases", violations, cases);
    CHECK (cases > 6000);

    // Non-positive lengths do not move the clock or the sources.
    ModulationEngine mod;
    mod.prepare (48000.0);
    mod.setParams (allShapes (false));
    mod.advance (kHalfScale, 1000);
    const std::int64_t position = mod.getSamplePosition();
    const float before = mod.sourceValue (ModSource::Lfo1), envBefore = mod.sourceValue (ModSource::Env1);
    mod.advance (kHalfScale, 0);
    mod.advance (kHalfScale, -5);
    mod.advance (kHalfScale, std::numeric_limits<int>::min());
    CHECK (mod.getSamplePosition() == position);
    CHECK (mod.sourceValue (ModSource::Lfo1) == before);
    CHECK (mod.sourceValue (ModSource::Env1) == envBefore);
}

TEST_CASE ("audit: non-finite rates, times and depths, enum values that do not exist")
{
    const double bad[] = { kNaN, kInf, -kInf, -1.0, 0.0, 1.0e308, -1.0e308, 4.9e-324 };
    const int badIndices[] = { std::numeric_limits<int>::min(), -1000, -1, 7, 8, 17, 81, 1000, std::numeric_limits<int>::max() };

    int violations = 0;
    for (double value : bad)
        for (int index : badIndices)
        {
            ModParams p;
            for (auto& l : p.lfos)
                l = { (LfoShape) index, true, value, index, value };
            for (auto& e : p.envs)
                e = { (EnvSource) index, value, value, value };
            for (size_t i = 0; i < p.slots.size(); ++i)
                p.slots[i] = { (ModSource) (i % 2 == 0 ? index : 1 + (int) i % 6), i % 3 == 0 ? index : 1 + (int) i, value };

            ModulationEngine mod;
            mod.prepare (44100.0);
            mod.setParams (p);
            violations += countViolations (mod);
            ModulationEngine::Levels levels;
            for (float& l : levels.value)
                l = (float) value;
            for (int i = 0; i < 50; ++i)
            {
                mod.advance (levels, 32);
                violations += countViolations (mod);
            }

            // The static helpers take the same garbage.
            for (int shape = -2; shape < kNumLfoShapes + 2; ++shape)
            {
                const double w = ModulationEngine::lfoWaveform ((LfoShape) shape, index, value);
                violations += ! (std::isfinite (w) && std::abs (w) <= 1.0);
            }
            const double r = ModulationEngine::randomValue (index, (std::int64_t) index * 1000003);
            violations += ! (r >= -1.0 && r < 1.0);
            violations += ! std::isfinite (ModulationEngine::toNormalised (index, value));
            violations += ! std::isfinite (ModulationEngine::fromNormalised (index, value));
        }
    CHECK_MSG (violations == 0, "%d values out of range", violations);

    // lfoWaveform at positions where a double has no fractional part left, and at the 64-bit edges.
    for (double x : { 1.0e15, -1.0e15, 9.3e18, -9.3e18, 1.0e30, -1.0e30, 1.0e300, -1.0e300 })
        for (int shape = 0; shape < kNumLfoShapes; ++shape)
        {
            const double w = ModulationEngine::lfoWaveform ((LfoShape) shape, 1, x);
            CHECK_MSG (std::isfinite (w) && std::abs (w) <= 1.0, "shape %d at %.3g gives %.17g", shape, x, w);
        }
    CHECK (ModulationEngine::randomValue (0, kInt64Min) >= -1.0);
    CHECK (ModulationEngine::randomValue (3, kInt64Max) < 1.0);
}

TEST_CASE ("audit: sixteen full-depth slots on one logarithmic target cannot overflow")
{
    // offset = +-16 normalised ranges: the factor is (max / min) ^ 16, about 1e48 for a feedback
    // frequency. It has to stay a number and the result has to stay in the range.
    for (double direction : { 1.0, -1.0 })
    {
        ModParams p;
        p.lfos[0].shape = LfoShape::Square; // +1 at the start of the cycle
        p.lfos[0].rateHz = 0.01;
        const int t = target::band (3, BandTarget::FeedbackFreq);
        for (auto& s : p.slots)
            s = { ModSource::Lfo1, t, direction };
        ModulationEngine mod;
        mod.prepare (48000.0);
        mod.setParams (p);
        CHECK_NEAR (mod.getModulationOffset (t), 16.0 * direction, 1.0e-12);
        for (double base : { 20.0, 250.0, 20000.0, 0.0, -5.0, 1.0e300, kInf, -kInf, kNaN, 4.9e-324 })
        {
            const double v = mod.apply (t, base);
            CHECK_MSG (std::isfinite (v) && v >= 20.0 && v <= 20000.0, "base %.3g gives %.17g", base, v);
        }
        CHECK (mod.apply (t, 250.0) == (direction > 0.0 ? 20000.0 : 20.0));
    }
}

TFW_MAIN()
