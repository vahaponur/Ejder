// Audit: the free-running LFOs, re-measured from the outside.
//
//   - rate accuracy over the whole range 0.01 .. 40 Hz at seven sample rates, read off the phase
//     of a rising saw (value -> phase is exact for that shape) and unwrapped over the run,
//   - the five periodic shapes sample by sample against closed forms written down here, with
//     phase offsets including 0 and one full turn,
//   - the generator behind S&H and Drift against a SplitMix64 written from the published
//     algorithm and checked against its published test vector; the seeds are pinned here,
//   - determinism of the random shapes: two instances, several ways of chopping advance(),
//     reset and prepare in between,
//   - the phase survives any sequence of rate changes at arbitrary samples.
//
// No reference value comes from the code under test.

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
constexpr double kTwoPi = 6.283185307179586476925;
const ModulationEngine::Levels kSilence {};

double frac (double x) { return x - std::floor (x); }

/** Distance between two phases on the circle, in cycles. */
double phaseDistance (double a, double b)
{
    const double d = frac (a - b);
    return std::min (d, 1.0 - d);
}

/** xorshift64*: test-side randomness, unrelated to the generator under test. */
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

//--------------------------------------------------------------------------------------
// The shapes as the header describes them, at x cycles.
double sineAt (double x) { return std::sin (kTwoPi * frac (x)); }
double triangleAt (double x) { return 1.0 - 4.0 * std::abs (frac (x + 0.25) - 0.5); } // 0, +1, 0, -1 at 0, 1/4, 1/2, 3/4
double sawUpAt (double x) { return 2.0 * frac (x) - 1.0; }
double sawDownAt (double x) { return 1.0 - 2.0 * frac (x); }
double squareAt (double x) { return frac (x) < 0.5 ? 1.0 : -1.0; }

double shapeAt (LfoShape shape, double x)
{
    switch (shape)
    {
        case LfoShape::Sine:     return sineAt (x);
        case LfoShape::Triangle: return triangleAt (x);
        case LfoShape::SawUp:    return sawUpAt (x);
        case LfoShape::SawDown:  return sawDownAt (x);
        case LfoShape::Square:   return squareAt (x);
        default:                 break;
    }
    return 0.0;
}

/** How close x is to a point where the shape jumps (in cycles); 1 if it never does. */
double distanceToJump (LfoShape shape, double x)
{
    const double f = frac (x);
    if (shape == LfoShape::SawUp || shape == LfoShape::SawDown)
        return std::min (f, 1.0 - f);
    if (shape == LfoShape::Square)
        return std::min ({ f, 1.0 - f, std::abs (f - 0.5) });
    return 1.0;
}

//--------------------------------------------------------------------------------------
// SplitMix64 (Steele, Lea & Flood 2014; the reference C version by Vigna), stepped.
struct SplitMix64
{
    std::uint64_t x;
    std::uint64_t next()
    {
        std::uint64_t z = (x += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
};

// The seeds as shipped (hexadecimal digits of pi). Projects depend on them.
constexpr std::uint64_t kExpectedSeeds[4] = { 0x243F6A8885A308D3ull, 0x13198A2E03707344ull, 0xA4093822299F31D0ull, 0x082EFA98EC4E6C89ull };

/** The value the header documents for (lfo, cycle): output number `cycle` of the generator seeded
    with the LFO's seed, i.e. one step from the state seed + (cycle - 1) * increment (the state
    arithmetic is modulo 2^64, so this also names the outputs "before the first"). That this
    addressing agrees with stepping the generator is checked in its own test below. */
double documentedRandom (int lfo, std::int64_t cycle)
{
    SplitMix64 gen { kExpectedSeeds[lfo] + (std::uint64_t) (cycle - 1) * 0x9E3779B97F4A7C15ull };
    return (double) (gen.next() >> 11) / 4503599627370496.0 - 1.0; // 53 bits / 2^52 - 1: [-1, 1)
}

/** Monotone cubic (Fritsch-Butland tangents) between `from` and `to`, written from the header's
    description: Hermite segment with node tangents equal to the harmonic mean of the two
    neighbouring slopes, or zero where they have different signs. */
double documentedDrift (double before, double from, double to, double after, double t)
{
    const auto tangent = [] (double left, double right) { return left * right > 0.0 ? 2.0 * left * right / (left + right) : 0.0; };
    const double m0 = tangent (from - before, to - from), m1 = tangent (to - from, after - to);
    const double h00 = (1.0 + 2.0 * t) * (1.0 - t) * (1.0 - t), h10 = t * (1.0 - t) * (1.0 - t);
    const double h01 = t * t * (3.0 - 2.0 * t), h11 = t * t * (t - 1.0);
    return h00 * from + h10 * m0 + h01 * to + h11 * m1;
}

ModParams oneLfo (LfoShape shape, double rateHz, double phase = 0.0)
{
    ModParams p;
    p.lfos[0].shape = shape;
    p.lfos[0].rateHz = rateHz;
    p.lfos[0].phase = phase;
    return p;
}
} // namespace

//======================================================================================
TEST_CASE ("audit: free rate 0.01 .. 40 Hz at 22.05 .. 384 kHz: phase and rate read off a saw")
{
    const double rates[] = { 0.01, 0.0173, 0.05, 0.11, 0.3, 1.0, 2.5, 7.0, 13.37, 25.0, 39.999, 40.0 };
    std::printf ("    sample rate   worst phase error (cycles)   worst rate error (relative)   at (Hz)\n");
    for (double sampleRate : { 22050.0, 44100.0, 48000.0, 88200.0, 96000.0, 192000.0, 384000.0 })
    {
        double worstPhase = 0.0, worstRate = 0.0, worstRateAt = 0.0;
        for (double rate : rates)
        {
            ModulationEngine mod;
            mod.prepare (sampleRate);
            mod.setParams (oneLfo (LfoShape::SawUp, rate, 0.37));

            // At least two full cycles and at least two seconds, in control blocks of 32.
            const double seconds = std::max (2.0, 2.0 / rate);
            const auto numBlocks = (std::int64_t) std::ceil (seconds * sampleRate / 32.0);
            double previousPhase = 0.5 * ((double) mod.sourceValue (ModSource::Lfo1) + 1.0), unwrapped = previousPhase;
            const double startPhase = previousPhase;
            CHECK_NEAR (startPhase, 0.37, 1.0e-7);
            for (std::int64_t b = 1; b <= numBlocks; ++b)
            {
                mod.advance (kSilence, 32);
                const double phase = 0.5 * ((double) mod.sourceValue (ModSource::Lfo1) + 1.0);
                double step = phase - previousPhase;
                if (step < -0.5)
                    step += 1.0; // the saw wrapped
                unwrapped += step;
                previousPhase = phase;
                const double expected = rate * (double) (b * 32) / sampleRate + 0.37;
                if (std::min (frac (expected), 1.0 - frac (expected)) > 1.0e-6) // the jump itself may fall either way
                    worstPhase = std::max (worstPhase, phaseDistance (phase, expected));
            }
            const double measuredRate = (unwrapped - startPhase) * sampleRate / (double) (numBlocks * 32);
            const double error = std::abs (measuredRate / rate - 1.0);
            if (error > worstRate)
            {
                worstRate = error;
                worstRateAt = rate;
            }
        }
        std::printf ("    %8.0f      %.2e                     %.2e                      %g\n", sampleRate, worstPhase, worstRate, worstRateAt);
        // A float carries the phase of a saw to 3e-8 cycles; over >= 2 cycles that is a rate error below 3e-8.
        CHECK_MSG (worstPhase <= 1.0e-7, "%.0f Hz: phase off by %.3g cycles", sampleRate, worstPhase);
        CHECK_MSG (worstRate <= 1.0e-4, "%.0f Hz: rate off by %.3g (target 1e-4)", sampleRate, worstRate);
        CHECK_MSG (worstRate <= 1.0e-7, "%.0f Hz: rate off by %.3g, the phase is closed-form and should be exact", sampleRate, worstRate);
    }
}

TEST_CASE ("audit: the five periodic shapes, sample by sample, with phase offsets from 0 to a full turn")
{
    const double sampleRate = 48000.0, rate = 17.3; // 2774.6 samples per cycle: no sample ever repeats a phase
    const LfoShape shapes[] = { LfoShape::Sine, LfoShape::Triangle, LfoShape::SawUp, LfoShape::SawDown, LfoShape::Square };
    std::printf ("    shape       worst error over all offsets   lowest   highest\n");
    for (LfoShape shape : shapes)
    {
        double worst = 0.0, lowest = 2.0, highest = -2.0;
        for (double offset : { 0.0, 0.125, 0.25, 1.0 / 3.0, 0.5, 0.75, 0.999, 1.0 })
        {
            ModulationEngine mod;
            mod.prepare (sampleRate);
            mod.setParams (oneLfo (shape, rate, offset));
            for (int n = 0; n <= 3 * 2775; ++n)
            {
                const double x = rate * (double) n / sampleRate + offset;
                const double value = (double) mod.sourceValue (ModSource::Lfo1);
                lowest = std::min (lowest, value);
                highest = std::max (highest, value);
                if (distanceToJump (shape, x) > 1.0e-9)
                    worst = std::max (worst, std::abs (value - shapeAt (shape, x)));
                mod.advance (kSilence, 1);
            }
        }
        std::printf ("    %-9s   %.2e                       %+.5f %+.5f\n", kLfoShapeNames[(int) shape], worst, lowest, highest);
        CHECK_MSG (worst <= 2.0e-7, "%s: off by %.3g", kLfoShapeNames[(int) shape], worst);
        CHECK (lowest >= -1.0 && lowest <= -0.998 && highest <= 1.0 && highest >= 0.998); // bipolar, full range, never beyond
    }

    // The static waveform function is the same thing, in double precision.
    Rng rng { 31 };
    double worst = 0.0;
    for (int i = 0; i < 20000; ++i)
    {
        const double x = (rng.unit() - 0.5) * 2000.0;
        for (LfoShape shape : shapes)
            if (distanceToJump (shape, x) > 1.0e-9)
                worst = std::max (worst, std::abs (ModulationEngine::lfoWaveform (shape, i % kNumLfos, x) - shapeAt (shape, x)));
    }
    CHECK_MSG (worst <= 1.0e-12, "lfoWaveform is off by %.3g", worst);

    // Where the header says the shapes are in phase with each other: sine and triangle rise
    // through zero together, the square is positive exactly while the sine is, the saws cross
    // zero in mid-cycle.
    for (double x : { 0.0, 1.0, -3.0, 17.0 })
    {
        CHECK_NEAR (ModulationEngine::lfoWaveform (LfoShape::Sine, 0, x), 0.0, 1.0e-12);
        CHECK_NEAR (ModulationEngine::lfoWaveform (LfoShape::Triangle, 0, x), 0.0, 1.0e-12);
        CHECK (ModulationEngine::lfoWaveform (LfoShape::Sine, 0, x + 0.01) > 0.0 && ModulationEngine::lfoWaveform (LfoShape::Triangle, 0, x + 0.01) > 0.0);
        CHECK (ModulationEngine::lfoWaveform (LfoShape::Square, 0, x + 0.01) == 1.0 && ModulationEngine::lfoWaveform (LfoShape::Square, 0, x + 0.51) == -1.0);
        CHECK_NEAR (ModulationEngine::lfoWaveform (LfoShape::SawUp, 0, x + 0.5), 0.0, 1.0e-12);
        CHECK_NEAR (ModulationEngine::lfoWaveform (LfoShape::SawDown, 0, x + 0.5), 0.0, 1.0e-12);
        CHECK_NEAR (ModulationEngine::lfoWaveform (LfoShape::SawUp, 0, x + 0.25), -0.5, 1.0e-12);
        CHECK_NEAR (ModulationEngine::lfoWaveform (LfoShape::SawDown, 0, x + 0.25), 0.5, 1.0e-12);
    }
}

//======================================================================================
TEST_CASE ("audit: the random generator is SplitMix64 with the shipped seeds")
{
    // The reference implementation above reproduces the published outputs for seed 0 ...
    SplitMix64 vector { 0 };
    CHECK (vector.next() == 0xE220A8397B1DCDAFull);
    CHECK (vector.next() == 0x6E789E6AA1B965F4ull);
    CHECK (vector.next() == 0x06C45D188009454Full);

    // ... the seeds are the ones projects were saved with ...
    for (int l = 0; l < kNumLfos; ++l)
        CHECK (ModulationEngine::kLfoSeeds[l] == kExpectedSeeds[l]);

    // ... and randomValue is that generator, addressed by output number, scaled to [-1, 1).
    int mismatches = 0;
    for (int l = 0; l < kNumLfos; ++l)
    {
        SplitMix64 gen { kExpectedSeeds[l] - 0x9E3779B97F4A7C15ull };
        for (int cycle = 0; cycle < 5000; ++cycle)
        {
            const double expected = (double) (gen.next() >> 11) / 4503599627370496.0 - 1.0;
            mismatches += ModulationEngine::randomValue (l, cycle) != expected;
        }
        // Negative cycle numbers (a count-in before bar 1) continue the same sequence backwards:
        // stepping forward from cycle -1000 reaches cycle 0 after 1000 steps.
        SplitMix64 back { kExpectedSeeds[l] - 1001ull * 0x9E3779B97F4A7C15ull };
        for (int cycle = -1000; cycle <= 0; ++cycle)
            mismatches += ModulationEngine::randomValue (l, cycle) != (double) (back.next() >> 11) / 4503599627370496.0 - 1.0;
    }
    CHECK_MSG (mismatches == 0, "%d values differ from the documented generator", mismatches);
    CHECK (documentedRandom (0, 0) == ModulationEngine::randomValue (0, 0));
    CHECK (documentedRandom (3, 7) == ModulationEngine::randomValue (3, 7));

    // Not degenerate: over 20000 cycles the values fill [-1, 1) evenly (ten bins, 2000 each, +-200).
    for (int l = 0; l < kNumLfos; ++l)
    {
        int bins[10] {};
        for (int cycle = 0; cycle < 20000; ++cycle)
            ++bins[std::clamp ((int) std::floor ((ModulationEngine::randomValue (l, cycle) + 1.0) * 5.0), 0, 9)];
        for (int count : bins)
            CHECK_MSG (std::abs (count - 2000) < 200, "LFO %d: a tenth of the range holds %d of 20000 values", l + 1, count);
    }
}

TEST_CASE ("audit: S&H holds one documented value per cycle; Drift is the documented curve through them")
{
    // 9.7 Hz at 44.1 kHz, sample by sample, all four LFOs: 4546.4 samples per cycle.
    const double sampleRate = 44100.0, rate = 9.7, offset = 0.11;
    for (LfoShape shape : { LfoShape::SampleAndHold, LfoShape::SmoothRandom })
    {
        ModParams params;
        for (auto& l : params.lfos)
            l = { shape, false, rate, 8, offset };
        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (params);

        double worst = 0.0, largestStep = 0.0, lowest = 2.0, highest = -2.0;
        int changesInsideCycle = 0, cyclesSeen = 0;
        float previous[kNumLfos] {};
        int previousCycle = -1;
        const int numSamples = 30 * 4547;
        for (int n = 0; n < numSamples; ++n)
        {
            const double x = rate * (double) n / sampleRate + offset;
            const int cycle = (int) std::floor (x);
            const bool nearBoundary = std::min (frac (x), 1.0 - frac (x)) < 1.0e-9;
            for (int l = 0; l < kNumLfos; ++l)
            {
                const float value = mod.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l));
                double expected = documentedRandom (l, cycle);
                if (shape == LfoShape::SmoothRandom)
                    expected = documentedDrift (documentedRandom (l, cycle - 1), expected, documentedRandom (l, cycle + 1),
                                                documentedRandom (l, cycle + 2), frac (x));
                if (! nearBoundary)
                    worst = std::max (worst, std::abs ((double) value - expected));
                if (n > 0 && cycle == previousCycle)
                {
                    changesInsideCycle += value != previous[l];
                    largestStep = std::max (largestStep, (double) std::abs (value - previous[l]));
                }
                previous[l] = value;
                lowest = std::min (lowest, (double) value);
                highest = std::max (highest, (double) value);
            }
            cyclesSeen += cycle != previousCycle;
            previousCycle = cycle;
            mod.advance (kSilence, 1);
        }
        CHECK (cyclesSeen == 31); // x runs from 0.11 to 30.11: cycles 0 .. 30
        CHECK_MSG (worst <= 1.0e-7, "%s: off the documented values by %.3g", kLfoShapeNames[(int) shape], worst);
        CHECK (lowest >= -1.0 && highest <= 1.0 && highest - lowest > 1.5);
        if (shape == LfoShape::SampleAndHold)
            CHECK_MSG (changesInsideCycle == 0, "S&H changed %d times inside a cycle", changesInsideCycle);
        else
        {
            // The tangents are at most twice the smaller neighbouring secant slope and the values
            // are at most 2 apart, so the curve is never steeper than 4 per cycle: no steps.
            CHECK_MSG (largestStep <= 4.0 * rate / sampleRate + 2.0e-7, "Drift steps by %.6f per sample", largestStep);
            CHECK (changesInsideCycle > 100000); // it really moves
        }
    }
}

TEST_CASE ("audit: the phase offset shifts the random shapes too, without a step at the top of its range")
{
    // The offset is added to the position in cycles. For S&H that means: with offset p the value
    // of cycle floor (x + p) plays at position x, so sweeping the offset from 0 to 1 walks from
    // this cycle's value to the next one's, and 1.0 is where 0.999999 was heading. (An offset of
    // exactly 1 used to wrap to 0, which made the last notch of the knob jump back a cycle.)
    const double sampleRate = 48000.0, rate = 5.0; // 9600 samples per cycle
    const auto valueAt = [&] (LfoShape shape, double offset, int sample)
    {
        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (oneLfo (shape, rate, offset));
        mod.advance (kSilence, sample);
        return (double) mod.sourceValue (ModSource::Lfo1);
    };

    for (int sample : { 1000, 4800, 12345, 100000 })
    {
        const double x = rate * sample / sampleRate;
        const auto cycle = (std::int64_t) std::floor (x);
        CHECK_NEAR (valueAt (LfoShape::SampleAndHold, 0.0, sample), documentedRandom (0, cycle), 1.0e-7);
        CHECK_NEAR (valueAt (LfoShape::SampleAndHold, 1.0, sample), documentedRandom (0, cycle + 1), 1.0e-7);
        CHECK (valueAt (LfoShape::SampleAndHold, 0.999999, sample) == valueAt (LfoShape::SampleAndHold, 1.0, sample));

        const double driftAtOne = documentedDrift (documentedRandom (0, cycle), documentedRandom (0, cycle + 1), documentedRandom (0, cycle + 2),
                                                   documentedRandom (0, cycle + 3), frac (x));
        CHECK_NEAR (valueAt (LfoShape::SmoothRandom, 1.0, sample), driftAtOne, 1.0e-7);
        CHECK_NEAR (valueAt (LfoShape::SmoothRandom, 0.999999, sample), driftAtOne, 1.0e-5); // continuous in the offset

        // Periodic shapes: 1 is the same as 0.
        for (LfoShape shape : { LfoShape::Sine, LfoShape::Triangle, LfoShape::SawUp, LfoShape::SawDown, LfoShape::Square })
            CHECK_NEAR (valueAt (shape, 1.0, sample), valueAt (shape, 0.0, sample), 1.0e-6);
    }

    // Offsets outside 0 .. 1 are not offered by any control; they wrap around, and garbage is 0.
    CHECK_NEAR (valueAt (LfoShape::SawUp, 1.25, 1000), valueAt (LfoShape::SawUp, 0.25, 1000), 1.0e-6);
    CHECK_NEAR (valueAt (LfoShape::SawUp, -0.25, 1000), valueAt (LfoShape::SawUp, 0.75, 1000), 1.0e-6);
    CHECK (valueAt (LfoShape::SampleAndHold, 7.5, 1000) == valueAt (LfoShape::SampleAndHold, 0.5, 1000));
    CHECK (valueAt (LfoShape::SawUp, std::nan (""), 1000) == valueAt (LfoShape::SawUp, 0.0, 1000));
    CHECK (valueAt (LfoShape::SawUp, std::numeric_limits<double>::infinity(), 1000) == valueAt (LfoShape::SawUp, 0.0, 1000));
}

TEST_CASE ("audit: random shapes are deterministic: two instances, any chunking of advance(), after reset and prepare")
{
    ModParams params;
    params.lfos[0] = { LfoShape::SampleAndHold, false, 31.7, 8, 0.2 };
    params.lfos[1] = { LfoShape::SmoothRandom, false, 3.3, 8, 0.9 };
    params.lfos[2] = { LfoShape::SampleAndHold, true, 1.0, 14, 0.0 };  // 1/16 at the default tempo, transport stopped
    params.lfos[3] = { LfoShape::SmoothRandom, true, 1.0, 11, 0.45 };
    const double sampleRate = 96000.0;
    const int checkpointEvery = 1056, numCheckpoints = 400; // 33 control blocks: lines up with none of the chunkings below

    const auto run = [&] (ModulationEngine& mod, int chunking, std::uint64_t seed)
    {
        Rng rng { seed };
        std::vector<float> values;
        std::int64_t pos = 0;
        for (int c = 1; c <= numCheckpoints; ++c)
        {
            const std::int64_t target = (std::int64_t) c * checkpointEvery;
            while (pos < target)
            {
                int n = chunking > 0 ? chunking : rng.range (1, 200);
                n = (int) std::min<std::int64_t> (n, target - pos);
                mod.advance (kSilence, n);
                pos += n;
            }
            for (int l = 0; l < kNumLfos; ++l)
                values.push_back (mod.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l)));
        }
        return values;
    };

    ModulationEngine a;
    a.prepare (sampleRate);
    a.setParams (params);
    const std::vector<float> reference = run (a, 32, 1);
    CHECK (reference.size() == (size_t) (numCheckpoints * kNumLfos));

    for (int chunking : { 1, 7, 32, 33, 64, 1000, 0, 0 })
    {
        ModulationEngine b;
        b.prepare (sampleRate);
        b.setParams (params);
        const std::vector<float> other = run (b, chunking, 100u + (std::uint64_t) chunking);
        CHECK_MSG (other == reference, "chunks of %d samples give different values", chunking);
    }

    // The same object again after reset(), and after prepare(): the same curve from the start.
    a.reset();
    CHECK (run (a, 0, 9) == reference);
    a.prepare (sampleRate);
    CHECK (run (a, 13, 9) == reference);

    // The values are not trivially constant: every LFO takes many different values.
    for (int l = 0; l < kNumLfos; ++l)
    {
        int changes = 0;
        for (size_t i = (size_t) (kNumLfos + l); i < reference.size(); i += (size_t) kNumLfos)
            changes += reference[i] != reference[i - (size_t) kNumLfos];
        CHECK_MSG (changes > 5, "LFO %d hardly moves (%d changes)", l + 1, changes);
    }
}

//======================================================================================
TEST_CASE ("audit: 300 rate changes at arbitrary samples: the phase is the integral of the rate, with no jump at any change")
{
    for (double sampleRate : { 44100.0, 192000.0 })
    {
        Rng rng { (std::uint64_t) sampleRate };
        ModParams params = oneLfo (LfoShape::SawUp, 1.0, 0.25);
        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (params);

        long double cycles = 0.25L;
        double worst = 0.0, worstJump = 0.0;
        for (int change = 0; change < 300; ++change)
        {
            const double rate = 0.01 * std::pow (4000.0, rng.unit()); // 0.01 .. 40 Hz, log-uniform
            params.lfos[0].rateHz = rate;
            const float before = mod.sourceValue (ModSource::Lfo1);
            mod.setParams (params);
            worstJump = std::max (worstJump, (double) std::abs (mod.sourceValue (ModSource::Lfo1) - before));

            const int samples = rng.range (1, 30000);
            for (int done = 0; done < samples;)
            {
                const int n = std::min (samples - done, rng.range (1, 64));
                mod.advance (kSilence, n);
                done += n;
            }
            cycles += (long double) rate * samples / (long double) sampleRate;
            const double expected = (double) (cycles - std::floor (cycles));
            if (std::min (expected, 1.0 - expected) > 1.0e-6)
                worst = std::max (worst, phaseDistance (0.5 * ((double) mod.sourceValue (ModSource::Lfo1) + 1.0), expected));
        }
        CHECK_MSG (worstJump == 0.0, "%.0f Hz: a rate change moved the value by %.3g", sampleRate, worstJump);
        CHECK_MSG (worst <= 1.0e-7, "%.0f Hz: phase off by %.3g cycles after rate changes", sampleRate, worst);
    }
}

TFW_MAIN()
