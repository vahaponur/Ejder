// The LFOs when they run free: the shapes against their textbook definitions, the absence of
// steps in the continuous ones, the accuracy of the rate, and the two random shapes (generator,
// determinism, smoothness of the drift curve).

#include "tfw.h"

#include "ejder/Modulation.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr int kBlock = 32;
const ModulationEngine::Levels kSilence {};

double frac (double x) { return x - std::floor (x); }

/** The five periodic shapes written down independently, at x cycles. */
double referenceShape (LfoShape shape, double x)
{
    switch (shape)
    {
        case LfoShape::Sine:     return std::sin (2.0 * kPi * x);
        case LfoShape::Triangle: return std::asin (std::sin (2.0 * kPi * x)) * 2.0 / kPi;
        case LfoShape::SawUp:    return 2.0 * frac (x) - 1.0;
        case LfoShape::SawDown:  return 1.0 - 2.0 * frac (x);
        case LfoShape::Square:   return frac (x) < 0.5 ? 1.0 : -1.0;
        case LfoShape::SampleAndHold:
        case LfoShape::SmoothRandom: break;
    }
    return 0.0;
}

/** Distance, in cycles, from x to the nearest jump of a shape (1 if it has none). */
double distanceToJump (LfoShape shape, double x)
{
    const double f = frac (x);
    if (shape == LfoShape::SawUp || shape == LfoShape::SawDown)
        return std::min (f, 1.0 - f);
    if (shape == LfoShape::Square)
        return std::min ({ f, 1.0 - f, std::abs (f - 0.5) });
    return 1.0;
}

/** SplitMix64 as published (Steele, Lea, Flood), in its usual stepping form. */
struct SplitMix64
{
    std::uint64_t state;

    std::uint64_t next()
    {
        std::uint64_t z = (state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
};

/** The random values of cycles first .. first + count - 1 of an LFO, from the documented
    recipe: the generator seeded with kLfoSeeds[lfo], output number = cycle number, top 53 bits
    scaled to [-1, 1). */
std::vector<double> referenceRandom (int lfo, std::int64_t first, int count)
{
    // One step before the first cycle wanted, so that the first next() lands on it.
    SplitMix64 gen { ModulationEngine::kLfoSeeds[lfo] + (std::uint64_t) (first - 1) * 0x9E3779B97F4A7C15ull };
    std::vector<double> values ((size_t) count);
    for (auto& v : values)
        v = std::ldexp ((double) (gen.next() >> 11), -52) - 1.0;
    return values;
}

/** Monotone cubic through four consecutive nodes, evaluated between the middle two at t in
    [0, 1], in power form (the implementation uses the Hermite basis). */
double referenceDrift (double before, double from, double to, double after, double t)
{
    const auto tangent = [] (double a, double b) { return a * b > 0.0 ? 2.0 / (1.0 / a + 1.0 / b) : 0.0; };
    const double m0 = tangent (from - before, to - from), m1 = tangent (to - from, after - to);
    const double c2 = 3.0 * (to - from) - 2.0 * m0 - m1, c3 = 2.0 * (from - to) + m0 + m1;
    return from + t * (m0 + t * (c2 + t * c3));
}

ModulationEngine makeEngine (double sampleRate, const ModParams& params)
{
    ModulationEngine mod;
    mod.prepare (sampleRate);
    mod.setParams (params);
    return mod;
}

ModParams lfo1 (LfoShape shape, double rateHz, double phase = 0.0)
{
    ModParams p;
    p.lfos[0].shape = shape;
    p.lfos[0].rateHz = rateHz;
    p.lfos[0].phase = phase;
    return p;
}
} // namespace

//======================================================================================
TEST_CASE ("periodic shapes follow their definitions, bipolar, with the phase offset")
{
    const double sampleRate = 48000.0, rate = 2.5;
    for (LfoShape shape : { LfoShape::Sine, LfoShape::Triangle, LfoShape::SawUp, LfoShape::SawDown, LfoShape::Square })
    {
        for (double offset : { 0.0, 0.25, 0.6, 0.999 })
        {
            ModulationEngine mod = makeEngine (sampleRate, lfo1 (shape, rate, offset));
            double worst = 0.0, lowest = 2.0, highest = -2.0;
            int compared = 0;
            for (std::int64_t pos = 0; pos <= 2 * 48000; pos += kBlock)
            {
                const double x = rate * (double) pos / sampleRate + offset;
                const double value = mod.sourceValue (ModSource::Lfo1);
                lowest = std::min (lowest, value);
                highest = std::max (highest, value);
                if (distanceToJump (shape, x) > 1.0e-9) // exactly on a jump either side is right
                {
                    worst = std::max (worst, std::abs (value - referenceShape (shape, x)));
                    ++compared;
                }
                mod.advance (kSilence, kBlock);
            }
            CHECK_MSG (worst <= 1.0e-6, "%s, offset %.3f: off by %.3g", kLfoShapeNames[(int) shape], offset, worst);
            CHECK (compared >= 2980); // of 3001 read-outs
            // Five full cycles, 600 read-outs per cycle: the whole range -1 .. +1 is used (to
            // within the 1/300 that a ramp moves between two read-outs) and never exceeded.
            CHECK (lowest >= -1.0 && lowest < -0.99);
            CHECK (highest <= 1.0 && highest > 0.99);
        }
    }

    // Landmarks, to pin the conventions down in plain numbers (position in cycles -> value).
    const auto at = [] (LfoShape shape, double x) { return ModulationEngine::lfoWaveform (shape, 0, x); };
    CHECK_NEAR (at (LfoShape::Sine, 0.0), 0.0, 1e-15);
    CHECK_NEAR (at (LfoShape::Sine, 0.25), 1.0, 1e-15);
    CHECK_NEAR (at (LfoShape::Sine, 0.75), -1.0, 1e-15);
    CHECK_NEAR (at (LfoShape::Triangle, 0.0), 0.0, 1e-15);
    CHECK_NEAR (at (LfoShape::Triangle, 0.125), 0.5, 1e-15);
    CHECK_NEAR (at (LfoShape::Triangle, 0.25), 1.0, 1e-15);
    CHECK_NEAR (at (LfoShape::Triangle, 0.5), 0.0, 1e-15);
    CHECK_NEAR (at (LfoShape::Triangle, 0.75), -1.0, 1e-15);
    CHECK_NEAR (at (LfoShape::SawUp, 0.0), -1.0, 1e-15);
    CHECK_NEAR (at (LfoShape::SawUp, 0.5), 0.0, 1e-15);
    CHECK_NEAR (at (LfoShape::SawUp, 0.999), 0.998, 1e-12);
    CHECK_NEAR (at (LfoShape::SawDown, 0.0), 1.0, 1e-15);
    CHECK_NEAR (at (LfoShape::SawDown, 0.75), -0.5, 1e-15);
    CHECK_NEAR (at (LfoShape::Square, 0.1), 1.0, 0.0);
    CHECK_NEAR (at (LfoShape::Square, 0.6), -1.0, 0.0);
    // Cycles before zero continue the pattern (the song position can be negative during a count-in).
    CHECK_NEAR (at (LfoShape::SawUp, -0.25), 0.5, 1e-15);
    CHECK_NEAR (at (LfoShape::Sine, -0.25), -1.0, 1e-15);
    CHECK_NEAR (at (LfoShape::Square, -0.1), -1.0, 0.0);
    // A hair before a cycle starts is the end of the cycle before.
    CHECK_NEAR (at (LfoShape::Sine, -1.0e-18), 0.0, 1e-15);
    CHECK_NEAR (at (LfoShape::Triangle, -1.0e-18), 0.0, 1e-15);
    CHECK_NEAR (at (LfoShape::SawUp, -1.0e-18), 1.0, 1e-15);
    CHECK (at (LfoShape::SmoothRandom, -1.0e-18) == ModulationEngine::randomValue (0, 0));
}

TEST_CASE ("sine, triangle and drift move without steps; saw, square and S&H jump")
{
    // The fastest LFO, looked at sample by sample: the largest change between two samples must
    // be what the steepest part of the curve allows, and not a bit more.
    const double sampleRate = 44100.0, rate = 40.0, cyclesPerSample = rate / sampleRate;
    struct Case
    {
        LfoShape shape;
        double steepestSlope; // per cycle
        bool continuous;
    };
    const Case cases[] = {
        { LfoShape::Sine, 2.0 * kPi, true },   { LfoShape::Triangle, 4.0, true }, { LfoShape::SmoothRandom, 4.0, true },
        { LfoShape::SawUp, 2.0, false },       { LfoShape::SawDown, 2.0, false }, { LfoShape::Square, 0.0, false },
        { LfoShape::SampleAndHold, 0.0, false },
    };
    std::printf ("    shape      largest step between samples at 40 Hz / 44.1 kHz      bound for a step-free curve\n");
    for (const Case& c : cases)
    {
        ModulationEngine mod = makeEngine (sampleRate, lfo1 (c.shape, rate, 0.1));
        double largestStep = 0.0, previous = mod.sourceValue (ModSource::Lfo1);
        for (int i = 0; i < 44100; ++i)
        {
            mod.advance (kSilence, 1);
            const double value = mod.sourceValue (ModSource::Lfo1);
            largestStep = std::max (largestStep, std::abs (value - previous));
            previous = value;
        }
        const double bound = c.steepestSlope * cyclesPerSample;
        std::printf ("    %-9s  %.6f                                             %.6f\n", kLfoShapeNames[(int) c.shape], largestStep, bound);
        if (c.continuous)
            CHECK_MSG (largestStep <= bound + 2.0e-7, "%s: step of %.6f, the slope allows %.6f", kLfoShapeNames[(int) c.shape], largestStep, bound);
        else
            CHECK_MSG (largestStep > 0.1, "%s should jump", kLfoShapeNames[(int) c.shape]);
    }
}

TEST_CASE ("free rate 0.01 .. 40 Hz is accurate to 0.01 %")
{
    // Frequency of the sine measured from its upward zero crossings (located by linear
    // interpolation between control blocks).
    std::printf ("    sample rate   nominal (Hz)   measured (Hz)        error\n");
    for (double sampleRate : { 44100.0, 48000.0, 96000.0, 192000.0 })
    {
        for (double rate : { 0.01, 0.0731, 1.0, 7.77, 40.0 })
        {
            ModulationEngine mod = makeEngine (sampleRate, lfo1 (LfoShape::Sine, rate, 0.9));
            const int cyclesWanted = rate < 0.1 ? 2 : 50;
            const auto totalSamples = (std::int64_t) ((cyclesWanted + 0.5) * sampleRate / rate);

            double previous = mod.sourceValue (ModSource::Lfo1), firstCrossing = 0.0, lastCrossing = 0.0;
            int crossings = 0;
            for (std::int64_t pos = kBlock; pos <= totalSamples; pos += kBlock)
            {
                mod.advance (kSilence, kBlock);
                const double value = mod.sourceValue (ModSource::Lfo1);
                if (previous < 0.0 && value >= 0.0)
                {
                    lastCrossing = (double) (pos - kBlock) + kBlock * (-previous) / (value - previous);
                    if (crossings++ == 0)
                        firstCrossing = lastCrossing;
                }
                previous = value;
            }
            CHECK (crossings == cyclesWanted + 1);
            const double measured = (crossings - 1) * sampleRate / (lastCrossing - firstCrossing);
            const double error = measured / rate - 1.0;
            std::printf ("    %8.0f      %7.4f        %.8f      %+.2e\n", sampleRate, rate, measured, error);
            CHECK_MSG (std::abs (error) <= 1.0e-4, "%.4f Hz at %.0f Hz: error %.3g", rate, sampleRate, error);
            CHECK_MSG (std::abs (error) <= 1.0e-5, "%.4f Hz at %.0f Hz: error %.3g (the phase is exact; this is the measurement)", rate, sampleRate, error);
        }
    }

    // The phase itself, after a long time: an hour at 40 Hz is 144000 cycles, and the sine is
    // still where the formula says to within 1e-6, which is a rate error below 1e-11.
    for (double sampleRate : { 44100.0, 192000.0 })
    {
        ModulationEngine mod = makeEngine (sampleRate, lfo1 (LfoShape::Sine, 40.0));
        const auto hour = (std::int64_t) (3600.0 * sampleRate);
        const int chunk = 1 << 20;
        std::int64_t pos = 0;
        while (pos < hour)
        {
            const int n = (int) std::min<std::int64_t> (chunk, hour - pos);
            mod.advance (kSilence, n);
            pos += n;
        }
        CHECK (mod.getSamplePosition() == hour);
        mod.advance (kSilence, 7); // somewhere inside a cycle
        const double cycles = 40.0 * (double) (hour + 7) / sampleRate;
        CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), std::sin (2.0 * kPi * frac (cycles)), 1.0e-6);
    }

    // Rates outside 0.01 .. 40 Hz are clamped to that range.
    for (double requested : { 0.0, -3.0, 1000.0 })
    {
        const double sampleRate = 48000.0, effective = requested > 1.0 ? 40.0 : 0.01;
        ModulationEngine mod = makeEngine (sampleRate, lfo1 (LfoShape::SawUp, requested));
        mod.advance (kSilence, 4000);
        CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), 2.0 * frac (effective * 4000.0 / sampleRate) - 1.0, 1.0e-6);
    }
}

//======================================================================================
TEST_CASE ("S&H: one value per cycle from the documented generator, a different sequence per LFO, identical every run")
{
    // 10 Hz at 48 kHz: a cycle is 4800 samples, 150 control blocks. The small phase offset keeps
    // the cycle boundaries away from the block boundaries, so every read-out is unambiguous.
    const double sampleRate = 48000.0, rate = 10.0, offset = 0.0005;
    const int numCycles = 40;

    ModParams params;
    for (auto& l : params.lfos)
    {
        l.shape = LfoShape::SampleAndHold;
        l.rateHz = rate;
        l.phase = offset;
    }
    ModulationEngine mod = makeEngine (sampleRate, params), second = makeEngine (sampleRate, params);

    std::vector<double> reference[kNumLfos];
    for (int l = 0; l < kNumLfos; ++l)
        reference[l] = referenceRandom (l, 0, numCycles + 1);

    double worst = 0.0;
    int changesInsideACycle = 0, differencesBetweenRuns = 0;
    std::int64_t previousCycle = -1;
    float previous[kNumLfos] {};
    for (std::int64_t pos = 0; pos < numCycles * 4800; pos += kBlock)
    {
        const auto cycle = (std::int64_t) std::floor (rate * (double) pos / sampleRate + offset);
        for (int l = 0; l < kNumLfos; ++l)
        {
            const float value = mod.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l));
            worst = std::max (worst, std::abs ((double) value - reference[l][(size_t) cycle]));
            changesInsideACycle += cycle == previousCycle && value != previous[l];
            differencesBetweenRuns += value != second.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l));
            previous[l] = value;
        }
        previousCycle = cycle;
        mod.advance (kSilence, kBlock);
        second.advance (kSilence, kBlock);
    }
    CHECK_MSG (worst <= 1.0e-7, "S&H deviates from the documented generator by %.3g", worst);
    CHECK (changesInsideACycle == 0);
    CHECK (differencesBetweenRuns == 0);

    // The four LFOs do not share a sequence, and the values are spread over -1 .. +1 like
    // uniform noise should be: mean 0, variance 1/3, no correlation between neighbours.
    for (int l = 0; l < kNumLfos; ++l)
    {
        const int n = 50000;
        const std::vector<double> ref = referenceRandom (l, -1000, n);
        double sum = 0.0, sumSquares = 0.0, sumLagged = 0.0, lowest = 1.0, highest = -1.0, worstVsReference = 0.0;
        double last = 0.0;
        for (int i = 0; i < n; ++i)
        {
            const double v = ModulationEngine::randomValue (l, (std::int64_t) i - 1000); // includes negative cycles
            worstVsReference = std::max (worstVsReference, std::abs (v - ref[(size_t) i]));
            sum += v;
            sumSquares += v * v;
            sumLagged += v * last;
            lowest = std::min (lowest, v);
            highest = std::max (highest, v);
            last = v;
        }
        CHECK (worstVsReference == 0.0);
        CHECK (lowest >= -1.0 && lowest < -0.999 && highest < 1.0 && highest > 0.999);
        CHECK_NEAR (sum / n, 0.0, 0.01);
        CHECK_NEAR (sumSquares / n, 1.0 / 3.0, 0.01);
        CHECK_NEAR (sumLagged / n, 0.0, 0.01);
        for (int other = 0; other < l; ++other)
        {
            int equal = 0;
            for (int i = 0; i < 100; ++i)
                equal += ModulationEngine::randomValue (l, i) == ModulationEngine::randomValue (other, i);
            CHECK (equal == 0);
        }
    }

    // The first values, written out: these are part of how existing projects sound.
    CHECK_NEAR (ModulationEngine::randomValue (0, 0), referenceRandom (0, 0, 1)[0], 0.0);
    CHECK_NEAR (ModulationEngine::lfoWaveform (LfoShape::SampleAndHold, 2, 17.3), referenceRandom (2, 17, 1)[0], 0.0);
    CHECK_NEAR (ModulationEngine::lfoWaveform (LfoShape::SampleAndHold, 3, -0.5), referenceRandom (3, -1, 1)[0], 0.0);
}

TEST_CASE ("Drift: a smooth, monotone curve from each S&H value to the next, never outside -1 .. +1")
{
    for (int l = 0; l < kNumLfos; ++l)
    {
        const int numCycles = 400, stepsPerCycle = 200;
        const std::vector<double> nodes = referenceRandom (l, -1, numCycles + 3); // nodes[k + 1] is cycle k

        double worstVsReference = 0.0, worstOvershoot = 0.0, largestSecondDifference = 0.0;
        double v1 = 0.0, v2 = 0.0; // the two values before the current one
        for (int k = 0; k < numCycles; ++k)
        {
            const double before = nodes[(size_t) k], from = nodes[(size_t) k + 1], to = nodes[(size_t) k + 2], after = nodes[(size_t) k + 3];
            // At the start of a cycle the curve is exactly that cycle's S&H value.
            CHECK (ModulationEngine::lfoWaveform (LfoShape::SmoothRandom, l, (double) k) == from);

            for (int i = 0; i < stepsPerCycle; ++i)
            {
                const double t = (double) i / stepsPerCycle;
                const double value = ModulationEngine::lfoWaveform (LfoShape::SmoothRandom, l, (double) k + t);
                worstVsReference = std::max (worstVsReference, std::abs (value - referenceDrift (before, from, to, after, t)));
                // Monotone between the nodes: never outside the two values it connects.
                worstOvershoot = std::max ({ worstOvershoot, std::min (from, to) - value, value - std::max (from, to) });
                if (k > 0 || i >= 2)
                    largestSecondDifference = std::max (largestSecondDifference, std::abs (value - 2.0 * v1 + v2));
                v2 = v1;
                v1 = value;
            }
        }
        CHECK_MSG (worstVsReference <= 1.0e-12, "LFO %d: differs from the reference cubic by %.3g", l + 1, worstVsReference);
        CHECK_MSG (worstOvershoot <= 1.0e-12, "LFO %d: overshoots by %.3g", l + 1, worstOvershoot);

        // Continuous slope, also across the nodes: the second difference of a twice
        // differentiable curve is curvature * h^2, with |curvature| <= 44 for these cubics
        // (6 |d| + 4 |m0| + 4 |m1|, |d| <= 2, |m| <= 4). A kink of slope s would give s * h,
        // some hundred times more at this step size.
        const double h = 1.0 / stepsPerCycle;
        CHECK_MSG (largestSecondDifference <= 44.0 * h * h, "LFO %d: second difference %.3g, limit %.3g", l + 1,
                   largestSecondDifference, 44.0 * h * h);
    }

    // The running LFO traces that curve.
    const double sampleRate = 48000.0, rate = 3.0, offset = 0.2;
    ModParams params = lfo1 (LfoShape::SmoothRandom, rate, offset);
    params.lfos[2] = params.lfos[0];
    ModulationEngine mod = makeEngine (sampleRate, params);
    const std::vector<double> nodes1 = referenceRandom (0, -1, 20), nodes3 = referenceRandom (2, -1, 20);
    double worst = 0.0;
    for (std::int64_t pos = 0; pos < 4 * 48000; pos += kBlock)
    {
        const double x = rate * (double) pos / sampleRate + offset;
        const auto k = (size_t) std::floor (x);
        worst = std::max (worst, std::abs (mod.sourceValue (ModSource::Lfo1)
                                           - referenceDrift (nodes1[k], nodes1[k + 1], nodes1[k + 2], nodes1[k + 3], frac (x))));
        worst = std::max (worst, std::abs (mod.sourceValue (ModSource::Lfo3)
                                           - referenceDrift (nodes3[k], nodes3[k + 1], nodes3[k + 2], nodes3[k + 3], frac (x))));
        mod.advance (kSilence, kBlock);
    }
    CHECK_MSG (worst <= 1.0e-6, "running drift LFO is off by %.3g", worst);
}

//======================================================================================
TEST_CASE ("changing the rate keeps the phase; shape and phase offset apply at once")
{
    const double sampleRate = 48000.0;
    ModParams params = lfo1 (LfoShape::SawUp, 1.0);
    ModulationEngine mod = makeEngine (sampleRate, params);

    // 1 Hz for 10016 samples, then 3 Hz, then 0.5 Hz: the position in cycles just accumulates.
    double cycles = 0.0;
    const auto run = [&] (double rate, int numBlocks)
    {
        double worst = 0.0;
        for (int i = 0; i < numBlocks; ++i)
        {
            mod.advance (kSilence, kBlock);
            cycles += rate * kBlock / sampleRate;
            if (distanceToJump (LfoShape::SawUp, cycles) > 1.0e-9)
                worst = std::max (worst, std::abs (mod.sourceValue (ModSource::Lfo1) - referenceShape (LfoShape::SawUp, cycles)));
        }
        return worst;
    };
    CHECK (run (1.0, 313) <= 1.0e-6);
    const float beforeChange = mod.sourceValue (ModSource::Lfo1);
    params.lfos[0].rateHz = 3.0;
    mod.setParams (params);
    CHECK (mod.sourceValue (ModSource::Lfo1) == beforeChange); // no jump at the change itself
    CHECK (run (3.0, 1000) <= 1.0e-6);
    params.lfos[0].rateHz = 0.5;
    mod.setParams (params);
    CHECK (run (0.5, 1000) <= 1.0e-6);

    // Shape and phase offset are read when the value is computed: they act immediately.
    params.lfos[0].shape = LfoShape::Triangle;
    mod.setParams (params);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), referenceShape (LfoShape::Triangle, cycles), 1.0e-6);
    params.lfos[0].phase = 0.25;
    mod.setParams (params);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), referenceShape (LfoShape::Triangle, cycles + 0.25), 1.0e-6);
    // A phase offset of one full turn is no offset for a periodic shape (for S&H and Drift it is
    // the next cycle's value: test_modulation_audit_lfo).
    params.lfos[0].phase = 1.0;
    mod.setParams (params);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), referenceShape (LfoShape::Triangle, cycles), 1.0e-6);

    // The four LFOs are independent of each other.
    ModParams four;
    const double rates[] = { 0.3, 1.7, 5.0, 23.0 };
    const LfoShape shapes[] = { LfoShape::Sine, LfoShape::Triangle, LfoShape::Sine, LfoShape::Triangle };
    for (int l = 0; l < kNumLfos; ++l)
    {
        four.lfos[(size_t) l].rateHz = rates[l];
        four.lfos[(size_t) l].shape = shapes[l];
    }
    ModulationEngine all = makeEngine (sampleRate, four);
    for (int i = 0; i < 2000; ++i)
        all.advance (kSilence, kBlock);
    for (int l = 0; l < kNumLfos; ++l)
        CHECK_NEAR (all.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l)),
                    referenceShape (shapes[l], rates[l] * 2000.0 * kBlock / sampleRate), 1.0e-6);
    CHECK (all.sourceValue (ModSource::None) == 0.0f);

    // reset() starts the same curve again from the beginning.
    all.reset();
    CHECK (all.getSamplePosition() == 0);
    for (int l = 0; l < kNumLfos; ++l)
        CHECK_NEAR (all.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l)), 0.0, 1.0e-12);
}

TFW_MAIN()
