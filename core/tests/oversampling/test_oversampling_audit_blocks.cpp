// Audit: the oversampler's behaviour as a stream processor, attacked from the caller's side.
//
//   - block structure: one-sample blocks, odd sizes, sizes around the internal pass length, the
//     two directions cut differently from each other; all against one single call, bit for bit,
//   - buffer discipline: exactly numBaseSamples * factor (up) and numBaseSamples (down) samples
//     written, nothing read outside the input (every call gets exact-size heap buffers, so the
//     address sanitizer sees any stray access; canaries catch stray writes in a normal build),
//   - switching the factor in the middle of a stream, preparing again, copying the object,
//   - linearity and extreme values.
//
// The reference for "what should come out" is always the object itself used in the simplest
// possible way (fresh instance, one call); what that call computes is established separately
// in test_oversampling_audit_response.cpp.

#include "tfw.h"

#include "ejder/Oversampler.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

using ejder::Oversampler;

namespace
{
/** xorshift64*: deterministic, no <random>. */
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

std::vector<float> noise (int numSamples, std::uint64_t seed)
{
    Rng rng { seed * 0x9E3779B97F4A7C15ull + 1 };
    std::vector<float> x ((size_t) numSamples);
    for (float& v : x)
        v = (float) (2.0 * rng.unit() - 1.0);
    return x;
}

bool sameBits (const std::vector<float>& a, const std::vector<float>& b)
{
    return a.size() == b.size() && (a.empty() || std::memcmp (a.data(), b.data(), a.size() * sizeof (float)) == 0);
}

Oversampler fresh (int factor, int maxBlock = 64)
{
    Oversampler os;
    os.prepare (8, maxBlock);
    os.setFactor (factor);
    return os;
}

struct Streams
{
    std::vector<float> high, out;
};

/** The whole signal in one upsample() and one downsample() call on a fresh instance. */
Streams reference (int factor, const std::vector<float>& in)
{
    Oversampler os = fresh (factor);
    Streams s { std::vector<float> (in.size() * (size_t) factor), std::vector<float> (in.size()) };
    os.upsample (in.data(), s.high.data(), (int) in.size());
    os.downsample (s.high.data(), s.out.data(), (int) in.size());
    return s;
}

/** One upsample() call with heap buffers of exactly the sizes the contract names. */
void upsampleExact (Oversampler& os, const float* in, float* outHigh, int n)
{
    const size_t factor = (size_t) os.getFactor();
    std::unique_ptr<float[]> src (new float[(size_t) n]), dst (new float[(size_t) n * factor]);
    std::memcpy (src.get(), in, sizeof (float) * (size_t) n);
    os.upsample (src.get(), dst.get(), n);
    CHECK (std::memcmp (src.get(), in, sizeof (float) * (size_t) n) == 0); // the input is left alone
    std::memcpy (outHigh, dst.get(), sizeof (float) * (size_t) n * factor);
}

void downsampleExact (Oversampler& os, const float* inHigh, float* out, int n)
{
    const size_t factor = (size_t) os.getFactor();
    std::unique_ptr<float[]> src (new float[(size_t) n * factor]), dst (new float[(size_t) n]);
    std::memcpy (src.get(), inHigh, sizeof (float) * (size_t) n * factor);
    os.downsample (src.get(), dst.get(), n);
    CHECK (std::memcmp (src.get(), inHigh, sizeof (float) * (size_t) n * factor) == 0);
    std::memcpy (out, dst.get(), sizeof (float) * (size_t) n);
}

/** Runs both directions over `in`, each cut into its own sequence of block lengths. The
    up-sampler may run ahead of the down-sampler by any amount. */
template <typename NextUp, typename NextDown>
Streams processCut (Oversampler& os, const std::vector<float>& in, NextUp&& nextUp, NextDown&& nextDown)
{
    const int factor = os.getFactor(), total = (int) in.size();
    Streams s { std::vector<float> (in.size() * (size_t) factor), std::vector<float> (in.size()) };
    int upPos = 0, downPos = 0;
    while (downPos < total)
    {
        if (upPos < total)
        {
            const int n = std::min (total - upPos, nextUp());
            upsampleExact (os, in.data() + upPos, s.high.data() + (size_t) upPos * (size_t) factor, n);
            upPos += n;
        }
        while (downPos < upPos)
        {
            const int n = std::min (upPos - downPos, nextDown());
            downsampleExact (os, s.high.data() + (size_t) downPos * (size_t) factor, s.out.data() + downPos, n);
            downPos += n;
            if (upPos < total && downPos + 3 > upPos)
                break; // let the up-sampler get ahead again
        }
    }
    return s;
}
} // namespace

//======================================================================================
TEST_CASE ("audit: blocks of 1, odd sizes and sizes around the internal pass length; both directions cut independently")
{
    const std::vector<float> in = noise (9000, 11);
    for (int factor : { 2, 4, 8 })
    {
        const Streams expected = reference (factor, in);

        // The same length for both directions.
        for (int block : { 1, 2, 3, 5, 7, 9, 13, 31, 63, 64, 65, 127, 129, 255, 256, 257, 511, 513, 1000, 8192 })
        {
            Oversampler os = fresh (factor);
            const Streams s = processCut (os, in, [block] { return block; }, [block] { return block; });
            CHECK_MSG (sameBits (s.high, expected.high), "%dx, blocks of %d: the high-rate signal differs", factor, block);
            CHECK_MSG (sameBits (s.out, expected.out), "%dx, blocks of %d: the output differs", factor, block);
        }

        // Different lengths for the two directions, fixed and random.
        const int pairs[][2] = { { 1, 7 }, { 7, 1 }, { 3, 256 }, { 257, 2 }, { 100, 33 }, { 5, 5000 }, { 4096, 1 } };
        for (const auto& pair : pairs)
        {
            Oversampler os = fresh (factor);
            const Streams s = processCut (os, in, [&pair] { return pair[0]; }, [&pair] { return pair[1]; });
            CHECK_MSG (sameBits (s.high, expected.high) && sameBits (s.out, expected.out), "%dx, up in %d / down in %d", factor,
                       pair[0], pair[1]);
        }
        Rng rng { 77u + (std::uint64_t) factor };
        for (int trial = 0; trial < 6; ++trial)
        {
            const int upMax = trial % 2 == 0 ? 9 : 700, downMax = trial < 3 ? 9 : 700;
            Oversampler os = fresh (factor, 1 + trial * 50);
            const Streams s = processCut (os, in, [&] { return rng.range (1, upMax); }, [&] { return rng.range (1, downMax); });
            CHECK_MSG (sameBits (s.high, expected.high) && sameBits (s.out, expected.out), "%dx, random cut %d", factor, trial);
        }

        // The block-size hint of prepare() changes nothing but the memory used.
        for (int hint : { std::numeric_limits<int>::min(), -1, 0, 1, 2, 7, 255, 256, 257, 100000, std::numeric_limits<int>::max() })
        {
            Oversampler os = fresh (factor, hint);
            const Streams s = processCut (os, in, [] { return 37; }, [] { return 37; });
            CHECK_MSG (sameBits (s.high, expected.high) && sameBits (s.out, expected.out), "%dx, prepared for blocks of %d", factor, hint);
        }
    }
}

TEST_CASE ("audit: exactly the announced number of samples is written, in place too")
{
    const float canary = 12345.678f;
    Rng rng { 5 };
    for (int factor : { 1, 2, 4, 8 })
    {
        Oversampler os = fresh (factor, 16);
        for (int trial = 0; trial < 200; ++trial)
        {
            const int n = trial < 20 ? trial : rng.range (1, 700);
            const int guard = 64;
            const std::vector<float> in = noise (n, 1000u + (std::uint64_t) trial);
            std::vector<float> high ((size_t) (n * factor + 2 * guard), canary), out ((size_t) (n + 2 * guard), canary);

            os.upsample (in.data(), high.data() + guard, n);
            int touched = 0;
            for (int i = 0; i < guard; ++i)
                touched += high[(size_t) i] != canary || high[(size_t) (guard + n * factor + i)] != canary;
            CHECK_MSG (touched == 0, "%dx upsample of %d samples wrote outside its output", factor, n);

            os.downsample (high.data() + guard, out.data() + guard, n);
            touched = 0;
            for (int i = 0; i < guard; ++i)
                touched += out[(size_t) i] != canary || out[(size_t) (guard + n + i)] != canary;
            CHECK_MSG (touched == 0, "%dx downsample of %d samples wrote outside its output", factor, n);
        }

        // In place: the output overwrites the start of the high-rate buffer and nothing else.
        if (factor > 1)
        {
            const int n = 777;
            const std::vector<float> highIn = noise (n * factor, 42);
            Oversampler a = fresh (factor, 1), b = fresh (factor, 1); // one-sample passes: the hardest case for in-place work
            std::vector<float> separate ((size_t) n), shared (highIn);
            a.downsample (highIn.data(), separate.data(), n);
            b.downsample (shared.data(), shared.data(), n);
            CHECK (std::memcmp (shared.data(), separate.data(), sizeof (float) * (size_t) n) == 0);
            CHECK (std::memcmp (shared.data() + n, highIn.data() + n, sizeof (float) * (size_t) (n * factor - n)) == 0);
        }
    }
}

//======================================================================================
TEST_CASE ("audit: switching the factor in the middle of a stream always starts from a clean state")
{
    // A long session of random factor changes and random block sizes. After every change the
    // object must behave exactly like a new one that was given the same factor: same output, bit
    // for bit, same latency. Anything left over from before (a stale history, a window position
    // that was not rewound) would show up here, or as an out-of-bounds access under ASan.
    Rng rng { 2024 };
    const int factors[] = { 1, 2, 4, 8 };
    Oversampler os;
    os.prepare (8, 48);

    int switches = 0, mismatches = 0;
    int current = 1;
    for (int segment = 0; segment < 400; ++segment)
    {
        int next = factors[rng.range (0, 3)];
        if (segment % 7 == 0)
            next = current; // sometimes ask for the factor that is already set: no reset then (checked below)
        const bool changed = next != current;
        os.setFactor (next);
        current = next;
        CHECK (os.getFactor() == current);
        CHECK (os.getLatencySamples() == Oversampler::latencyFor (current));
        switches += changed;

        const int length = rng.range (1, 900);
        const std::vector<float> in = noise (length, 5000u + (std::uint64_t) segment);
        Streams s = processCut (os, in, [&] { return rng.range (1, 130); }, [&] { return rng.range (1, 130); });
        if (changed)
        {
            const Streams expected = reference (current, in);
            mismatches += ! (sameBits (s.high, expected.high) && sameBits (s.out, expected.out));
        }
    }
    CHECK (switches > 200);
    CHECK_MSG (mismatches == 0, "%d of %d segments after a factor change differ from a fresh instance", mismatches, switches);

    // Asking for the current factor is not a reset: the stream continues without a seam.
    for (int factor : { 2, 4, 8 })
    {
        const std::vector<float> in = noise (2000, 99);
        const Streams expected = reference (factor, in);
        Oversampler seamless = fresh (factor);
        std::vector<float> out (in.size()), high (in.size() * (size_t) factor);
        for (int pos = 0; pos < 2000; pos += 50)
        {
            seamless.setFactor (factor);
            seamless.upsample (in.data() + pos, high.data() + (size_t) pos * (size_t) factor, 50);
            seamless.setFactor (factor + 1); // rounds down to the same factor
            seamless.downsample (high.data() + (size_t) pos * (size_t) factor, out.data() + pos, 50);
        }
        CHECK (sameBits (out, expected.out));
    }
}

TEST_CASE ("audit: preparing again, with any arguments, gives a clean object; copies are independent")
{
    const std::vector<float> junk = noise (333, 1), in = noise (1500, 2);
    const int maxFactors[] = { 8, 2, 4, 1, 8, 3, 100, -4, 8 };
    const int hints[] = { 64, 1, 300, 17, 0, 256, 5, 9, 100000 };

    const auto matchesFresh = [&in] (Oversampler& candidate)
    {
        const int factor = candidate.getFactor();
        const Streams expected = reference (factor, in);
        std::vector<float> high (in.size() * (size_t) factor), out (in.size());
        candidate.upsample (in.data(), high.data(), (int) in.size());
        candidate.downsample (high.data(), out.data(), (int) in.size());
        return sameBits (high, expected.high) && sameBits (out, expected.out);
    };

    Oversampler os;
    for (int round = 0; round < 9; ++round)
    {
        // Leave it dirty from the round before, in the middle of a window.
        const int factorBefore = os.getFactor();
        if (factorBefore > 1)
        {
            std::vector<float> high (junk.size() * (size_t) factorBefore), out (junk.size());
            os.upsample (junk.data(), high.data(), (int) junk.size());
            os.downsample (high.data(), out.data(), (int) junk.size());
        }
        os.prepare (maxFactors[round], hints[round]);
        const int expectedMax = maxFactors[round] >= 8 ? 8 : (maxFactors[round] >= 4 ? 4 : (maxFactors[round] >= 2 ? 2 : 1));
        CHECK (os.getMaxFactor() == expectedMax);

        // prepare() keeps the selected factor (or the largest one still available) and clears
        // the state: used straight away, without another call, it is a new object.
        CHECK (os.getFactor() == std::min (factorBefore, expectedMax));
        CHECK_MSG (matchesFresh (os), "round %d: not clean after prepare (%d, %d)", round, maxFactors[round], hints[round]);

        for (int factor : { 1, 2, 4, 8 }) // ends on the largest factor available, which the next round finds in use
        {
            os.setFactor (factor);
            os.reset(); // setFactor() alone clears nothing when the (limited) factor stays the same
            CHECK (os.getFactor() == std::min (factor, expectedMax));
            CHECK_MSG (matchesFresh (os), "round %d, factor %d", round, os.getFactor());
        }
    }

    // A copy taken in the middle of a stream carries the state; original and copy then go their own ways.
    for (int factor : { 2, 4, 8 })
    {
        const Streams expected = reference (factor, in);
        Oversampler original = fresh (factor, 20);
        std::vector<float> high (in.size() * (size_t) factor), out (in.size());
        const int split = 701;
        original.upsample (in.data(), high.data(), split);
        original.downsample (high.data(), out.data(), split);

        Oversampler copy = original;
        Oversampler assigned;
        assigned = original;

        // The original wanders off with other material ...
        std::vector<float> scrapHigh (junk.size() * (size_t) factor), scrapOut (junk.size());
        original.upsample (junk.data(), scrapHigh.data(), (int) junk.size());
        original.downsample (scrapHigh.data(), scrapOut.data(), (int) junk.size());

        // ... while the copies finish the stream as if nothing had happened.
        for (Oversampler* os2 : { &copy, &assigned })
        {
            const int rest = (int) in.size() - split;
            os2->upsample (in.data() + split, high.data() + (size_t) split * (size_t) factor, rest);
            os2->downsample (high.data() + (size_t) split * (size_t) factor, out.data() + split, rest);
            CHECK_MSG (sameBits (out, expected.out), "%dx: a copied oversampler does not continue the stream", factor);
        }
    }
}

//======================================================================================
TEST_CASE ("audit: linear and time-invariant on real signals; large and tiny values pass; non-finite values leave")
{
    for (int factor : { 2, 4, 8 })
    {
        // Superposition and homogeneity, to within single-precision rounding.
        const std::vector<float> a = noise (3000, 21), b = noise (3000, 22);
        std::vector<float> mix (a.size());
        for (size_t i = 0; i < a.size(); ++i)
            mix[i] = 0.5f * a[i] - 0.25f * b[i];
        const Streams ra = reference (factor, a), rb = reference (factor, b), rmix = reference (factor, mix);
        double worst = 0.0;
        for (size_t i = 0; i < rmix.high.size(); ++i)
            worst = std::max (worst, std::abs ((double) rmix.high[i] - (0.5 * (double) ra.high[i] - 0.25 * (double) rb.high[i])));
        for (size_t i = 0; i < rmix.out.size(); ++i)
            worst = std::max (worst, std::abs ((double) rmix.out[i] - (0.5 * (double) ra.out[i] - 0.25 * (double) rb.out[i])));
        CHECK_MSG (worst <= 1.0e-6, "%dx: superposition violated by %.3g", factor, worst);

        // Scaling by a power of two is exact in floating point, so the output scales exactly:
        // levels from far below the 24-bit noise floor (-361 dBFS) to far above full scale (+361 dBFS)
        // behave the same.
        for (float gain : { 0x1.0p-60f, 0x1.0p-20f, 0x1.0p+8f, 0x1.0p+60f })
        {
            std::vector<float> scaled (a.size());
            for (size_t i = 0; i < a.size(); ++i)
                scaled[i] = gain * a[i];
            const Streams rs = reference (factor, scaled);
            int differing = 0;
            for (size_t i = 0; i < rs.out.size(); ++i)
                differing += rs.out[i] != gain * ra.out[i];
            for (size_t i = 0; i < rs.high.size(); ++i)
                differing += rs.high[i] != gain * ra.high[i];
            CHECK_MSG (differing == 0, "%dx: gain %g changes %d samples", factor, (double) gain, differing);
        }

        // A delayed input gives the same output, delayed (the round trip has no phase of its own).
        std::vector<float> delayed (a.size(), 0.0f);
        const int shift = 5;
        std::copy (a.begin(), a.end() - shift, delayed.begin() + shift);
        const Streams rd = reference (factor, delayed);
        int differing = 0;
        for (size_t i = shift; i < rd.out.size(); ++i)
            differing += rd.out[i] != ra.out[i - shift];
        CHECK_MSG (differing == 0, "%dx: a shifted input changes %d output samples", factor, differing);

        // Garbage in the stream is gone after the documented 2 * latency + 1 samples, and
        // everything before it is untouched.
        std::vector<float> dirty (a);
        const int at = 500, latency = Oversampler::latencyFor (factor);
        dirty[(size_t) at] = std::numeric_limits<float>::infinity();
        dirty[(size_t) at + 1] = -std::numeric_limits<float>::quiet_NaN();
        dirty[(size_t) at + 2] = std::numeric_limits<float>::max();
        dirty[(size_t) at + 3] = -std::numeric_limits<float>::max();
        Oversampler os = fresh (factor, 13);
        const Streams s = processCut (os, dirty, [] { return 13; }, [] { return 29; });
        int before = 0, after = 0, stillBad = 0;
        for (int i = 0; i < at; ++i)
            before += s.out[(size_t) i] != ra.out[(size_t) i];
        for (int i = at + 3 + 2 * latency + 1; i < (int) a.size(); ++i)
        {
            after += s.out[(size_t) i] != ra.out[(size_t) i];
            stillBad += ! std::isfinite (s.out[(size_t) i]);
        }
        CHECK_MSG (before == 0 && after == 0 && stillBad == 0, "%dx: %d samples changed before, %d after, %d not finite", factor, before, after, stillBad);
    }
}

TFW_MAIN()
