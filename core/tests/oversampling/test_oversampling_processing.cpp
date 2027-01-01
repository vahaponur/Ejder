// The oversampler's processing against its definition and its contract:
//
//   - upsample() / downsample() equal the textbook operations (insert zeros, convolve, drop
//     samples) carried out naively in double precision with the published kernels,
//   - the output is bit-identical for any block size, and independent of prepare()'s block hint,
//   - factor 1 is an exact pass-through, reset() / setFactor() behave as documented,
//   - nothing is allocated after prepare().

#include "tfw.h"

#include "ejder/Oversampler.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <random>
#include <vector>

using ejder::Oversampler;

//======================================================================================
// Every allocation of this executable goes through here, so a test can prove that a stretch of
// code does not allocate.
namespace
{
std::atomic<long> allocationCount { 0 };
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
//======================================================================================
std::vector<float> makeNoise (int numSamples, unsigned seed)
{
    std::mt19937 rng (seed);
    std::uniform_real_distribution<float> dist (-1.0f, 1.0f);
    std::vector<float> x ((size_t) numSamples);
    for (auto& v : x)
        v = dist (rng);
    return x;
}

bool identical (const std::vector<float>& a, const std::vector<float>& b)
{
    return a.size() == b.size() && std::memcmp (a.data(), b.data(), sizeof (float) * a.size()) == 0;
}

/** Causal convolution from rest: y[n] = gain * sum_k h[k] x[n - k]. */
std::vector<double> convolve (const std::vector<double>& x, const std::vector<float>& h, double gain)
{
    std::vector<double> y (x.size(), 0.0);
    for (size_t n = 0; n < x.size(); ++n)
    {
        double acc = 0.0;
        for (size_t k = 0; k < h.size() && k <= n; ++k)
            acc += (double) h[k] * x[n - k];
        y[n] = gain * acc;
    }
    return y;
}

/** Up-sampling by definition: per stage, insert a zero after every sample and low-pass with
    twice the half-band kernel. */
std::vector<double> referenceUpsample (const std::vector<float>& in, int factor)
{
    std::vector<double> x (in.begin(), in.end());
    for (int stage = 1; stage <= Oversampler::numStagesFor (factor); ++stage)
    {
        std::vector<double> stuffed (2 * x.size(), 0.0);
        for (size_t i = 0; i < x.size(); ++i)
            stuffed[2 * i] = x[i];
        x = convolve (stuffed, Oversampler::halfbandKernel (stage), 2.0);
    }
    return x;
}

/** Down-sampling by definition: the latency padding, then per stage (from the top rate down)
    low-pass with the half-band kernel and keep every second sample. */
std::vector<double> referenceDownsample (const std::vector<float>& inHigh, int factor)
{
    std::vector<double> x ((size_t) Oversampler::paddingFor (factor), 0.0);
    x.insert (x.end(), inHigh.begin(), inHigh.end());
    x.resize (inHigh.size());
    for (int stage = Oversampler::numStagesFor (factor); stage >= 1; --stage)
    {
        const std::vector<double> filtered = convolve (x, Oversampler::halfbandKernel (stage), 1.0);
        x.resize (filtered.size() / 2);
        for (size_t i = 0; i < x.size(); ++i)
            x[i] = filtered[2 * i];
    }
    return x;
}

struct RoundTrip
{
    std::vector<float> high, out;
};

/** Up and down again, cutting the stream into blocks whose lengths come from nextLength(). */
template <typename NextLength>
RoundTrip process (Oversampler& os, const std::vector<float>& in, NextLength&& nextLength)
{
    const int factor = os.getFactor(), n = (int) in.size();
    RoundTrip r { std::vector<float> (in.size() * (size_t) factor), std::vector<float> (in.size()) };
    for (int pos = 0; pos < n;)
    {
        const int len = std::min (n - pos, nextLength());
        os.upsample (in.data() + pos, r.high.data() + (size_t) pos * (size_t) factor, len);
        os.downsample (r.high.data() + (size_t) pos * (size_t) factor, r.out.data() + pos, len);
        pos += len;
    }
    return r;
}

RoundTrip processAtOnce (Oversampler& os, const std::vector<float>& in)
{
    return process (os, in, [&in] { return (int) in.size(); });
}

Oversampler makeOversampler (int factor, int maxBlock = 64)
{
    Oversampler os;
    os.prepare (8, maxBlock);
    os.setFactor (factor);
    return os;
}
} // namespace

//======================================================================================
TEST_CASE ("factor 1 is an exact pass-through with zero latency")
{
    CHECK (Oversampler::latencyFor (1) == 0);
    const std::vector<float> in = makeNoise (3000, 1);

    for (bool prepared : { false, true })
    {
        Oversampler os; // a new object is at factor 1, prepared or not
        if (prepared)
            os.prepare (8, 64);
        CHECK (os.getFactor() == 1);
        CHECK (os.getLatencySamples() == 0);

        std::vector<float> high (in.size(), -5.0f), out (in.size(), -5.0f);
        os.upsample (in.data(), high.data(), (int) in.size());
        os.downsample (high.data(), out.data(), (int) in.size());
        CHECK (identical (high, in));
        CHECK (identical (out, in));

        std::vector<float> inPlace (in);
        os.upsample (inPlace.data(), inPlace.data(), (int) inPlace.size());
        os.downsample (inPlace.data(), inPlace.data(), (int) inPlace.size());
        CHECK (identical (inPlace, in));
    }
}

TEST_CASE ("upsample equals zero insertion + convolution with the kernels (naive, double precision)")
{
    const std::vector<float> in = makeNoise (1500, 2);
    for (int factor : { 2, 4, 8 })
    {
        Oversampler os = makeOversampler (factor);
        std::vector<float> high (in.size() * (size_t) factor);
        os.upsample (in.data(), high.data(), (int) in.size());

        const std::vector<double> reference = referenceUpsample (in, factor);
        CHECK (reference.size() == high.size());
        double worst = 0.0;
        for (size_t i = 0; i < high.size(); ++i)
            worst = std::max (worst, std::abs ((double) high[i] - reference[i]));
        std::printf ("    %dx up: largest deviation from the naive reference %.3g\n", factor, worst);
        CHECK_MSG (worst <= 1.0e-6, "%dx: %.3g", factor, worst);
    }
}

TEST_CASE ("downsample equals padding + convolution with the kernels + dropping samples (naive, double precision)")
{
    for (int factor : { 2, 4, 8 })
    {
        const std::vector<float> inHigh = makeNoise (1500 * factor, 3);
        Oversampler os = makeOversampler (factor);
        std::vector<float> out (inHigh.size() / (size_t) factor);
        os.downsample (inHigh.data(), out.data(), (int) out.size());

        const std::vector<double> reference = referenceDownsample (inHigh, factor);
        CHECK (reference.size() == out.size());
        double worst = 0.0;
        for (size_t i = 0; i < out.size(); ++i)
            worst = std::max (worst, std::abs ((double) out[i] - reference[i]));
        std::printf ("    %dx down: largest deviation from the naive reference %.3g\n", factor, worst);
        CHECK_MSG (worst <= 1.0e-6, "%dx: %.3g", factor, worst);
    }
}

TEST_CASE ("round trip of an impulse: symmetric about latencyFor (linear phase, integer latency)")
{
    for (int factor : { 2, 4, 8 })
    {
        Oversampler os = makeOversampler (factor);
        const int latency = Oversampler::latencyFor (factor), start = 5, n = 2 * latency + 64;
        std::vector<float> in ((size_t) n, 0.0f);
        in[(size_t) start] = 1.0f;
        const RoundTrip r = processAtOnce (os, in);

        const int centre = start + latency;
        int peak = 0;
        for (int i = 0; i < n; ++i)
            if (std::abs (r.out[(size_t) i]) > std::abs (r.out[(size_t) peak]))
                peak = i;
        CHECK (peak == centre);

        double worstAsymmetry = 0.0;
        for (int d = 1; d <= latency; ++d)
            worstAsymmetry = std::max (worstAsymmetry, (double) std::abs (r.out[(size_t) (centre + d)] - r.out[(size_t) (centre - d)]));
        CHECK_MSG (worstAsymmetry <= 2.0e-7, "%dx: asymmetry %.3g", factor, worstAsymmetry);

        // Nothing before the impulse, nothing later than twice the latency after it.
        for (int i = 0; i < start; ++i)
            CHECK (r.out[(size_t) i] == 0.0f);
        for (int i = start + 2 * latency + 1; i < n; ++i)
            CHECK (r.out[(size_t) i] == 0.0f);
    }
}

TEST_CASE ("the output is bit-identical for every way of cutting the stream into blocks")
{
    const std::vector<float> in = makeNoise (20000, 4);
    for (int factor : { 2, 4, 8 })
    {
        // Reference: the whole signal in one call (far larger than the block size given to prepare).
        Oversampler whole = makeOversampler (factor);
        const RoundTrip reference = processAtOnce (whole, in);

        std::mt19937 rng (100u + (unsigned) factor);
        std::uniform_int_distribution<int> small (1, 9), wide (1, 300);
        int toggle = 0;
        const int fixedSizes[] = { 1, 2, 3, 4, 5, 7, 16, 32, 33, 64, 255, 256, 257 };

        for (int fixed : fixedSizes)
        {
            Oversampler os = makeOversampler (factor);
            const RoundTrip r = process (os, in, [fixed] { return fixed; });
            CHECK_MSG (identical (r.high, reference.high), "%dx, blocks of %d: high-rate signal differs", factor, fixed);
            CHECK_MSG (identical (r.out, reference.out), "%dx, blocks of %d: output differs", factor, fixed);
        }
        {
            Oversampler os = makeOversampler (factor);
            const RoundTrip r = process (os, in, [&] { return wide (rng); });
            CHECK_MSG (identical (r.high, reference.high) && identical (r.out, reference.out), "%dx, random blocks of 1 .. 300", factor);
        }
        {
            Oversampler os = makeOversampler (factor);
            const RoundTrip r = process (os, in, [&] { return (toggle++ & 1) ? small (rng) : 1; });
            CHECK_MSG (identical (r.high, reference.high) && identical (r.out, reference.out), "%dx, random blocks of 1 .. 9", factor);
        }
        // The block size announced to prepare() only sizes buffers.
        for (int maxBlock : { 1, 3, 32, 4096 })
        {
            Oversampler os = makeOversampler (factor, maxBlock);
            const RoundTrip r = process (os, in, [&] { return wide (rng); });
            CHECK_MSG (identical (r.high, reference.high) && identical (r.out, reference.out), "%dx, prepared for blocks of %d", factor, maxBlock);
        }
    }
}

TEST_CASE ("reset and factor changes clear the state; setting the same factor again does not")
{
    const std::vector<float> junk = makeNoise (700, 5), signal = makeNoise (900, 6);
    for (int factor : { 2, 4, 8 })
    {
        Oversampler fresh = makeOversampler (factor);
        const RoundTrip expected = processAtOnce (fresh, signal);

        Oversampler os = makeOversampler (factor);
        processAtOnce (os, junk);
        os.reset();
        CHECK (identical (processAtOnce (os, signal).out, expected.out));

        // Away to another factor and back: cleared again.
        processAtOnce (os, junk);
        os.setFactor (factor == 8 ? 2 : 8);
        processAtOnce (os, junk);
        os.setFactor (factor);
        CHECK (os.getFactor() == factor);
        CHECK (identical (processAtOnce (os, signal).out, expected.out));

        // The same factor again is not a reset: the stream simply continues.
        os.reset();
        const std::vector<float> firstHalf (signal.begin(), signal.begin() + 450), secondHalf (signal.begin() + 450, signal.end());
        const RoundTrip a = processAtOnce (os, firstHalf);
        os.setFactor (factor);
        const RoundTrip b = processAtOnce (os, secondHalf);
        std::vector<float> joined (a.out);
        joined.insert (joined.end(), b.out.begin(), b.out.end());
        CHECK (identical (joined, expected.out));

        // Empty and negative lengths do nothing at all.
        os.reset();
        const RoundTrip c = processAtOnce (os, firstHalf);
        os.upsample (nullptr, nullptr, 0);
        os.downsample (nullptr, nullptr, 0);
        os.upsample (nullptr, nullptr, -3);
        os.downsample (nullptr, nullptr, -3);
        const RoundTrip d = processAtOnce (os, secondHalf);
        CHECK (identical (c.out, a.out) && identical (d.out, b.out));
    }
}

TEST_CASE ("prepare limits the factor; other factors are rounded down to 1, 2, 4 or 8")
{
    Oversampler os;
    CHECK (os.getFactor() == 1 && os.getMaxFactor() == 1);
    os.setFactor (4); // nothing allocated yet
    CHECK (os.getFactor() == 1);

    os.prepare (2, 64);
    CHECK (os.getMaxFactor() == 2 && os.getFactor() == 1);
    os.setFactor (8);
    CHECK (os.getFactor() == 2);
    CHECK (os.getLatencySamples() == 71);

    os.prepare (8, 64); // the selected factor survives prepare
    CHECK (os.getMaxFactor() == 8 && os.getFactor() == 2);
    const int requested[] = { -7, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 64 };
    const int expected[] = { 1, 1, 1, 2, 2, 4, 4, 4, 4, 8, 8, 8 };
    for (int i = 0; i < 12; ++i)
    {
        os.setFactor (requested[i]);
        CHECK_MSG (os.getFactor() == expected[i], "setFactor (%d) gave %d", requested[i], os.getFactor());
    }

    os.prepare (6, 64); // rounds down to 4, and takes the selected factor (8) down with it
    CHECK (os.getMaxFactor() == 4 && os.getFactor() == 4);
    os.prepare (1, 64);
    CHECK (os.getMaxFactor() == 1 && os.getFactor() == 1);

    // An object prepared for a smaller maximum behaves exactly like one prepared for 8x.
    const std::vector<float> in = makeNoise (600, 7);
    Oversampler small;
    small.prepare (2, 16);
    small.setFactor (2);
    Oversampler large = makeOversampler (2);
    CHECK (identical (processAtOnce (small, in).out, processAtOnce (large, in).out));
}

TEST_CASE ("no allocation after prepare")
{
    const std::vector<float> in = makeNoise (1000, 8);
    std::vector<float> high (in.size() * 8), out (in.size());
    Oversampler os;
    os.prepare (8, 256);

    const long before = allocationCount.load();
    for (int factor : { 8, 4, 2, 1, 8 })
    {
        os.setFactor (factor);
        os.reset();
        for (int block : { 1, 3, 64, 256, 1000 }) // 1000 exceeds the prepared block size
        {
            os.upsample (in.data(), high.data(), block);
            os.downsample (high.data(), out.data(), block);
        }
        CHECK (os.getLatencySamples() == Oversampler::latencyFor (factor));
    }
    CHECK (allocationCount.load() == before);

    // The counter does see allocations: preparing another instance is one.
    Oversampler other;
    other.prepare (8, 256);
    CHECK (allocationCount.load() > before);
}

TEST_CASE ("downsample works in place")
{
    for (int factor : { 2, 4, 8 })
    {
        const std::vector<float> inHigh = makeNoise (1000 * factor, 9);
        Oversampler a = makeOversampler (factor), b = makeOversampler (factor);
        std::vector<float> separate (1000);
        a.downsample (inHigh.data(), separate.data(), 1000);

        std::vector<float> shared (inHigh);
        b.downsample (shared.data(), shared.data(), 1000);
        shared.resize (1000);
        CHECK (identical (shared, separate));
    }
}

TEST_CASE ("non-finite input leaves the filters after their length: nothing sticks")
{
    for (int factor : { 2, 4, 8 })
    {
        std::vector<float> clean ((size_t) 800);
        for (size_t i = 0; i < clean.size(); ++i)
            clean[i] = 0.5f * (float) std::sin (0.05 * (double) i);
        std::vector<float> dirty (clean);
        dirty[100] = std::numeric_limits<float>::quiet_NaN();
        dirty[101] = std::numeric_limits<float>::infinity();

        Oversampler a = makeOversampler (factor), b = makeOversampler (factor);
        const RoundTrip expected = processAtOnce (a, clean), actual = processAtOnce (b, dirty);

        // The round trip's impulse response is 2 * latency + 1 samples long.
        const int firstCleanSample = 101 + 2 * Oversampler::latencyFor (factor) + 1;
        int differing = 0;
        for (int i = firstCleanSample; i < (int) clean.size(); ++i)
            differing += std::memcmp (&expected.out[(size_t) i], &actual.out[(size_t) i], sizeof (float)) != 0;
        CHECK_MSG (differing == 0, "%dx: %d samples still affected", factor, differing);
        for (int i = 0; i < 100; ++i)
            CHECK (expected.out[(size_t) i] == actual.out[(size_t) i]);
    }
}

TFW_MAIN()
