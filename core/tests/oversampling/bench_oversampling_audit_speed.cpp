// Audit: the oversampler's speed, measured again with a different harness.
//
// bench_oversampling_speed times repeated calls on a handful of input blocks. Here a long noise
// stream runs through the object the way a plugin feeds it: consecutive blocks of one size, up,
// then straight down again from the same small high-rate buffer; the whole pass is timed and the
// best and the median of 11 passes are reported. A second table puts as many instances side by
// side as the plugin has band channels (ARCHITECTURE.md 4.8: 3 bands at 2x, 6 bands at 4x and
// 8x, stereo, 512-sample blocks at 48 kHz), which is what decides whether the working sets of
// all of them still behave in the cache, and states the result as a share of real time.
//
// Targets from the implementer's brief: round trip <= 15 ns per base-rate sample and channel
// at 2x, <= 50 ns at 8x. Build in Release; run without arguments. Exit code 1 if a target is
// missed at the block sizes a host normally uses (32 samples and up).

#include "ejder/Oversampler.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <vector>

using ejder::Oversampler;

namespace
{
using Clock = std::chrono::steady_clock;

std::vector<float> makeNoise (size_t numSamples, std::uint64_t seed)
{
    std::vector<float> x (numSamples);
    std::uint64_t s = seed;
    for (float& v : x)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        v = (float) ((double) (s >> 11) * (1.0 / 9007199254740992.0) - 0.5);
    }
    return x;
}

struct Result
{
    double best = 0.0, median = 0.0; // ns per base-rate sample
};

Result summarise (std::vector<double> ns)
{
    std::sort (ns.begin(), ns.end());
    return { ns.front(), ns[ns.size() / 2] };
}

/** One instance, a stream of `total` samples in blocks of `block`. */
Result timeStream (int factor, int block, const std::vector<float>& in)
{
    Oversampler os;
    os.prepare (8, block);
    os.setFactor (factor);
    const int total = (int) in.size() / block * block;
    std::vector<float> high ((size_t) block * (size_t) factor), out ((size_t) total);

    std::vector<double> passes;
    double checksum = 0.0;
    for (int pass = 0; pass < 11; ++pass)
    {
        const auto t0 = Clock::now();
        for (int pos = 0; pos < total; pos += block)
        {
            os.upsample (in.data() + pos, high.data(), block);
            os.downsample (high.data(), out.data() + pos, block);
        }
        const auto t1 = Clock::now();
        passes.push_back (std::chrono::duration<double, std::nano> (t1 - t0).count() / total);
        checksum += out[(size_t) (pass * 97 % total)];
    }
    if (! (checksum == checksum))
        std::printf ("non-finite output\n");
    return summarise (passes);
}

/** `numChannels` instances taking turns, block by block, with a cheap waveshaper at the high rate. */
Result timeBank (int factor, int numChannels, int block, const std::vector<float>& in)
{
    std::vector<Oversampler> bank ((size_t) numChannels);
    for (Oversampler& os : bank)
    {
        os.prepare (8, block);
        os.setFactor (factor);
    }
    const int total = (int) in.size() / block * block;
    std::vector<float> high ((size_t) block * (size_t) factor), out ((size_t) block);

    std::vector<double> passes;
    double checksum = 0.0;
    for (int pass = 0; pass < 11; ++pass)
    {
        const auto t0 = Clock::now();
        for (int pos = 0; pos < total; pos += block)
            for (int ch = 0; ch < numChannels; ++ch)
            {
                Oversampler& os = bank[(size_t) ch];
                os.upsample (in.data() + pos, high.data(), block);
                for (float& x : high)
                    x = x - x * x * x * (1.0f / 3.0f);
                os.downsample (high.data(), out.data(), block);
                checksum += out[0];
            }
        const auto t1 = Clock::now();
        passes.push_back (std::chrono::duration<double, std::nano> (t1 - t0).count() / ((double) total * numChannels));
    }
    if (! (checksum == checksum))
        std::printf ("non-finite output\n");
    return summarise (passes);
}
} // namespace

int main()
{
    const std::vector<float> in = makeNoise (1 << 17, 0x9E3779B97F4A7C15ull);
    bool targetsMet = true;

    std::printf ("Round trip, one instance, consecutive blocks of a 131072-sample stream\n");
    std::printf ("ns per base-rate sample and channel: best / median of 11 passes\n");
    std::printf ("   block        2x              4x              8x\n");
    for (int block : { 1, 2, 3, 8, 16, 32, 33, 64, 128, 512, 4096 })
    {
        std::printf ("  %6d", block);
        for (int factor : { 2, 4, 8 })
        {
            const Result r = timeStream (factor, block, in);
            std::printf ("   %6.2f / %6.2f", r.best, r.median);
            const double target = factor == 2 ? 15.0 : (factor == 8 ? 50.0 : 1.0e9);
            if (block >= 32 && r.best > target)
                targetsMet = false;
        }
        std::printf ("\n");
    }

    std::printf ("\nBand channels side by side, 512-sample blocks, cubic waveshaper at the high rate\n");
    std::printf ("  configuration                      ns per sample and channel (best / median)   share of one core at 48 kHz\n");
    struct Config
    {
        const char* name;
        int factor, numChannels;
    };
    for (const Config& c : { Config { "3 bands stereo, Normal (2x)", 2, 6 }, Config { "6 bands stereo, High (4x)  ", 4, 12 },
                             Config { "6 bands stereo, Ultra (8x) ", 8, 12 } })
    {
        const Result r = timeBank (c.factor, c.numChannels, 512, in);
        std::printf ("  %s        %6.2f / %6.2f                             %.3f %%\n", c.name, r.best, r.median,
                     r.best * 1.0e-9 * 48000.0 * c.numChannels * 100.0);
    }

    std::printf ("\nTargets (2x <= 15 ns, 8x <= 50 ns, blocks of 32 samples and up): %s\n", targetsMet ? "met" : "MISSED");
    return targetsMet ? 0 : 1;
}
