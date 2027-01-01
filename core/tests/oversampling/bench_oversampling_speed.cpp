// Speed of the oversampler, and the comparison behind its hand-written convolution kernel.
//
//   1. Time per base-rate sample and channel of upsample(), downsample() and the round trip,
//      for every factor and a range of block sizes. Targets (ARCHITECTURE.md 4.3 / task brief):
//      8x round trip <= 50 ns, 2x <= 15 ns.
//   2. The same cascade built from Accelerate calls (vDSP_conv, vDSP_ctoz, vDSP_ztoc, vDSP_vsma)
//      with the same filters: how fast it is, how closely the two agree, and how much the output
//      of each depends on the way the stream is cut into blocks. vDSP_conv rounds differently
//      depending on where an output falls inside a call; the library's kernel does not, which
//      is why the library uses its own.
//
// Build in Release. Run without arguments.

#include "ejder/Oversampler.h"

#include <Accelerate/Accelerate.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

using ejder::Oversampler;

namespace
{
//======================================================================================
/** The oversampler's signal path, written with Accelerate. Same filters, same latency. */
class VdspOversampler
{
public:
    void prepare (int factorToUse, int maxBaseBlockSize)
    {
        factor = factorToUse;
        numStages = Oversampler::numStagesFor (factor);
        maxBlock = maxBaseBlockSize;
        for (int s = 0; s < numStages; ++s)
        {
            Stage& st = stages[s];
            const std::vector<float> kernel = Oversampler::halfbandKernel (s + 1);
            st.numTaps = ((int) kernel.size() + 1) / 2;
            st.decimation.resize ((size_t) st.numTaps);
            st.interpolation.resize ((size_t) st.numTaps);
            for (int j = 0; j < st.numTaps; ++j)
            {
                st.decimation[(size_t) j] = kernel[(size_t) (2 * j)];
                st.interpolation[(size_t) j] = 2.0f * kernel[(size_t) (2 * j)];
            }
            st.extraDelay = s == numStages - 1 ? Oversampler::paddingFor (factor) / 2 : 0;
            st.history = st.numTaps - 1 + st.extraDelay;
            const size_t length = (size_t) (st.history + (maxBlock << s));
            st.upInput.assign (length, 0.0f);
            st.even.assign (length, 0.0f);
            st.odd.assign (length, 0.0f);
        }
        scratchA.assign ((size_t) maxBlock * (size_t) factor, 0.0f);
        scratchB.assign ((size_t) maxBlock * (size_t) factor, 0.0f);
    }

    void upsample (const float* in, float* outHigh, int numBaseSamples) noexcept
    {
        const float* x = in;
        int length = numBaseSamples;
        for (int s = 0; s < numStages; ++s)
        {
            Stage& st = stages[s];
            float* out = s + 1 < numStages ? ((s & 1) ? scratchB.data() : scratchA.data()) : outHigh;
            float* window = st.upInput.data();
            const int history = st.numTaps - 1;
            std::memcpy (window + history, x, sizeof (float) * (size_t) length);
            float* fir = scratchFir (length);
            vDSP_conv (window, 1, st.interpolation.data(), 1, fir, 1, (vDSP_Length) length, (vDSP_Length) st.numTaps);
            DSPSplitComplex branches { fir, window + st.numTaps / 2 }; // FIR branch, delay branch
            vDSP_ztoc (&branches, 1, reinterpret_cast<DSPComplex*> (out), 2, (vDSP_Length) length);
            std::memmove (window, window + length, sizeof (float) * (size_t) history);
            x = out;
            length *= 2;
        }
    }

    void downsample (const float* inHigh, float* out, int numBaseSamples) noexcept
    {
        const float* x = inHigh;
        int length = numBaseSamples << (numStages - 1);
        for (int s = numStages - 1; s >= 0; --s)
        {
            Stage& st = stages[s];
            float* y = s > 0 ? ((s & 1) ? scratchB.data() : scratchA.data()) : out;
            DSPSplitComplex halves { st.even.data() + st.history, st.odd.data() + st.history };
            vDSP_ctoz (reinterpret_cast<const DSPComplex*> (x), 2, &halves, 1, (vDSP_Length) length);
            vDSP_conv (st.even.data(), 1, st.decimation.data(), 1, y, 1, (vDSP_Length) length, (vDSP_Length) st.numTaps);
            const float half = 0.5f;
            vDSP_vsma (st.odd.data() + st.history - st.extraDelay - st.numTaps / 2, 1, &half, y, 1, y, 1, (vDSP_Length) length);
            std::memmove (st.even.data(), st.even.data() + length, sizeof (float) * (size_t) st.history);
            std::memmove (st.odd.data(), st.odd.data() + length, sizeof (float) * (size_t) st.history);
            x = y;
            length /= 2;
        }
    }

private:
    struct Stage
    {
        std::vector<float> interpolation, decimation, upInput, even, odd;
        int numTaps = 0, history = 0, extraDelay = 0;
    };

    float* scratchFir (int length)
    {
        if ((int) firOut.size() < length)
            firOut.resize ((size_t) length);
        return firOut.data();
    }

    Stage stages[Oversampler::kNumStages];
    std::vector<float> scratchA, scratchB, firOut;
    int factor = 1, numStages = 0, maxBlock = 0;
};

//======================================================================================
using Clock = std::chrono::steady_clock;

struct Timing
{
    double up = 0.0, down = 0.0, roundTrip = 0.0; // ns per base-rate sample
};

template <typename Processor>
Timing measure (Processor& p, int factor, int block)
{
    // A few different input blocks so that no call depends on the result of the one before:
    // the processor can overlap consecutive calls the way it does in a plugin.
    const int numBlocks = 8;
    std::vector<float> in ((size_t) (numBlocks * block)), high ((size_t) (block * factor)), out ((size_t) block);
    std::mt19937 rng (1234);
    std::uniform_real_distribution<float> dist (-0.5f, 0.5f);
    for (auto& v : in)
        v = dist (rng);

    const int reps = std::max (8, 400000 / block);
    Timing best { 1.0e30, 1.0e30, 1.0e30 };
    double checksum = 0.0;
    const auto nsPerSample = [reps, block] (Clock::time_point a, Clock::time_point b)
    {
        return std::chrono::duration<double, std::nano> (b - a).count() / ((double) reps * block);
    };

    for (int trial = 0; trial < 15; ++trial)
    {
        auto t0 = Clock::now();
        for (int r = 0; r < reps; ++r)
        {
            p.upsample (in.data() + (r % numBlocks) * block, high.data(), block);
            checksum += high[(size_t) (r % (block * factor))];
        }
        auto t1 = Clock::now();
        best.up = std::min (best.up, nsPerSample (t0, t1));

        t0 = Clock::now();
        for (int r = 0; r < reps; ++r)
        {
            p.downsample (high.data(), out.data(), block);
            checksum += out[(size_t) (r % block)];
        }
        t1 = Clock::now();
        best.down = std::min (best.down, nsPerSample (t0, t1));

        t0 = Clock::now();
        for (int r = 0; r < reps; ++r)
        {
            p.upsample (in.data() + (r % numBlocks) * block, high.data(), block);
            p.downsample (high.data(), out.data(), block);
            checksum += out[(size_t) (r % block)];
        }
        t1 = Clock::now();
        best.roundTrip = std::min (best.roundTrip, nsPerSample (t0, t1));
    }
    if (! std::isfinite (checksum))
        std::printf ("non-finite output\n");
    return best;
}

/** Runs a round trip over the same input twice, once in one block and once in random blocks of
    1 .. 97 samples, and returns the largest difference between the two outputs. */
template <typename Processor>
double blockDependence (int factor, bool& bitExact)
{
    const int n = 1 << 14;
    std::vector<float> in ((size_t) n);
    std::mt19937 rng (99);
    std::uniform_real_distribution<float> dist (-1.0f, 1.0f);
    for (auto& v : in)
        v = dist (rng);

    Processor whole, chopped;
    whole.prepare (factor, n);
    chopped.prepare (factor, n);
    std::vector<float> highA ((size_t) n * (size_t) factor), highB (highA.size()), outA ((size_t) n), outB ((size_t) n);
    whole.upsample (in.data(), highA.data(), n);
    whole.downsample (highA.data(), outA.data(), n);

    std::uniform_int_distribution<int> lengths (1, 97);
    for (int pos = 0; pos < n;)
    {
        const int len = std::min (n - pos, lengths (rng));
        chopped.upsample (in.data() + pos, highB.data() + (size_t) pos * (size_t) factor, len);
        chopped.downsample (highB.data() + (size_t) pos * (size_t) factor, outB.data() + pos, len);
        pos += len;
    }

    double worst = 0.0;
    for (size_t i = 0; i < highA.size(); ++i)
        worst = std::max (worst, (double) std::abs (highA[i] - highB[i]));
    for (size_t i = 0; i < outA.size(); ++i)
        worst = std::max (worst, (double) std::abs (outA[i] - outB[i]));
    bitExact = std::memcmp (highA.data(), highB.data(), sizeof (float) * highA.size()) == 0
               && std::memcmp (outA.data(), outB.data(), sizeof (float) * outA.size()) == 0;
    return worst;
}

/** Adapter giving the library class the prepare (factor, maxBlock) signature used above. */
struct Library
{
    void prepare (int factor, int maxBaseBlockSize)
    {
        os.prepare (factor, maxBaseBlockSize);
        os.setFactor (factor);
    }
    void upsample (const float* in, float* outHigh, int n) noexcept { os.upsample (in, outHigh, n); }
    void downsample (const float* inHigh, float* out, int n) noexcept { os.downsample (inHigh, out, n); }
    Oversampler os;
};
} // namespace

int main()
{
    std::printf ("Half-band stages (taps of the full kernel / of the polyphase FIR branch):");
    for (int s = 1; s <= Oversampler::kNumStages; ++s)
        std::printf ("  stage %d: %d / %d", s, Oversampler::halfbandLength (s), (Oversampler::halfbandLength (s) + 1) / 2);
    std::printf ("\nLatency (base-rate samples): 2x %d, 4x %d, 8x %d\n\n", Oversampler::latencyFor (2),
                 Oversampler::latencyFor (4), Oversampler::latencyFor (8));

    const int blocks[] = { 1, 2, 4, 8, 16, 32, 64, 128, 512, 4096 };
    std::printf ("ns per base-rate sample and channel (best of 15 runs)\n");
    std::printf ("                    ------ ejder::Oversampler ------    ---- Accelerate reference ----\n");
    std::printf ("  factor   block        up      down   round trip          up      down   round trip\n");
    for (int factor : { 2, 4, 8 })
    {
        for (int block : blocks)
        {
            Library lib;
            lib.prepare (factor, block);
            VdspOversampler ref;
            ref.prepare (factor, block);
            const Timing a = measure (lib, factor, block), b = measure (ref, factor, block);
            std::printf ("  %4dx  %6d   %8.2f  %8.2f  %8.2f      %8.2f  %8.2f  %8.2f\n", factor, block,
                         a.up, a.down, a.roundTrip, b.up, b.down, b.roundTrip);
        }
        std::printf ("\n");
    }

    std::printf ("Largest difference between processing 16384 samples at once and in random blocks of 1 .. 97\n");
    for (int factor : { 2, 4, 8 })
    {
        bool exactLib = false, exactRef = false;
        const double lib = blockDependence<Library> (factor, exactLib);
        const double ref = blockDependence<VdspOversampler> (factor, exactRef);
        std::printf ("  %dx   ejder::Oversampler: %.3g (%s)     Accelerate reference: %.3g = %.1f dBFS (%s)\n", factor, lib,
                     exactLib ? "bit-identical" : "NOT bit-identical", ref, 20.0 * std::log10 (std::max (ref, 1.0e-30)),
                     exactRef ? "bit-identical" : "not bit-identical");
    }

    // The two implementations compute the same thing.
    std::printf ("\nLargest difference between the two implementations (white noise, full scale)\n");
    for (int factor : { 2, 4, 8 })
    {
        const int n = 8192;
        std::vector<float> in ((size_t) n), highA ((size_t) n * (size_t) factor), highB (highA.size()), outA ((size_t) n), outB ((size_t) n);
        std::mt19937 rng (5);
        std::uniform_real_distribution<float> dist (-1.0f, 1.0f);
        for (auto& v : in)
            v = dist (rng);
        Library lib;
        lib.prepare (factor, n);
        VdspOversampler ref;
        ref.prepare (factor, n);
        lib.upsample (in.data(), highA.data(), n);
        lib.downsample (highA.data(), outA.data(), n);
        ref.upsample (in.data(), highB.data(), n);
        ref.downsample (highB.data(), outB.data(), n);
        double worstUp = 0.0, worstDown = 0.0;
        for (size_t i = 0; i < highA.size(); ++i)
            worstUp = std::max (worstUp, (double) std::abs (highA[i] - highB[i]));
        for (size_t i = 0; i < outA.size(); ++i)
            worstDown = std::max (worstDown, (double) std::abs (outA[i] - outB[i]));
        std::printf ("  %dx   after upsample: %.3g     after the round trip: %.3g\n", factor, worstUp, worstDown);
    }
    return 0;
}
