// Crossover under abuse: any block size, random settings, broken input, denormals, odd calls.

#include "tfw.h"

#include "ejder/Basics.h"
#include "ejder/Crossover.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <vector>

using namespace ejder;

// libmalloc calls this hook, when it is set, for every allocation and deallocation in the process,
// whoever makes it (it is what the system's allocation tracing uses). The test below uses it to
// prove that the audio path stays off the heap, Accelerate included. Weakly imported: should a
// future system library drop the symbol, the test says that it could not check.
extern "C"
{
typedef void (MallocLogger) (uint32_t type, uintptr_t arg1, uintptr_t arg2, uintptr_t arg3, uintptr_t result, uint32_t numHotFramesToSkip);
extern MallocLogger* malloc_logger __attribute__ ((weak_import));
}

namespace
{
using Signal = std::vector<float>;

int heapEvents = 0;
void countHeapEvent (uint32_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uint32_t) { ++heapEvents; }

/** Output of one run: [band * numChannels + channel][sample]. */
using Output = std::vector<Signal>;

Signal whiteNoise (int numSamples, unsigned seed, float peak = 0.5f)
{
    std::mt19937 rng (seed);
    std::uniform_real_distribution<float> dist (-peak, peak);
    Signal x ((size_t) numSamples);
    for (auto& v : x)
        v = dist (rng);
    return x;
}

Crossover::Settings makeSettings (int numBands, CrossoverSlope slope, CrossoverMode mode, std::array<double, kMaxCrossovers> hz = { 120.0, 500.0, 2000.0, 6000.0, 12000.0 })
{
    Crossover::Settings s;
    s.numBands = numBands;
    s.slope = slope;
    s.mode = mode;
    s.crossoverHz = hz;
    return s;
}

/** A settings change at an absolute sample position. */
struct Event
{
    int position;
    Crossover::Settings settings;
};

/** Runs input (one Signal per channel) through xover. nextBlockSize() chops the stream the way a
    host would; in addition the stream is cut wherever an event is due, the way the engine cuts
    it when it hands over new settings. */
Output run (Crossover& xover, const std::vector<Signal>& input, const std::vector<Event>& events, const std::function<int()>& nextBlockSize)
{
    const int numChannels = (int) input.size(), numSamples = (int) input[0].size();
    Output out ((size_t) (kMaxBands * numChannels), Signal ((size_t) numSamples, 0.0f));
    size_t nextEvent = 0;
    int pos = 0;

    while (pos < numSamples)
    {
        const int blockEnd = std::min (numSamples, pos + std::max (1, nextBlockSize()));
        while (pos < blockEnd)
        {
            while (nextEvent < events.size() && events[nextEvent].position <= pos)
                xover.setSettings (events[nextEvent++].settings);
            const int until = nextEvent < events.size() ? std::min (blockEnd, events[nextEvent].position) : blockEnd;

            const float* in[2] = {};
            float* outPtr[kMaxBands * 2] = {};
            for (int ch = 0; ch < numChannels; ++ch)
                in[ch] = input[(size_t) ch].data() + pos;
            for (int i = 0; i < kMaxBands * numChannels; ++i)
                outPtr[i] = out[(size_t) i].data() + pos;
            xover.process (in, numChannels, until - pos, outPtr);
            pos = until;
        }
    }
    return out;
}

/** Hands over the settings, resets and runs: the instance then behaves like a new one.

    Runs that are compared bit by bit are made on ONE instance on purpose. The vDSP FFT behind the
    linear-phase mode takes a different code path, with different rounding, depending on where its
    work buffers happen to lie in memory, so two instances may differ in the last bit of a float
    (about -135 dB). That is a property of the allocation, not of the block size under test. */
Output runFromReset (Crossover& xover, const std::vector<Signal>& input, const Crossover::Settings& initial,
                     const std::vector<Event>& events, const std::function<int()>& nextBlockSize)
{
    xover.setSettings (initial);
    xover.reset();
    return run (xover, input, events, nextBlockSize);
}

double worstDifference (const Output& a, const Output& b)
{
    double worst = 0.0;
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t n = 0; n < a[i].size(); ++n)
            worst = std::max (worst, (double) std::abs (a[i][n] - b[i][n]));
    return worst;
}

std::function<int()> fixedBlocks (int size) { return [size] { return size; }; }

std::function<int()> irregularBlocks (unsigned seed, int maxSize = 8192)
{
    auto rng = std::make_shared<std::mt19937> (seed);
    return [rng, maxSize] {
        const unsigned r = (*rng)();
        // mostly small and odd sizes, sometimes a very large one
        return (int) ((r & 7u) == 0u ? 1 + (r >> 8) % (unsigned) maxSize : 1 + (r >> 8) % 257u);
    };
}

/** Frequencies moving every 32 samples plus a structural change now and then, at awkward positions. */
std::vector<Event> movingScript (CrossoverMode firstMode, int numSamples, double sampleRate)
{
    std::vector<Event> events;
    auto s = makeSettings (6, CrossoverSlope::dB24, firstMode);
    for (int pos = 0; pos < numSamples; pos += 32)
    {
        const double base[] = { 120.0, 500.0, 2000.0, 6000.0, 12000.0 };
        for (int j = 0; j < kMaxCrossovers; ++j)
            s.crossoverHz[(size_t) j] = base[j] * std::pow (2.0, 0.4 * std::sin (kTwoPi * (7.0 + 9.0 * j) * pos / sampleRate + j));
        events.push_back ({ pos, s });

        // structural changes land between the frequency updates, off any internal lattice
        if (pos == 4992)  { s.numBands = 3;                        events.push_back ({ pos + 5, s }); }
        if (pos == 9984)  { s.slope = CrossoverSlope::dB48;        events.push_back ({ pos + 17, s }); }
        if (pos == 15008) { s.mode = CrossoverMode::LinearPhase;   events.push_back ({ pos + 1, s }); }
        if (pos == 22016) { s.numBands = 6;                        events.push_back ({ pos + 31, s }); }
        if (pos == 27008) { s.mode = CrossoverMode::MinimumPhase;  events.push_back ({ pos + 13, s }); }
        if (pos == 30016) { s.slope = CrossoverSlope::dB6;         events.push_back ({ pos + 2, s }); }
    }
    return events;
}

double secondsFor (Crossover& xover, const std::vector<Signal>& input)
{
    const auto t0 = std::chrono::steady_clock::now();
    run (xover, input, {}, fixedBlocks (512));
    return std::chrono::duration<double> (std::chrono::steady_clock::now() - t0).count();
}
} // namespace

//======================================================================================
TEST_CASE ("block-size independence: static settings")
{
    const int numSamples = 40000;
    const std::vector<Signal> input { whiteNoise (numSamples, 1u), whiteNoise (numSamples, 2u) };
    std::printf ("    largest difference to a single 40000-sample block (0 = bit-identical), stereo, 6 bands\n");
    std::printf ("    mode / slope          |  1        7        64       480      512      4096     irregular\n");

    for (auto mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        for (auto slope : { CrossoverSlope::dB6, CrossoverSlope::dB12, CrossoverSlope::dB24, CrossoverSlope::dB48 })
        {
            const auto settings = makeSettings (6, slope, mode, { 70.0, 300.0, 1100.0, 5000.0, 14000.0 });
            Crossover xover;
            xover.prepare (48000.0, 512, 2);
            const Output reference = runFromReset (xover, input, settings, {}, fixedBlocks (numSamples));
            std::printf ("    %-14s %2d dB |", mode == CrossoverMode::MinimumPhase ? "minimum phase" : "linear phase", 6 << (int) slope);

            for (int size : { 1, 7, 64, 480, 512, 4096, 0 })
            {
                const Output other = runFromReset (xover, input, settings, {}, size > 0 ? fixedBlocks (size) : irregularBlocks (5u));
                const double diff = worstDifference (reference, other);
                std::printf (" %7.1e ", diff);
                CHECK_MSG (diff < 1.0e-5 * 0.5, "block size %d changes the output by %g", size, diff); // -100 dB re the input peak
                CHECK (diff == 0.0);                                                                     // in fact not a single bit
            }
            std::printf ("\n");
        }
}

//======================================================================================
TEST_CASE ("block-size independence: moving frequencies, structural changes and mode switches")
{
    for (double sampleRate : { 48000.0, 96000.0 })
        for (auto firstMode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        {
            const int numSamples = 36000;
            const std::vector<Signal> input { whiteNoise (numSamples, 3u), whiteNoise (numSamples, 4u) };
            const auto events = movingScript (firstMode, numSamples, sampleRate);
            const auto initial = events.front().settings;

            // reference: the stream is cut at the events only
            Crossover xover;
            xover.prepare (sampleRate, 512, 2);
            const Output reference = runFromReset (xover, input, initial, events, fixedBlocks (numSamples));
            double worst = 0.0;
            for (int size : { 1, 7, 64, 480, 512, 4096, 0 })
                worst = std::max (worst, worstDifference (reference, runFromReset (xover, input, initial, events, size > 0 ? fixedBlocks (size) : irregularBlocks (11u))));

            std::printf ("    %6.0f Hz, starting in %s: largest difference over block sizes 1, 7, 64, 480, 512, 4096, irregular: %.1e\n",
                         sampleRate, firstMode == CrossoverMode::MinimumPhase ? "minimum phase" : "linear phase", worst);
            CHECK (worst == 0.0);

            for (auto& channel : reference)
                for (float v : channel)
                    CHECK (std::isfinite (v) && std::abs (v) < 4.0f);
        }
}

//======================================================================================
TEST_CASE ("offline flag: real-time and non-real-time renders are identical")
{
    const int numSamples = 30000;
    const std::vector<Signal> input { whiteNoise (numSamples, 8u) };
    const auto events = movingScript (CrossoverMode::LinearPhase, numSamples, 48000.0);

    Crossover xover;
    xover.prepare (48000.0, 512, 1);
    const Output realtime = runFromReset (xover, input, events.front().settings, events, fixedBlocks (512));
    xover.setNonRealtime (true);
    const Output offline = runFromReset (xover, input, events.front().settings, events, fixedBlocks (512));
    CHECK (realtime == offline);
}

//======================================================================================
TEST_CASE ("random settings every 32 samples, random blocks, all sample rates: finite, bounded, and the sums hold")
{
    const double inf = std::numeric_limits<double>::infinity(), nan = std::numeric_limits<double>::quiet_NaN();
    std::printf ("    rate      ch | largest sample | worst |sum - delayed input| in linear phase | worst |sum - input| with 6 dB/oct minimum phase\n");

    for (double sampleRate : { 22050.0, 44100.0, 48000.0, 96000.0, 192000.0, 384000.0 })
        for (int numChannels : { 1, 2 })
        {
            const int numSamples = (int) (0.6 * sampleRate);
            std::vector<Signal> input;
            for (int ch = 0; ch < numChannels; ++ch)
                input.push_back (whiteNoise (numSamples, 100u + (unsigned) ch));

            // Random walk through the settings: frequencies jump anywhere (including illegal
            // values), and every now and then the structure changes, sometimes to garbage.
            std::mt19937 rng (4242u + (unsigned) sampleRate + (unsigned) numChannels);
            std::uniform_real_distribution<double> logHz (std::log (5.0), std::log (60000.0));
            std::vector<Event> events;

            // What must be in force at each sample, worked out here (not by the crossover): the
            // requested structure with out-of-range values clamped to the nearest legal one.
            struct Structure
            {
                int numBands;
                bool linearPhase, firstOrder;
            };
            const auto structureOf = [] (const Crossover::Settings& request) {
                return Structure { std::min (std::max (request.numBands, 1), kMaxBands), (int) request.mode >= 1, (int) request.slope <= 0 };
            };
            std::vector<Structure> structureAt ((size_t) numSamples);
            Crossover::Settings s = makeSettings (4, CrossoverSlope::dB24, CrossoverMode::MinimumPhase);
            int lastEvent = 0;
            const auto commit = [&] (int pos) {
                for (int i = lastEvent; i < pos; ++i)
                    structureAt[(size_t) i] = structureOf (events.back().settings);
                events.push_back ({ pos, s });
                lastEvent = pos;
            };
            commit (0);
            for (int pos = 32; pos < numSamples; pos += 32)
            {
                const unsigned r = rng();
                for (auto& f : s.crossoverHz)
                    if ((rng() & 3u) == 0u)
                        f = std::exp (logHz (rng));
                if ((r & 0xffu) == 1u) s.crossoverHz[rng() % 5u] = nan;
                if ((r & 0xffu) == 2u) s.crossoverHz[rng() % 5u] = inf;
                if ((r & 0xffu) == 3u) s.crossoverHz[rng() % 5u] = -1.0e300;
                if ((r & 0x3f00u) == 0x100u) s.numBands = (int) (rng() % 9u) - 1;          // -1 .. 7
                if ((r & 0x3f00u) == 0x200u) s.slope = (CrossoverSlope) ((int) (rng() % 6u) - 1);
                if ((r & 0x3f00u) == 0x300u) s.mode = (CrossoverMode) ((int) (rng() % 4u) - 1);
                commit (pos);
            }
            for (int i = lastEvent; i < numSamples; ++i)
                structureAt[(size_t) i] = structureOf (s);

            Crossover xover;
            xover.prepare (sampleRate, 512, numChannels);
            const Output out = runFromReset (xover, input, events.front().settings, events, irregularBlocks (77u, 3000));
            const int latency = Crossover::latencyFor (CrossoverMode::LinearPhase, sampleRate);

            double largest = 0.0, worstLinear = 0.0, worstFirstOrder = 0.0;
            for (int ch = 0; ch < numChannels; ++ch)
                for (int i = 0; i < numSamples; ++i)
                {
                    const auto& in = input[(size_t) ch];
                    const Structure active = structureAt[(size_t) i];
                    double sum = 0.0;
                    for (int b = 0; b < kMaxBands; ++b)
                    {
                        const float v = out[(size_t) (b * numChannels + ch)][(size_t) i];
                        CHECK (std::isfinite (v));
                        if (b >= active.numBands)
                            CHECK (v == 0.0f);
                        largest = std::max (largest, (double) std::abs (v));
                        sum += (double) v;
                    }
                    if (active.linearPhase)
                        worstLinear = std::max (worstLinear, std::abs (sum - (i >= latency ? (double) in[(size_t) (i - latency)] : 0.0)));
                    else if (active.firstOrder || active.numBands == 1)
                        worstFirstOrder = std::max (worstFirstOrder, std::abs (sum - (double) in[(size_t) i]));
                }

            std::printf ("    %6.0f Hz  %d  |     %5.2f      |            %.1e                     |            %.1e\n", sampleRate, numChannels, largest, worstLinear, worstFirstOrder);
            CHECK (largest < 4.0);          // input peak 0.5; filters restarted from rest and swept wildly
            CHECK (worstLinear < 1.0e-6);   // exact by construction, whatever the filters are doing
            CHECK (worstFirstOrder < 1.0e-6);
        }
}

//======================================================================================
TEST_CASE ("non-finite and absurd input samples are treated as zero and never poison the state")
{
    const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
    const int numSamples = 20000;

    for (auto mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        for (int numBands : { 1, 6 })
        {
            Signal dirty = whiteNoise (numSamples, 51u), clean = dirty;
            const auto poison = [&] (int i, float v) { dirty[(size_t) i] = v; clean[(size_t) i] = 0.0f; };
            poison (100, nan);
            poison (101, inf);
            poison (102, -inf);
            poison (5000, 3.0e38f);
            poison (5001, -1.0e20f);
            for (int i = 9000; i < 9300; ++i)
                poison (i, (i & 1) != 0 ? nan : inf);
            dirty[12000] = clean[12000] = 9.0e14f; // huge but legal: passes

            const auto settings = makeSettings (numBands, CrossoverSlope::dB48, mode);
            Crossover xover;
            xover.prepare (48000.0, 512, 2);
            const Output a = runFromReset (xover, { dirty, dirty }, settings, {}, irregularBlocks (3u, 700));
            const Output b = runFromReset (xover, { clean, clean }, settings, {}, irregularBlocks (3u, 700));
            CHECK (a == b);
            for (auto& channel : a)
                for (float v : channel)
                    CHECK (std::isfinite (v));
        }
}

//======================================================================================
TEST_CASE ("denormals: tails end in true zeros, a dying tail is not slower than signal, the caller's FP mode is restored")
{
    const double sampleRate = 48000.0;
    // The lowest corners decay slowest: this bank needs about 1.2 s to fall below the smallest
    // normal float and about 10 s to fall below the smallest normal double.
    const auto settings = makeSettings (6, CrossoverSlope::dB48, CrossoverMode::MinimumPhase, { 30.0, 38.0, 48.0, 61.0, 77.0 });
    const int second = 48000;
    const std::vector<Signal> noise { whiteNoise (second, 61u), whiteNoise (second, 62u) };
    const auto silence = [] (int numSamples) { return std::vector<Signal> (2, Signal ((size_t) numSamples, 0.0f)); };

   #if defined (__aarch64__)
    const auto fpcrBefore = __builtin_arm_rsr64 ("fpcr");
   #endif

    Crossover xover;
    xover.prepare (sampleRate, 512, 2);
    xover.setSettings (settings);

    // 1. No denormal float ever leaves the crossover, and the tail ends in exact zeros.
    xover.reset();
    run (xover, noise, {}, fixedBlocks (512));
    const Output tail = run (xover, silence (4 * second), {}, fixedBlocks (512));
    int subnormals = 0, lastNonZero = 0;
    for (auto& channel : tail)
        for (int i = 0; i < (int) channel.size(); ++i)
        {
            subnormals += std::fpclassify (channel[(size_t) i]) == FP_SUBNORMAL ? 1 : 0;
            if (channel[(size_t) i] != 0.0f)
                lastNonZero = std::max (lastNonZero, i);
        }
    std::printf ("    float outputs: %d denormals; the last non-zero output sample comes %.2f s after the end of the noise\n", subnormals, lastNonZero / sampleRate);
    CHECK (subnormals == 0);
    CHECK (lastNonZero > second / 2 && lastNonZero < 2 * second);

    // 2. Speed while the double-precision filter state itself passes through the denormal range
    //    (9 .. 11.5 s after the noise), against the speed with noise. Best of three, to keep
    //    scheduling hiccups out of the ratio.
    double bestRatio = 1.0e9, noiseNs = 0.0, tailNs = 0.0;
    for (int repeat = 0; repeat < 3; ++repeat)
    {
        xover.reset();
        const double perNoiseSample = secondsFor (xover, noise) / second;
        run (xover, silence (9 * second), {}, fixedBlocks (512));
        const double perTailSample = secondsFor (xover, silence (5 * second / 2)) / (5 * second / 2);
        if (perTailSample / perNoiseSample < bestRatio)
        {
            bestRatio = perTailSample / perNoiseSample;
            noiseNs = perNoiseSample * 1.0e9;
            tailNs = perTailSample * 1.0e9;
        }
    }
    std::printf ("    6 bands, 48 dB/oct, 30 .. 77 Hz: %.1f ns per stereo sample with noise, %.1f ns while the state decays through the denormal range (ratio %.2f)\n",
                 noiseNs, tailNs, bestRatio);
    CHECK (bestRatio < 1.5);

    // 3. Linear phase: silence in, exact zeros out as soon as the FIR has run empty.
    xover.setSettings (makeSettings (6, CrossoverSlope::dB48, CrossoverMode::LinearPhase));
    run (xover, noise, {}, fixedBlocks (512));
    const Output linearTail = run (xover, silence (8192), {}, fixedBlocks (512));
    for (auto& channel : linearTail)
        for (int i = 4096; i < 8192; ++i) // the FIR spans less than 2 * latency = 4096 samples
            CHECK (channel[(size_t) i] == 0.0f);

    // 4. The floating-point environment of the caller is untouched: denormals still work out here.
   #if defined (__aarch64__)
    CHECK (__builtin_arm_rsr64 ("fpcr") == fpcrBefore);
   #endif
    volatile double tiny = 1.0e-310;
    CHECK (tiny * 0.5 > 0.0);
}

//======================================================================================
TEST_CASE ("in-place use: a band may be written over an input buffer")
{
    const int numSamples = 5000;
    for (auto mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        for (bool crossed : { false, true })
        {
            const auto settings = makeSettings (5, CrossoverSlope::dB24, mode);
            const std::vector<Signal> input { whiteNoise (numSamples, 71u), whiteNoise (numSamples, 72u) };
            Crossover xover;
            xover.prepare (48000.0, 300, 2);
            const Output reference = runFromReset (xover, input, settings, {}, fixedBlocks (300));

            // Band 0 of each channel is written straight over an input buffer: its own, or (crossed)
            // the one of the other channel, which is only safe if both inputs are read first.
            std::vector<Signal> buffers = input;
            Output out ((size_t) (kMaxBands * 2), Signal ((size_t) numSamples, 0.0f));
            xover.reset();
            for (int pos = 0; pos < numSamples; pos += 300)
            {
                const int n = std::min (300, numSamples - pos);
                const float* in[2] = { buffers[0].data() + pos, buffers[1].data() + pos };
                float* outPtr[kMaxBands * 2];
                for (int i = 0; i < kMaxBands * 2; ++i)
                    outPtr[i] = out[(size_t) i].data() + pos;
                outPtr[0] = buffers[crossed ? 1 : 0].data() + pos;
                outPtr[1] = buffers[crossed ? 0 : 1].data() + pos;
                xover.process (in, 2, n, outPtr);
            }
            CHECK (buffers[crossed ? 1 : 0] == reference[0]);
            CHECK (buffers[crossed ? 0 : 1] == reference[1]);
            for (size_t i = 2; i < out.size(); ++i)
                CHECK (out[i] == reference[i]);
        }
}

//======================================================================================
TEST_CASE ("the audio path never touches the heap")
{
    if (&malloc_logger == nullptr)
    {
        std::printf ("    libmalloc's logger hook is not available on this system: not checked\n");
        return;
    }

    // Everything the audio thread may call, in both modes, with moving frequencies, structural
    // changes and mode switches (the script), irregular blocks and a reset in the middle.
    int total = 0, calls = 0;
    for (double sampleRate : { 44100.0, 96000.0 })
        for (auto firstMode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        {
            const int numSamples = 36000;
            const std::vector<Signal> input { whiteNoise (numSamples, 5u), whiteNoise (numSamples, 6u) };
            const auto events = movingScript (firstMode, numSamples, sampleRate);
            Output out ((size_t) (kMaxBands * 2), Signal ((size_t) numSamples, 0.0f));
            const auto nextBlockSize = irregularBlocks (9u, 2000);
            Crossover xover;
            xover.prepare (sampleRate, 512, 2);

            heapEvents = 0;
            malloc_logger = countHeapEvent;

            xover.setNonRealtime (false);
            xover.setSettings (events.front().settings);
            xover.reset();
            size_t nextEvent = 0;
            for (int pos = 0; pos < numSamples;)
            {
                const int blockEnd = std::min (numSamples, pos + nextBlockSize());
                while (pos < blockEnd)
                {
                    while (nextEvent < events.size() && events[nextEvent].position <= pos)
                        xover.setSettings (events[nextEvent++].settings);
                    const int until = nextEvent < events.size() ? std::min (blockEnd, events[nextEvent].position) : blockEnd;
                    const float* in[2] = { input[0].data() + pos, input[1].data() + pos };
                    float* outPtr[kMaxBands * 2];
                    for (int i = 0; i < kMaxBands * 2; ++i)
                        outPtr[i] = out[(size_t) i].data() + pos;
                    xover.process (in, 2, until - pos, outPtr);
                    ++calls;
                    if (pos <= 20000 && until > 20000)
                        xover.reset();
                    pos = until;
                }
            }
            (void) xover.getLatencySamples();
            (void) xover.getEffectiveCrossovers();

            malloc_logger = nullptr;
            total += heapEvents;
        }

    // the hook itself works (otherwise a zero above would mean nothing)
    heapEvents = 0;
    malloc_logger = countHeapEvent;
    {
        std::vector<int> probe (1000, 1);
        volatile int* keep = probe.data(); // so that the allocation cannot be optimised away
        keep[0] = 2;
    }
    malloc_logger = nullptr;
    const int probeEvents = heapEvents;

    std::printf ("    %d process() calls with settings changes in between: %d heap events (the hook counted %d for one std::vector)\n", calls, total, probeEvents);
    CHECK (total == 0);
   #if ! defined (__SANITIZE_ADDRESS__) && ! defined (__SANITIZE_THREAD__) \
       && ! (defined (__has_feature) && (__has_feature (address_sanitizer) || __has_feature (thread_sanitizer)))
    CHECK (probeEvents >= 2); // under the address and thread sanitizers the allocator is replaced and the hook stays silent
   #endif
}

//======================================================================================
TEST_CASE ("odd calls: nothing prepared, no samples, channel counts that do not match, huge blocks, prepare again")
{
    const Signal x = whiteNoise (3000, 81u);
    const auto settings = makeSettings (3, CrossoverSlope::dB24, CrossoverMode::MinimumPhase);

    // before prepare(): silence, and the static queries work
    {
        Crossover xover;
        xover.setSettings (makeSettings (3, CrossoverSlope::dB24, CrossoverMode::LinearPhase));
        CHECK (xover.getLatencySamples() == 2048); // assumes 48 kHz until told otherwise
        CHECK_NEAR (xover.getEffectiveCrossovers()[0], 120.0, 1e-12);
        Output out ((size_t) kMaxBands, Signal (3000, 1.0f));
        const float* in[1] = { x.data() };
        float* outPtr[kMaxBands];
        for (int b = 0; b < kMaxBands; ++b)
            outPtr[b] = out[(size_t) b].data();
        xover.reset();
        xover.process (in, 1, 3000, outPtr);
        for (auto& band : out)
            for (float v : band)
                CHECK (v == 0.0f);

        // the settings handed over before prepare() are in force afterwards
        xover.prepare (96000.0, 512, 1);
        CHECK (xover.getLatencySamples() == 4096);
    }

    // zero or negative sample counts do nothing at all
    {
        Crossover xover;
        xover.prepare (48000.0, 512, 1);
        xover.setSettings (settings);
        float sentinel = 123.0f;
        const float* in[1] = { x.data() };
        float* outPtr[kMaxBands] = { &sentinel, &sentinel, &sentinel, &sentinel, &sentinel, &sentinel };
        xover.process (in, 1, 0, outPtr);
        xover.process (in, 1, -5, outPtr);
        CHECK (sentinel == 123.0f);
    }

    // prepared for stereo, called with one channel: the left channel is processed as usual
    {
        Crossover xover;
        xover.prepare (48000.0, 256, 2);
        const Output stereo = runFromReset (xover, { x, Signal (3000, 0.0f) }, settings, {}, fixedBlocks (256));
        const Output mono = runFromReset (xover, { x }, settings, {}, fixedBlocks (256));
        for (int b = 0; b < kMaxBands; ++b)
            CHECK (mono[(size_t) b] == stereo[(size_t) (2 * b)]);
    }

    // prepared for mono, called with two channels: the second gets silence in every band
    {
        Crossover xover;
        xover.prepare (48000.0, 256, 1);
        const Output mono = runFromReset (xover, { x }, settings, {}, fixedBlocks (256));
        const Output two = runFromReset (xover, { x, x }, settings, {}, fixedBlocks (256));
        for (int b = 0; b < kMaxBands; ++b)
        {
            CHECK (two[(size_t) (2 * b)] == mono[(size_t) b]);
            for (float v : two[(size_t) (2 * b + 1)])
                CHECK (v == 0.0f);
        }
    }

    // one block far beyond maxBlockSize, in both modes
    for (auto mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
    {
        const Signal big = whiteNoise (200000, 91u);
        const auto s = makeSettings (6, CrossoverSlope::dB24, mode);
        Crossover xover;
        xover.prepare (48000.0, 16, 1);
        const Output a = runFromReset (xover, { big }, s, {}, fixedBlocks (200000));
        const Output b = runFromReset (xover, { big }, s, {}, fixedBlocks (512));
        CHECK (a == b);
    }

    // prepare() again with another rate and channel count: behaves like a new object
    {
        const auto s = makeSettings (4, CrossoverSlope::dB12, CrossoverMode::LinearPhase);
        Crossover xover;
        xover.prepare (192000.0, 512, 2);
        xover.setSettings (s);
        run (xover, { x, x }, {}, fixedBlocks (512));
        xover.prepare (44100.0, 512, 1);
        CHECK (xover.getLatencySamples() == 2048);
        const Output a = run (xover, { x }, {}, fixedBlocks (512));
        Crossover fresh;
        fresh.prepare (44100.0, 512, 1);
        const Output b = runFromReset (fresh, { x }, s, {}, fixedBlocks (512));
        CHECK (worstDifference (a, b) < 1.0e-6); // two instances: equal up to the rounding of the FFT (see runFromReset)
    }
}

TFW_MAIN()
