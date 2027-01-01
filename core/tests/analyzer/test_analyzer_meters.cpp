#include "tfw.h"

#include "ejder/Meters.h"

#include <atomic>
#include <cmath>
#include <limits>
#include <random>
#include <thread>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kTwoPi = 6.283185307179586;

double toDb (double gain) { return 20.0 * std::log10 (std::max (gain, 1.0e-12)); }

/** Feeds `seconds` of a sine in blocks whose sizes are drawn from blockSizes in turn. */
void feedSine (StereoPeakMeter& meter, double rate, double seconds, double hz, double ampL, double ampR,
               const std::vector<int>& blockSizes, bool mono = false)
{
    const long total = (long) (seconds * rate);
    std::vector<float> l (8192), r (8192);
    long done = 0;
    for (size_t b = 0; done < total; ++b)
    {
        const int n = (int) std::min<long> (blockSizes[b % blockSizes.size()], total - done);
        for (int i = 0; i < n; ++i)
        {
            const double s = std::sin (kTwoPi * hz * (double) (done + i) / rate);
            l[(size_t) i] = (float) (ampL * s);
            r[(size_t) i] = (float) (ampR * s);
        }
        meter.process (l.data(), mono ? nullptr : r.data(), n);
        done += n;
    }
}
} // namespace

TEST_CASE ("peak: the largest absolute sample since the previous read, per channel")
{
    StereoPeakMeter meter;
    meter.prepare (48000.0);

    auto r = meter.read();
    CHECK_NEAR (r.peak[0], 0.0, 0.0);
    CHECK_NEAR (r.rms[1], 0.0, 0.0);

    std::vector<float> l (300, 0.01f), rr (300, -0.02f);
    l[17] = -0.8f;   // a negative peak counts by its magnitude
    rr[299] = 0.3f;
    meter.process (l.data(), rr.data(), 300);
    l[17] = 0.01f;
    l[100] = 0.5f;
    meter.process (l.data(), rr.data(), 300); // a later, lower block must not hide the earlier peak

    r = meter.read();
    CHECK_NEAR (r.peak[0], 0.8, 1e-7);
    CHECK_NEAR (r.peak[1], 0.3, 1e-7);

    r = meter.read(); // collected: gone
    CHECK_NEAR (r.peak[0], 0.0, 0.0);
    CHECK_NEAR (r.peak[1], 0.0, 0.0);

    meter.process (l.data(), rr.data(), 300);
    r = meter.read();
    CHECK_NEAR (r.peak[0], 0.5, 1e-7);

    meter.process (l.data(), rr.data(), 0); // empty block: nothing happens
    CHECK_NEAR (meter.read().peak[0], 0.0, 0.0);
}

TEST_CASE ("mono input reports the same on both channels")
{
    StereoPeakMeter meter;
    meter.prepare (44100.0);
    feedSine (meter, 44100.0, 2.0, 997.0, 0.5, 0.0, { 512 }, true);
    const auto r = meter.read();
    CHECK_NEAR (r.peak[0], 0.5, 1e-4);
    CHECK_NEAR (r.peak[1], r.peak[0], 0.0);
    CHECK_NEAR (r.rms[1], r.rms[0], 0.0);
    CHECK_NEAR (toDb (r.rms[0]), toDb (0.5 / std::sqrt (2.0)), 0.02);
}

TEST_CASE ("rms: a sine reads amplitude / sqrt (2), whatever the block size")
{
    for (double rate : { 44100.0, 96000.0 })
    {
        const std::vector<std::vector<int>> patterns = { { 1 }, { 64 }, { 512 }, { 8192 }, { 3, 1024, 17, 4096, 255 } };
        for (const auto& pattern : patterns)
        {
            StereoPeakMeter meter;
            meter.prepare (rate);
            feedSine (meter, rate, 3.0, 1000.0, 0.25, 1.0, pattern);
            const auto r = meter.read();
            // 3 s = 10 time constants: settled to within 0.0002 dB of the true mean square
            CHECK_NEAR (toDb (r.rms[0]), toDb (0.25 / std::sqrt (2.0)), 0.03);
            CHECK_NEAR (toDb (r.rms[1]), toDb (1.0 / std::sqrt (2.0)), 0.03);
            CHECK_NEAR (r.peak[1], 1.0, 1e-3);
        }
    }
}

TEST_CASE ("rms: integration time is kRmsSeconds for every block size")
{
    // A unit step in power: after t seconds a one-pole average has reached 1 - exp (-t / tau).
    for (int block : { 16, 480, 4096 })
    {
        StereoPeakMeter meter;
        meter.prepare (48000.0);
        std::vector<float> ones ((size_t) block, 1.0f);
        const int blocks = (int) std::lround (StereoPeakMeter::kRmsSeconds * 48000.0 / block);
        for (int i = 0; i < blocks; ++i)
            meter.process (ones.data(), ones.data(), block);

        const double t = (double) blocks * block / 48000.0;
        const double expected = 1.0 - std::exp (-t / StereoPeakMeter::kRmsSeconds);
        const double rms = meter.read().rms[0];
        CHECK_NEAR (rms * rms, expected, 0.002);
    }
}

TEST_CASE ("non-finite input is reported as a far-over peak, never as NaN, and does not poison the rms")
{
    StereoPeakMeter meter;
    meter.prepare (48000.0);
    feedSine (meter, 48000.0, 3.0, 440.0, 0.5, 0.5, { 512 });
    const double before = meter.read().rms[0];

    std::vector<float> bad (512, 0.1f);
    bad[5] = std::numeric_limits<float>::quiet_NaN();
    bad[300] = std::numeric_limits<float>::infinity();
    meter.process (bad.data(), bad.data(), 512);

    const auto r = meter.read();
    CHECK (std::isfinite (r.peak[0]) && std::isfinite (r.rms[0]));
    CHECK_NEAR (r.peak[0], StereoPeakMeter::kNonFinitePeak, 0.0);
    CHECK_NEAR (r.rms[0], before, 0.0); // both 256-sample pieces of the block were contaminated and left out
}

TEST_CASE ("reset clears peaks and rms")
{
    StereoPeakMeter meter;
    meter.prepare (48000.0);
    feedSine (meter, 48000.0, 1.0, 440.0, 0.5, 0.5, { 512 });
    meter.reset();
    auto r = meter.read();
    CHECK_NEAR (r.peak[0], 0.0, 0.0);
    CHECK_NEAR (r.rms[0], 0.0, 0.0);

    // the audio thread picks the reset up: the average restarts from zero, not from the old value
    std::vector<float> quiet (48, 0.001f);
    meter.process (quiet.data(), quiet.data(), 48);
    r = meter.read();
    CHECK (r.rms[0] < 0.001f);
    CHECK_NEAR (r.peak[0], 0.001, 1e-9);
}

// Audio thread and UI thread for real. Every block carries one sample that is larger than
// everything before it, so the peaks collected by the reader must (a) never exceed the largest
// value that is ever fed, (b) never go back, and (c) end exactly at the last block's peak: no
// peak is lost in the exchange between the two threads. Runs under ThreadSanitizer as well.
// (An earlier version bounded each reading by the block counter read right after it. That
// compares two unrelated atomics, and a weakly ordered CPU may show the later peak store
// before the earlier counter store, so the bound was not a property of the meter.)
TEST_CASE ("threads: no peak is lost between process() and read()")
{
    StereoPeakMeter meter;
    meter.prepare (48000.0);

    constexpr int numBlocks = 200000;
    std::atomic<int> blocksDone { 0 };

    std::thread audio ([&]
    {
        std::vector<float> block (64, 0.0f);
        for (int b = 0; b < numBlocks; ++b)
        {
            block[(size_t) (b % 64)] = (float) (b + 1) / (float) numBlocks; // rising, exactly representable ratios
            meter.process (block.data(), block.data(), 64);
            block[(size_t) (b % 64)] = 0.0f;
            blocksDone.store (b + 1, std::memory_order_release);
            if (b % 50000 == 0)
                meter.reset(); // reset() is allowed at any time, from any thread
        }
    });

    float highest = 0.0f;
    int reads = 0, outOfOrder = 0, tooHigh = 0, nonFinite = 0;
    while (blocksDone.load (std::memory_order_acquire) < numBlocks)
    {
        const auto r = meter.read();
        ++reads;

        nonFinite += std::isfinite (r.peak[0]) && std::isfinite (r.rms[0]) ? 0 : 1;
        if (r.peak[0] > 0.0f)
        {
            // a non-empty reading is the newest peak: above every earlier one, and never
            // beyond the largest value that is fed at all
            outOfOrder += r.peak[0] > highest ? 0 : 1;
            tooHigh += r.peak[0] <= 1.0f ? 0 : 1;
            highest = r.peak[0];
        }
    }
    audio.join();
    highest = std::max (highest, meter.read().peak[0]);

    CHECK (nonFinite == 0);
    CHECK (outOfOrder == 0);
    CHECK (tooHigh == 0);
    CHECK_NEAR (highest, 1.0, 0.0);
    CHECK (reads > 100);
}

TFW_MAIN()
