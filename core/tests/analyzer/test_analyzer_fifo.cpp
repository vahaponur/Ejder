#include "tfw.h"

#include "ejder/Analyzer.h"

#include <atomic>
#include <chrono>
#include <random>
#include <thread>
#include <vector>

using namespace ejder;

namespace
{
// The test stream: sample i has the value i mod 2^24, which a float holds exactly. Any lost,
// repeated or mixed-up sample shows as a break in the count.
constexpr std::uint32_t kModulus = 1u << 24;

float valueAt (std::uint64_t index) { return (float) (index % kModulus); }

void pushCounting (AnalyzerFifo& fifo, std::uint64_t& next, int n)
{
    std::vector<float> block ((size_t) n);
    for (int i = 0; i < n; ++i)
        block[(size_t) i] = valueAt (next + (std::uint64_t) i);
    fifo.push (block.data(), nullptr, n);
    next += (std::uint64_t) n;
}
} // namespace

TEST_CASE ("an unprepared FIFO is inert")
{
    AnalyzerFifo fifo;
    float x[4] = { 1.0f, 2.0f, 3.0f, 4.0f };
    fifo.push (x, nullptr, 4);
    fifo.clear();
    bool gap = true;
    CHECK (fifo.pull (x, 4, &gap) == 0);
    CHECK (! gap);
    CHECK (fifo.getNumReady() == 0);
    CHECK (fifo.getCapacity() == 0);
}

TEST_CASE ("mono round trip and the stereo sum (L + R) / 2")
{
    AnalyzerFifo fifo;
    fifo.prepare (1000);
    CHECK (fifo.getCapacity() >= 1000);

    const float left[5] = { 0.25f, -1.0f, 0.5f, 0.125f, 1.0f };
    const float right[5] = { 0.75f, 1.0f, 0.5f, -0.375f, 1.0f };
    fifo.push (left, nullptr, 5);
    fifo.push (left, right, 5);
    CHECK (fifo.getNumReady() == 10);

    float out[16] = {};
    bool gap = true;
    CHECK (fifo.pull (out, 16, &gap) == 10);
    CHECK (! gap);
    for (int i = 0; i < 5; ++i)
    {
        CHECK_NEAR (out[i], left[i], 0.0);
        CHECK_NEAR (out[5 + i], 0.5f * (left[i] + right[i]), 0.0);
    }

    CHECK (fifo.pull (out, 16, &gap) == 0);
    CHECK (! gap);

    // degenerate calls change nothing
    fifo.push (left, nullptr, 0);
    fifo.push (left, nullptr, -3);
    CHECK (fifo.pull (out, 0) == 0);
    CHECK (fifo.getNumReady() == 0);
}

TEST_CASE ("wrap-around: irregular block sizes through a small ring stay in sequence")
{
    AnalyzerFifo fifo;
    fifo.prepare (96); // ring of 128, 96 of them usable
    CHECK (fifo.getCapacity() == 96);

    std::mt19937 rng (1u);
    std::uniform_int_distribution<int> pushSize (1, 40), pullSize (1, 64);
    std::uint64_t produced = 0, consumed = 0;
    std::vector<float> out (64);
    bool brokeSequence = false, sawGap = false;

    for (int round = 0; round < 20000; ++round)
    {
        // never more than the capacity outstanding: nothing may be lost
        const int room = fifo.getCapacity() - (int) (produced - consumed);
        pushCounting (fifo, produced, std::min (pushSize (rng), room));

        bool gap = false;
        const int n = fifo.pull (out.data(), pullSize (rng), &gap);
        sawGap = sawGap || gap;
        for (int i = 0; i < n; ++i)
            brokeSequence = brokeSequence || out[(size_t) i] != valueAt (consumed + (std::uint64_t) i);
        consumed += (std::uint64_t) n;
    }

    CHECK (! brokeSequence);
    CHECK (! sawGap);
    CHECK (consumed > 100000); // went round the 128-sample ring about a thousand times
}

TEST_CASE ("overflow: the oldest audio is overwritten, the newest survives, the gap is reported once")
{
    AnalyzerFifo fifo;
    fifo.prepare (96);
    std::uint64_t produced = 0;
    std::vector<float> out (256);

    for (int trial = 0; trial < 50; ++trial)
    {
        // the "editor closed" case: far more than the ring holds, in blocks of 7
        const std::uint64_t start = produced;
        while (produced - start < 1000)
            pushCounting (fifo, produced, 7);

        CHECK (fifo.getNumReady() == 96);

        bool gap = false;
        int n = fifo.pull (out.data(), 50, &gap);
        CHECK (n == 50);
        CHECK (gap);
        for (int i = 0; i < n; ++i)
            CHECK_NEAR (out[(size_t) i], valueAt (produced - 96 + (std::uint64_t) i), 0.0);

        n = fifo.pull (out.data(), 256, &gap); // the rest continues without a second gap
        CHECK (n == 46);
        CHECK (! gap);
        for (int i = 0; i < n; ++i)
            CHECK_NEAR (out[(size_t) i], valueAt (produced - 46 + (std::uint64_t) i), 0.0);
    }
}

TEST_CASE ("a single block larger than the whole ring keeps its tail")
{
    AnalyzerFifo fifo;
    fifo.prepare (96);
    std::uint64_t produced = 0;
    pushCounting (fifo, produced, 5);
    pushCounting (fifo, produced, 1000); // ring size is 128

    std::vector<float> out (256);
    bool gap = false;
    const int n = fifo.pull (out.data(), 256, &gap);
    CHECK (n == 96);
    CHECK (gap);
    for (int i = 0; i < n; ++i)
        CHECK_NEAR (out[(size_t) i], valueAt (produced - 96 + (std::uint64_t) i), 0.0);

    // and the FIFO keeps working normally afterwards
    pushCounting (fifo, produced, 10);
    CHECK (fifo.pull (out.data(), 256, &gap) == 10);
    CHECK (! gap);
    CHECK_NEAR (out[9], valueAt (produced - 1), 0.0);
}

TEST_CASE ("clear() discards what was pushed and is reported as a gap")
{
    AnalyzerFifo fifo;
    fifo.prepare (96);
    std::uint64_t produced = 0;
    std::vector<float> out (256);
    bool gap = false;

    pushCounting (fifo, produced, 30);
    CHECK (fifo.pull (out.data(), 10, &gap) == 10);
    fifo.clear();
    CHECK (fifo.getNumReady() == 0);
    CHECK (fifo.pull (out.data(), 256, &gap) == 0);
    CHECK (gap); // told once, even though nothing new has arrived yet

    pushCounting (fifo, produced, 12);
    CHECK (fifo.pull (out.data(), 256, &gap) == 12);
    CHECK (! gap);
    CHECK_NEAR (out[0], valueAt (produced - 12), 0.0);

    // prepare() empties as well
    pushCounting (fifo, produced, 12);
    fifo.prepare (200);
    CHECK (fifo.getCapacity() >= 200);
    CHECK (fifo.pull (out.data(), 256, &gap) == 0);
    CHECK (! gap);
}

// The property that matters: whatever the audio thread does, the UI thread only ever receives
// runs of consecutive samples, and it is told whenever two runs are not adjacent.
TEST_CASE ("threads: the consumer never receives torn or mixed-up audio while being overwritten")
{
    for (int capacity : { 24, 96, 3072 })
    {
        AnalyzerFifo fifo;
        fifo.prepare (capacity);

        std::atomic<bool> stop { false };
        std::atomic<std::uint64_t> producedTotal { 0 };

        // Producer: as fast as it can, block sizes from 1 sample to more than the whole ring.
        std::thread producer ([&]
        {
            std::mt19937 rng (11u);
            std::uniform_int_distribution<int> small (1, std::max (2, capacity / 3)), large (1, capacity * 3);
            std::vector<float> block ((size_t) capacity * 3);
            std::uint64_t next = 0;
            while (! stop.load (std::memory_order_relaxed))
            {
                const int n = (rng() % 16u == 0u) ? large (rng) : small (rng);
                for (int i = 0; i < n; ++i)
                    block[(size_t) i] = valueAt (next + (std::uint64_t) i);
                fifo.push (block.data(), nullptr, n);
                next += (std::uint64_t) n;
                producedTotal.store (next, std::memory_order_relaxed);
            }
        });

        // A third thread that clears now and then (clear() is allowed from anywhere).
        std::thread clearer ([&]
        {
            while (! stop.load (std::memory_order_relaxed))
            {
                fifo.clear();
                std::this_thread::sleep_for (std::chrono::microseconds (300));
            }
        });

        std::mt19937 rng (5u);
        std::uniform_int_distribution<int> pullSize (1, capacity * 2);
        std::vector<float> out ((size_t) capacity * 2);
        std::uint64_t pulledTotal = 0;
        int brokenRuns = 0, silentJumps = 0, emptyGaps = 0, gaps = 0;
        bool haveLast = false;
        float last = 0.0f;

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds (700);
        while (std::chrono::steady_clock::now() < deadline)
        {
            bool gap = false;
            const int n = fifo.pull (out.data(), pullSize (rng), &gap);
            gaps += gap ? 1 : 0;

            if (n > 0)
            {
                for (int i = 1; i < n; ++i)
                    if (out[(size_t) i] != std::fmod (out[(size_t) i - 1] + 1.0f, (float) kModulus))
                        ++brokenRuns;

                if (haveLast)
                {
                    const bool adjacent = out[0] == std::fmod (last + 1.0f, (float) kModulus);
                    if (! gap && ! adjacent)
                        ++silentJumps; // audio was skipped without the flag
                    if (gap && adjacent)
                        ++emptyGaps;   // the flag without any loss
                }

                last = out[(size_t) n - 1];
                haveLast = true;
                pulledTotal += (std::uint64_t) n;
            }
            else if (gap)
            {
                haveLast = false; // the announced gap lies before whatever comes next
            }

            if (rng() % 64u == 0u)
                std::this_thread::yield();
        }

        stop.store (true);
        producer.join();
        clearer.join();

        CHECK_MSG (brokenRuns == 0, "capacity %d: %d breaks inside a pulled run", capacity, brokenRuns);
        CHECK_MSG (silentJumps == 0, "capacity %d: %d unreported gaps", capacity, silentJumps);
        CHECK_MSG (emptyGaps == 0, "capacity %d: %d gaps reported without loss", capacity, emptyGaps);
        CHECK_MSG (pulledTotal > 1000, "capacity %d: only %llu samples pulled", capacity, (unsigned long long) pulledTotal);
        CHECK_MSG (gaps > 10, "capacity %d: the overwrite path was hardly exercised (%d gaps)", capacity, gaps);
        std::printf ("    capacity %5d: produced %llu, pulled %llu samples in consecutive runs, %d gaps\n", capacity,
                     (unsigned long long) producedTotal.load(), (unsigned long long) pulledTotal, gaps);
    }
}

TEST_CASE ("threads: a consumer that keeps up loses nothing")
{
    AnalyzerFifo fifo;
    fifo.prepare (8192);

    constexpr std::uint64_t total = 3000000;
    std::atomic<std::uint64_t> pulled { 0 };

    // Producer paced by the consumer's progress, so the ring never overflows; apart from that
    // both sides run flat out.
    std::thread producer ([&]
    {
        std::mt19937 rng (3u);
        std::uniform_int_distribution<int> size (1, 700);
        std::vector<float> block (700);
        std::uint64_t next = 0;
        while (next < total)
        {
            const int n = (int) std::min<std::uint64_t> ((std::uint64_t) size (rng), total - next);
            if (next + (std::uint64_t) n - pulled.load (std::memory_order_acquire) > 8192)
            {
                std::this_thread::yield();
                continue;
            }
            for (int i = 0; i < n; ++i)
                block[(size_t) i] = valueAt (next + (std::uint64_t) i);
            fifo.push (block.data(), nullptr, n);
            next += (std::uint64_t) n;
        }
    });

    std::vector<float> out (1024);
    std::uint64_t consumed = 0;
    int errors = 0, gaps = 0;
    while (consumed < total)
    {
        bool gap = false;
        const int n = fifo.pull (out.data(), 1024, &gap);
        gaps += gap ? 1 : 0;
        for (int i = 0; i < n; ++i)
            errors += out[(size_t) i] != valueAt (consumed + (std::uint64_t) i) ? 1 : 0;
        consumed += (std::uint64_t) n;
        pulled.store (consumed, std::memory_order_release);
    }
    producer.join();

    CHECK (errors == 0);
    CHECK (gaps == 0);
    CHECK (consumed == total);
}

TFW_MAIN()
