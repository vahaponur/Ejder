// Real-time properties of the analyzer's data path:
//   * nothing on it touches the heap after prepare() / setSettings() (audio side and UI side);
//   * an audio thread and a UI thread can run flat out against each other (this is the test
//     that ThreadSanitizer is pointed at for the whole chain FIFO -> analyzer and the meter).

#include "tfw.h"

#include "ejder/Analyzer.h"
#include "ejder/Meters.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <new>
#include <pthread.h>
#include <thread>
#include <vector>

using namespace ejder;

//======================================================================================
// Two independent ways of seeing heap activity:
//  1. replaced global operator new / delete: everything C++ in this executable and in the
//     (statically linked) core;
//  2. macOS' malloc logger hook: every malloc / free of the process, including those inside
//     system libraries such as Accelerate. Sanitizer builds replace the allocator and may not
//     call it, so the test checks that the hook works before relying on it.
namespace
{
std::atomic<long> gNewCalls { 0 }, gMallocEvents { 0 };
std::atomic<pthread_t> gWatchedThread { nullptr };

// Counts the heap events of the thread under test only: the hook sees the whole process, and
// what a system thread does in the background is not the analyzer's business.
void countMallocEvent (uint32_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uint32_t)
{
    if (pthread_equal (pthread_self(), gWatchedThread.load (std::memory_order_relaxed)))
        gMallocEvents.fetch_add (1, std::memory_order_relaxed);
}

void* allocate (std::size_t size)
{
    gNewCalls.fetch_add (1, std::memory_order_relaxed);
    if (void* p = std::malloc (size != 0 ? size : 1))
        return p;
    throw std::bad_alloc();
}

void* allocateAligned (std::size_t size, std::align_val_t alignment)
{
    gNewCalls.fetch_add (1, std::memory_order_relaxed);
    void* p = nullptr;
    if (posix_memalign (&p, std::max (sizeof (void*), (std::size_t) alignment), size != 0 ? size : 1) == 0)
        return p;
    throw std::bad_alloc();
}
} // namespace

extern "C"
{
typedef void (malloc_logger_t) (uint32_t type, uintptr_t arg1, uintptr_t arg2, uintptr_t arg3, uintptr_t result, uint32_t framesToSkip);
extern malloc_logger_t* malloc_logger;
}

void* operator new (std::size_t size) { return allocate (size); }
void* operator new[] (std::size_t size) { return allocate (size); }
void* operator new (std::size_t size, std::align_val_t alignment) { return allocateAligned (size, alignment); }
void* operator new[] (std::size_t size, std::align_val_t alignment) { return allocateAligned (size, alignment); }
void operator delete (void* p) noexcept { std::free (p); }
void operator delete[] (void* p) noexcept { std::free (p); }
void operator delete (void* p, std::size_t) noexcept { std::free (p); }
void operator delete[] (void* p, std::size_t) noexcept { std::free (p); }
void operator delete (void* p, std::align_val_t) noexcept { std::free (p); }
void operator delete[] (void* p, std::align_val_t) noexcept { std::free (p); }
void operator delete (void* p, std::size_t, std::align_val_t) noexcept { std::free (p); }
void operator delete[] (void* p, std::size_t, std::align_val_t) noexcept { std::free (p); }

//======================================================================================
TEST_CASE ("no heap allocation anywhere in the data path after prepare() / setSettings()")
{
    // Does the malloc hook see anything in this build?
    gWatchedThread.store (pthread_self());
    malloc_logger = countMallocEvent;
    {
        void* volatile probe = std::malloc (64);
        std::free (probe);
    }
    const bool hookWorks = gMallocEvents.load() >= 2;
    {
        const long before = gNewCalls.load();
        std::vector<float>* volatile probe = new std::vector<float> (16);
        delete probe;
        CHECK (gNewCalls.load() >= before + 2); // the operator new counter certainly works
    }

    long newCalls = 0, mallocEvents = 0;

    for (double rate : { 44100.0, 192000.0 })
    {
        for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
        {
            SpectrumAnalyzer analyzer;
            AnalyzerFifo fifo;
            StereoPeakMeter meter;
            fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));
            meter.prepare (rate);
            analyzer.prepare (rate);
            AnalyzerSettings settings;
            settings.resolution = resolution;
            analyzer.setSettings (settings);

            std::vector<float> left (8192), right (8192), db (1024);
            for (size_t i = 0; i < left.size(); ++i)
            {
                left[i] = (float) std::sin (0.05 * (double) i);
                right[i] = (float) std::sin (0.031 * (double) i);
            }
            std::vector<double> freqs (1024);
            for (size_t i = 0; i < freqs.size(); ++i)
                freqs[i] = 10.0 * std::pow (3000.0, (double) i / 1023.0);

            const long newBefore = gNewCalls.load(), mallocBefore = gMallocEvents.load();

            for (int frame = 0; frame < 400; ++frame)
            {
                // audio side: every block size from 1 to 8192, mono and stereo
                const int n = 1 + (frame * 131) % 8192;
                fifo.push (left.data(), frame % 2 == 0 ? right.data() : nullptr, n);
                meter.process (left.data(), right.data(), n);

                // UI side
                analyzer.update (fifo, 1.0 / 60.0);
                analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
                analyzer.getPeakHoldDb (freqs.data(), (int) freqs.size(), db.data());
                (void) analyzer.isActive();
                (void) analyzer.getNoiseBandwidthHz (1000.0);
                (void) meter.read();

                // everything that may happen without a rebuild: speed, tilt, freeze, reset, clear, a stall
                if (frame % 50 == 49)
                {
                    settings.speed = (frame / 50) % kNumAnalyzerSpeeds;
                    settings.tiltDbPerOctave = (double) ((frame / 50) % 7);
                    settings.freeze = frame == 199;
                    analyzer.setSettings (settings);
                }
                if (frame == 250)
                {
                    analyzer.reset();
                    fifo.clear();
                    meter.reset();
                }
                if (frame == 300)
                    for (int k = 0; k < 40; ++k)
                        fifo.push (left.data(), nullptr, 8192);
                if (frame == 350)
                    for (int k = 0; k < 60; ++k)
                        analyzer.update (fifo, 1.0 / 60.0); // no new audio for a second: the "starved" path
            }

            newCalls += gNewCalls.load() - newBefore;
            mallocEvents += gMallocEvents.load() - mallocBefore;
        }
    }

    malloc_logger = nullptr;

    CHECK_MSG (newCalls == 0, "%ld calls of operator new on the data path", newCalls);
    if (hookWorks)
        CHECK_MSG (mallocEvents == 0, "%ld malloc / free events on the data path", mallocEvents);
    std::printf ("    3200 frames of push / process / update / get*: %ld operator new calls, %s\n", newCalls,
                 hookWorks ? (mallocEvents == 0 ? "0 malloc events (system libraries included)" : "malloc events seen")
                           : "malloc hook not available in this build (sanitizer allocator)");
}

// The audio thread pushes and meters as fast as it can (so the FIFO is overwritten all the
// time), the UI thread updates and reads. Nothing may race, hang or produce garbage.
TEST_CASE ("threads: audio thread and UI thread running flat out against each other")
{
    const double rate = 48000.0;
    SpectrumAnalyzer analyzer;
    AnalyzerFifo fifo;
    StereoPeakMeter meter;
    fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));
    meter.prepare (rate);
    analyzer.prepare (rate);

    std::atomic<bool> stop { false };
    std::atomic<long> blocks { 0 };

    std::thread audio ([&]
    {
        float left[512], right[512];
        std::int64_t position = 0;
        while (! stop.load (std::memory_order_relaxed))
        {
            const int n = 1 + (int) (position % 509);
            for (int i = 0; i < n; ++i)
            {
                left[i] = (float) (0.5 * std::sin (0.1309 * (double) (position + i))); // 1 kHz at 48 kHz
                right[i] = left[i];
            }
            fifo.push (left, right, n);
            meter.process (left, right, n);
            position += n;
            blocks.fetch_add (1, std::memory_order_relaxed);
        }
    });

    std::vector<double> freqs;
    for (double f = 10.0; f < 24000.0; f *= 1.05)
        freqs.push_back (f);
    std::vector<float> db (freqs.size());

    int frames = 0, garbage = 0;
    float highestPeak = 0.0f;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds (600);
    while (std::chrono::steady_clock::now() < deadline)
    {
        analyzer.update (fifo, 1.0 / 60.0);
        analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
        for (float v : db)
            garbage += std::isfinite (v) && v >= kAnalyzerFloorDb && v < 12.0f ? 0 : 1;

        const auto reading = meter.read();
        garbage += std::isfinite (reading.peak[0]) && reading.peak[0] <= 0.5f && reading.rms[1] <= 0.5f ? 0 : 1;
        highestPeak = std::max (highestPeak, reading.peak[0]);

        if (frames % 97 == 0)
            fifo.clear(); // allowed from this thread at any time
        if (frames % 211 == 0)
            meter.reset();
        ++frames;
    }

    stop.store (true);
    audio.join();

    CHECK (garbage == 0);
    CHECK (frames > 20);
    CHECK (blocks.load() > 100);
    CHECK (highestPeak > 0.49f && highestPeak <= 0.5f); // 48 samples per cycle: one is within 0.2 % of the crest
    std::printf ("    %ld audio blocks against %d UI frames\n", blocks.load(), frames);

    // With the audio thread gone the chain still works: 2 s of the same tone, properly paced.
    analyzer.reset();
    fifo.clear();
    float block[800];
    for (int frame = 0; frame < 120; ++frame)
    {
        for (int i = 0; i < 800; ++i)
            block[i] = (float) (0.5 * std::sin (0.1309 * (double) (frame * 800 + i)));
        fifo.push (block, nullptr, 800);
        analyzer.update (fifo, 1.0 / 60.0);
    }
    const double tone = 0.1309 / 6.283185307179586 * rate;
    float level = 0.0f;
    analyzer.getSpectrumDb (&tone, 1, &level);
    CHECK_NEAR (level, 20.0 * std::log10 (0.5), 0.1);
}

TFW_MAIN()
