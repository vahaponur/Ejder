#include "ejder/Analyzer.h"

#include <algorithm>

// AnalyzerFifo: a single-producer / single-consumer ring in which the producer never waits for
// the consumer. See the class comment in Analyzer.h for the behaviour; this file explains why it
// is correct.
//
// Positions are absolute sample counts, sample i lives in ring[i & (size - 1)].
//
//   producer (push)                               consumer (pull)
//   ---------------                               ---------------
//   writeIntent = end of the new block            w = writeEnd                    (acquire)
//   release fence                                 copy [r, r + n), n <= w - r     (relaxed loads)
//   store the samples   (relaxed)                 acquire fence
//   writeEnd = end of the new block (release)     i = writeIntent
//                                                 valid if i <= r + size
//
// 1. Completeness. Every sample below writeEnd was stored before writeEnd was (release), and
//    the consumer reads writeEnd with acquire, so it never copies a slot that has not been
//    written yet.
//
// 2. No torn reads. The slot of sample j is reused for sample j + size, whose block announces
//    writeIntent >= j + size + 1 before it stores anything. The release fence orders that
//    announcement before the block's stores, the acquire fence orders the consumer's copies
//    before its look at writeIntent ([atomics.fences]: the fences synchronise through any slot
//    the consumer read from that block). So if any copied slot already holds a sample of a later
//    lap, the consumer is guaranteed to see writeIntent > r + size and throws the copy away.
//    Plain release/acquire on writeIntent alone would not give this: nothing would connect the
//    relaxed data accesses to it, and ARM does reorder such loads and stores.
//
// 3. The ring elements are std::atomic<float>, so a concurrent store and load of one slot is
//    not a data race; a relaxed load or store is an ordinary move instruction.
//
// The consumer keeps only the newest 3/4 of the ring when it has been lapped. The spare quarter
// is where the producer can write its next block without invalidating the copy in progress, so
// retries are rare (they need a single block larger than size / 4 arriving during one copy).

namespace ejder
{

static_assert (std::atomic<float>::is_always_lock_free && std::atomic<std::uint64_t>::is_always_lock_free,
               "AnalyzerFifo must be lock-free");

AnalyzerFifo::~AnalyzerFifo() = default;

void AnalyzerFifo::prepare (int capacitySamples)
{
    // usable = 3/4 size >= capacitySamples
    const std::int64_t wanted = std::max<std::int64_t> (16, capacitySamples);
    int newSize = 32;
    while ((std::int64_t) newSize * 3 / 4 < wanted && newSize < (1 << 30))
        newSize <<= 1;

    ring = std::make_unique<std::atomic<float>[]> ((size_t) newSize); // value-initialised: zeros
    size = newSize;
    usable = newSize / 4 * 3;
    writeEnd.store (0, std::memory_order_relaxed);
    writeIntent.store (0, std::memory_order_relaxed);
    clearedUpTo.store (0, std::memory_order_relaxed);
    readPos = 0;
}

void AnalyzerFifo::push (const float* left, const float* rightOrNull, int numSamples) noexcept
{
    if (size == 0 || numSamples <= 0)
        return;

    std::uint64_t w = writeEnd.load (std::memory_order_relaxed); // only this thread changes it

    // A block longer than the ring would overwrite itself: only its tail can survive.
    if (numSamples > size)
    {
        const int skipped = numSamples - size;
        left += skipped;
        if (rightOrNull != nullptr)
            rightOrNull += skipped;
        w += (std::uint64_t) skipped;
        numSamples = size;
    }

    const std::uint64_t end = w + (std::uint64_t) numSamples;
    writeIntent.store (end, std::memory_order_relaxed);
    std::atomic_thread_fence (std::memory_order_release);

    const int start = (int) (w & (std::uint64_t) (size - 1));
    const int firstPart = std::min (numSamples, size - start);
    std::atomic<float>* const part1 = ring.get() + start;
    std::atomic<float>* const part2 = ring.get();

    if (rightOrNull == nullptr)
    {
        for (int i = 0; i < firstPart; ++i)
            part1[i].store (left[i], std::memory_order_relaxed);
        for (int i = firstPart; i < numSamples; ++i)
            part2[i - firstPart].store (left[i], std::memory_order_relaxed);
    }
    else
    {
        for (int i = 0; i < firstPart; ++i)
            part1[i].store (0.5f * (left[i] + rightOrNull[i]), std::memory_order_relaxed);
        for (int i = firstPart; i < numSamples; ++i)
            part2[i - firstPart].store (0.5f * (left[i] + rightOrNull[i]), std::memory_order_relaxed);
    }

    writeEnd.store (end, std::memory_order_release);
}

int AnalyzerFifo::pull (float* dest, int maxSamples, bool* gapBefore) noexcept
{
    bool gap = false;
    int copied = 0;

    if (size != 0 && maxSamples > 0)
    {
        std::uint64_t r = readPos;

        const std::uint64_t cleared = clearedUpTo.load (std::memory_order_acquire);
        if (cleared > r)
        {
            r = cleared;
            gap = true;
        }

        // The copy is retried if the producer laps it while it is running. That needs more than
        // a quarter of the ring to arrive within one copy, so the last attempt is never reached
        // in practice; the limit only bounds the loop. If it is ever exhausted, everything
        // pushed so far is given up and the next pull starts afresh.
        constexpr int maxAttempts = 3;

        for (int attempt = 0; attempt <= maxAttempts; ++attempt)
        {
            const std::uint64_t w = writeEnd.load (std::memory_order_acquire);

            if (attempt == maxAttempts)
            {
                r = w;
                break;
            }

            if (w - r > (std::uint64_t) usable)
            {
                r = w - (std::uint64_t) usable; // lapped: keep the newest part
                gap = true;
            }

            const int n = (int) std::min<std::uint64_t> (w - r, (std::uint64_t) maxSamples);
            if (n == 0)
                break;

            const int start = (int) (r & (std::uint64_t) (size - 1));
            const int firstPart = std::min (n, size - start);
            const std::atomic<float>* const part1 = ring.get() + start;
            const std::atomic<float>* const part2 = ring.get();
            for (int i = 0; i < firstPart; ++i)
                dest[i] = part1[i].load (std::memory_order_relaxed);
            for (int i = firstPart; i < n; ++i)
                dest[i] = part2[i - firstPart].load (std::memory_order_relaxed);

            std::atomic_thread_fence (std::memory_order_acquire);
            const std::uint64_t intent = writeIntent.load (std::memory_order_relaxed);

            if (intent - r <= (std::uint64_t) size)
            {
                r += (std::uint64_t) n;
                copied = n;
                break;
            }

            gap = true; // some of what was copied may belong to the next lap: start over
        }

        readPos = r;
    }

    if (gapBefore != nullptr)
        *gapBefore = gap;
    return copied;
}

void AnalyzerFifo::clear() noexcept
{
    // Positions only grow, and pull() takes the maximum of this mark and its own position, so a
    // stale value written by a racing second clear() is harmless.
    clearedUpTo.store (writeEnd.load (std::memory_order_acquire), std::memory_order_release);
}

int AnalyzerFifo::getNumReady() const noexcept
{
    if (size == 0)
        return 0;

    const std::uint64_t r = std::max (readPos, clearedUpTo.load (std::memory_order_acquire));
    const std::uint64_t w = writeEnd.load (std::memory_order_acquire);
    return (int) std::min<std::uint64_t> (w - r, (std::uint64_t) usable);
}

} // namespace ejder
