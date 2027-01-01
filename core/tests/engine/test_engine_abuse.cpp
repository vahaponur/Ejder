// Acceptance criteria j (abuse) and k (real-time safety).

#include "engine/test_engine_util.h"

#include <atomic>
#include <cstdlib>
#include <limits>
#include <new>
#include <thread>

//======================================================================================
// Heap watch. Every C++ allocation and deallocation of this executable goes through the
// replaced operators below, which count while `watching` is set; that works under the sanitizers
// too. Without sanitizers libmalloc's logger hook additionally sees raw malloc / free calls,
// whoever makes them (Accelerate included); it is silent under the sanitizers.
namespace
{
std::atomic<bool> watching { false };
std::atomic<int> operatorCalls { 0 }, mallocEvents { 0 };

void countMallocEvent (uint32_t, uintptr_t, uintptr_t, uintptr_t, uintptr_t, uint32_t)
{
    if (watching.load (std::memory_order_relaxed))
        ++mallocEvents;
}
} // namespace

extern "C"
{
typedef void (MallocLogger) (uint32_t type, uintptr_t arg1, uintptr_t arg2, uintptr_t arg3, uintptr_t result, uint32_t numHotFramesToSkip);
extern MallocLogger* malloc_logger __attribute__ ((weak_import));
}

void* operator new (std::size_t size)
{
    if (watching.load (std::memory_order_relaxed))
        ++operatorCalls;
    if (void* p = std::malloc (size > 0 ? size : 1))
        return p;
    throw std::bad_alloc();
}
void* operator new[] (std::size_t size) { return operator new (size); }
void operator delete (void* p) noexcept
{
    if (p != nullptr && watching.load (std::memory_order_relaxed))
        ++operatorCalls;
    std::free (p);
}
void operator delete[] (void* p) noexcept { operator delete (p); }
void operator delete (void* p, std::size_t) noexcept { operator delete (p); }
void operator delete[] (void* p, std::size_t) noexcept { operator delete (p); }

using namespace et;

namespace
{
/** A value from a range stretched by 20 % on either side; in hostile mode sometimes not a number at all. */
double wild (Random& r, double lo, double hi, bool hostile)
{
    if (hostile)
    {
        const double kind = r.next();
        if (kind < 0.04)
            return kind < 0.01 ? std::numeric_limits<double>::quiet_NaN()
                               : (kind < 0.02 ? std::numeric_limits<double>::infinity() : (kind < 0.03 ? -std::numeric_limits<double>::infinity() : 1.0e300));
    }
    return r.range (lo - 0.2 * (hi - lo), hi + 0.2 * (hi - lo));
}

/** A whole new parameter set, legal or not. The structure (bands, slope, mode, quality) changes
    only now and then: changing it in every block would keep the engine inside its fades. */
EngineParams randomParams (Random& r, const EngineParams& previous, bool hostile)
{
    EngineParams p;
    auto& g = p.global;
    g = previous.global;
    if (r.next() < 0.08)
    {
        g.numBands = r.integer (-1, kMaxBands + 2);
        g.crossoverSlope = (CrossoverSlope) r.integer (-1, kNumCrossoverSlopes);
        g.crossoverMode = (CrossoverMode) r.integer (hostile ? -1 : 0, hostile ? 2 : 1);
        g.quality = (Quality) r.integer (-1, kNumQualities);
    }
    for (auto& f : g.crossoverHz)
        f = hostile && r.next() < 0.03 ? wild (r, 0.0, 1.0, true) : std::exp (r.range (std::log (15.0), std::log (24000.0)));
    g.inputGainDb = wild (r, -24.0, 24.0, hostile);
    g.outputGainDb = wild (r, -24.0, 24.0, hostile);
    g.mix = wild (r, 0.0, 1.0, hostile);
    g.bypass = r.next() < 0.05;

    for (auto& b : p.bands)
    {
        b.style = (Style) r.integer (-1, kNumStyles);
        b.drive = r.next() < 0.3 ? 0.0 : wild (r, 0.0, 1.0, hostile);
        b.mix = wild (r, 0.0, 1.0, hostile);
        b.levelDb = wild (r, -24.0, 24.0, hostile);
        b.pan = wild (r, -1.0, 1.0, hostile);
        b.width = wild (r, 0.0, 2.0, hostile);
        b.feedback = r.next() < 0.5 ? 0.0 : wild (r, 0.0, 1.0, hostile);
        b.feedbackFreqHz = std::exp (r.range (std::log (10.0), std::log (30000.0)));
        b.dynamics = r.next() < 0.4 ? 0.0 : wild (r, -1.0, 1.0, hostile);
        for (double* tone : { &b.toneBassDb, &b.toneMidDb, &b.toneTrebleDb, &b.tonePresenceDb })
            *tone = r.next() < 0.5 ? 0.0 : wild (r, -12.0, 12.0, hostile);
        b.enabled = r.next() > 0.1;
        b.mute = r.next() < 0.1;
        b.solo = r.next() < 0.05;
    }

    for (auto& lfo : p.mod.lfos)
        lfo = { (LfoShape) r.integer (-1, kNumLfoShapes), r.next() < 0.5, wild (r, 0.01, 40.0, hostile), r.integer (-2, kNumSyncDivisions + 1), wild (r, 0.0, 1.0, hostile) };
    for (auto& env : p.mod.envs)
        env = { (EnvSource) r.integer (-1, kNumEnvSources), wild (r, 0.1, 500.0, hostile), wild (r, 5.0, 5000.0, hostile), wild (r, -24.0, 24.0, hostile) };
    for (auto& slot : p.mod.slots)
        slot = { (ModSource) r.integer (-1, kNumModSources), r.integer (-3, target::count + 3), r.next() < 0.3 ? 0.0 : wild (r, -1.0, 1.0, hostile) };
    return p;
}

/** Feeds an engine random parameters, transport and audio, block after block. Owns its buffers,
    so that run() itself never touches the heap. */
struct Abuser
{
    Random random;
    EngineParams params;
    std::vector<float> left, right, sidechain;
    double largest = 0.0;
    bool finite = true;

    explicit Abuser (std::uint64_t seed) : random (seed), left (8192), right (8192), sidechain (8192) {}

    void run (Engine& e, int channels, int totalSamples, bool hostile)
    {
        Random& r = random;
        for (int pos = 0; pos < totalSamples;)
        {
            const double kind = r.next();
            const int n = std::min (totalSamples - pos, kind < 0.6 ? r.integer (1, 64) : (kind < 0.9 ? r.integer (65, 1024) : r.integer (1025, 8192)));

            params = randomParams (r, params, hostile);
            e.setParams (params);
            e.setTransport ({ wild (r, 20.0, 300.0, hostile), wild (r, 0.0, 1000.0, hostile), r.next() < 0.7 });

            const float amplitude = (float) std::exp (r.range (std::log (0.01), std::log (4.0)));
            for (int i = 0; i < n; ++i)
            {
                left[(size_t) i] = amplitude * (float) r.range (-1.0, 1.0);
                right[(size_t) i] = amplitude * (float) r.range (-1.0, 1.0);
                sidechain[(size_t) i] = (float) r.range (-1.0, 1.0);
            }
            if (hostile)
                for (int k = 0; k < 3; ++k)
                {
                    const float poison[] = { std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                                             -std::numeric_limits<float>::infinity(), 1.0e30f, -3.0e38f };
                    (r.next() < 0.5 ? left : right)[(size_t) r.integer (0, n - 1)] = poison[r.integer (0, 4)];
                    sidechain[(size_t) r.integer (0, n - 1)] = poison[r.integer (0, 4)];
                }

            float* io[2] = { left.data(), right.data() };
            const float* sc[2] = { sidechain.data(), sidechain.data() };
            e.process (io, channels, n, r.next() < 0.5 ? sc : nullptr, r.integer (0, 2));

            for (int ch = 0; ch < channels; ++ch)
                for (int i = 0; i < n; ++i)
                {
                    const float v = io[ch][i];
                    if (std::isfinite (v))
                        largest = std::max (largest, (double) std::abs (v));
                    else
                        finite = false;
                }
            pos += n;
        }
    }
};
} // namespace

TEST_CASE ("j: random parameters every block, poisoned input, 22.05 .. 384 kHz, mono and stereo, blocks of 1 .. 8192")
{
    // Bound: the input is limited to +/-128 inside the engine; the largest gains of every stage
    // that follows (input gain, dynamics make-up, four tone filters, level, width, pan, six
    // bands, output gain) multiply to about 3e9. Nothing can grow beyond that; in practice the
    // output stays many orders of magnitude below.
    const double bound = 128.0 * 3.0e9;
    struct Config { double sampleRate; int channels, samples; };
    for (const Config c : { Config { 22050.0, 1, 150000 }, Config { 44100.0, 2, 150000 }, Config { 48000.0, 2, 150000 },
                            Config { 96000.0, 1, 150000 }, Config { 192000.0, 2, 120000 }, Config { 384000.0, 2, 120000 } })
    {
        Engine e;
        e.prepare (c.sampleRate, 512, c.channels);
        Abuser abuser ((std::uint64_t) c.sampleRate + (std::uint64_t) c.channels);
        abuser.run (e, c.channels, c.samples, true);
        std::printf ("    %6.0f Hz, %d ch: finite %s, largest output sample %.3g\n", c.sampleRate, c.channels, abuser.finite ? "yes" : "NO", abuser.largest);
        CHECK (abuser.finite);
        CHECK (abuser.largest < bound);

        // Nothing is left behind: with sane settings and a reset the engine is transparent again.
        e.setParams (paramsWithBands (1));
        e.reset();
        const Buffer in = noise (c.channels, 4000, 31);
        Buffer out = in;
        render (e, out);
        CHECK (residualDb (out, in, 71, 71) == -400.0);
    }
}

TEST_CASE ("j: calls that a host should not make, but might")
{
    Buffer b = noise (2, 256, 32);
    const Buffer original = b;
    float* io[2] = { b[0].data(), b[1].data() };

    Engine e;
    e.setParams (paramsWithBands (3));
    e.setTransport ({});
    e.process (io, 2, 256); // not prepared: nothing happens
    CHECK (b == original);
    CHECK (e.getBandMeters (0).inputDb == -100.0f);

    e.prepare (48000.0, 64, 1); // mono engine, stereo call: the second channel is left alone
    e.process (io, 2, 256);
    e.process (io, 2, 0);
    e.process (io, 2, -5);
    e.process (nullptr, 2, 256);
    CHECK (allFinite (b) && b[1] == original[1]);

    e.prepare (-1.0, 0, 7); // nonsense: falls back to 48 kHz stereo
    e.process (io, 1, 256); // stereo engine, mono call
    e.process (io, 2, 256);
    CHECK (allFinite (b));
}

TEST_CASE ("k: setParams(), setTransport() and process() never touch the heap")
{
    for (auto firstMode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
    {
        Engine e;
        e.prepare (48000.0, 512, 2);
        Abuser abuser (firstMode == CrossoverMode::LinearPhase ? 41 : 42);
        abuser.params.global.crossoverMode = firstMode;

        const bool haveLogger = &malloc_logger != nullptr;
        if (haveLogger)
            malloc_logger = countMallocEvent;
        watching = true;
        abuser.run (e, 2, 200000, true); // every style, quality, mode and band count comes by
        e.setNonRealtime (true);
        abuser.run (e, 2, 20000, false);
        watching = false;
        if (haveLogger)
            malloc_logger = nullptr;

        std::printf ("    220000 samples of abuse starting in %s phase: %d operator new / delete calls, %d malloc events%s\n", modeName (firstMode),
                     operatorCalls.load(), mallocEvents.load(), haveLogger ? "" : " (libmalloc's logger is not available)");
        CHECK (operatorCalls.load() == 0);
        CHECK (mallocEvents.load() == 0);
        CHECK (abuser.finite);
    }
}

TEST_CASE ("meters and read-outs may be read from another thread while audio runs")
{
    Engine e;
    e.prepare (48000.0, 512, 2);
    std::atomic<bool> stop { false };
    std::atomic<long> reads { 0 };
    double checksum = 0.0;

    std::thread ui ([&] {
        while (! stop.load())
        {
            for (int b = 0; b < kMaxBands; ++b)
            {
                const auto m = e.getBandMeters (b);
                checksum += m.inputDb + m.outputDb + m.dynamicsGainDb + m.heat;
            }
            for (int t = 0; t < target::count; ++t)
                checksum += e.getModulatedValue (t);
            for (int s = 0; s < kNumModSources; ++s)
                checksum += e.getModSourceValue ((ModSource) s);
            checksum += e.getLatencySamples();
            ++reads;
        }
    });

    Abuser abuser (51);
    abuser.run (e, 2, 150000, false);
    stop = true;
    ui.join();
    std::printf ("    %ld complete read-outs during 150000 samples\n", reads.load());
    CHECK (std::isfinite (checksum));
    CHECK (abuser.finite);
}

TFW_MAIN()
