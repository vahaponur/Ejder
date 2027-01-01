// Robustness of all 25 styles: the interface contract, bounded output, no DC, silence,
// non-finite input, denormals, and the heat meter.

#include "tfw.h"

#include "ejder/FFT.h"
#include "ejder/Styles.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <complex>
#include <cstdint>
#include <limits>
#include <thread>
#include <vector>

using namespace ejder;

namespace
{
const char* nameOf (int style) { return kStyleInfo[style].name; }

/** Deterministic white noise, uniform in -1 .. +1. */
struct Random
{
    uint32_t state;

    explicit Random (uint32_t seed) : state (seed * 2654435761u + 12345u) {}

    float next() noexcept
    {
        state = state * 1664525u + 1013904223u;
        return (float) (int32_t) state / 2147483648.0f;
    }
};

/** One period of pink noise, 20 Hz .. 20 kHz, synthesised in the frequency domain (magnitude
    1 / sqrt (f), random phases): exactly pink, band-limited, zero mean, 2^order samples long. */
std::vector<float> makePinkNoise (double sampleRate, int order, double rmsDb, uint64_t seed)
{
    const int n = 1 << order;
    FFTd fft (order);
    std::vector<std::complex<double>> spectrum ((size_t) fft.numBins());
    uint64_t state = seed * 0x9E3779B97F4A7C15ull + 0x2545F4914F6CDD1Dull;
    for (int k = 1; k < fft.numBins() - 1; ++k)
    {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        const double phase = kTwoPi * (double) (state >> 11) / 9007199254740992.0;
        const double freq = (double) k * sampleRate / (double) n;
        if (freq >= 20.0 && freq <= 20000.0)
            spectrum[(size_t) k] = std::polar (1.0 / std::sqrt (freq), phase);
    }
    std::vector<double> time ((size_t) n);
    fft.inverse (spectrum.data(), time.data());

    double sumSquares = 0.0;
    for (double v : time)
        sumSquares += v * v;
    const double scale = dbToGain (rmsDb) / std::sqrt (sumSquares / (double) n);
    std::vector<float> noise ((size_t) n);
    for (int i = 0; i < n; ++i)
        noise[(size_t) i] = (float) (time[(size_t) i] * scale);
    return noise;
}

void processMono (StyleProcessor& p, std::vector<float>& x, float drive, int blockSize = 512, const std::vector<float>* feedback = nullptr)
{
    for (size_t pos = 0; pos < x.size(); pos += (size_t) blockSize)
    {
        const int n = (int) std::min ((size_t) blockSize, x.size() - pos);
        float* io = x.data() + pos;
        const float* fb = feedback != nullptr ? feedback->data() + pos : nullptr;
        p.process (&io, 1, n, drive, drive, feedback != nullptr ? &fb : nullptr);
    }
}

double rmsOf (const float* x, size_t n)
{
    double s = 0.0;
    for (size_t i = 0; i < n; ++i)
        s += (double) x[i] * x[i];
    return std::sqrt (s / (double) n);
}

bool allFinite (const std::vector<float>& x)
{
    for (float v : x)
        if (! std::isfinite (v))
            return false;
    return true;
}

float peakOf (const std::vector<float>& x)
{
    float peak = 0.0f;
    for (float v : x)
        peak = std::max (peak, std::abs (v));
    return peak;
}
} // namespace

//======================================================================================
TEST_CASE ("interface: defaults, style switching, moving")
{
    StyleProcessor p;
    CHECK (p.getStyle() == Style::WarmPentode);
    CHECK_NEAR (p.getHeat(), 0.0, 0.0);

    // Usable without prepare(): the constructor prepares for 48 kHz.
    std::vector<float> x (1000, 0.1f);
    processMono (p, x, 0.5f);
    CHECK (allFinite (x));
    CHECK (peakOf (x) > 0.01f);

    for (int s = 0; s < kNumStyles; ++s)
    {
        p.setStyle ((Style) s);
        CHECK (p.getStyle() == (Style) s);
    }
    p.setStyle ((Style) 99); // out of range: falls back to the default style
    CHECK (p.getStyle() == Style::WarmPentode);

    StyleProcessor moved (std::move (p));
    moved.setStyle (Style::Console);
    std::vector<float> y (1000, 0.1f);
    processMono (moved, y, 0.5f);
    CHECK (allFinite (y));

    // Degenerate calls do nothing and do not crash.
    float sample = 0.5f;
    float* io = &sample;
    moved.process (&io, 1, 0, 0.5f, 0.5f);
    moved.process (&io, 0, 1, 0.5f, 0.5f);
    moved.process (nullptr, 1, 1, 0.5f, 0.5f);
    CHECK_NEAR (sample, 0.5f, 0.0);
}

TEST_CASE ("setStyle clears the new style's state, and only when the style changes")
{
    for (int s = 0; s < kNumStyles; ++s)
    {
        const Style style = (Style) s;
        const Style other = style == Style::Console ? Style::HardClip : Style::Console;
        Random rng (7);
        std::vector<float> excitation (20000), probe (4000);
        for (auto& v : excitation)
            v = 0.5f * rng.next();
        for (auto& v : probe)
            v = 0.2f * rng.next();

        // Reference: a fresh processor.
        StyleProcessor fresh;
        fresh.prepare (48000.0, 48000.0, 512, 1);
        fresh.setStyle (style);
        auto expected = probe;
        processMono (fresh, expected, 0.6f);

        // Used, switched away and back: must behave like the fresh one.
        StyleProcessor used;
        used.prepare (48000.0, 48000.0, 512, 1);
        used.setStyle (style);
        auto scratch = excitation;
        processMono (used, scratch, 0.9f);
        used.setStyle (other);
        used.setStyle (style);
        auto actual = probe;
        processMono (used, actual, 0.6f);

        double worst = 0.0;
        for (size_t i = 0; i < probe.size(); ++i)
            worst = std::max (worst, (double) std::abs (actual[i] - expected[i]));
        CHECK_MSG (worst <= 1.0e-6, "%s: output after switching away and back differs from a fresh processor by %.3g", nameOf (s), worst);

        // Selecting the current style again must not touch the state: the stream continues unbroken.
        StyleProcessor a, b;
        for (auto* q : { &a, &b })
        {
            q->prepare (48000.0, 48000.0, 512, 1);
            q->setStyle (style);
        }
        auto first = excitation, second = excitation;
        processMono (a, first, 0.7f);
        for (size_t pos = 0; pos < second.size(); pos += 500)
        {
            b.setStyle (style);
            float* io = second.data() + pos;
            b.process (&io, 1, 500, 0.7f, 0.7f);
        }
        worst = 0.0;
        for (size_t i = 0; i < first.size(); ++i)
            worst = std::max (worst, (double) std::abs (first[i] - second[i]));
        CHECK_MSG (worst <= 1.0e-6, "%s: re-selecting the current style changed the output by %.3g", nameOf (s), worst);
    }
}

//======================================================================================
TEST_CASE ("bounded: +24 dBFS in gives finite output below +12 dBFS, with and without feedback")
{
    const float inPeak = (float) dbToGain (24.0);
    const float limit = (float) dbToGain (12.0);
    const double rate = 96000.0;
    const size_t n = 48000;
    float worstPeak = 0.0f;

    // Five nasty signals at +24 dBFS peak.
    std::vector<std::vector<float>> signals (5, std::vector<float> (n));
    Random rng (3);
    for (size_t i = 0; i < n; ++i)
    {
        const double t = (double) i / rate;
        signals[0][i] = inPeak * (float) std::sin (kTwoPi * 50.0 * t);
        signals[1][i] = inPeak * (float) std::sin (kTwoPi * 9000.0 * t);
        signals[2][i] = inPeak * (std::fmod (t * 173.0, 1.0) < 0.5 ? 1.0f : -1.0f);       // square wave
        signals[3][i] = inPeak * rng.next();                                               // white noise
        signals[4][i] = inPeak * (((i / 4000) % 3 == 0) ? 1.0f : ((i / 4000) % 3 == 1 ? -1.0f : (i % 2 ? 1.0f : -1.0f))); // DC steps and Nyquist
    }

    // Feedback inputs bounded by 1.0: none, a square wave, noise.
    std::vector<float> fbSquare (n), fbNoise (n);
    for (size_t i = 0; i < n; ++i)
    {
        fbSquare[i] = (i / 97) % 2 ? 1.0f : -1.0f;
        fbNoise[i] = rng.next();
    }
    const std::vector<float>* feedbacks[] = { nullptr, &fbSquare, &fbNoise };

    for (int s = 0; s < kNumStyles; ++s)
    {
        float stylePeak = 0.0f;
        bool finite = true;
        int faults = 0;
        for (const auto& signal : signals)
            for (float drive : { 0.0f, 0.35f, 0.7f, 1.0f })
                for (const auto* fb : feedbacks)
                {
                    StyleProcessor p;
                    p.prepare (rate, 48000.0, 512, 1);
                    p.setStyle ((Style) s);
                    auto x = signal;
                    processMono (p, x, drive, 480, fb);
                    finite = finite && allFinite (x);
                    stylePeak = std::max (stylePeak, peakOf (x));
                    faults += p.getFaultCount();
                }
        CHECK_MSG (finite, "%s: non-finite output", nameOf (s));
        // Finite output is not enough: it must not be the work of the safety net that drops a chunk
        // when a style produces a non-finite value.
        CHECK_MSG (faults == 0, "%s: the style itself produced non-finite values (%d chunks dropped)", nameOf (s), faults);
        CHECK_MSG (stylePeak < limit, "%s: output peak %.3f (%.2f dBFS) is not below +12 dBFS", nameOf (s), (double) stylePeak, gainToDb (stylePeak));
        CHECK (stylePeak <= StyleProcessor::kOutputCeiling);
        worstPeak = std::max (worstPeak, stylePeak);
    }
    std::printf ("    worst output peak over all styles: %.3f (%+.2f dBFS)\n", (double) worstPeak, gainToDb (worstPeak));
}

TEST_CASE ("bounded: absurd but finite input and drive values")
{
    const float values[] = { 1.0e30f, -1.0e30f, std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), 1.0e-40f, -1.0e-42f, 0.0f, 33.0f };
    for (int s = 0; s < kNumStyles; ++s)
    {
        StyleProcessor p;
        p.prepare (44100.0, 44100.0, 64, 2);
        p.setStyle ((Style) s);
        std::vector<float> left (4096), right (4096), fb (4096);
        for (size_t i = 0; i < left.size(); ++i)
        {
            left[i] = values[i % std::size (values)];
            right[i] = values[(i * 7 + 3) % std::size (values)];
            fb[i] = values[(i * 5 + 1) % std::size (values)];
        }
        float* io[2] = { left.data(), right.data() };
        const float* feedback[2] = { fb.data(), fb.data() };
        p.process (io, 2, 2048, -5.0f, 7.0f, feedback); // drive outside 0 .. 1 is clamped
        io[0] += 2048;
        io[1] += 2048;
        p.process (io, 2, 2048, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
        CHECK_MSG (allFinite (left) && allFinite (right), "%s: non-finite output", nameOf (s));
        CHECK_MSG (peakOf (left) <= StyleProcessor::kOutputCeiling && peakOf (right) <= StyleProcessor::kOutputCeiling, "%s: output above the ceiling", nameOf (s));
        CHECK (std::isfinite (p.getHeat()));
        CHECK_MSG (p.getFaultCount() == 0, "%s: the style itself produced non-finite values", nameOf (s));
    }
}

//======================================================================================
TEST_CASE ("non-finite input does not poison the state")
{
    // NaN must behave exactly like 0 and an infinity exactly like the largest value the processor
    // accepts. If that holds sample for sample, for the garbage itself and for everything after
    // it, no state variable ever saw a non-finite value.
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    const double rate = 48000.0;

    for (int s = 0; s < kNumStyles; ++s)
    {
        Random rng (11);
        std::vector<float> poisoned (48000), poisonedFeedback (48000);
        for (size_t i = 0; i < poisoned.size(); ++i)
        {
            poisoned[i] = 0.25f * rng.next();
            poisonedFeedback[i] = 0.1f * rng.next();
        }
        for (size_t i = 10000; i < 10600; ++i)
            poisoned[i] = (i % 3 == 0) ? nan : ((i % 3 == 1) ? inf : -inf);
        for (size_t i = 10200; i < 10400; ++i)
            poisonedFeedback[i] = (i % 2) ? nan : -inf;
        poisoned[30000] = nan; // and a few stragglers
        poisoned[30001] = inf;
        poisonedFeedback[35000] = inf;

        auto equivalent = [] (std::vector<float> x, float clamp)
        {
            for (auto& v : x)
                v = std::isnan (v) ? 0.0f : std::min (std::max (v, -clamp), clamp);
            return x;
        };
        auto reference = equivalent (poisoned, StyleProcessor::kInputClamp);
        const auto referenceFeedback = equivalent (poisonedFeedback, StyleProcessor::kFeedbackClamp);

        StyleProcessor a, b;
        for (auto* p : { &a, &b })
        {
            p->prepare (rate, rate, 512, 1);
            p->setStyle ((Style) s);
        }
        processMono (a, reference, 0.6f, 512, &referenceFeedback);
        processMono (b, poisoned, 0.6f, 512, &poisonedFeedback);

        CHECK_MSG (allFinite (poisoned), "%s: non-finite output", nameOf (s));
        CHECK_MSG (peakOf (poisoned) <= StyleProcessor::kOutputCeiling, "%s: output above the ceiling", nameOf (s));
        CHECK (std::isfinite (b.getHeat()));
        CHECK_MSG (b.getFaultCount() == 0, "%s: a non-finite value got past the input stage", nameOf (s));

        size_t differing = 0;
        for (size_t i = 0; i < poisoned.size(); ++i)
            differing += poisoned[i] != reference[i] ? 1 : 0;
        CHECK_MSG (differing == 0, "%s: %zu samples differ from the run with the equivalent finite input", nameOf (s), differing);
        CHECK_MSG (peakOf (reference) > 0.01f, "%s: the reference run is silent", nameOf (s));
    }
}

//======================================================================================
TEST_CASE ("silence in gives exact silence out, also after a loud signal")
{
    const double rate = 48000.0;
    for (int s = 0; s < kNumStyles; ++s)
    {
        for (float drive : { 0.0f, 0.5f, 1.0f })
        {
            StyleProcessor p;
            p.prepare (rate, rate, 512, 1);
            p.setStyle ((Style) s);

            // From rest: not a single non-zero sample, and a cold heat meter.
            std::vector<float> silence (24000, 0.0f);
            processMono (p, silence, drive);
            CHECK_MSG (peakOf (silence) == 0.0f, "%s drive %.1f: noise from silence, peak %.3g", nameOf (s), (double) drive, (double) peakOf (silence));
            CHECK_MSG (p.getHeat() == 0.0f, "%s drive %.1f: heat %.3f on silence", nameOf (s), (double) drive, (double) p.getHeat());

            // After a loud burst: the tail dies away completely (no self-oscillation, no noise floor).
            Random rng (5);
            std::vector<float> burst (24000);
            for (auto& v : burst)
                v = 2.0f * rng.next();
            processMono (p, burst, drive);
            std::vector<float> tail (480000, 0.0f);
            processMono (p, tail, drive);
            const std::vector<float> end (tail.end() - 48000, tail.end());
            CHECK_MSG (peakOf (end) == 0.0f, "%s drive %.1f: the tail is still at %.3g after 9 seconds", nameOf (s), (double) drive, (double) peakOf (end));
            // The tail must also fall monotonically in the large: one second in it is far below the burst.
            const std::vector<float> early (tail.begin() + 48000, tail.begin() + 96000);
            CHECK_MSG (peakOf (early) < 1.0e-3f, "%s drive %.1f: tail at %.3g after one second", nameOf (s), (double) drive, (double) peakOf (early));
            CHECK_MSG (p.getHeat() == 0.0f, "%s drive %.1f: heat %.3f after 10 seconds of silence", nameOf (s), (double) drive, (double) p.getHeat());
        }
    }
}

TEST_CASE ("no denormal slow-down while a tail decays into silence")
{
    using Clock = std::chrono::steady_clock;
    const double rate = 48000.0;
    constexpr int kSegment = 12000;       // a quarter of a second
    constexpr int kBusySegments = 8, kSilentSegments = 40, kRepetitions = 5;

    // Signal for two seconds, then ten seconds of silence, each quarter second timed on its own:
    // every state variable passes through the denormal range on its way down, unless it is flushed
    // first. The processing is deterministic, so a denormal problem slows down the same segment in
    // every repetition, while a pre-empted thread hits a different one each time: taking the fastest
    // of several repetitions per segment keeps the first and discards the second.
    double worstRatio = 0.0;
    for (int s = 0; s < kNumStyles; ++s)
    {
        double busy = 1.0e30, silent[kSilentSegments];
        std::fill (std::begin (silent), std::end (silent), 1.0e30);

        for (int repetition = 0; repetition < kRepetitions; ++repetition)
        {
            StyleProcessor p;
            p.prepare (rate, rate, 512, 2);
            p.setStyle ((Style) s);

            Random rng (9);
            std::vector<float> left ((size_t) kSegment), right ((size_t) kSegment);
            auto run = [&] (bool isSilent)
            {
                for (size_t i = 0; i < left.size(); ++i)
                {
                    left[i] = isSilent ? 0.0f : 0.3f * rng.next();
                    right[i] = isSilent ? 0.0f : 0.3f * rng.next();
                }
                const auto start = Clock::now();
                for (int pos = 0; pos < kSegment; pos += 480)
                {
                    float* io[2] = { left.data() + pos, right.data() + pos };
                    p.process (io, 2, 480, 0.8f, 0.8f);
                }
                return std::chrono::duration<double, std::micro> (Clock::now() - start).count();
            };

            for (int i = 0; i < kBusySegments; ++i)
                busy = std::min (busy, run (false));
            for (int i = 0; i < kSilentSegments; ++i)
                silent[i] = std::min (silent[i], run (true));
        }

        const double ratio = *std::max_element (std::begin (silent), std::end (silent)) / busy;
        worstRatio = std::max (worstRatio, ratio);
        // Arithmetic on denormals costs a factor of 10 to 100 where it costs anything at all.
        CHECK_MSG (ratio < 3.0, "%s: a silent segment took %.1f times as long as one with signal", nameOf (s), ratio);
    }
    std::printf ("    slowest silent segment / fastest busy segment, worst style: %.2f\n", worstRatio);
}

//======================================================================================
TEST_CASE ("no DC at the output")
{
    // Periodic input, so the steady-state output is periodic too and its mean over one period is
    // exactly its DC component.
    const double rate = 96000.0;
    const int order = 18; // 2.7 seconds
    const auto noise = makePinkNoise (rate, order, -18.0, 3);
    const auto sine = [&]
    {
        std::vector<float> x (noise.size());
        for (size_t i = 0; i < x.size(); ++i)
            x[i] = 0.25f * (float) std::sin (kTwoPi * 375.0 * (double) i / rate); // 375 Hz: a whole number of cycles per period
        return x;
    }();

    auto dcDb = [&] (Style style, float drive, const std::vector<float>& signal)
    {
        StyleProcessor p;
        p.prepare (rate, 48000.0, 512, 1);
        p.setStyle (style);
        auto warmUp = signal, x = signal;
        processMono (p, warmUp, drive);
        processMono (p, x, drive);
        double sum = 0.0;
        for (float v : x)
            sum += v;
        return gainToDb (std::abs (sum / (double) x.size()) / std::max (rmsOf (x.data(), x.size()), 1.0e-9), -400.0);
    };

    // Styles with an odd-symmetric curve and no DC blocker: they cannot create DC from a symmetric
    // wave, but they do turn the asymmetry of a wave into some (a noise sample is never perfectly
    // symmetric). Blocking it would cost the clippers their exact ceiling, so that is left to the
    // engine's own DC blocker and only reported here.
    auto isDcCoupled = [] (Style s)
    {
        return s == Style::SmoothTape || s == Style::HotTape || s == Style::Console || s == Style::Transformer
            || s == Style::SoftClip || s == Style::HardClip || s == Style::Foldback || s == Style::SineFold || s == Style::BitCrush;
    };

    double worstSine = -400.0, worstNoise = -400.0, worstCoupled = -400.0;
    for (int s = 0; s < kNumStyles; ++s)
    {
        for (float drive : { 0.3f, 0.7f, 1.0f })
        {
            const double forSine = dcDb ((Style) s, drive, sine), forNoise = dcDb ((Style) s, drive, noise);
            worstSine = std::max (worstSine, forSine);
            CHECK_MSG (forSine < -60.0, "%s drive %.1f: DC %.1f dB below the output RMS for a sine", nameOf (s), (double) drive, -forSine);

            if (isDcCoupled ((Style) s))
            {
                worstCoupled = std::max (worstCoupled, forNoise);
                CHECK_MSG (forNoise < -30.0, "%s drive %.1f: DC %.1f dB below the output RMS for noise", nameOf (s), (double) drive, -forNoise);
            }
            else
            {
                // Decimate folds part of the noise down to a fraction of a hertz; within one period of
                // the test signal that is indistinguishable from DC, even behind its 20 Hz high-pass.
                const double limit = (Style) s == Style::Decimate ? -50.0 : -60.0;
                worstNoise = std::max (worstNoise, forNoise);
                CHECK_MSG (forNoise < limit, "%s drive %.1f: DC %.1f dB below the output RMS for noise", nameOf (s), (double) drive, -forNoise);
            }
        }
    }
    std::printf ("    worst DC relative to the output RMS: sine %.1f dB (all styles), pink noise %.1f dB (styles with a DC blocker),\n"
                 "    pink noise %.1f dB (odd-symmetric styles without one)\n", worstSine, worstNoise, worstCoupled);
}

//======================================================================================
TEST_CASE ("heat: zero when clean, rising with drive, lock-free value in 0 .. 1")
{
    const double rate = 96000.0;
    const auto noise = makePinkNoise (rate, 17, -18.0, 4);
    const auto quiet = makePinkNoise (rate, 17, -50.0, 4);

    auto heatAt = [&] (Style style, float drive, const std::vector<float>& signal)
    {
        StyleProcessor p;
        p.prepare (rate, 48000.0, 512, 1);
        p.setStyle (style);
        auto x = signal;
        processMono (p, x, drive);
        return p.getHeat();
    };

    std::printf ("    heat for pink noise at -18 dBFS      drive 0   0.25    0.5   0.75      1 | -50 dBFS, drive 0\n");
    for (int s = 0; s < kNumStyles; ++s)
    {
        const Style style = (Style) s;
        float heat[5];
        for (int i = 0; i < 5; ++i)
        {
            heat[i] = heatAt (style, 0.25f * (float) i, noise);
            CHECK (heat[i] >= 0.0f && heat[i] <= 1.0f);
        }
        const float cold = heatAt (style, 0.0f, quiet);
        std::printf ("    %-13s                       %6.2f %6.2f %6.2f %6.2f %6.2f | %6.2f\n", nameOf (s),
                     (double) heat[0], (double) heat[1], (double) heat[2], (double) heat[3], (double) heat[4], (double) cold);

        // Rising with drive: never falling by more than a hair from one quarter of the knob to the
        // next, and clearly hotter at the top than at the bottom.
        for (int i = 1; i < 5; ++i)
            CHECK_MSG (heat[i] >= heat[i - 1] - 0.03f, "%s: heat falls from %.2f to %.2f between drive %.2f and %.2f", nameOf (s),
                       (double) heat[i - 1], (double) heat[i], 0.25 * (i - 1), 0.25 * i);
        CHECK_MSG (heat[4] >= 0.5f, "%s: only %.2f at full drive", nameOf (s), (double) heat[4]);

        // Fuzz and Sputter are the exception to the next two by design: their starved stages have
        // next to no gain around zero, so they mangle a signal at any drive, a quiet one most of all.
        if (style != Style::Fuzz && style != Style::Sputter)
        {
            CHECK_MSG (heat[4] >= heat[0] + 0.3f, "%s: heat %.2f at full drive against %.2f at drive 0", nameOf (s), (double) heat[4], (double) heat[0]);
            // Near zero when clean: a quiet signal at the mildest setting.
            CHECK_MSG (cold <= 0.1f, "%s: heat %.2f for a -50 dBFS signal at drive 0", nameOf (s), (double) cold);
        }
    }
}

//======================================================================================
TEST_CASE ("extreme sample rates: 22.05 kHz without oversampling, 384 kHz with eight-times")
{
    struct Config
    {
        double rate, base;
    };
    for (const Config c : { Config { 22050.0, 22050.0 }, Config { 3072000.0, 384000.0 }, Config { 8000.0, 8000.0 } })
    {
        // A second of mid-band tone plus noise, then a second of silence.
        const size_t n = (size_t) c.rate;
        for (int s = 0; s < kNumStyles; ++s)
        {
            StyleProcessor p;
            p.prepare (c.rate, c.base, 512, 1);
            p.setStyle ((Style) s);

            Random rng (21);
            std::vector<float> x (n);
            for (size_t i = 0; i < n; ++i)
                x[i] = 0.2f * (float) std::sin (kTwoPi * 400.0 * (double) i / c.rate) + 0.05f * rng.next();
            const double inRms = rmsOf (x.data(), n);
            processMono (p, x, 0.5f);
            CHECK_MSG (allFinite (x) && peakOf (x) <= StyleProcessor::kOutputCeiling, "%s at %.0f Hz: output not finite or above the ceiling", nameOf (s), c.rate);
            CHECK_MSG (p.getFaultCount() == 0, "%s at %.0f Hz: the style produced non-finite values", nameOf (s), c.rate);

            // Still roughly at its level (the compensation was measured with pink noise at 96 kHz, so
            // this is only a sanity check: nothing has blown up or collapsed). Sputter gates this
            // signal and Decimate, limited to the host rate, leaves little of it at 8 kHz.
            const double gain = gainToDb (rmsOf (x.data() + n / 2, n / 2) / inRms);
            if ((Style) s != Style::Sputter)
                CHECK_MSG (std::abs (gain) < 12.0, "%s at %.0f Hz: level changed by %+.1f dB", nameOf (s), c.rate, gain);

            std::vector<float> silence;
            for (int repeat = 0; repeat < 8; ++repeat)
            {
                silence.assign (n, 0.0f);
                processMono (p, silence, 0.5f);
            }
            CHECK_MSG (peakOf (silence) == 0.0f, "%s at %.0f Hz: tail still at %.3g after seven seconds", nameOf (s), c.rate, (double) peakOf (silence));
        }
    }
}

TEST_CASE ("getHeat() may be read from another thread while audio is processed")
{
    // Run under -DEJDER_SANITIZE=thread this is the proof that the meter is free of data races.
    StyleProcessor p;
    p.prepare (96000.0, 48000.0, 512, 2);
    p.setStyle (Style::HotStack);

    std::atomic<bool> running { true };
    std::atomic<int> reads { 0 };
    float highest = 0.0f;
    std::thread reader ([&]
    {
        while (running.load())
        {
            const float h = p.getHeat();
            highest = std::max (highest, h);
            if (! (h >= 0.0f && h <= 1.0f) || p.getFaultCount() != 0)
                highest = 2.0f;
            reads.fetch_add (1);
        }
    });

    Random rng (31);
    std::vector<float> left (512), right (512);
    // At least 400 blocks, and then until the reader has had a fair number of looks.
    for (int block = 0; block < 400 || (reads.load() < 1000 && block < 400000); ++block)
    {
        for (size_t i = 0; i < left.size(); ++i)
        {
            left[i] = 0.4f * rng.next();
            right[i] = 0.4f * rng.next();
        }
        float* io[2] = { left.data(), right.data() };
        p.process (io, 2, 512, 0.2f, 0.9f);
    }
    running.store (false);
    reader.join();

    CHECK (reads.load() > 0);
    CHECK_MSG (highest > 0.3f && highest <= 1.0f, "highest heat seen by the reader: %.2f", (double) highest);
}

TFW_MAIN()
