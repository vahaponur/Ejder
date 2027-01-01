#include "tfw.h"

#include "ejder/FeedbackPath.h"

#include <complex>
#include <limits>
#include <random>

using namespace ejder;

namespace
{
using Cx = std::complex<double>;
using Style = std::function<float (float, int)>; // (input sample, channel) -> output sample

double dB (double x) { return 20.0 * std::log10 (std::max (std::abs (x), 1.0e-30)); }

/** Brute-force DTFT of x[from .. from + count) at one frequency (phase reference: sample `from`). */
Cx dtft (const std::vector<float>& x, double freqHz, double sampleRate, size_t from = 0, size_t count = (size_t) -1)
{
    count = std::min (count, x.size() - from);
    const Cx rot = std::polar (1.0, -kTwoPi * freqHz / sampleRate);
    Cx phasor { 1.0, 0.0 }, acc { 0.0, 0.0 };
    for (size_t n = 0; n < count; ++n)
    {
        acc += (double) x[from + n] * phasor;
        phasor *= rot;
    }
    return acc;
}

/** Independent reference for the documented loop gain. */
double refLoopGain (double amount) { return 1.0 - std::pow (0.02, amount); }

/** Independent reference for the documented limiter. */
double refLimit (double v)
{
    const double a = std::abs (v), s = v < 0.0 ? -1.0 : 1.0;
    if (a <= 0.5) return v;
    if (a >= 1.5) return s;
    return s * (a - (a - 0.5) * (a - 0.5) / 2.0);
}

//======================================================================================
/** The loop exactly as the engine closes it: read, style, write, in chunks of at most maxChunk(). */
struct ClosedLoop
{
    FeedbackPath path;
    Style style;
    int numChannels = 1;
    int chunkMode = 0;        // 0: maxChunk(), 1: single samples, 2: random 1 .. maxChunk()
    std::mt19937 rng { 123 };
    float worstFeedback = 0.0f;
    std::vector<float> feedbackOfChannel0;
    bool keepFeedback = false;

    /** Processes io in place; returns the largest |output|. */
    float process (std::vector<float>& left, std::vector<float>* right, size_t from, size_t count)
    {
        std::vector<float> fbL ((size_t) 8192), fbR ((size_t) 8192);
        float peak = 0.0f;
        size_t pos = from;
        while (pos < from + count)
        {
            const int limit = path.maxChunk();
            int n = (int) std::min ((size_t) limit, from + count - pos);
            if (chunkMode == 1) n = 1;
            if (chunkMode == 2) n = 1 + (int) (rng() % (unsigned) n);

            float* fb[2] = { fbL.data(), fbR.data() };
            path.read (fb, numChannels, n);
            for (int i = 0; i < n; ++i)
            {
                worstFeedback = std::max ({ worstFeedback, std::abs (fbL[(size_t) i]), numChannels == 2 ? std::abs (fbR[(size_t) i]) : 0.0f });
                left[pos + (size_t) i] = style (left[pos + (size_t) i] + fbL[(size_t) i], 0);
                peak = std::max (peak, std::abs (left[pos + (size_t) i]));
                if (right != nullptr)
                {
                    (*right)[pos + (size_t) i] = style ((*right)[pos + (size_t) i] + fbR[(size_t) i], 1);
                    peak = std::max (peak, std::abs ((*right)[pos + (size_t) i]));
                }
                if (keepFeedback)
                    feedbackOfChannel0.push_back (fbL[(size_t) i]);
            }
            const float* out[2] = { left.data() + pos, right != nullptr ? right->data() + pos : left.data() + pos };
            path.write (out, numChannels, n);
            pos += (size_t) n;
        }
        return peak;
    }
};

const Style kIdentity = [] (float x, int) { return x; };

/** Impulse response of the OPEN loop (style output -> fed-back signal), measured through the
    public interface: an impulse is written, zeros follow, and read() shows what comes back. */
std::vector<float> openLoopImpulseResponse (double sr, double freqHz, double amount, int length)
{
    FeedbackPath path;
    path.setParams (amount, freqHz);
    path.prepare (sr, 4096, 1);
    CHECK (path.isActive());

    const float probe = 0.25f; // inside the limiter's linear range
    std::vector<float> h ((size_t) length), fb (4096), in (4096);
    int pos = 0;
    while (pos < length)
    {
        const int n = std::min (path.maxChunk(), length - pos);
        float* out[1] = { fb.data() };
        path.read (out, 1, n);
        for (int i = 0; i < n; ++i)
        {
            h[(size_t) (pos + i)] = fb[(size_t) i] / probe;
            in[(size_t) i] = pos + i == 0 ? probe : 0.0f;
        }
        const float* w[1] = { in.data() };
        path.write (w, 1, n);
        pos += n;
    }
    return h;
}

/** Frequency of the largest value of |1 / (1 - G)| around f (grid of 0.02 %, +/-4 % unless
    told otherwise). */
double closedLoopPeakHz (const std::vector<float>& openLoop, double sr, double f, int gridPoints = 200)
{
    double best = 0.0, bestHz = 0.0;
    for (int k = -gridPoints; k <= gridPoints; ++k)
    {
        const double hz = f * (1.0 + 0.0002 * k);
        if (hz >= 0.5 * sr)
            break;
        const double mag = 1.0 / std::abs (1.0 - dtft (openLoop, hz, sr));
        if (mag > best)
        {
            best = mag;
            bestHz = hz;
        }
    }
    return bestHz;
}
} // namespace

//======================================================================================
TEST_CASE ("amount to loop gain, and the soft limiter")
{
    CHECK (FeedbackPath::loopGainFor (0.0) == 0.0);
    CHECK_NEAR (FeedbackPath::loopGainFor (1.0), 0.98, 1.0e-12);
    double last = -1.0;
    for (double a = 0.0; a <= 1.0001; a += 0.01)
    {
        CHECK_NEAR (FeedbackPath::loopGainFor (a), refLoopGain (a), 1.0e-12);
        CHECK (FeedbackPath::loopGainFor (a) > last);
        last = FeedbackPath::loopGainFor (a);
    }
    CHECK (FeedbackPath::loopGainFor (7.0) == FeedbackPath::loopGainFor (1.0));
    CHECK (FeedbackPath::loopGainFor (std::nan ("")) == 0.0);

    // limiter: documented curve, exactly linear below 0.5, never beyond 1, odd, monotonic, smooth
    double worst = 0.0, lastOut = -2.0, worstSlopeStep = 0.0, lastSlope = 0.0;
    for (int k = -40000; k <= 40000; ++k)
    {
        const float v = (float) (k * 1.0e-4);
        const float y = FeedbackPath::limit (v);
        worst = std::max (worst, std::abs ((double) y - refLimit (v)));
        CHECK (std::abs (y) <= 1.0f && y >= lastOut);
        if (std::abs (v) <= 0.5f)
            CHECK (y == v);
        CHECK (FeedbackPath::limit (-v) == -y);
        if (k > -40000)
        {
            const double slope = ((double) y - lastOut) / 1.0e-4;
            if (k > -39999)
                worstSlopeStep = std::max (worstSlopeStep, std::abs (slope - lastSlope));
            lastSlope = slope;
        }
        lastOut = y;
    }
    CHECK (worst < 1.0e-6);
    CHECK (worstSlopeStep < 2.0e-3); // no corner anywhere (float rounding of the difference quotient included)
    CHECK (FeedbackPath::limit (1.0e30f) == 1.0f && FeedbackPath::limit (-3.0f) == -1.0f);
    CHECK (FeedbackPath::limit (std::numeric_limits<float>::infinity()) == 1.0f);
}

TEST_CASE ("resonant frequency: within 1 % of freqHz, 30 Hz .. 8 kHz, at 48 / 96 / 384 kHz")
{
    // From the measured open-loop response G: the closed loop around a unity-gain style is
    // 1 / (1 - G). Checked for a gentle, a medium and the maximum amount.
    std::printf ("    rate      worst peak error   worst |G(f)| / g(amount) - 1   worst phase of G(f)\n");
    for (double sr : { 48000.0, 96000.0, 384000.0 })
    {
        double worstPeak = 0.0, worstGain = 0.0, worstPhase = 0.0;
        for (double f : { 30.0, 47.0, 100.0, 250.0, 440.0, 1000.0, 2345.0, 4000.0, 6000.0, 8000.0 })
            for (double amount : { 0.25, 0.6, 1.0 })
            {
                const int length = (int) (40.0 * sr / f) + 64; // the open loop has died out long before
                const auto h = openLoopImpulseResponse (sr, f, amount, length);
                const double peak = closedLoopPeakHz (h, sr, f);
                const Cx g = dtft (h, f, sr);

                worstPeak = std::max (worstPeak, std::abs (peak / f - 1.0));
                worstGain = std::max (worstGain, std::abs (std::abs (g) / refLoopGain (amount) - 1.0));
                worstPhase = std::max (worstPhase, std::abs (std::arg (g)));
                CHECK_MSG (std::abs (peak / f - 1.0) < 0.01, "peak at %.2f Hz for %.0f Hz (rate %.0f, amount %.2f)", peak, f, sr, amount);
            }
        std::printf ("    %6.0f    %.3f %%            %.2e                     %.2e rad\n", sr, 100.0 * worstPeak, worstGain, worstPhase);
        CHECK (worstGain < 2.0e-3);  // the amount means the same loop gain at every tuning
        CHECK (worstPhase < 2.0e-3); // exactly one period around the loop
    }
}

TEST_CASE ("resonant frequency above 8 kHz: exact from 2x up, limited by the interpolator at 1x")
{
    // The specification asks for 30 Hz .. 8 kHz. This documents the rest of the dial.
    std::printf ("    rate      freqHz   peak error   loop gain at freqHz / g(100 %%)\n");
    for (double sr : { 44100.0, 48000.0, 96000.0, 384000.0 })
        for (double f : { 10000.0, 12000.0, 14000.0, 16000.0, 18000.0, 20000.0 })
        {
            const auto h = openLoopImpulseResponse (sr, f, 1.0, 4096 + (int) (40.0 * sr / f));
            const double peak = closedLoopPeakHz (h, sr, f, 750), gain = std::abs (dtft (h, f, sr)) / refLoopGain (1.0);
            if (sr < 50000.0 || f == 20000.0)
                std::printf ("    %6.0f    %5.0f    %+6.2f %%     %.3f\n", sr, f, 100.0 * (peak / f - 1.0), gain);
            if (sr > 50000.0 || f <= 16000.0)
            {
                // full strength and in tune
                CHECK_NEAR (peak / f, 1.0, 0.002);
                CHECK_NEAR (gain, 1.0, 0.002);
            }
            else
            {
                // 18 and 20 kHz at 44.1 / 48 kHz: three samples or fewer around the loop. The
                // resonance is weaker and its (broad) peak is pulled down, but it is there.
                CHECK (gain > 0.35 && gain < 1.002);
                CHECK (peak / f > (sr < 48000.0 ? 0.9 : 0.98) && peak / f < 1.002);
            }
        }
}

TEST_CASE ("resonant frequency, measured directly on the ringing closed loop")
{
    std::printf ("    closed loop, impulse in, DTFT of what rings:");
    for (double sr : { 48000.0, 96000.0, 384000.0 })
        for (double f : { 30.0, 440.0, 8000.0 })
        {
            ClosedLoop loop;
            loop.style = kIdentity;
            loop.path.setParams (0.5, f);
            loop.path.prepare (sr, 8192, 1);

            std::vector<float> y ((size_t) (70.0 * sr / f), 0.0f); // 1.5 x T60 at 50 %
            y[0] = 0.05f;
            loop.process (y, nullptr, 0, y.size());

            // coarse grid, then a parabola through the top three points (in dB)
            double best = -1.0e9;
            int bestK = 0;
            auto level = [&] (int k) { return dB (std::abs (dtft (y, f * (1.0 + 0.001 * k), sr))); };
            for (int k = -20; k <= 20; ++k)
                if (level (k) > best)
                {
                    best = level (k);
                    bestK = k;
                }
            const double a = level (bestK - 1), b = level (bestK), c = level (bestK + 1);
            const double peak = f * (1.0 + 0.001 * (bestK + 0.5 * (a - c) / (a - 2.0 * b + c)));
            std::printf ("  %.0f Hz @ %.0fk: %+.3f %%", f, sr / 1000.0, 100.0 * (peak / f - 1.0));
            CHECK_MSG (std::abs (peak / f - 1.0) < 0.01, "peak at %.3f Hz for %.0f Hz at %.0f", peak, f, sr);
        }
    std::printf ("\n");
}

TEST_CASE ("stability margin: loop gain below 1 wherever the loop phase is 0, any tuning, any rate")
{
    // For a unity-gain style the loop is linear at small levels, and it is stable if |G| < 1 at
    // every frequency where G is real and positive (Nyquist). Scanned on the measured G at 100 %.
    std::printf ("    rate      largest |G| on a phase-0 crossing (at Hz, for freqHz)   largest |G| anywhere\n");
    for (double sr : { 22050.0, 44100.0, 48000.0, 96000.0, 384000.0 })
    {
        double worstCrossing = 0.0, worstAt = 0.0, worstFor = 0.0, worstAnywhere = 0.0;
        for (double f = 20.0; f <= 20000.0; f *= 1.37)
        {
            const double fEff = std::min (f, 0.48 * sr);
            const int length = (int) (40.0 * sr / fEff) + 64;
            const auto h = openLoopImpulseResponse (sr, f, 1.0, length);

            Cx previous = dtft (h, fEff * 0.02, sr);
            for (double hz = fEff * 0.02 * 1.01; hz < 0.4999 * sr; hz *= 1.01)
            {
                const Cx g = dtft (h, hz, sr);
                worstAnywhere = std::max (worstAnywhere, std::abs (g));
                // imaginary part changes sign while the real part is positive: a phase-0 crossing
                if (previous.imag() * g.imag() <= 0.0 && g.real() > 0.0 && std::max (std::abs (g), std::abs (previous)) > worstCrossing)
                {
                    worstCrossing = std::max (std::abs (g), std::abs (previous));
                    worstAt = hz;
                    worstFor = f;
                }
                previous = g;
            }
        }
        std::printf ("    %6.0f    %.4f  (at %.0f Hz, for %.0f Hz)                        %.4f\n", sr, worstCrossing, worstAt, worstFor, worstAnywhere);
        CHECK (worstCrossing < 0.995);
        CHECK (worstCrossing > 0.9); // and 100 % really is close to the edge
    }

    // The same statement without any theory: at 100 % around a unity-gain style an impulse dies
    // away, at every tuning and every rate (level 1.6 x T60 later, relative to the impulse).
    double worstTail = -300.0;
    for (double sr : { 22050.0, 44100.0, 48000.0, 96000.0, 384000.0 })
        for (double f = 20.0; f <= 20000.0; f *= 1.37)
        {
            ClosedLoop loop;
            loop.style = kIdentity;
            loop.path.setParams (1.0, f);
            loop.path.prepare (sr, 8192, 1);
            const double t60 = 1.075 * std::log (1000.0) / -std::log (0.98) / std::min (f, 0.45 * sr);
            std::vector<float> y ((size_t) (1.6 * t60 * sr) + 2048, 0.0f);
            y[0] = 0.25f;
            const float peak = loop.process (y, nullptr, 0, y.size());
            float tail = 0.0f;
            for (size_t n = y.size() - 1024; n < y.size(); ++n)
                tail = std::max (tail, std::abs (y[n]));
            CHECK (peak <= 0.2501f); // nothing ever exceeds the impulse itself
            worstTail = std::max (worstTail, dB (tail / 0.25));
        }
    std::printf ("    impulse response at 100 %%, all tunings and rates: at most %.1f dB left after 1.6 x T60\n", worstTail);
    CHECK (worstTail < -80.0);
}

TEST_CASE ("ring-out time versus amount")
{
    // T60 of the resonance itself: level of the freqHz component in successive windows of a
    // whole number of periods, straight-line fit of the decay in dB.
    //
    // Expected: the resonance loses a factor g (amount) per trip around the loop, and a trip
    // takes the loop's GROUP delay at freqHz. The delay line and the filters' phases add up to
    // exactly one period; the group delays of the two one-pole filters (corners at f / 4 and
    // 4 f, each r / (1 + r^2) / w with r = 1/4) add 2 * 0.2353 / (2 pi) = 7.49 % to that.
    const double sr = 96000.0;
    const double tripPeriods = 1.0 + 2.0 * (0.25 / (1.0 + 0.0625)) / kTwoPi;
    std::printf ("    amount   freq     T60 measured   T60 = %.4f * ln(1000) / (-ln g) periods   periods\n", tripPeriods);
    double lastT60 = 0.0;
    for (double amount : { 0.25, 0.5, 0.75, 1.0 })
        for (double f : { 60.0, 440.0, 3000.0 })
        {
            const double g = refLoopGain (amount);
            const double expected = tripPeriods * std::log (1000.0) / -std::log (g) / f;

            ClosedLoop loop;
            loop.style = kIdentity;
            loop.path.setParams (amount, f);
            loop.path.prepare (sr, 4096, 1);
            std::vector<float> y ((size_t) (1.3 * expected * sr) + 4096, 0.0f);
            y[0] = 0.1f;
            loop.process (y, nullptr, 0, y.size());

            // windows of 4 periods (a whole number of them, so that the harmonics of the
            // resonance do not leak into the measurement); fit between 15 % and 95 % of T60
            const size_t hop = (size_t) std::lround (4.0 * sr / f);
            double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
            int points = 0;
            for (size_t start = (size_t) (0.15 * expected * sr); start + hop < (size_t) (0.95 * expected * sr); start += hop)
            {
                const double t = (double) start / sr, level = dB (std::abs (dtft (y, f, sr, start, hop)));
                sx += t;
                sy += level;
                sxx += t * t;
                sxy += t * level;
                ++points;
            }
            const double slope = (points * sxy - sx * sy) / (points * sxx - sx * sx); // dB per second
            const double measured = -60.0 / slope;
            std::printf ("    %4.0f %%  %5.0f Hz   %8.4f s     %8.4f s                                  %6.1f\n",
                         100.0 * amount, f, measured, expected, expected * f);
            CHECK_NEAR (measured, expected, 0.03 * expected);
            if (f == 60.0)
            {
                CHECK (measured > 2.5 * lastT60); // each quarter of the control roughly triples it
                lastT60 = measured;
            }
        }
}

TEST_CASE ("bounded with any nonlinearity in the loop; the fed-back signal never exceeds 1.0")
{
    struct Named
    {
        const char* name;
        Style style;
        double outputBound; // for |input + feedback| <= 3
    };
    float memory[2] = { 0.0f, 0.0f };
    const Named styles[] = {
        { "identity", kIdentity, 3.0 },
        { "tanh", [] (float x, int) { return std::tanh (x); }, 1.0 },
        { "hard clip", [] (float x, int) { return std::min (1.0f, std::max (-1.0f, x)); }, 1.0 },
        { "foldback", [] (float x, int) { return std::abs (std::fmod (std::abs (4.0f * x - 1.0f), 4.0f) - 2.0f) - 1.0f; }, 1.0 },
        { "quantiser", [] (float x, int) { return std::round (x * 4.0f) / 4.0f; }, 3.0 },
        { "gain of 4", [] (float x, int) { return 4.0f * x; }, 12.0 },
        { "gain of -4", [] (float x, int) { return -4.0f * x; }, 12.0 },
        { "asymmetric x + x^2", [] (float x, int) { return x + x * x; }, 12.0 },
        { "dynamic: 4 x into a one-pole", [&memory] (float x, int ch) { return memory[ch] += 0.3f * (4.0f * x - memory[ch]); }, 12.0 },
    };

    std::printf ("    style                          peak out   max |fb|   after the input stops (level 2 s later)\n");
    for (const Named& s : styles)
        for (double sr : { 48000.0, 384000.0 })
        {
            memory[0] = memory[1] = 0.0f;
            ClosedLoop loop;
            loop.style = s.style;
            loop.numChannels = 2;
            loop.path.setParams (1.0, 250.0);
            loop.path.prepare (sr, 2048, 2);

            // 1 s of loud programme (tone on the resonance + noise + DC offset on one channel),
            // with the tuning and the amount jumping around, then 2 s of silence.
            const size_t active = (size_t) sr, total = (size_t) (3.0 * sr);
            std::vector<float> l (total, 0.0f), r (total, 0.0f);
            std::mt19937 rng (17);
            std::uniform_real_distribution<float> u (-1.0f, 1.0f);
            for (size_t n = 0; n < active; ++n)
            {
                l[n] = (float) std::sin (kTwoPi * 250.0 * (double) n / sr) + 0.5f * u (rng);
                r[n] = 0.7f * u (rng) + 0.6f;
            }

            float peak = 0.0f;
            const size_t step = (size_t) (sr / 100.0);
            std::uniform_real_distribution<double> uf (0.0, 1.0);
            for (size_t pos = 0; pos < total; pos += step)
            {
                if (pos < active && (pos / step) % 7 == 3)
                    loop.path.setParams (0.5 + 0.5 * uf (rng), 20.0 * std::pow (1000.0, uf (rng)));
                if (pos == active)
                    loop.path.setParams (1.0, 1000.0);
                peak = std::max (peak, loop.process (l, &r, pos, std::min (step, total - pos)));
            }

            bool finite = true;
            for (size_t n = 0; n < total; ++n)
                finite = finite && std::isfinite (l[n]) && std::isfinite (r[n]);
            float tail = 0.0f;
            for (size_t n = total - (size_t) (0.05 * sr); n < total; ++n)
                tail = std::max ({ tail, std::abs (l[n]), std::abs (r[n]) });

            std::printf ("    %-28s %3.0fk  %7.3f    %.6f   %s (%.2e)\n", s.name, sr / 1000.0, peak, loop.worstFeedback,
                         tail < 1.0e-3f ? "rings out" : "keeps howling, bounded", tail);
            CHECK (finite);
            CHECK (loop.worstFeedback <= 1.0f);
            CHECK_MSG (peak <= s.outputBound, "%s: peak %.3f", s.name, peak);
        }
}

TEST_CASE ("unity-gain styles ring out; a style with gain howls at a fixed level and does not latch up on DC")
{
    const double sr = 96000.0;

    // identity at 100 %, 440 Hz: silence 1.5 x T60 after the input stops
    {
        ClosedLoop loop;
        loop.style = kIdentity;
        loop.path.setParams (1.0, 440.0);
        loop.path.prepare (sr, 1024, 1);
        const double t60 = std::log (1000.0) / -std::log (0.98) / 440.0;
        std::vector<float> y ((size_t) ((0.2 + 1.5 * t60) * sr), 0.0f);
        for (size_t n = 0; n < (size_t) (0.2 * sr); ++n)
            y[n] = 0.02f * (float) std::sin (kTwoPi * 440.0 * (double) n / sr);
        const float peak = loop.process (y, nullptr, 0, y.size());
        std::printf ("    identity, 100 %%: a 0.02 tone on the resonance builds up to %.3f (1 / (1 - 0.98) = 50x would be 1.0), ", peak);
        float tail = 0.0f;
        for (size_t n = y.size() - 2000; n < y.size(); ++n)
            tail = std::max (tail, std::abs (y[n]));
        std::printf ("%.1f dB of that 1.5 x T60 later\n", dB (tail / peak));
        CHECK (peak > 0.3f && peak < 1.01f);
        CHECK (dB (tail / peak) < -80.0);
    }

    // gain of 4 with a DC offset at the input: a steady howl, no DC in the fed-back signal
    {
        ClosedLoop loop;
        loop.style = [] (float x, int) { return 4.0f * x; };
        loop.keepFeedback = true;
        loop.path.setParams (0.8, 440.0);
        loop.path.prepare (sr, 1024, 1);
        std::vector<float> y ((size_t) (2.0 * sr), 0.3f);
        y[0] = 0.31f;
        loop.process (y, nullptr, 0, y.size());

        const auto& fb = loop.feedbackOfChannel0;
        double mean = 0.0, peakFb = 0.0, rms = 0.0;
        for (size_t n = fb.size() / 2; n < fb.size(); ++n)
        {
            mean += fb[n];
            rms += (double) fb[n] * fb[n];
            peakFb = std::max (peakFb, (double) std::abs (fb[n]));
        }
        mean /= (double) (fb.size() / 2);
        rms = std::sqrt (rms / (double) (fb.size() / 2));
        // where does it howl? count the zero crossings of the last second
        int crossings = 0;
        for (size_t n = fb.size() - (size_t) sr + 1; n < fb.size(); ++n)
            crossings += (fb[n] > 0.0f) != (fb[n - 1] > 0.0f) ? 1 : 0;
        const double howlHz = 0.5 * crossings;
        std::printf ("    gain of 4 with DC at the input: the feedback howls with peak %.3f, RMS %.3f, mean %+.4f, at %.1f Hz (dial: 440)\n",
                     peakFb, rms, mean, howlHz);
        CHECK (peakFb <= 1.0 && rms > 0.3);  // a full-size oscillation
        CHECK (std::abs (mean) < 0.05);      // around zero: the limiter is not pinned to one rail
        // ... and it is the tuned resonance that howls. A saturated loop runs a little flat: its
        // square wave also has to carry harmonics, which the low-pass delays.
        CHECK (howlHz > 0.97 * 440.0 && howlHz < 1.005 * 440.0);
    }
}

TEST_CASE ("amount 0 contributes exactly nothing; the path empties itself and restarts from silence")
{
    const double sr = 96000.0;
    std::mt19937 rng (4);
    std::uniform_real_distribution<float> u (-1.0f, 1.0f);

    FeedbackPath path;
    path.prepare (sr, 512, 2);
    CHECK (! path.isActive());
    CHECK (path.maxChunk() == 512);

    std::vector<float> a (512), b (512), fa (512, 9.0f), fb (512, 9.0f);
    for (int block = 0; block < 50; ++block)
    {
        for (int i = 0; i < 512; ++i)
        {
            a[(size_t) i] = u (rng);
            b[(size_t) i] = u (rng);
        }
        if (block == 10)
            path.setParams (0.0, 5000.0); // moving the tuning alone does not wake it up
        float* out[2] = { fa.data(), fb.data() };
        path.read (out, 2, 512);
        for (int i = 0; i < 512; ++i)
            CHECK (fa[(size_t) i] == 0.0f && fb[(size_t) i] == 0.0f);
        const float* in[2] = { a.data(), b.data() };
        path.write (in, 2, 512);
        CHECK (! path.isActive());
    }

    // Switch it on with a loud signal, then back to 0: it fades out and reports inactive.
    ClosedLoop loop;
    loop.style = [] (float x, int) { return std::tanh (2.0f * x); };
    loop.keepFeedback = true;
    loop.path.prepare (sr, 512, 1);
    std::vector<float> x ((size_t) sr);
    for (auto& v : x)
        v = 0.5f * u (rng);
    loop.path.setParams (0.9, 300.0);
    CHECK (loop.path.isActive());
    loop.process (x, nullptr, 0, 24000);
    CHECK (loop.worstFeedback > 0.2f);

    loop.path.setParams (0.0, 300.0);
    size_t inactiveAfter = 0;
    for (size_t pos = 24000; pos < 48000; pos += 16)
    {
        loop.process (x, nullptr, pos, 16);
        if (inactiveAfter == 0 && ! loop.path.isActive())
            inactiveAfter = pos + 16 - 24000;
    }
    std::printf ("    inactive %.1f ms after the amount was set to 0 (20 ms ramp)\n", 1000.0 * (double) inactiveAfter / sr);
    CHECK (inactiveAfter > 0 && inactiveAfter < (size_t) (0.025 * sr));
    for (size_t n = 24000 + inactiveAfter; n < 48000; ++n)
        CHECK (loop.feedbackOfChannel0[n] == 0.0f);

    // the fade itself is smooth: no jump larger than a normal sample-to-sample step
    float worstStep = 0.0f, normalStep = 0.0f;
    for (size_t n = 12000; n < 24000; ++n)
        normalStep = std::max (normalStep, std::abs (loop.feedbackOfChannel0[n] - loop.feedbackOfChannel0[n - 1]));
    for (size_t n = 24000; n < 24000 + inactiveAfter + 16; ++n)
        worstStep = std::max (worstStep, std::abs (loop.feedbackOfChannel0[n] - loop.feedbackOfChannel0[n - 1]));
    CHECK (worstStep <= normalStep);

    // Silence in, amount back up: nothing stale comes out of the delay line.
    std::vector<float> silence (24000, 0.0f);
    loop.style = kIdentity;
    loop.path.setParams (1.0, 300.0);
    loop.feedbackOfChannel0.clear();
    loop.process (silence, nullptr, 0, silence.size());
    for (float v : loop.feedbackOfChannel0)
        CHECK (v == 0.0f);
    for (float v : silence)
        CHECK (v == 0.0f);
}

TEST_CASE ("maxChunk: about one period, and the result does not depend on how the stream is chunked")
{
    // steady state: floor (delay) - 1 with delay = one period minus the filters' share
    for (double sr : { 48000.0, 96000.0, 384000.0 })
        for (double f : { 20.0, 250.0, 3000.0, 20000.0 })
        {
            FeedbackPath path;
            path.setParams (0.5, f);
            path.prepare (sr, 1 << 20, 1);
            const int chunk = path.maxChunk();
            const double period = sr / f;
            CHECK (chunk >= 1);
            CHECK_MSG (chunk <= (int) period && chunk >= (int) (0.9 * period) - 3, "chunk %d for a period of %.1f", chunk, period);
        }
    {
        FeedbackPath path;
        path.setParams (1.0, 20.0);
        path.prepare (384000.0, 256, 2);
        CHECK (path.maxChunk() == 256); // never more than the engine's buffers hold
    }

    // Same input, same parameter changes at the same samples, three ways of chunking, with a
    // chaotic loop (gain 4 into a fold): any difference at all would be amplified without bound,
    // so the outputs must be identical bit for bit.
    const double sr = 96000.0;
    const size_t total = 96000;
    std::mt19937 rng (8);
    std::uniform_real_distribution<float> u (-0.5f, 0.5f);
    std::vector<float> x (total);
    for (auto& v : x)
        v = u (rng);

    std::vector<std::vector<float>> results;
    for (int mode = 0; mode < 3; ++mode)
    {
        ClosedLoop loop;
        loop.chunkMode = mode;
        loop.style = [] (float v, int) { return std::abs (std::fmod (std::abs (4.0f * v - 1.0f), 4.0f) - 2.0f) - 1.0f; };
        loop.path.prepare (sr, 4096, 1);
        loop.path.setParams (0.7, 180.0);
        std::vector<float> y = x;
        const size_t events[] = { 0, 5000, 5100, 30011, 47000, 60000, 60001, 80000, total };
        for (int e = 0; e + 1 < (int) std::size (events); ++e)
        {
            if (events[e] == 5000) loop.path.setParams (1.0, 2500.0);   // glide up
            if (events[e] == 5100) loop.path.setParams (1.0, 60.0);     // re-targeted mid-glide
            if (events[e] == 30011) loop.path.setParams (0.3, 9000.0);
            if (events[e] == 47000) loop.path.setParams (0.0, 9000.0);  // off ...
            if (events[e] == 60000) loop.path.setParams (0.9, 20000.0); // ... and on again, at the top
            if (events[e] == 60001) loop.path.setParams (0.9, 19000.0);
            if (events[e] == 80000) loop.path.setParams (0.9, 20.0);    // the longest glide there is
            loop.process (y, nullptr, events[e], events[e + 1] - events[e]);
        }
        results.push_back (y);
    }
    CHECK (std::memcmp (results[0].data(), results[1].data(), total * sizeof (float)) == 0);
    CHECK (std::memcmp (results[0].data(), results[2].data(), total * sizeof (float)) == 0);
    CHECK (std::memcmp (results[0].data(), x.data(), total * sizeof (float)) != 0);
}

TEST_CASE ("frequency sweeps and jumps move the delay smoothly")
{
    // Open loop: a steady 500 Hz tone is written, and the fed-back signal is watched while the
    // tuning is swept like an LFO would (new value every 64 samples) and then jumps. A click is
    // a step in the signal; a smooth glide only bends it. Measured as the largest second
    // difference, relative to that of the same tone at rest.
    const double sr = 96000.0;
    FeedbackPath path;
    path.setParams (0.6, 400.0);
    path.prepare (sr, 64, 1);

    const size_t total = (size_t) (2.0 * sr);
    std::vector<float> fbAll;
    std::vector<float> in (64), fb (64);
    size_t pos = 0;
    while (pos < total)
    {
        if (pos % 64 == 0 && pos >= (size_t) (0.5 * sr) && pos < (size_t) (1.5 * sr))
            path.setParams (0.6, 400.0 * std::pow (8.0, 0.5 - 0.5 * std::cos (kTwoPi * 3.0 * ((double) pos / sr - 0.5)))); // 400 Hz .. 3.2 kHz and back, 3 times per second
        if (pos == (size_t) (1.6 * sr)) path.setParams (0.6, 5000.0);
        if (pos == (size_t) (1.7 * sr)) path.setParams (0.6, 100.0);
        if (pos == (size_t) (1.8 * sr)) path.setParams (0.3, 1000.0);

        const int n = (int) std::min ((size_t) std::min (path.maxChunk(), 64 - (int) (pos % 64)), total - pos);
        float* out[1] = { fb.data() };
        path.read (out, 1, n);
        for (int i = 0; i < n; ++i)
        {
            fbAll.push_back (fb[(size_t) i]);
            in[(size_t) i] = 0.3f * (float) std::sin (kTwoPi * 500.0 * (double) (pos + (size_t) i) / sr);
        }
        const float* w[1] = { in.data() };
        path.write (w, 1, n);
        pos += (size_t) n;
    }

    auto worstSecondDifference = [&] (size_t from, size_t to)
    {
        double worst = 0.0;
        for (size_t n = from + 2; n < to; ++n)
            worst = std::max (worst, std::abs ((double) fbAll[n] - 2.0 * fbAll[n - 1] + fbAll[n - 2]));
        return worst;
    };
    const double atRest = worstSecondDifference ((size_t) (0.2 * sr), (size_t) (0.5 * sr));
    const double sweeping = worstSecondDifference ((size_t) (0.5 * sr), (size_t) (1.5 * sr));
    const double jumping = worstSecondDifference ((size_t) (1.5 * sr), total);
    std::printf ("    largest second difference of the fed-back tone: at rest %.2e, during the 3 Hz sweep %.2e, around the jumps %.2e"
                 "  (a click of 1 %% of the tone would be %.2e)\n", atRest, sweeping, jumping, 0.01 * 0.3 * 0.6);
    CHECK (atRest > 0.0);
    CHECK (sweeping < 2.0 * atRest);         // a sweep bends the tone, nothing more
    CHECK (jumping < 0.05 * 0.3 * 0.6);      // a jump of octaves in 5 ms is a chirp, but never a step
}

TEST_CASE ("after a glide the loop is tuned and normalised for the new settings")
{
    // Open loop again, but this time the path gets its settings while it is running.
    const double sr = 96000.0;
    FeedbackPath path;
    path.setParams (0.3, 150.0);
    path.prepare (sr, 512, 1);

    std::vector<float> zeros (512, 0.0f), fb (512);
    auto run = [&] (int samples, std::vector<float>* response)
    {
        int pos = 0;
        while (pos < samples)
        {
            const int n = std::min (path.maxChunk(), samples - pos);
            float* out[1] = { fb.data() };
            path.read (out, 1, n);
            path.read (out, 1, 0);                // a chunk of nothing changes nothing
            std::vector<float> in ((size_t) n, 0.0f);
            if (response != nullptr)
            {
                for (int i = 0; i < n; ++i)
                    (*response)[(size_t) (pos + i)] = fb[(size_t) i] / 0.25f;
                if (pos == 0)
                    in[0] = 0.25f;
            }
            const float* w[1] = { in.data() };
            path.write (w, 1, n);
            pos += n;
        }
    };

    run (2000, nullptr);
    path.setParams (0.3, 4000.0);  // glide up ...
    run (100, nullptr);
    path.setParams (0.9, 700.0);   // ... re-targeted on the way, with a new amount
    run ((int) (0.05 * sr), nullptr);

    std::vector<float> h ((size_t) (40.0 * sr / 700.0) + 64);
    run ((int) h.size(), &h);
    const Cx g = dtft (h, 700.0, sr);
    const double peak = closedLoopPeakHz (h, sr, 700.0);
    std::printf ("    after gliding to 700 Hz / 90 %%: |G| = %.6f (g = %.6f), phase %.1e rad, closed-loop peak at %.2f Hz\n",
                 std::abs (g), refLoopGain (0.9), std::arg (g), peak);
    CHECK_NEAR (std::abs (g), refLoopGain (0.9), 1.0e-5);
    CHECK_NEAR (std::arg (g), 0.0, 1.0e-5);
    CHECK_NEAR (peak, 700.0, 0.7);
    CHECK (path.maxChunk() == (int) (sr / 700.0) - 1); // 137 samples per period, floor - 1
}

TEST_CASE ("channels are independent; mono; non-finite input; every rate")
{
    // an impulse on the left only: the right feedback stays exactly silent
    {
        ClosedLoop loop;
        loop.style = kIdentity;
        loop.numChannels = 2;
        loop.path.setParams (1.0, 1000.0);
        loop.path.prepare (96000.0, 512, 2);
        std::vector<float> l (48000, 0.0f), r (48000, 0.0f);
        l[10] = 0.2f;
        loop.process (l, &r, 0, l.size());
        float rightPeak = 0.0f, leftEnergy = 0.0f;
        for (size_t n = 0; n < l.size(); ++n)
        {
            rightPeak = std::max (rightPeak, std::abs (r[n]));
            leftEnergy += l[n] * l[n];
        }
        CHECK (rightPeak == 0.0f);
        CHECK (leftEnergy > 0.0401f); // 0.04 is the impulse itself: the rest is the ringing

        // the mono path gives the same left channel
        ClosedLoop mono;
        mono.style = kIdentity;
        mono.path.setParams (1.0, 1000.0);
        mono.path.prepare (96000.0, 512, 1);
        std::vector<float> m (48000, 0.0f);
        m[10] = 0.2f;
        mono.process (m, nullptr, 0, m.size());
        CHECK (std::memcmp (m.data(), l.data(), m.size() * sizeof (float)) == 0);
    }

    // NaN and infinities written into the path do not stay in it
    {
        FeedbackPath path;
        path.setParams (1.0, 2000.0);
        path.prepare (48000.0, 256, 2);
        std::vector<float> l (256, 0.1f), r (256, -0.1f), fl (256), fr (256);
        l[3] = std::numeric_limits<float>::quiet_NaN();
        r[5] = std::numeric_limits<float>::infinity();
        l[7] = -std::numeric_limits<float>::infinity();
        l[9] = 1.0e30f;
        bool allFinite = true;
        float worst = 0.0f;
        for (int block = 0; block < 400; ++block)
        {
            int done = 0;
            while (done < 256)
            {
                const int n = std::min (path.maxChunk(), 256 - done);
                float* out[2] = { fl.data(), fr.data() };
                path.read (out, 2, n);
                for (int i = 0; i < n; ++i)
                {
                    allFinite = allFinite && std::isfinite (fl[(size_t) i]) && std::isfinite (fr[(size_t) i]);
                    worst = std::max ({ worst, std::abs (fl[(size_t) i]), std::abs (fr[(size_t) i]) });
                }
                const float* in[2] = { l.data() + done, r.data() + done };
                path.write (in, 2, n);
                done += n;
            }
            if (block == 0)
            {
                std::fill (l.begin(), l.end(), 0.0f);
                std::fill (r.begin(), r.end(), 0.0f);
            }
        }
        CHECK (allFinite);
        CHECK (worst <= 1.0f);
        CHECK (std::abs (fl[255]) < 1.0e-6f && std::abs (fr[255]) < 1.0e-6f); // open loop: it has drained
    }

    // garbage parameters and unusual rates: still tuned (or as high as the rate allows), bounded
    for (double sr : { 22050.0, 44100.0, 88200.0, 192000.0 })
    {
        ClosedLoop loop;
        loop.style = [] (float v, int) { return std::tanh (v); };
        loop.path.prepare (sr, 512, 1);
        loop.path.setParams (std::nan (""), std::nan (""));
        CHECK (! loop.path.isActive());
        loop.path.setParams (5.0, 1.0e9); // clamped to 100 %, 20 kHz (or what the rate can do)
        CHECK (loop.path.isActive());
        CHECK (loop.path.maxChunk() >= 1);
        std::vector<float> y ((size_t) sr, 0.0f);
        y[0] = 1.0f;
        const float peak = loop.process (y, nullptr, 0, y.size());
        CHECK (peak <= 1.0f && loop.worstFeedback <= 1.0f);
        loop.path.setParams (1.0, -4.0); // clamped to 20 Hz
        loop.process (y, nullptr, 0, y.size());
        CHECK (loop.path.maxChunk() == 512); // a period of 20 Hz is longer than the engine's buffers
    }
}

TFW_MAIN()
