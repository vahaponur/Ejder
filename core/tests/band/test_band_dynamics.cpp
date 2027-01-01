#include "tfw.h"

#include "ejder/BandDynamics.h"

#include <atomic>
#include <limits>
#include <random>
#include <thread>

using namespace ejder;

namespace
{
//======================================================================================
// Independent references, written from the documentation in BandDynamics.h (not from its code).
//======================================================================================
double refKnee (double x)
{
    if (x <= -6.0) return 0.0;
    if (x >= 6.0) return x;
    return (x + 6.0) * (x + 6.0) / 24.0;
}

double refSlope (double a) { return a * (107.0 - 44.0 * a) / 72.0; }
double refThreshold (double a) { return -12.0 - 18.0 * a; }

double refStaticGainDb (double amount, double levelDb)
{
    if (amount >= 0.0)
    {
        const double s = refSlope (amount), t = refThreshold (amount);
        return s * refKnee (-12.0 - t) - s * refKnee (levelDb - t);
    }
    const double e = -amount, u = std::min (1.0, std::max (0.0, ((-60.0 + 36.0 * e) - levelDb) / 12.0));
    return -48.0 * e * u * u * (3.0 - 2.0 * u);
}

struct RefTiming
{
    double attack, release, hold;
};

RefTiming refTiming (double lo, double hi)
{
    const double fc = std::sqrt (lo * hi);
    return { std::min (0.025, std::max (0.0003, 0.020 * std::pow (49.0 / fc, 0.65))),
             std::min (0.250, std::max (0.030, 0.200 * std::pow (49.0 / fc, 0.3))),
             1.05 * std::max (1.0 / lo, 0.0125) };
}

double dB (double x) { return 20.0 * std::log10 (std::max (std::abs (x), 1.0e-30)); }

std::vector<float> sine (double freqHz, double levelDb, double sampleRate, int numSamples)
{
    std::vector<float> x ((size_t) numSamples);
    const double a = std::pow (10.0, levelDb / 20.0);
    for (int n = 0; n < numSamples; ++n)
        x[(size_t) n] = (float) (a * std::sin (kTwoPi * freqHz * n / sampleRate));
    return x;
}

std::vector<float> runMono (BandDynamics& d, const std::vector<float>& in, int block = 512)
{
    std::vector<float> out = in;
    for (size_t pos = 0; pos < out.size(); pos += (size_t) block)
    {
        float* io[1] = { out.data() + pos };
        d.process (io, 1, (int) std::min ((size_t) block, out.size() - pos));
    }
    return out;
}

/** Steady-state gain in dB of a sine: RMS out / RMS in over the last `tail` samples. */
double tailGainDb (const std::vector<float>& in, const std::vector<float>& out, int tail)
{
    double si = 0.0, so = 0.0;
    for (size_t n = in.size() - (size_t) tail; n < in.size(); ++n)
    {
        si += (double) in[n] * in[n];
        so += (double) out[n] * out[n];
    }
    return 10.0 * std::log10 (so / si);
}

double steadyGainDb (double amount, double levelDb, double lo = 2000.0, double hi = 6000.0, double sr = 48000.0)
{
    BandDynamics d;
    d.setBandRange (lo, hi);
    d.setAmount (amount);
    d.prepare (sr, 1); // keeps the settings, starts settled as after a long silence
    const auto in = sine (997.0, levelDb, sr, (int) (1.5 * sr));
    const auto out = runMono (d, in);
    return tailGainDb (in, out, (int) (0.25 * sr));
}

/** THD of a tone whose period is an integer number of samples: harmonics 2 .. 20 by direct DFT. */
double thdPercent (const std::vector<float>& y, size_t from, int period, int numPeriods)
{
    double h[21] = {};
    for (int k = 1; k <= 20; ++k)
    {
        // direct DFT at harmonic k; the phasor is advanced by rotation and restarted from an
        // exact value at the start of every period, so no error accumulates
        const double w = kTwoPi * k / period, c = std::cos (w), sn = std::sin (w);
        double re = 0.0, im = 0.0;
        for (int p = 0; p < numPeriods; ++p)
        {
            double pr = 1.0, pi = 0.0;
            const float* x = y.data() + from + (size_t) p * (size_t) period;
            for (int n = 0; n < period; ++n)
            {
                re += x[n] * pr;
                im += x[n] * pi;
                const double t = pr * c - pi * sn;
                pi = pr * sn + pi * c;
                pr = t;
            }
        }
        h[k] = re * re + im * im;
    }
    double sum = 0.0;
    for (int k = 2; k <= 20; ++k)
        sum += h[k];
    return 100.0 * std::sqrt (sum / h[1]);
}

/** Gain applied to a constant (DC) input, sample by sample: out / in is the gain exactly. */
std::vector<double> dcGainTrace (BandDynamics& d, const std::vector<float>& in, int block = 256)
{
    const auto out = runMono (d, in, block);
    std::vector<double> g (in.size());
    for (size_t n = 0; n < in.size(); ++n)
        g[n] = dB ((double) out[n] / (double) in[n]);
    return g;
}

/** Time constant of an exponential approach from three equally spaced samples of it. */
double fitTimeConstant (const std::vector<double>& g, size_t start, size_t spacing, double sr)
{
    const double y1 = g[start], y2 = g[start + spacing], y3 = g[start + 2 * spacing];
    return (double) spacing / sr / std::log ((y1 - y2) / (y2 - y3));
}

const double kBands[6][2] = { { 20.0, 120.0 }, { 120.0, 500.0 }, { 500.0, 2000.0 },
                              { 2000.0, 6000.0 }, { 6000.0, 12000.0 }, { 12000.0, 20000.0 } };
} // namespace

//======================================================================================
TEST_CASE ("static curve: documented formula, measured with steady tones")
{
    // 1. The exported curve is the documented one.
    double worstFormula = 0.0;
    for (double a = -1.0; a <= 1.0001; a += 0.01)
        for (double level = -100.0; level <= 30.0; level += 0.37)
            worstFormula = std::max (worstFormula, std::abs (BandDynamics::staticGainDb (a, level) - refStaticGainDb (a, level)));
    CHECK (worstFormula < 1.0e-9);
    for (double level : { -80.0, -30.0, -12.0, 0.0, 12.0 })
        CHECK (BandDynamics::staticGainDb (0.0, level) == 0.0);

    // 2. The processor realises it: steady 997 Hz tones, every amount, levels from -70 to +6 dBFS.
    double worst = 0.0;
    std::printf ("    measured steady-state gain in dB (rows: amount, columns: tone peak level)\n    amount ");
    const double levels[] = { -70.0, -60.0, -48.0, -36.0, -30.0, -24.0, -18.0, -12.0, -6.0, 0.0, 6.0 };
    for (double l : levels)
        std::printf ("%7.0f", l);
    std::printf ("\n");
    for (double a : { -1.0, -0.75, -0.5, -0.25, 0.25, 0.5, 0.75, 1.0 })
    {
        std::printf ("    %+5.2f  ", a);
        for (double l : levels)
        {
            const double g = steadyGainDb (a, l);
            std::printf ("%7.2f", g);
            worst = std::max (worst, std::abs (g - refStaticGainDb (a, l)));
        }
        std::printf ("\n");
    }
    std::printf ("    worst deviation from the documented curve: %.4f dB\n", worst);
    CHECK (worst < 0.02);
}

TEST_CASE ("compression: ratio 1.5:1 at 25 % to 8:1 at 100 %, falling threshold, pivot at -12 dBFS")
{
    // Ratio from two steady tones well above the knee: d (input level) / d (output level).
    std::printf ("    amount  ratio (measured)  threshold  make-up   gain at the pivot\n");
    double previousRatio = 1.0, previousThreshold = 0.0;
    for (double a : { 0.1, 0.25, 0.5, 0.75, 1.0 })
    {
        const double g0 = steadyGainDb (a, 0.0), g6 = steadyGainDb (a, 6.0);
        const double ratio = 6.0 / (6.0 + g6 - g0);
        const double pivot = steadyGainDb (a, -12.0);
        const double makeup = steadyGainDb (a, -80.0);
        // threshold: where the asymptote of the compressed branch meets the uncompressed line
        const double slope = 1.0 - 1.0 / ratio;
        const double threshold = 0.0 - (makeup - g0) / slope;
        std::printf ("    %4.0f %%   %6.3f:1        %7.2f   %6.2f    %+.4f\n", 100.0 * a, ratio, threshold, makeup, pivot);

        CHECK_NEAR (ratio, 1.0 / (1.0 - refSlope (a)), 0.02 * ratio);
        CHECK_NEAR (threshold, refThreshold (a), 0.1);
        CHECK_NEAR (pivot, 0.0, 0.02);
        CHECK (ratio > previousRatio && threshold < previousThreshold);
        CHECK (makeup > 0.0 && makeup < 15.76);
        previousRatio = ratio;
        previousThreshold = threshold;
    }
    CHECK_NEAR (1.0 / (1.0 - refSlope (0.25)), 1.5, 1.0e-12);
    CHECK_NEAR (1.0 / (1.0 - refSlope (1.0)), 8.0, 1.0e-12);

    // Soft knee: the measured curve has no corner. Its slope changes by less than 0.1 dB/dB
    // per dB of input anywhere (a hard knee at 8:1 would jump by 0.875).
    double worstBend = 0.0, last = 0.0, lastSlope = 0.0;
    for (int i = 0; i <= 60; ++i)
    {
        const double g = steadyGainDb (1.0, -48.0 + i);
        if (i >= 2)
            worstBend = std::max (worstBend, std::abs ((g - last) - lastSlope));
        lastSlope = g - last;
        last = g;
    }
    std::printf ("    largest change of slope per dB through the knee at 100 %%: %.3f dB/dB\n", worstBend);
    CHECK (worstBend < 0.1);
}

TEST_CASE ("expansion: rising threshold, steeper with amount, limited attenuation")
{
    std::printf ("    amount  threshold  full attenuation  steepest slope (dB/dB)\n");
    double previousThreshold = -100.0, previousSlope = 0.0;
    for (double e : { 0.25, 0.5, 0.75, 1.0 })
    {
        // sample the measured curve in 1 dB steps
        double threshold = -100.0, floorGain = 0.0, steepest = 0.0, last = 0.0;
        for (int l = 0; l >= -90; --l)
        {
            const double g = steadyGainDb (-e, (double) l);
            if (g < -0.05 && threshold < -99.0)
                threshold = l + 1.0; // last level that was still untouched
            if (l < 0)
                steepest = std::max (steepest, last - g);
            CHECK (g <= 1.0e-3 && g <= last + 1.0e-3); // never a boost, monotonic
            floorGain = g;
            last = g;
        }
        std::printf ("    %4.0f %%   %7.1f    %7.2f dB        %.2f\n", -100.0 * e, threshold, floorGain, steepest);
        CHECK_NEAR (threshold, -60.0 + 36.0 * e, 2.0);
        CHECK_NEAR (floorGain, -48.0 * e, 0.02);       // the limit, reached 12 dB below the threshold
        CHECK_NEAR (steepest, 6.0 * e, 0.15 * 6.0 * e);
        CHECK (threshold > previousThreshold && steepest > previousSlope);
        previousThreshold = threshold;
        previousSlope = steepest;
    }
    // a signal above the threshold is left completely alone
    CHECK_NEAR (steadyGainDb (-1.0, -20.0), 0.0, 1.0e-4);
    CHECK_NEAR (steadyGainDb (-0.5, -30.0), 0.0, 1.0e-4);
}

TEST_CASE ("gate hysteresis: closes 3 dB lower than it opens")
{
    // Constant input levels, so out / in is the gain. -30 dBFS lies in the middle of the
    // transition zone at -100 % (threshold -24 dBFS).
    const double sr = 48000.0;
    const float zone = (float) std::pow (10.0, -30.0 / 20.0);
    // Levels are joined by 20 ms raised-cosine fades: a hard step would make the inter-sample
    // peak estimate overshoot by half a dB, and the hysteresis would (correctly) remember that.
    std::vector<float> in (480, 0.0005f);
    auto append = [&] (float level, double seconds)
    {
        const float from = in.back();
        const int fade = 960, total = (int) (seconds * sr);
        for (int n = 0; n < total; ++n)
        {
            const double x = n < fade ? 0.5 - 0.5 * std::cos (kPi * (n + 1) / fade) : 1.0;
            in.push_back ((float) (from + (level - from) * x));
        }
    };
    append (zone, 1.0);      // reached from silence
    const size_t t1 = in.size();
    append (0.3f, 0.3);      // a loud note ...
    append (zone, 2.0);      // ... that falls back to the same level
    const size_t t2 = in.size();
    append (0.0005f, 2.0);   // down to the floor
    const size_t t3 = in.size();
    append (zone, 1.0);      // and up again

    BandDynamics d;
    d.setBandRange (500.0, 2000.0);
    d.setAmount (-1.0);
    d.prepare (sr, 1);
    const auto g = dcGainTrace (d, in);

    const double rising = g[t1 - 1], falling = g[t2 - 1], floorGain = g[t3 - 1], risingAgain = g.back();
    std::printf ("    -30 dBFS reached from below: %.2f dB;  from above: %.2f dB;  floor: %.2f dB;  from below again: %.2f dB\n",
                 rising, falling, floorGain, risingAgain);
    CHECK_NEAR (rising, refStaticGainDb (-1.0, -30.0), 0.02);         // -24 dB
    CHECK_NEAR (falling, refStaticGainDb (-1.0, -30.0 + 3.0), 0.02);  // as if it were 3 dB louder: -7.5 dB
    CHECK_NEAR (floorGain, -48.0, 0.02);
    CHECK_NEAR (risingAgain, rising, 0.02);
}

TEST_CASE ("no gain-modulation distortion on a 40 Hz sine: THD below 1 % at every setting")
{
    const double sr = 48000.0;
    const int period = 1200; // 40 Hz at 48 kHz
    double worstOverall = 0.0;
    std::printf ("    worst THD of a 40 Hz sine over amounts -100 .. +100 %% (step 10) and levels -54 .. +6 dBFS\n");
    const double ranges[][2] = { { 20.0, 120.0 }, { 20.0, 20000.0 }, { 20.0, 30.0 }, { 30.0, 500.0 }, { 40.0, 200.0 },
                                 { 120.0, 500.0 }, { 2000.0, 6000.0 }, { 12000.0, 20000.0 } };
    for (const auto& r : ranges)
    {
        double worst = 0.0, worstAmount = 0.0, worstLevel = 0.0;
        for (int ai = -10; ai <= 10; ++ai)
            for (double level : { -54.0, -45.0, -39.0, -33.0, -27.0, -21.0, -15.0, -9.0, -3.0, 6.0 })
            {
                BandDynamics d;
                d.setBandRange (r[0], r[1]);
                d.setAmount (0.1 * ai);
                d.prepare (sr, 1);
                const auto in = sine (40.0, level, sr, 2 * 48000);
                const auto out = runMono (d, in, 480);
                const double thd = thdPercent (out, 48000, period, 40);
                if (thd > worst)
                {
                    worst = thd;
                    worstAmount = 0.1 * ai;
                    worstLevel = level;
                }
            }
        std::printf ("    band %5.0f .. %5.0f Hz: %.2e %%  (at amount %+.1f, %.0f dBFS)\n", r[0], r[1], worst, worstAmount, worstLevel);
        CHECK_MSG (worst < 1.0, "THD %.3f %% in band %.0f..%.0f", worst, r[0], r[1]);
        worstOverall = std::max (worstOverall, worst);
    }
    CHECK (worstOverall < 0.01); // the design goal is far stricter than the 1 % of the specification

    // Is the measurement able to see the problem at all? The same static curve at 100 % on a
    // 0 dBFS 40 Hz sine, with detectors that have no hold:
    //   (a) none at all: the curve applied to every sample on its own;
    //   (b) the textbook peak follower with the attack and release of the lowest band
    //       (20 ms / 200 ms) and of a single full-range band (3.8 ms / 93 ms).
    {
        auto followerThd = [&] (double lo, double hi)
        {
            const RefTiming t = refTiming (lo, hi);
            const double ca = 1.0 - std::exp (-1.0 / (t.attack * sr)), cr = 1.0 - std::exp (-1.0 / (t.release * sr));
            std::vector<float> out (2 * 48000);
            double g = 0.0;
            for (size_t n = 0; n < out.size(); ++n)
            {
                const double x = std::sin (kTwoPi * 40.0 * (double) n / sr);
                const double target = refStaticGainDb (1.0, dB (x));
                g += (target < g ? ca : cr) * (target - g);
                out[n] = (float) (x * std::pow (10.0, g / 20.0));
            }
            return thdPercent (out, 48000, period, 40);
        };
        std::vector<float> instant (2 * 48000);
        for (size_t n = 0; n < instant.size(); ++n)
        {
            const double x = std::sin (kTwoPi * 40.0 * (double) n / sr);
            instant[n] = (float) (x * std::pow (10.0, refStaticGainDb (1.0, dB (x)) / 20.0));
        }
        const double thdInstant = thdPercent (instant, 48000, period, 40);
        const double thdLow = followerThd (20.0, 120.0), thdFull = followerThd (20.0, 20000.0);
        std::printf ("    for comparison, the same curve without the hold: sample-by-sample %.1f %%; peak follower with the timing"
                     " of band 20..120 Hz %.2f %%, of band 20..20000 Hz %.2f %%\n", thdInstant, thdLow, thdFull);
        CHECK (thdInstant > 10.0);
        CHECK (thdFull > 1.0);
    }

    // 44.1 kHz, and an asymmetric bass waveform (fundamental + second harmonic: positive and
    // negative peaks differ, so a detector that holds for only half a period would ripple).
    {
        const double sr2 = 44100.0;
        BandDynamics d;
        d.setBandRange (20.0, 120.0);
        d.setAmount (1.0);
        d.prepare (sr2, 1);
        std::vector<float> in (3 * 44100);
        for (size_t n = 0; n < in.size(); ++n)
            in[n] = (float) (0.4 * std::sin (kTwoPi * 40.0 * (double) n / sr2) + 0.2 * std::sin (kTwoPi * 80.0 * (double) n / sr2 + 0.9));
        const auto out = runMono (d, in, 441);
        // gain = out / in wherever the input is not near a zero crossing
        double lo = 1.0e9, hi = -1.0e9;
        for (size_t n = 2 * 44100; n < in.size(); ++n)
            if (std::abs (in[n]) > 0.1f)
            {
                const double g = dB ((double) out[n] / (double) in[n]);
                lo = std::min (lo, g);
                hi = std::max (hi, g);
            }
        std::printf ("    asymmetric 40 + 80 Hz waveform, 100 %%, 44.1 kHz: gain ripple %.2e dB peak to peak\n", hi - lo);
        CHECK (hi - lo < 0.01);
    }
}

TEST_CASE ("timing: attack, hold and release follow the band; low bands react more slowly")
{
    const double sr = 48000.0;
    std::printf ("    band (Hz)        attack ms (doc)   hold ms (doc)   release ms (doc: base, with q)   gate open ms (doc)\n");
    double lastAttack = 1.0, lastRelease = 1.0;
    for (const auto& band : kBands)
    {
        const RefTiming ref = refTiming (band[0], band[1]);
        const auto api = BandDynamics::timingFor (band[0], band[1]);
        CHECK_NEAR (api.attack, ref.attack, 1.0e-12);
        CHECK_NEAR (api.release, ref.release, 1.0e-12);
        CHECK_NEAR (api.hold, ref.hold, 1.0e-12);
        CHECK_NEAR (api.slowRelease, 4.0 * ref.release, 1.0e-12);
        CHECK_NEAR (api.open, ref.attack / 4.0, 1.0e-12);
        CHECK_NEAR (api.close, ref.release, 1.0e-12);

        // Compressor at 100 %: quiet DC, then a short loud burst (20 ms: the "sustain" measure
        // stays near 0, so the release is the fast one), then quiet again.
        const int burstAt = 4800, burstLen = 960, total = 48000;
        std::vector<float> in ((size_t) total, 0.003f); // -50 dBFS
        for (int n = burstAt; n < burstAt + burstLen; ++n)
            in[(size_t) n] = 0.5f;                      // -6 dBFS

        BandDynamics d;
        d.setBandRange (band[0], band[1]);
        d.setAmount (1.0);
        d.prepare (sr, 1);
        const auto g = dcGainTrace (d, in);

        // attack: exponential fit over the first samples of the burst
        const size_t aSpacing = (size_t) std::max (2.0, 0.3 * ref.attack * sr);
        const double attack = fitTimeConstant (g, (size_t) burstAt + 1, aSpacing, sr);

        // hold: how long after the burst the gain stays within 0.01 dB of where it was
        const size_t burstEnd = (size_t) (burstAt + burstLen);
        size_t n = burstEnd;
        while (n + 1 < g.size() && g[n + 1] <= g[n] + 1.0e-7)
            ++n; // the gain is still falling or flat: the detector is holding the burst
        const double hold = (double) (n - burstEnd) / sr;

        // release: the rate at which the gain approaches its target, 2 ms after the hold has
        // expired, against the documented rule. The burst and the hold have charged the
        // "sustained" measure q a little (time constant 2 * release), which slows the release:
        //     rate = (1 - q) / release + q / (4 * release)
        const size_t at = n + 96, span = 48;
        const double target = refStaticGainDb (1.0, dB (0.003));
        const double perSample = 1.0 - std::pow ((target - g[at + span]) / (target - g[at]), 1.0 / (double) span);
        const double release = 1.0 / (-std::log (1.0 - perSample) * sr);
        const double q = (1.0 - std::exp (-((double) burstLen / sr + hold) / (2.0 * ref.release)))
                         * std::exp (-(96.0 + 24.0) / sr / (8.0 * ref.release));
        const double expectedRelease = 1.0 / ((1.0 - q) / ref.release + q / (4.0 * ref.release));

        // Gate at -100 %: closed on silence, opened by a -20 dBFS step.
        BandDynamics gate;
        gate.setBandRange (band[0], band[1]);
        gate.setAmount (-1.0);
        gate.prepare (sr, 1);
        std::vector<float> gin (9600, 0.1f);
        const auto gg = dcGainTrace (gate, gin);
        CHECK_NEAR (gg[0], -48.0, 48.0 * 2.0 / (0.25 * ref.attack * sr) + 0.05); // starts closed
        const size_t oSpacing = (size_t) std::max (2.0, 0.3 * 0.25 * ref.attack * sr);
        const double open = fitTimeConstant (gg, 1, oSpacing, sr);

        std::printf ("    %5.0f .. %5.0f   %6.2f (%5.2f)    %6.2f (%5.2f)   %7.1f (%5.1f, %5.1f)            %6.3f (%5.3f)\n",
                     band[0], band[1], 1000.0 * attack, 1000.0 * ref.attack, 1000.0 * hold, 1000.0 * ref.hold,
                     1000.0 * release, 1000.0 * ref.release, 1000.0 * expectedRelease, 1000.0 * open, 250.0 * ref.attack);

        CHECK_NEAR (attack, ref.attack, 0.03 * ref.attack);
        CHECK (hold >= ref.hold - 1.0e-4 && hold <= ref.hold + 0.0012); // H .. H + two sub-blocks
        CHECK_NEAR (release, expectedRelease, 0.02 * expectedRelease);
        CHECK (release >= ref.release);
        CHECK_NEAR (open, 0.25 * ref.attack, 0.03 * 0.25 * ref.attack);
        CHECK (attack < lastAttack && release < lastRelease);
        lastAttack = attack;
        lastRelease = release;
    }
}

TEST_CASE ("timing is the same at every sample rate")
{
    // Attack, hold and gate opening of the 500 .. 2000 Hz band, measured as above at five rates.
    const RefTiming ref = refTiming (500.0, 2000.0);
    std::printf ("    rate      attack ms   hold ms   gate open ms     (documented: %.2f, %.2f, %.3f)\n",
                 1000.0 * ref.attack, 1000.0 * ref.hold, 250.0 * ref.attack);
    for (double sr : { 22050.0, 44100.0, 96000.0, 192000.0, 384000.0 })
    {
        const int burstAt = (int) (0.1 * sr), burstLen = (int) (0.02 * sr), total = (int) (0.5 * sr);
        std::vector<float> in ((size_t) total, 0.003f);
        for (int n = burstAt; n < burstAt + burstLen; ++n)
            in[(size_t) n] = 0.5f;

        BandDynamics d;
        d.setBandRange (500.0, 2000.0);
        d.setAmount (1.0);
        d.prepare (sr, 1);
        const auto g = dcGainTrace (d, in, 333);
        const double attack = fitTimeConstant (g, (size_t) burstAt + 1, (size_t) std::max (2.0, 0.3 * ref.attack * sr), sr);
        size_t n = (size_t) (burstAt + burstLen);
        while (n + 1 < g.size() && g[n + 1] <= g[n] + 1.0e-7)
            ++n;
        const double hold = (double) (n - (size_t) (burstAt + burstLen)) / sr;

        BandDynamics gate;
        gate.setBandRange (500.0, 2000.0);
        gate.setAmount (-1.0);
        gate.prepare (sr, 1);
        const auto gg = dcGainTrace (gate, std::vector<float> ((size_t) (0.1 * sr), 0.1f), 77);
        const double open = fitTimeConstant (gg, 1, (size_t) std::max (2.0, 0.3 * 0.25 * ref.attack * sr), sr);

        std::printf ("    %6.0f    %6.3f     %6.2f     %6.4f\n", sr, 1000.0 * attack, 1000.0 * hold, 1000.0 * open);
        CHECK_NEAR (attack, ref.attack, 0.03 * ref.attack);
        CHECK (hold >= ref.hold - 1.0e-4 && hold <= ref.hold + 0.0012);
        CHECK_NEAR (open, 0.25 * ref.attack, 0.05 * 0.25 * ref.attack);
    }
}

TEST_CASE ("program-dependent release: slow after sustained compression, fast after a transient")
{
    const double sr = 48000.0, lo = 500.0, hi = 2000.0;
    const RefTiming ref = refTiming (lo, hi);

    auto recoveryTime = [&] (double loudSeconds)
    {
        const int loud = (int) (loudSeconds * sr), total = loud + (int) (3.0 * sr);
        std::vector<float> in ((size_t) total, 0.003f);
        for (int n = 0; n < loud; ++n)
            in[(size_t) n] = 0.5f;
        BandDynamics d;
        d.setBandRange (lo, hi);
        d.setAmount (1.0);
        d.prepare (sr, 1);
        const auto g = dcGainTrace (d, in);
        const double from = g[(size_t) loud - 1], to = g.back();
        size_t n = (size_t) loud;
        while (n < g.size() && g[n] < from + 0.9 * (to - from))
            ++n;
        return (double) (n - (size_t) loud) / sr - ref.hold; // time for 90 % of the recovery, after the hold
    };

    const double afterTransient = recoveryTime (0.010), afterSustained = recoveryTime (3.0);
    std::printf ("    90 %% recovery after a 10 ms burst: %.0f ms (2.3 time constants of %.0f ms = %.0f ms);"
                 " after 3 s of compression: %.0f ms\n",
                 1000.0 * afterTransient, 1000.0 * ref.release, 2303.0 * ref.release, 1000.0 * afterSustained);
    CHECK (afterTransient > 2.303 * ref.release && afterTransient < 1.25 * 2.303 * ref.release);
    CHECK (afterSustained > 2.0 * afterTransient);
    CHECK (afterSustained < 4.0 * 2.303 * ref.release); // never slower than the slow release alone
}

TEST_CASE ("the gate does not chatter")
{
    const double sr = 48000.0;

    // 1. A steady tone anywhere in the transition zone gets a constant gain, down to the lowest
    //    frequency of the band (the gain of an instantaneous gate would swing by tens of dB
    //    twice per cycle).
    double worstRipple = 0.0;
    for (const auto& band : kBands)
        for (double level : { -26.0, -30.0, -34.0, -38.0 })
        {
            BandDynamics d;
            d.setBandRange (band[0], band[1]);
            d.setAmount (-1.0);
            d.prepare (sr, 1);
            const auto in = sine (band[0] * 1.003, level, sr, 96000);
            const auto out = runMono (d, in);
            double lo = 1.0e9, hi = -1.0e9;
            const float gate = 0.5f * (float) std::pow (10.0, level / 20.0);
            for (size_t n = 48000; n < in.size(); ++n)
                if (std::abs (in[n]) > gate)
                {
                    const double g = dB ((double) out[n] / (double) in[n]);
                    lo = std::min (lo, g);
                    hi = std::max (hi, g);
                }
            worstRipple = std::max (worstRipple, hi - lo);
            CHECK (lo < -1.0); // really inside the zone, not simply open
        }
    std::printf ("    gain ripple on steady tones inside the gate's transition zone: %.5f dB peak to peak\n", worstRipple);
    CHECK (worstRipple < 0.01);

    // 2. Noise hovering around the threshold (the classic chatter case): count how often the
    //    gain reverses direction by more than 3 dB, per second, and compare with a gate that
    //    applies the same static curve to every sample on its own.
    std::mt19937 rng (99);
    std::normal_distribution<float> gauss (0.0f, 1.0f);
    std::vector<float> noise (4 * 48000);
    const float rms = (float) std::pow (10.0, -40.0 / 20.0);
    for (auto& v : noise)
        v = rms * gauss (rng);

    auto reversalsPerSecond = [&] (const std::vector<double>& g)
    {
        int count = 0, direction = 0; // +1: last swing was upwards, -1: downwards
        double high = g[0], low = g[0];
        for (double v : g)
        {
            high = std::max (high, v);
            low = std::min (low, v);
            if (direction >= 0 && v < high - 3.0)
            {
                direction = -1;
                low = v;
                ++count;
            }
            else if (direction <= 0 && v > low + 3.0)
            {
                direction = 1;
                high = v;
                ++count;
            }
        }
        return count / ((double) g.size() / sr);
    };

    BandDynamics d;
    d.setBandRange (500.0, 2000.0);
    d.setAmount (-1.0);
    d.prepare (sr, 1);
    const auto out = runMono (d, noise);
    std::vector<double> gain, naive;
    for (size_t n = 48000; n < noise.size(); ++n)
        if (std::abs (noise[n]) > 1.0e-4f)
        {
            gain.push_back (dB ((double) out[n] / (double) noise[n]));
            naive.push_back (refStaticGainDb (-1.0, dB (noise[n])));
        }
    const double ours = reversalsPerSecond (gain), instant = reversalsPerSecond (naive);
    double fastestFall = 0.0;
    for (size_t n = 1; n < gain.size(); ++n)
        fastestFall = std::max (fastestFall, gain[n - 1] - gain[n]);
    std::printf ("    noise at the threshold: %.1f gain reversals of 3 dB per second (sample-by-sample gate: %.0f)\n", ours, instant);
    CHECK (ours < 12.0);
    CHECK (instant > 100.0 * std::max (ours, 1.0));
    // closing is slew-limited by the release: never faster than 48 dB per release time constant
    CHECK (fastestFall <= 48.0 / (refTiming (500.0, 2000.0).release * sr) * 1.5 + 1.0e-3);
}

TEST_CASE ("amount 0 is exactly neutral; returning to 0 becomes bit-exact again")
{
    std::mt19937 rng (5);
    std::uniform_real_distribution<float> u (-1.0f, 1.0f);
    std::vector<float> noise (96000);
    for (auto& v : noise)
        v = u (rng);

    BandDynamics d;
    d.prepare (48000.0, 2);
    CHECK (d.isNeutral());
    std::vector<float> l = noise, r = noise;
    float* io[2] = { l.data(), r.data() };
    d.process (io, 2, 20000);
    CHECK (std::memcmp (l.data(), noise.data(), 20000 * sizeof (float)) == 0);
    CHECK (d.getGainDb() == 0.0f);

    for (double away : { 1.0, -1.0 })
    {
        d.setBandRange (20.0, 120.0); // slowest release: the worst case for getting back
        d.setAmount (away);
        CHECK (! d.isNeutral());
        if (away < 0.0)
            for (auto& v : noise)
                v *= 0.01f; // quiet enough for the gate to act
        l = noise;
        r = noise;
        d.process (io, 2, 24000);
        CHECK (std::memcmp (l.data(), noise.data(), 24000 * sizeof (float)) != 0);

        d.setAmount (0.0);
        int samplesToNeutral = -1;
        for (int pos = 24000; pos < 96000; pos += 16)
        {
            float* p[2] = { l.data() + pos, r.data() + pos };
            d.process (p, 2, 16);
            if (samplesToNeutral < 0 && d.isNeutral())
                samplesToNeutral = pos + 16 - 24000;
        }
        std::printf ("    from %+.0f back to 0: exactly neutral after %.0f ms (20 ms ramp, then a 5 ms glide)\n",
                     away, samplesToNeutral / 48.0);
        CHECK (samplesToNeutral > 0 && samplesToNeutral < 9600);
        const size_t from = (size_t) (24000 + samplesToNeutral);
        CHECK (std::memcmp (l.data() + from, noise.data() + from, (l.size() - from) * sizeof (float)) == 0);
        CHECK (std::memcmp (r.data() + from, noise.data() + from, (r.size() - from) * sizeof (float)) == 0);
        CHECK (d.getGainDb() == 0.0f);

        // no step at the hand-over: the last processed samples were already within 2e-7 of unity gain
        for (size_t n = from - 16; n < from; ++n)
            if (std::abs (noise[n]) > 1.0e-4f)
                CHECK_NEAR ((double) l[n] / (double) noise[n], 1.0, 3.0e-7);
    }

    // garbage amounts are neutral or clamped, never non-finite
    d.setAmount (std::numeric_limits<double>::quiet_NaN());
    CHECK (d.isNeutral());
    CHECK_NEAR (BandDynamics::staticGainDb (7.0, 0.0), refStaticGainDb (1.0, 0.0), 1.0e-12);
    CHECK_NEAR (BandDynamics::staticGainDb (-7.0, -80.0), -48.0, 1.0e-12);
}

TEST_CASE ("stereo link, mono, and the published gain")
{
    const double sr = 48000.0;
    const auto loud = sine (997.0, -3.0, sr, 96000), quiet = sine (1301.0, -40.0, sr, 96000);

    BandDynamics d;
    d.setBandRange (500.0, 2000.0);
    d.setAmount (0.75);
    d.prepare (sr, 2);
    std::vector<float> l = loud, r = quiet;
    float* io[2] = { l.data(), r.data() };
    for (int pos = 0; pos < 96000; pos += 480)
    {
        float* p[2] = { io[0] + pos, io[1] + pos };
        d.process (p, 2, 480);
    }
    const double gl = tailGainDb (loud, l, 12000), gr = tailGainDb (quiet, r, 12000);
    std::printf ("    loud left / quiet right at 75 %%: gains %.3f / %.3f dB, meter %.3f dB\n", gl, gr, (double) d.getGainDb());
    CHECK_NEAR (gl, gr, 1.0e-3);                                  // one gain for both channels
    CHECK_NEAR (gl, refStaticGainDb (0.75, -3.0), 0.02);          // set by the louder one
    CHECK_NEAR ((double) d.getGainDb(), gl, 0.01);                // and that is what the meter shows
    CHECK (d.getGainDb() < 0.0f);

    // the quiet channel alone would have been lifted by the make-up instead
    CHECK (steadyGainDb (0.75, -40.0, 500.0, 2000.0) > 5.0);

    // mono processing = stereo processing of the same signal on both channels
    BandDynamics m, s;
    for (BandDynamics* x : { &m, &s })
    {
        x->setBandRange (120.0, 500.0);
        x->setAmount (-0.6);
    }
    m.prepare (sr, 1);
    s.prepare (sr, 2);
    std::vector<float> a = quiet, b = quiet, c = quiet;
    float* mio[1] = { a.data() };
    float* sio[2] = { b.data(), c.data() };
    m.process (mio, 1, 96000);
    s.process (sio, 2, 96000);
    CHECK (std::memcmp (a.data(), b.data(), a.size() * sizeof (float)) == 0);
    CHECK (std::memcmp (b.data(), c.data(), b.size() * sizeof (float)) == 0);
}

TEST_CASE ("the meter value can be read from another thread while audio runs")
{
    // getGainDb() is the one cross-thread entry point of this module. A UI thread polls it
    // while the audio thread processes (run under ThreadSanitizer to prove there is no race).
    BandDynamics d;
    d.setBandRange (120.0, 2000.0);
    d.setAmount (0.8);
    d.prepare (48000.0, 2);

    std::atomic<bool> running { true };
    std::atomic<int> reads { 0 };
    float lowest = 0.0f, highest = 0.0f;
    std::thread ui ([&]
    {
        while (running.load())
        {
            const float g = d.getGainDb();
            lowest = std::min (lowest, g);
            highest = std::max (highest, g);
            ++reads;
        }
    });

    const auto loud = sine (500.0, -3.0, 48000.0, 48000);
    std::vector<float> l = loud, r = loud;
    for (int pass = 0; pass < 20 || reads.load() < 100; ++pass)
        for (int pos = 0; pos < 48000; pos += 256)
        {
            if (pos % 4096 == 0)
                d.setAmount (pos % 8192 == 0 ? 0.8 : -0.5);
            float* io[2] = { l.data() + pos, r.data() + pos };
            d.process (io, 2, std::min (256, 48000 - pos));
        }
    running = false;
    ui.join();

    CHECK (reads.load() >= 100);
    CHECK (std::isfinite (lowest) && std::isfinite (highest));
    CHECK (lowest < -1.0f && lowest > -60.0f && highest < 16.0f);
}

TEST_CASE ("output does not depend on the block size")
{
    const int total = 150000;
    std::mt19937 rng (21);
    std::normal_distribution<float> gauss (0.0f, 0.2f);
    std::vector<float> l ((size_t) total), r ((size_t) total);
    for (int n = 0; n < total; ++n)
    {
        // bursts, so that attack, hold, release and the gate are all exercised
        const float env = (n / 9000) % 2 == 0 ? 1.0f : 0.004f;
        l[(size_t) n] = env * gauss (rng);
        r[(size_t) n] = env * gauss (rng);
    }

    const int events[] = { 0, 3000, 20011, 40000, 61234, 90000, 90100, 120000, total };
    auto apply = [] (BandDynamics& d, int pos)
    {
        if (pos == 3000) d.setAmount (0.8);
        if (pos == 20011) d.setBandRange (120.0, 500.0);
        if (pos == 40000) d.setAmount (-1.0);
        if (pos == 61234) d.setAmount (0.0);
        if (pos == 90000) d.setAmount (0.35);
        if (pos == 90100) d.setAmount (-0.2); // re-targeted in the middle of a ramp
        if (pos == 120000) d.setBandRange (6000.0, 20000.0);
    };

    auto run = [&] (int mode, std::vector<float>& outL, std::vector<float>& outR)
    {
        BandDynamics d;
        d.prepare (48000.0, 2);
        d.setBandRange (20.0, 20000.0);
        outL = l;
        outR = r;
        std::mt19937 blockRng (77);
        for (int e = 0; e + 1 < (int) std::size (events); ++e)
        {
            apply (d, events[e]);
            int pos = events[e];
            while (pos < events[e + 1])
            {
                int n = events[e + 1] - pos;
                if (mode == 1) n = std::min (n, 1 + (int) (blockRng() % (blockRng() % 4 == 0 ? 8192u : 97u)));
                if (mode == 2) n = 1;
                float* io[2] = { outL.data() + pos, outR.data() + pos };
                d.process (io, 2, n);
                pos += n;
            }
        }
    };

    std::vector<float> aL, aR, bL, bR, cL, cR;
    run (0, aL, aR);
    run (1, bL, bR);
    run (2, cL, cR);
    double worst = 0.0, peak = 0.0;
    for (int n = 0; n < total; ++n)
    {
        worst = std::max ({ worst, (double) std::abs (aL[(size_t) n] - bL[(size_t) n]), (double) std::abs (aR[(size_t) n] - bR[(size_t) n]),
                            (double) std::abs (aL[(size_t) n] - cL[(size_t) n]) });
        peak = std::max (peak, (double) std::abs (aL[(size_t) n]));
    }
    std::printf ("    big blocks vs random blocks of 1..8192 vs single samples: %.1f dB\n", dB (worst / peak));
    CHECK (worst <= 1.0e-5 * peak); // -100 dB
    CHECK (std::memcmp (aL.data(), l.data(), l.size() * sizeof (float)) != 0);
}

TEST_CASE ("changing the amount is smooth: no steps in the gain")
{
    // Constant input, so out / in is the gain. The amount is driven the way the modulation
    // system would do it (a new value every 32 samples, here a 6 Hz sweep over the full range),
    // followed by hard jumps between the extremes.
    const double sr = 48000.0;
    BandDynamics d;
    d.setBandRange (500.0, 2000.0);
    d.prepare (sr, 1);
    std::vector<float> in (96000, 0.01f); // -40 dBFS: lifted by the compressor, shut out by the gate
    std::vector<float> out = in;
    for (int pos = 0; pos < 96000; pos += 32)
    {
        if (pos < 48000)
            d.setAmount (std::sin (kTwoPi * 6.0 * pos / sr));
        else
            d.setAmount ((pos / 4800) % 3 == 0 ? 1.0 : ((pos / 4800) % 3 == 1 ? -1.0 : 0.0));
        float* io[1] = { out.data() + pos };
        d.process (io, 1, 32);
    }
    double worstStep = 0.0, lo = 0.0, hi = 0.0;
    for (size_t n = 1; n < in.size(); ++n)
    {
        const double g0 = dB ((double) out[n - 1] / (double) in[n - 1]), g1 = dB ((double) out[n] / (double) in[n]);
        worstStep = std::max (worstStep, std::abs (g1 - g0));
        lo = std::min (lo, g1);
        hi = std::max (hi, g1);
    }
    std::printf ("    gain moved between %.1f and %+.1f dB; largest change from one sample to the next: %.4f dB\n", lo, hi, worstStep);
    CHECK (hi - lo > 40.0);
    // The fastest move there is: a jump from fully gated to fully compressed, 42 dB up within
    // the 20 ms ramp, most of it while the gate's steep curve sweeps past the signal. Even
    // then the gain changes by about 2 % per sample: a quick fade, not a click.
    CHECK (worstStep < 0.3);
}

TEST_CASE ("high tones: the gain does not wander with the sampling phase")
{
    // A sample-peak detector reads a tone near fs / 4 anywhere between 0 and -3 dB depending on
    // where the samples fall, and the reading drifts slowly when the tone is slightly off.
    // The mid-point estimate keeps that small.
    const double sr = 48000.0;
    std::printf ("    gain wander at 100 %% compression over 2 s:");
    for (double f : { 5999.0, 8001.0, 11999.0, 12003.0, 15999.0 })
    {
        BandDynamics d;
        d.setBandRange (2000.0, 20000.0);
        d.setAmount (1.0);
        d.prepare (sr, 1);
        const auto in = sine (f, -6.0, sr, 3 * 48000);
        const auto out = runMono (d, in);
        // gain = sqrt (block power out / block power in) over blocks of 480 samples
        double lo = 1.0e9, hi = -1.0e9;
        for (size_t b = 48000; b + 480 <= in.size(); b += 480)
        {
            double pi = 0.0, po = 0.0;
            for (size_t n = b; n < b + 480; ++n)
            {
                pi += (double) in[n] * in[n];
                po += (double) out[n] * out[n];
            }
            const double g = 10.0 * std::log10 (po / pi);
            lo = std::min (lo, g);
            hi = std::max (hi, g);
        }
        std::printf ("  %.0f Hz %.2f dB", f, hi - lo);
        CHECK (hi - lo < 1.0); // 0.875 * 3 dB = 2.6 dB without the mid-point estimate
    }
    std::printf ("\n");
}

TEST_CASE ("non-finite and extreme input")
{
    BandDynamics d;
    d.setAmount (1.0);
    d.prepare (48000.0, 2);
    const int total = 8 * 48000;
    std::vector<float> l ((size_t) total, 0.1f), r ((size_t) total, 0.1f);
    l[100000] = std::numeric_limits<float>::quiet_NaN();
    r[101000] = std::numeric_limits<float>::infinity();
    l[102000] = -std::numeric_limits<float>::infinity();
    float* io[2] = { l.data(), r.data() };
    d.process (io, 2, 110000);
    CHECK (std::isfinite (d.getGainDb()));
    for (size_t n = 102004; n < 110000; ++n)
        CHECK (std::isfinite (l[n]) && std::isfinite (r[n]));
    // Non-finite samples are not levels: the gain did not move (steady value for -20 dBFS).
    CHECK_NEAR (dB (l[99999] / 0.1), refStaticGainDb (1.0, -20.0), 0.01);
    CHECK_NEAR (dB (l[109999] / 0.1), refStaticGainDb (1.0, -20.0), 0.01);

    // An absurd but finite sample counts as +60 dBFS: a deep dip, then a normal (slow, because
    // the -20 dBFS signal is under sustained compression) recovery.
    l[110000] = 1.0e30f;
    float* io2[2] = { l.data() + 110000, r.data() + 110000 };
    d.process (io2, 2, total - 110000);
    const double dip = dB (l[110960] / 0.1);
    CHECK (dip < -55.0 && dip > refStaticGainDb (1.0, 60.0) - 0.5);
    for (size_t n = 110001; n < l.size(); ++n)
        CHECK (std::isfinite (l[n]) && std::isfinite (r[n]));
    CHECK_NEAR (dB (l[(size_t) total - 1] / 0.1), refStaticGainDb (1.0, -20.0), 0.05);

    // every sample rate the engine may run at, garbage band ranges
    for (double sr : { 22050.0, 44100.0, 96000.0, 192000.0, 384000.0 })
    {
        BandDynamics x;
        x.prepare (sr, 1);
        x.setBandRange (std::numeric_limits<double>::quiet_NaN(), -3.0);
        x.setAmount (0.5);
        x.setBandRange (1.0e9, 5.0);
        const auto in = sine (1000.0, -6.0, sr, (int) sr);
        const auto out = runMono (x, in, 8192);
        CHECK_NEAR (tailGainDb (in, out, (int) (0.1 * sr)), refStaticGainDb (0.5, -6.0), 0.05);
    }
}

TFW_MAIN()
