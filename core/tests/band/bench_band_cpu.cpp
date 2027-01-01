// CPU cost of the three band-processing classes, in nanoseconds per sample per channel.
//
//   bench_band_cpu            prints a table (best of 7 runs of 2 s of audio each)
//
// Conditions: stereo, 512-sample blocks at the base rate, noise at -18 dBFS RMS. The last column
// converts the figure into percent of one core for SIX stereo bands in real time at a base rate
// of 48 kHz (BandDynamics and ToneStack run at the base rate; FeedbackPath at the oversampled
// rate given in its row).

#include "ejder/BandDynamics.h"
#include "ejder/FeedbackPath.h"
#include "ejder/ToneStack.h"

#include <chrono>
#include <cstdio>
#include <functional>
#include <random>

using namespace ejder;

namespace
{
constexpr int kBlock = 512;

std::vector<float> makeNoise (size_t n, unsigned seed)
{
    std::mt19937 rng (seed);
    std::normal_distribution<float> gauss (0.0f, 0.126f); // -18 dBFS RMS
    std::vector<float> x (n);
    for (auto& v : x)
        v = gauss (rng);
    return x;
}

/** Runs `body` (which processes `samples` stereo samples) several times; returns the best
    time in ns per sample per channel. */
double measure (size_t samples, const std::function<void()>& body)
{
    double best = 1.0e30;
    for (int run = 0; run < 7; ++run)
    {
        const auto t0 = std::chrono::steady_clock::now();
        body();
        const auto t1 = std::chrono::steady_clock::now();
        best = std::min (best, std::chrono::duration<double, std::nano> (t1 - t0).count() / (double) (2 * samples));
    }
    return best;
}

void report (const char* what, double nsPerSampleChannel, double ratePerBand)
{
    // six stereo bands: 12 channels
    const double percent = nsPerSampleChannel * 1.0e-9 * ratePerBand * 12.0 * 100.0;
    std::printf ("  %-58s %7.2f ns      %6.3f %%\n", what, nsPerSampleChannel, percent);
}
} // namespace

int main()
{
    const double baseRate = 48000.0;
    const size_t seconds = 2;
    const size_t total = (size_t) baseRate * seconds;
    const auto noiseL = makeNoise (total, 1), noiseR = makeNoise (total, 2);
    std::vector<float> l (total), r (total);

    std::printf ("\n  %-58s per sample    6 stereo bands\n", "");
    std::printf ("  %-58s per channel   at 48 kHz base rate\n", "BandDynamics (48 kHz, stereo, blocks of 512)");

    //----------------------------------------------------------------------------------
    auto dynamicsCase = [&] (const char* name, double amount, bool modulate)
    {
        BandDynamics d;
        d.setBandRange (120.0, 2000.0);
        d.setAmount (amount);
        d.prepare (baseRate, 2);
        const double ns = measure (total, [&]
        {
            l = noiseL;
            r = noiseR;
            for (size_t pos = 0; pos < total; pos += kBlock)
            {
                float* io[2] = { l.data() + pos, r.data() + pos };
                const int n = (int) std::min ((size_t) kBlock, total - pos);
                if (modulate)
                {
                    for (int k = 0; k < n; k += 32) // the modulation system's control rate
                    {
                        d.setAmount (amount * std::sin (kTwoPi * 2.0 * (double) (pos + (size_t) k) / baseRate));
                        float* sub[2] = { io[0] + k, io[1] + k };
                        d.process (sub, 2, std::min (32, n - k));
                    }
                }
                else
                {
                    d.process (io, 2, n);
                }
            }
        });
        report (name, ns, baseRate);
    };
    // the copy of the input is part of every measurement; measure it alone to subtract by eye
    {
        const double ns = measure (total, [&] { l = noiseL; r = noiseR; });
        report ("(copying the test signal, included in every row)", ns, baseRate);
    }
    dynamicsCase ("amount 0 (neutral, skipped)", 0.0, false);
    dynamicsCase ("compressing, amount +0.6", 0.6, false);
    dynamicsCase ("expanding, amount -0.6", -0.6, false);
    dynamicsCase ("amount modulated +/-1 (new value every 32 samples)", 1.0, true);

    //----------------------------------------------------------------------------------
    std::printf ("  ToneStack (48 kHz, stereo, blocks of 512)\n");
    auto toneCase = [&] (const char* name, double bass, double mid, double treble, double presence, bool modulate)
    {
        ToneStack t;
        t.setBandRange (120.0, 2000.0);
        t.setGains (bass, mid, treble, presence);
        t.prepare (baseRate, 2);
        const double ns = measure (total, [&]
        {
            l = noiseL;
            r = noiseR;
            for (size_t pos = 0; pos < total; pos += kBlock)
            {
                float* io[2] = { l.data() + pos, r.data() + pos };
                const int n = (int) std::min ((size_t) kBlock, total - pos);
                if (modulate)
                {
                    for (int k = 0; k < n; k += 32)
                    {
                        const double m = std::sin (kTwoPi * 2.0 * (double) (pos + (size_t) k) / baseRate);
                        t.setGains (bass * m, mid * m, treble * m, presence * m);
                        float* sub[2] = { io[0] + k, io[1] + k };
                        t.process (sub, 2, std::min (32, n - k));
                    }
                }
                else
                {
                    t.process (io, 2, n);
                }
            }
        });
        report (name, ns, baseRate);
    };
    toneCase ("flat (skipped)", 0.0, 0.0, 0.0, 0.0, false);
    toneCase ("one filter in use", 0.0, 4.0, 0.0, 0.0, false);
    toneCase ("all four filters in use", 6.0, -4.0, 3.0, 5.0, false);
    toneCase ("all four gains modulated (new values every 32 samples)", 12.0, 12.0, 12.0, 12.0, true);

    //----------------------------------------------------------------------------------
    std::printf ("  FeedbackPath (read + write around a pass-through style, stereo)\n");
    auto feedbackCase = [&] (const char* name, int oversampling, double freqHz, bool sweep)
    {
        const double rate = baseRate * oversampling;
        const size_t n = total * (size_t) oversampling;
        const int block = kBlock * oversampling;
        std::vector<float> xl (n), xr (n), fl ((size_t) block), fr ((size_t) block);
        for (size_t i = 0; i < n; ++i)
        {
            xl[i] = noiseL[i / (size_t) oversampling];
            xr[i] = noiseR[i / (size_t) oversampling];
        }
        std::vector<float> yl (n), yr (n);

        FeedbackPath path;
        path.setParams (0.7, freqHz);
        path.prepare (rate, block, 2);
        const double ns = measure (n, [&]
        {
            yl = xl;
            yr = xr;
            for (size_t pos = 0; pos < n; pos += (size_t) block)
            {
                if (sweep)
                    path.setParams (0.7, freqHz * std::pow (4.0, std::sin (kTwoPi * 0.5 * (double) pos / rate)));
                int done = 0;
                const int len = (int) std::min ((size_t) block, n - pos);
                while (done < len)
                {
                    const int c = std::min (path.maxChunk(), len - done);
                    float* fb[2] = { fl.data(), fr.data() };
                    path.read (fb, 2, c);
                    float* a = yl.data() + pos + (size_t) done;
                    float* b = yr.data() + pos + (size_t) done;
                    for (int i = 0; i < c; ++i) // the "style": input plus feedback, slightly attenuated
                    {
                        a[i] = 0.5f * (a[i] + fl[(size_t) i]);
                        b[i] = 0.5f * (b[i] + fr[(size_t) i]);
                    }
                    const float* out[2] = { a, b };
                    path.write (out, 2, c);
                    done += c;
                }
            }
        });
        report (name, ns, rate);
    };
    feedbackCase ("  96 kHz (2x), 250 Hz, at rest", 2, 250.0, false);
    feedbackCase ("  96 kHz (2x), 250 Hz, swept (new target every block)", 2, 250.0, true);
    feedbackCase ("  96 kHz (2x), 8 kHz, at rest (chunks of 11 samples)", 2, 8000.0, false);
    feedbackCase (" 384 kHz (8x), 250 Hz, at rest", 8, 250.0, false);
    feedbackCase (" 384 kHz (8x), 250 Hz, swept (new target every block)", 8, 250.0, true);
    feedbackCase (" 384 kHz (8x), 8 kHz, at rest (chunks of 47 samples)", 8, 8000.0, false);
    feedbackCase ("  48 kHz (1x), 16 kHz, at rest (chunks of 1 sample)", 1, 16000.0, false);

    std::printf ("\n");
    return 0;
}
