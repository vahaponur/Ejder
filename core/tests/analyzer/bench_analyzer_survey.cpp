// Measurement tool for the spectrum analyzer: prints the numbers that the calibration tests
// check, over a much denser grid, so that a change to the analysis can be judged at a glance.
//
//   bench_analyzer_survey            everything
//   bench_analyzer_survey sine       sine calibration (every resolution x sample rate)
//   bench_analyzer_survey noise      pink / white noise flatness and absolute level
//   bench_analyzer_survey alias      spurious lines of a full-scale sine (decimator rejection, leakage)

#include "ejder/Analyzer.h"
#include "ejder/Basics.h"
#include "ejder/FFT.h"

#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

using namespace ejder;

namespace
{
const double kRates[] = { 44100.0, 48000.0, 88200.0, 96000.0, 176400.0, 192000.0 };

/** Runs `seconds` of the signal produced by gen (sample index -> value) through a FIFO and the
    analyzer, in 512-sample blocks with one update() per 60 Hz frame, like the plugin does.
    onFrame is called after every update. */
template <typename Generator, typename FrameCallback>
void run (SpectrumAnalyzer& analyzer, AnalyzerFifo& fifo, double sampleRate, double seconds,
          std::int64_t& position, Generator&& gen, FrameCallback&& onFrame)
{
    const std::int64_t end = position + (std::int64_t) (seconds * sampleRate);
    const double frameSamples = sampleRate / 60.0;
    double nextFrame = (double) position + frameSamples;
    float block[512];

    while (position < end)
    {
        const int n = (int) std::min<std::int64_t> (512, end - position);
        for (int i = 0; i < n; ++i)
            block[i] = (float) gen (position + i);
        fifo.push (block, nullptr, n);
        position += n;

        while ((double) position >= nextFrame)
        {
            analyzer.update (fifo, 1.0 / 60.0);
            onFrame();
            nextFrame += frameSamples;
        }
    }
}

/** Gaussian noise with an exactly known spectrum, made in the frequency domain: unit-variance
    white (slope 0) or pink (density proportional to 1/f, slope -1). Periodic with 2^order samples. */
std::vector<float> makeNoise (int order, double slope, unsigned seed, double* densityAt1HzBin)
{
    const int n = 1 << order;
    FFTd fft (order);
    std::vector<std::complex<double>> spectrum ((size_t) n / 2 + 1);
    std::mt19937_64 rng (seed);
    std::normal_distribution<double> normal (0.0, 1.0);

    double power = 0.0;
    for (int k = 1; k < n / 2; ++k)
    {
        const double magnitude = std::pow ((double) k, 0.5 * slope);
        spectrum[(size_t) k] = magnitude * std::complex<double> (normal (rng), normal (rng));
        power += 2.0 * magnitude * magnitude * 2.0; // E|c|^2 = 2 magnitude^2, two-sided
    }

    std::vector<double> time ((size_t) n);
    fft.inverse (spectrum.data(), time.data());

    // normalise to unit variance; report the density of bin 1 (power per bin) for absolute checks
    const double variance = power / ((double) n * (double) n);
    const double scale = 1.0 / std::sqrt (variance);
    std::vector<float> out ((size_t) n);
    for (int i = 0; i < n; ++i)
        out[(size_t) i] = (float) (time[(size_t) i] * scale);

    if (densityAt1HzBin != nullptr)
        *densityAt1HzBin = 4.0 / power; // power of bin k (both signs) = this * k^slope
    return out;
}

void sineSurvey()
{
    std::printf ("\nSine calibration: reading of a full-scale sine at its own frequency, dB (neutral tilt)\n");
    std::printf ("  rate   res |  worst+   worst-  at Hz      | 20 Hz    40 Hz    100 Hz   1 kHz    10 kHz   0.45fs\n");

    for (double rate : kRates)
    {
        for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
        {
            SpectrumAnalyzer analyzer;
            AnalyzerFifo fifo;
            fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));
            analyzer.prepare (rate);
            AnalyzerSettings settings;
            settings.resolution = resolution;
            settings.speed = 4;
            analyzer.setSettings (settings);

            const double settle = 3.0 * SpectrumAnalyzer::longestWindowSeconds (resolution) + 0.4;
            double worstHigh = 0.0, worstLow = 0.0, worstFreq = 0.0;
            double spot[6] = {};
            const double spotFreqs[6] = { 20.0, 40.0, 100.0, 1000.0, 10000.0, 0.45 * rate };

            // irrational steps: the frequencies fall anywhere between bins and analysis points
            std::vector<double> freqs (spotFreqs, spotFreqs + 6);
            for (double f = 20.0; f < std::min (0.45 * rate, 30000.0); f *= 1.3797)
                freqs.push_back (f);

            for (size_t i = 0; i < freqs.size(); ++i)
            {
                const double f = std::min (freqs[i], 30000.0);
                analyzer.reset();
                fifo.clear();
                std::int64_t position = 0;
                const double w = kTwoPi * f / rate;
                run (analyzer, fifo, rate, settle, position,
                     [w] (std::int64_t n) { return std::sin (w * (double) n + 0.3); }, [] {});

                float db = 0.0f;
                analyzer.getSpectrumDb (&f, 1, &db);
                if (i < 6)
                    spot[i] = db;
                if (db > worstHigh) { worstHigh = db; worstFreq = f; }
                if (db < worstLow)  { worstLow = db;  worstFreq = f; }
            }

            std::printf ("  %6.0f  %d  | %+7.3f  %+7.3f  %8.1f   | %+6.3f   %+6.3f   %+6.3f   %+6.3f   %+6.3f   %+6.3f\n",
                         rate, resolution, worstHigh, worstLow, worstFreq, spot[0], spot[1], spot[2], spot[3], spot[4], spot[5]);
        }
    }
}

/** Gaussian white noise without a period (for long runs at high sample rates). */
struct WhiteNoise
{
    explicit WhiteNoise (unsigned seed) : rng (seed) {}
    double operator() (std::int64_t) { return normal (rng); }
    std::mt19937_64 rng;
    std::normal_distribution<double> normal { 0.0, 1.0 };
};

void noiseSurvey()
{
    std::printf ("\nNoise: time-averaged displayed level at default speed, deviation in dB from the power in a 1/n octave band,\n");
    std::printf ("  10*log10 (2 * density(f) * f * (2^(1/2n) - 2^(-1/2n))). Averages over the bands given, and the extremes of the\n");
    std::printf ("  1/12 octave samples from 40 Hz to 16 kHz after removing their mean (= flatness with the matching tilt).\n");
    std::printf ("  kind   rate   res |  20-40  40-80  80-250 250-1k  1k-4k  4k-16k |  mean   flatness: min    max\n");

    for (int kind = 0; kind < 2; ++kind)
    {
        for (double rate : { 44100.0, 48000.0, 96000.0, 192000.0 })
        {
            const double slope = kind == 0 ? -1.0 : 0.0;
            const int order = rate > 100000.0 ? 23 : 22;
            const int length = 1 << order;
            double binDensity = 0.0;
            std::vector<float> noise;
            if (kind == 0)
                noise = makeNoise (order, slope, 777u, &binDensity);
            WhiteNoise white (4242u);

            for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
            {
                SpectrumAnalyzer analyzer;
                AnalyzerFifo fifo;
                fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));
                analyzer.prepare (rate);
                AnalyzerSettings settings;
                settings.resolution = resolution;
                analyzer.setSettings (settings);

                std::vector<double> freqs;
                for (double f = 20.0; f <= 16000.0 * 1.0001; f *= std::pow (2.0, 1.0 / 12.0))
                    freqs.push_back (f);
                std::vector<float> db (freqs.size());
                std::vector<double> sum (freqs.size(), 0.0);
                int frames = 0;

                std::int64_t position = 0;
                const auto gen = [&] (std::int64_t n)
                {
                    return 0.1 * (kind == 0 ? (double) noise[(size_t) (n & (length - 1))] : white (n));
                };
                const double seconds = kind == 0 ? (double) length / rate : 90.0;
                run (analyzer, fifo, rate, 3.0, position, gen, [] {});
                run (analyzer, fifo, rate, seconds, position, gen, [&]
                {
                    analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
                    for (size_t i = 0; i < freqs.size(); ++i)
                        sum[i] += db[i];
                    ++frames;
                });

                const double n = SpectrumAnalyzer::bandsPerOctave (resolution);
                const double band = std::pow (2.0, 0.5 / n) - std::pow (2.0, -0.5 / n);
                const double binHz = rate / length;
                const double edges[7] = { 20.0, 40.0, 80.0, 250.0, 1000.0, 4000.0, 16000.0 * 1.001 };
                double bandSum[6] = {}, mean = 0.0, lo = 1e9, hi = -1e9;
                int bandCount[6] = {}, count = 0;
                std::vector<double> deviation (freqs.size());

                for (size_t i = 0; i < freqs.size(); ++i)
                {
                    // one-sided density per Hz: pink = (power of bin k) / binHz with k = f / binHz;
                    // white = variance / (rate / 2)
                    const double density = kind == 0 ? 0.01 * binDensity * std::pow (freqs[i] / binHz, slope) / binHz
                                                     : 0.01 / (0.5 * rate);
                    deviation[i] = sum[i] / frames - 10.0 * std::log10 (2.0 * density * freqs[i] * band);
                    for (int b = 0; b < 6; ++b)
                        if (freqs[i] >= edges[b] * 0.999 && freqs[i] < edges[b + 1])
                        {
                            bandSum[b] += deviation[i];
                            ++bandCount[b];
                        }
                    if (freqs[i] >= 39.9)
                    {
                        mean += deviation[i];
                        ++count;
                    }
                }
                mean /= count;
                for (size_t i = 0; i < freqs.size(); ++i)
                    if (freqs[i] >= 39.9)
                    {
                        lo = std::min (lo, deviation[i] - mean);
                        hi = std::max (hi, deviation[i] - mean);
                    }

                std::printf ("  %s %6.0f  %d  | ", kind == 0 ? "pink " : "white", rate, resolution);
                for (int b = 0; b < 6; ++b)
                    std::printf (" %+5.2f ", bandSum[b] / bandCount[b]);
                std::printf ("| %+5.2f           %+5.2f  %+5.2f\n", mean, lo, hi);
            }
        }
    }
}

void aliasSurvey()
{
    std::printf ("\nSpurious lines: highest reading more than one octave away from a full-scale sine, dB\n");
    std::printf ("  rate   res |  sine at 37 Hz   1 kHz    5.3 kHz   9.7 kHz   15 kHz   0.4 fs\n");

    for (double rate : { 44100.0, 48000.0, 96000.0, 192000.0 })
    {
        for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
        {
            SpectrumAnalyzer analyzer;
            AnalyzerFifo fifo;
            fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));
            analyzer.prepare (rate);
            AnalyzerSettings settings;
            settings.resolution = resolution;
            settings.speed = 4;
            analyzer.setSettings (settings);

            std::printf ("  %6.0f  %d  | ", rate, resolution);
            for (double f : { 37.0, 1000.0, 5300.0, 9700.0, 15000.0, 0.4 * rate })
            {
                analyzer.reset();
                fifo.clear();
                std::int64_t position = 0;
                const double w = kTwoPi * f / rate;
                run (analyzer, fifo, rate, 3.0 * SpectrumAnalyzer::longestWindowSeconds (resolution) + 1.0, position,
                     [w] (std::int64_t n) { return std::sin (w * (double) n); }, [] {});

                double worst = -200.0;
                for (double probe = 10.0; probe < analyzer.getMaxFrequencyHz(); probe *= 1.01)
                {
                    if (std::abs (std::log2 (probe / f)) < 1.0)
                        continue;
                    float db = 0.0f;
                    analyzer.getSpectrumDb (&probe, 1, &db);
                    worst = std::max (worst, (double) db);
                }
                std::printf ("    %7.1f", worst);
            }
            std::printf ("\n");
        }
    }
}
} // namespace

int main (int argc, char** argv)
{
    const char* what = argc > 1 ? argv[1] : "all";
    const bool all = std::strcmp (what, "all") == 0;

    if (all || std::strcmp (what, "sine") == 0)
        sineSurvey();
    if (all || std::strcmp (what, "noise") == 0)
        noiseSurvey();
    if (all || std::strcmp (what, "alias") == 0)
        aliasSurvey();
    return 0;
}
