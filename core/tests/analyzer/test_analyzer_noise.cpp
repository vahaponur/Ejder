// Noise calibration of the spectrum analyzer.
//
// The analyzer shows the power in a 1/n octave band, scaled so that a full-scale sine reads 0 dB.
// For noise with a (one-sided) power density D(f) per Hz that makes the expected reading
//
//     10 * log10 (2 * D(f) * f * (2^(1/2n) - 2^(-1/2n)))        [before tilt]
//
// which is what these tests compare against. The noise itself is made here with an exactly
// known density: pink in the frequency domain (random phases, magnitude ~ 1/sqrt(f), inverse
// FFT), white from a Gaussian generator. "Reading" always means what the user sees: the
// displayed spectrum with its ballistics at the default speed, averaged over a long time.
//
// Flatness with the matching tilt: pink noise has equal power per octave, so it is flat at the
// neutral tilt (4.5 dB/oct, the default); white noise rises 3.01 dB/oct and is flat at 1.5.

#include "tfw.h"

#include "ejder/Analyzer.h"
#include "ejder/FFT.h"

#include <cmath>
#include <complex>
#include <random>
#include <vector>

using namespace ejder;

namespace
{
/** Unit-variance Gaussian pink noise, periodic with 2^order samples. powerOfBin1 receives the
    power of the component at bin 1; bin k then has powerOfBin1 / k. */
std::vector<float> makePinkNoise (int order, unsigned seed, double& powerOfBin1)
{
    const int n = 1 << order;
    std::vector<std::complex<double>> spectrum ((size_t) n / 2 + 1);
    std::mt19937_64 rng (seed);
    std::normal_distribution<double> normal (0.0, 1.0);

    // A bin with coefficient c becomes a sinusoid of amplitude 2 |c| / n, i.e. of power 2 |c|^2 / n^2.
    double power = 0.0;
    for (int k = 1; k < n / 2; ++k)
    {
        const std::complex<double> c = std::complex<double> (normal (rng), normal (rng)) / std::sqrt ((double) k);
        spectrum[(size_t) k] = c;
        power += 2.0 * std::norm (c) / ((double) n * (double) n);
    }

    std::vector<double> time ((size_t) n);
    FFTd (order).inverse (spectrum.data(), time.data());

    std::vector<float> out ((size_t) n);
    const double scale = 1.0 / std::sqrt (power);
    for (int i = 0; i < n; ++i)
        out[(size_t) i] = (float) (time[(size_t) i] * scale);

    // expected power of bin k: 2 * E|c|^2 / n^2 = 4 / (k n^2), divided by the total
    powerOfBin1 = 4.0 / ((double) n * (double) n) / power;
    return out;
}

double bandFactor (int resolution)
{
    const double n = SpectrumAnalyzer::bandsPerOctave (resolution);
    return std::pow (2.0, 0.5 / n) - std::pow (2.0, -0.5 / n);
}

/** Frequencies from lo to hi in 1/6 octave steps. */
std::vector<double> sixthOctaves (double lo, double hi)
{
    std::vector<double> f;
    for (double x = lo; x <= hi * 1.0001; x *= std::pow (2.0, 1.0 / 6.0))
        f.push_back (x);
    return f;
}

/** Feeds `seconds` of gen() (after a 3 s lead-in) in 512-sample blocks with one update per
    60 Hz frame and returns the time average of the displayed dB values at freqs. */
template <typename Generator>
std::vector<double> averageReading (double rate, const AnalyzerSettings& settings, double seconds,
                                    const std::vector<double>& freqs, Generator&& gen)
{
    SpectrumAnalyzer analyzer;
    AnalyzerFifo fifo;
    fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));
    analyzer.prepare (rate);
    analyzer.setSettings (settings);

    std::vector<float> db (freqs.size());
    std::vector<double> sum (freqs.size(), 0.0);
    int frames = 0;

    const std::int64_t leadIn = (std::int64_t) (3.0 * rate), end = leadIn + (std::int64_t) (seconds * rate);
    const double frameSamples = rate / 60.0;
    double nextFrame = frameSamples;
    float block[512];

    for (std::int64_t position = 0; position < end;)
    {
        const int n = (int) std::min<std::int64_t> (512, end - position);
        for (int i = 0; i < n; ++i)
            block[i] = (float) gen (position + i);
        fifo.push (block, nullptr, n);
        position += n;

        for (; (double) position >= nextFrame; nextFrame += frameSamples)
        {
            analyzer.update (fifo, 1.0 / 60.0);
            if (position > leadIn)
            {
                analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
                for (size_t i = 0; i < freqs.size(); ++i)
                    sum[i] += db[i];
                ++frames;
            }
        }
    }

    for (auto& s : sum)
        s /= frames;
    return sum;
}

struct Spread
{
    double mean = 0.0, lowest = 0.0, highest = 0.0; // lowest / highest relative to the mean
};

Spread spreadOf (const std::vector<double>& values)
{
    Spread s;
    for (double v : values)
        s.mean += v / (double) values.size();
    for (double v : values)
    {
        s.lowest = std::min (s.lowest, v - s.mean);
        s.highest = std::max (s.highest, v - s.mean);
    }
    return s;
}
} // namespace

TEST_CASE ("pink noise reads flat within +/-1.5 dB from 40 Hz to 16 kHz at the default tilt, at its band power")
{
    const int order = 22; // 87 s at 48 kHz
    const int length = 1 << order;
    double powerOfBin1 = 0.0;
    const auto pink = makePinkNoise (order, 20261128u, powerOfBin1);
    const auto freqs = sixthOctaves (40.0, 16000.0);
    const double gain = 0.1; // -20 dBFS RMS

    for (double rate : { 44100.0, 48000.0 })
    {
        for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
        {
            AnalyzerSettings settings; // defaults: tilt 4.5, speed Medium
            settings.resolution = resolution;
            const auto reading = averageReading (rate, settings, (double) length / rate, freqs,
                                                 [&] (std::int64_t n) { return gain * pink[(size_t) (n & (length - 1))]; });

            const Spread s = spreadOf (reading);
            CHECK_MSG (s.lowest >= -1.5 && s.highest <= 1.5, "%.0f Hz, resolution %d: pink noise deviates %+.2f .. %+.2f dB from flat",
                       rate, resolution, s.lowest, s.highest);

            // Absolute level. The density at f is (power of bin f / binHz) / binHz, so the power in
            // the band f * bandFactor is gain^2 * powerOfBin1 * bandFactor at every frequency.
            const double expected = 10.0 * std::log10 (2.0 * gain * gain * powerOfBin1 * bandFactor (resolution));
            CHECK_MSG (std::abs (s.mean - expected) <= 1.0, "%.0f Hz, resolution %d: pink noise reads %.2f dB, its band power is %.2f dB",
                       rate, resolution, s.mean, expected);

            std::printf ("    %6.0f Hz, resolution %d: flat within %+.2f .. %+.2f dB; level %+.2f dB re band power\n",
                         rate, resolution, s.lowest, s.highest, s.mean - expected);
        }
    }
}

TEST_CASE ("white noise reads flat at tilt 1.5 and rises 3.01 dB per octave before tilt")
{
    const auto freqs = sixthOctaves (40.0, 16000.0);
    const double gain = 0.1, rate = 48000.0;

    for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
    {
        for (double tilt : { 1.5, kAnalyzerNeutralTiltDbPerOctave })
        {
            AnalyzerSettings settings;
            settings.resolution = resolution;
            settings.tiltDbPerOctave = tilt;

            std::mt19937_64 rng (99u + (unsigned) resolution);
            std::normal_distribution<double> normal (0.0, gain);
            const auto reading = averageReading (rate, settings, 90.0, freqs, [&] (std::int64_t) { return normal (rng); });

            if (tilt == 1.5)
            {
                const Spread s = spreadOf (reading);
                CHECK_MSG (s.lowest >= -1.5 && s.highest <= 1.5, "resolution %d: white noise at tilt 1.5 deviates %+.2f .. %+.2f dB from flat",
                           resolution, s.lowest, s.highest);
                std::printf ("    resolution %d, tilt 1.5: flat within %+.2f .. %+.2f dB\n", resolution, s.lowest, s.highest);
            }
            else
            {
                // least-squares line through reading over log2 (f); and the level at every point
                double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, worst = 0.0;
                for (size_t i = 0; i < freqs.size(); ++i)
                {
                    const double x = std::log2 (freqs[i]);
                    sx += x; sy += reading[i]; sxx += x * x; sxy += x * reading[i];

                    const double density = gain * gain / (0.5 * rate);
                    const double expected = 10.0 * std::log10 (2.0 * density * freqs[i] * bandFactor (resolution));
                    worst = std::abs (reading[i] - expected) > std::abs (worst) ? reading[i] - expected : worst;
                }
                const double count = (double) freqs.size();
                const double slope = (count * sxy - sx * sy) / (count * sxx - sx * sx);
                CHECK_MSG (std::abs (slope - 3.0103) <= 0.15, "resolution %d: white noise rises %.3f dB per octave", resolution, slope);
                CHECK_MSG (std::abs (worst) <= 1.5, "resolution %d: white noise is %+.2f dB off its band power somewhere", resolution, worst);
                std::printf ("    resolution %d, before tilt: slope %.3f dB/oct, worst deviation from the band power %+.2f dB\n",
                             resolution, slope, worst);
            }
        }
    }
}

// The same noise density must give the same picture at every sample rate: the window lengths
// are defined in seconds, not in samples.
TEST_CASE ("noise of a given density reads the same at 44.1, 96 and 192 kHz")
{
    const std::vector<double> freqs = sixthOctaves (63.0, 16000.0);
    const double density = 1.0e-6; // per Hz, one-sided
    std::vector<std::vector<double>> readings;

    for (double rate : { 44100.0, 96000.0, 192000.0 })
    {
        AnalyzerSettings settings;
        std::mt19937_64 rng (5u);
        std::normal_distribution<double> normal (0.0, std::sqrt (density * 0.5 * rate));
        readings.push_back (averageReading (rate, settings, 60.0, freqs, [&] (std::int64_t) { return normal (rng); }));
    }

    // averages over two octaves (12 points) keep the comparison free of statistical scatter
    for (size_t first = 0; first + 12 <= freqs.size(); first += 12)
    {
        double mean[3] = {};
        for (int r = 0; r < 3; ++r)
            for (size_t i = first; i < first + 12; ++i)
                mean[r] += readings[(size_t) r][i] / 12.0;

        CHECK_MSG (std::abs (mean[1] - mean[0]) <= 0.4 && std::abs (mean[2] - mean[0]) <= 0.4,
                   "from %.0f Hz: %.2f dB at 44.1 kHz, %.2f at 96 kHz, %.2f at 192 kHz", freqs[first], mean[0], mean[1], mean[2]);
        std::printf ("    two octaves from %5.0f Hz: %+.2f dB (96 kHz) and %+.2f dB (192 kHz) relative to 44.1 kHz\n",
                     freqs[first], mean[1] - mean[0], mean[2] - mean[0]);
    }
}

TEST_CASE ("the noise bandwidth is the 1/n octave band wherever the longest window can resolve it")
{
    for (double rate : { 44100.0, 48000.0, 192000.0 })
    {
        for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
        {
            SpectrumAnalyzer analyzer;
            AnalyzerSettings settings;
            settings.resolution = resolution;
            analyzer.setSettings (settings);
            analyzer.prepare (rate);

            double worst = 0.0, previous = 0.0;
            for (double f = 50.0; f <= 16000.0; f *= 1.0123)
            {
                const double b = analyzer.getNoiseBandwidthHz (f);
                worst = std::max (worst, std::abs (b / (f * bandFactor (resolution)) - 1.0));
                CHECK (b > previous); // grows with frequency
                previous = b;
            }
            CHECK_MSG (worst <= 0.005, "%.0f Hz, resolution %d: bandwidth is up to %.2f %% off the band", rate, resolution, 100.0 * worst);

            // Below that the window sets the limit: the band cannot shrink any further, so the
            // bandwidth is larger than the band, by less than 1 dB at 40 Hz ...
            const double at40 = 10.0 * std::log10 (analyzer.getNoiseBandwidthHz (40.0) / (40.0 * bandFactor (resolution)));
            CHECK_MSG (at40 >= 0.0 && at40 <= 1.0, "%.0f Hz, resolution %d: %.2f dB at 40 Hz", rate, resolution, at40);

            // ... and it stays near what a Hann window as long as the longest one resolves:
            // 1.5 bins of the window itself, about 1.8 with the narrowest band kernel on top.
            const double window = SpectrumAnalyzer::longestWindowSeconds (resolution) * (rate == 44100.0 ? 48000.0 / 44100.0 : 1.0);
            const double at12 = analyzer.getNoiseBandwidthHz (12.0) * window;
            CHECK_MSG (at12 >= 1.5 && at12 <= 2.0, "%.0f Hz, resolution %d: %.2f bins at 12 Hz", rate, resolution, at12);
        }
    }
}

// Where the bandwidth deviates from the band (below 40 Hz) the accessor must still tell the
// truth: white noise reads its density times that bandwidth.
TEST_CASE ("getNoiseBandwidthHz predicts the reading of white noise below 40 Hz too")
{
    const std::vector<double> freqs = { 12.0, 16.0, 20.0, 25.0, 31.5 };
    const double gain = 0.1, rate = 48000.0;

    for (int resolution : { 0, 2 })
    {
        AnalyzerSettings settings;
        settings.resolution = resolution;
        std::mt19937_64 rng (31u);
        std::normal_distribution<double> normal (0.0, gain);
        const auto reading = averageReading (rate, settings, 120.0, freqs, [&] (std::int64_t) { return normal (rng); });

        SpectrumAnalyzer analyzer;
        analyzer.setSettings (settings);
        analyzer.prepare (rate);

        for (size_t i = 0; i < freqs.size(); ++i)
        {
            const double expected = 10.0 * std::log10 (2.0 * gain * gain / (0.5 * rate) * analyzer.getNoiseBandwidthHz (freqs[i]));
            CHECK_MSG (std::abs (reading[i] - expected) <= 1.5, "resolution %d, %.1f Hz: reads %.2f dB, density x bandwidth is %.2f dB",
                       resolution, freqs[i], reading[i], expected);
        }
    }
}

TFW_MAIN()
