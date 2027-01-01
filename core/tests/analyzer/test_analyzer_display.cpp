// The picture itself: frequency resolution, smooth interpolation between analysis points, and
// robustness (sample-rate changes, resolution changes, irregular calls, bad input, stalls).

#include "tfw.h"

#include "ejder/Analyzer.h"

#include <cmath>
#include <limits>
#include <random>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kTwoPi = 6.283185307179586;

struct Rig
{
    explicit Rig (double sampleRate, int resolution = 2, int speed = 4) : rate (sampleRate)
    {
        fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));
        analyzer.prepare (rate);
        settings.resolution = resolution;
        settings.speed = speed;
        analyzer.setSettings (settings);
    }

    /** Pushes `seconds` of gen (sample index) in 512-sample blocks, one update() per 60 Hz frame. */
    template <typename Generator>
    void run (double seconds, Generator&& gen)
    {
        const std::int64_t end = position + (std::int64_t) (seconds * rate);
        const double frameSamples = rate / 60.0;
        double nextFrame = (double) position + frameSamples;
        float block[512];

        while (position < end)
        {
            const int n = (int) std::min<std::int64_t> (512, end - position);
            for (int i = 0; i < n; ++i)
                block[i] = (float) gen (position + i);
            fifo.push (block, nullptr, n);
            position += n;

            for (; (double) position >= nextFrame; nextFrame += frameSamples)
                analyzer.update (fifo, 1.0 / 60.0);
        }
    }

    auto tones (std::vector<double> freqs, double amplitude) const
    {
        return [freqs = std::move (freqs), amplitude, r = rate] (std::int64_t n)
        {
            double s = 0.0;
            for (double f : freqs)
                s += amplitude * std::sin (kTwoPi * f / r * (double) n + f);
            return s;
        };
    }

    double at (double freqHz) const
    {
        float db = 0.0f;
        analyzer.getSpectrumDb (&freqHz, 1, &db);
        return db;
    }

    /** Lowest reading between two frequencies (fine search). */
    double lowestBetween (double f1, double f2) const
    {
        double lowest = 1.0e9;
        for (int i = 0; i <= 200; ++i)
            lowest = std::min (lowest, at (f1 * std::pow (f2 / f1, i / 200.0)));
        return lowest;
    }

    SpectrumAnalyzer analyzer;
    AnalyzerFifo fifo;
    AnalyzerSettings settings;
    double rate;
    std::int64_t position = 0;
};

/** Frequencies from lo to hi with `perOctave` points per octave. */
std::vector<double> logGrid (double lo, double hi, double perOctave)
{
    std::vector<double> f;
    const int count = (int) std::floor (std::log2 (hi / lo) * perOctave);
    for (int i = 0; i <= count; ++i)
        f.push_back (lo * std::pow (2.0, (double) i / perOctave));
    return f;
}

double largestStep (const SpectrumAnalyzer& analyzer, const std::vector<double>& freqs)
{
    std::vector<float> db (freqs.size());
    analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
    double largest = 0.0;
    for (size_t i = 1; i < db.size(); ++i)
        largest = std::max (largest, std::abs ((double) db[i] - db[i - 1]));
    return largest;
}

double largestSecondDifference (const SpectrumAnalyzer& analyzer, const std::vector<double>& freqs)
{
    std::vector<float> db (freqs.size());
    analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
    double largest = 0.0;
    for (size_t i = 1; i + 1 < db.size(); ++i)
        largest = std::max (largest, std::abs ((double) db[i - 1] - 2.0 * db[i] + db[i + 1]));
    return largest;
}
} // namespace

TEST_CASE ("two tones a semitone apart are resolved at Maximum resolution, merged at Low")
{
    const double semitone = std::pow (2.0, 1.0 / 12.0);

    for (double rate : { 44100.0, 96000.0 })
    {
        for (double f1 : { 60.0, 1000.0, 9000.0 })
        {
            const double f2 = f1 * semitone, each = 20.0 * std::log10 (0.5);

            Rig sharp (rate, 3);
            sharp.run (6.0, sharp.tones ({ f1, f2 }, 0.5));
            const double dip = sharp.lowestBetween (f1, f2);
            CHECK_NEAR (sharp.at (f1), each, 0.5);
            CHECK_NEAR (sharp.at (f2), each, 0.5);
            CHECK_MSG (dip <= each - 6.0, "%.0f Hz: %.0f and %.0f Hz read %.2f and %.2f dB, lowest point between them %.2f dB",
                       rate, f1, f2, sharp.at (f1), sharp.at (f2), dip);

            Rig coarse (rate, 0);
            coarse.run (3.0, coarse.tones ({ f1, f2 }, 0.5));
            const double valley = coarse.lowestBetween (f1, f2);
            CHECK_MSG (valley >= std::max (coarse.at (f1), coarse.at (f2)) - 1.0, "Low resolution: valley %.2f dB between %.2f and %.2f dB",
                       valley, coarse.at (f1), coarse.at (f2));
            // One band holds both tones: their powers add. (Not at 60 Hz: there the two beat
            // more slowly than the window of the Low setting is long, so the level really swings.)
            if (f1 >= 1000.0)
                CHECK_NEAR (coarse.at (std::sqrt (f1 * f2)), each + 10.0 * std::log10 (2.0), 0.5);

            std::printf ("    %6.0f Hz, %5.0f + %5.0f Hz: Maximum shows %.2f / %.2f dB with a %.1f dB dip, Low one hump of %.2f dB\n",
                         rate, f1, f2, sharp.at (f1), sharp.at (f2), each - dip, coarse.at (std::sqrt (f1 * f2)));
        }
    }
}

// Sampling a smooth curve twice as densely halves the largest step between neighbouring samples
// and divides the largest second difference by 4 (it shrinks with the square of the spacing).
// Stair-steps (holding each analysis point's value) would leave both unchanged; kinks (straight
// lines between analysis points) would only halve the second difference.
TEST_CASE ("interpolation between analysis points is smooth: no stair-steps, no kinks")
{
    for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
    {
        Rig rig (48000.0, resolution, 2);
        std::mt19937_64 rng (17u);
        std::normal_distribution<double> normal (0.0, 0.05);
        const auto tones = rig.tones ({ 97.0, 1234.0, 7777.0 }, 0.2);
        rig.run (4.0, [&] (std::int64_t n) { return tones (n) + normal (rng); });

        // the analysis points are 1/24 to 1/96 octave apart: 16 and 32 samples per 1/96 octave
        const auto coarseGrid = logGrid (20.0, 20000.0, 96.0 * 16.0), fineGrid = logGrid (20.0, 20000.0, 96.0 * 32.0);
        const double coarse = largestSecondDifference (rig.analyzer, coarseGrid);
        const double fine = largestSecondDifference (rig.analyzer, fineGrid);
        CHECK_MSG (coarse / fine >= 3.5 && coarse / fine <= 4.5, "resolution %d: second differences %.5f and %.5f dB (ratio %.2f)",
                   resolution, coarse, fine, coarse / fine);

        const double coarseStep = largestStep (rig.analyzer, coarseGrid), fineStep = largestStep (rig.analyzer, fineGrid);
        CHECK_MSG (coarseStep / fineStep >= 1.9 && coarseStep / fineStep <= 2.1, "resolution %d: steps %.4f and %.4f dB (ratio %.2f)",
                   resolution, coarseStep, fineStep, coarseStep / fineStep);

        std::printf ("    resolution %d, samples 1/1536 -> 1/3072 octave apart: largest step %.4f -> %.4f dB (x%.2f), "
                     "largest second difference %.5f -> %.5f dB (x%.2f)\n",
                     resolution, coarseStep, fineStep, fineStep / coarseStep, coarse, fine, fine / coarse);
    }
}

TEST_CASE ("the peak of a tone is a smooth single hump centred on its frequency")
{
    for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
    {
        Rig rig (48000.0, resolution);
        const double f0 = 2718.28; // on no grid of any kind
        rig.run (4.0, rig.tones ({ f0 }, 1.0));

        // within +/- one band width: rising monotonically up to f0, falling monotonically after it
        const double halfSpan = 1.0 / SpectrumAnalyzer::bandsPerOctave (resolution);
        int wrongDirection = 0;
        double highest = -1.0e9, highestAt = 0.0, previous = rig.at (f0 * std::pow (2.0, -halfSpan));
        for (int i = -399; i <= 400; ++i)
        {
            const double f = f0 * std::pow (2.0, halfSpan * i / 400.0);
            const double v = rig.at (f);
            wrongDirection += (f <= f0 ? v < previous - 1.0e-4 : v > previous + 1.0e-4) ? 1 : 0;
            if (v > highest) { highest = v; highestAt = f; }
            previous = v;
        }

        CHECK_MSG (wrongDirection == 0, "resolution %d: %d samples against the slope of the hump", resolution, wrongDirection);
        CHECK_NEAR (highest, 0.0, 0.1);
        CHECK_MSG (std::abs (std::log2 (highestAt / f0)) < 0.02 * halfSpan, "resolution %d: peak at %.2f Hz", resolution, highestAt);
        // Half a band above the tone, the reading is the tone seen through a Gaussian band kernel
        // (noise bandwidth = one band of the frequency read, B) at a distance d = that frequency
        // minus f0: exp (-pi (d / B)^2), i.e. 3.0 dB down for 1/3 octave .. 3.4 dB for 1/24 octave.
        const double n = SpectrumAnalyzer::bandsPerOctave (resolution);
        const double distanceInBands = (1.0 - std::pow (2.0, -0.5 / n)) / (std::pow (2.0, 0.5 / n) - std::pow (2.0, -0.5 / n));
        const double expected = -10.0 * std::log10 (std::exp (1.0)) * 3.141592653589793 * distanceInBands * distanceInBands;
        CHECK_NEAR (rig.at (f0 * std::pow (2.0, 0.5 * halfSpan)), expected, 0.15);
    }
}

// A full-scale tone must stay where it is: nothing may come back from the decimators' stop
// bands (aliases would land in the octaves below) and the window's leakage must stay low.
TEST_CASE ("a full-scale tone leaves the rest of the spectrum clean")
{
    for (double rate : { 44100.0, 192000.0 })
    {
        for (int resolution : { 2, 3 })
        {
            for (double f0 : { 61.0, 1000.0, 5300.0, 9700.0, 15000.0, 0.4 * rate })
            {
                Rig rig (rate, resolution);
                rig.run (3.0 * SpectrumAnalyzer::longestWindowSeconds (resolution) + 1.0, rig.tones ({ f0 }, 1.0));

                double worst = -1.0e9, worstAt = 0.0;
                for (double f = 10.0; f < rig.analyzer.getMaxFrequencyHz(); f *= 1.01)
                    if (std::abs (std::log2 (f / f0)) >= 1.0 && rig.at (f) > worst)
                    {
                        worst = rig.at (f);
                        worstAt = f;
                    }

                CHECK_MSG (worst < -80.0, "%.0f Hz, resolution %d: a tone at %.0f Hz shows %.1f dB at %.0f Hz",
                           rate, resolution, f0, worst, worstAt);
            }
        }
    }
}

// Next to digital silence the interpolating cubic would swing below the floor (and up above the
// data); it is limited there.
TEST_CASE ("the curve never dips below the floor, also right at the edge of silence")
{
    for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
    {
        Rig rig (48000.0, resolution);
        const auto freqs = logGrid (10.0, 23000.0, 700.0);
        std::vector<float> db (freqs.size());
        float lowest = 0.0f, highest = kAnalyzerFloorDb;
        const auto tone = rig.tones ({ 3000.0 }, 1.0);

        // the first frames of a tone out of silence: part of the spectrum has data, the rest has none
        for (int frame = 0; frame < 20; ++frame)
        {
            rig.run (1.0 / 60.0, tone);
            rig.analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
            for (float v : db)
            {
                lowest = std::min (lowest, v);
                highest = std::max (highest, v);
            }
        }

        CHECK_NEAR (lowest, kAnalyzerFloorDb, 0.0);
        CHECK (highest < 3.0f);
    }
}

TEST_CASE ("prepare() at a new sample rate leaves no stale data")
{
    Rig rig (48000.0);
    rig.run (2.0, rig.tones ({ 300.0, 5000.0 }, 0.5));
    CHECK (rig.analyzer.isActive());
    CHECK (rig.at (5000.0) > -7.0);

    rig.analyzer.prepare (96000.0);
    rig.fifo.clear();
    rig.rate = 96000.0;
    CHECK_NEAR (rig.analyzer.getSampleRate(), 96000.0, 0.0);
    CHECK (! rig.analyzer.isActive());

    const auto freqs = logGrid (10.0, 30000.0, 48.0);
    std::vector<float> db (freqs.size());
    const auto loudest = [&]
    {
        rig.analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
        float m = kAnalyzerFloorDb;
        for (float v : db)
            m = std::max (m, v);
        rig.analyzer.getPeakHoldDb (freqs.data(), (int) freqs.size(), db.data());
        for (float v : db)
            m = std::max (m, v);
        return m;
    };
    CHECK_NEAR (loudest(), kAnalyzerFloorDb, 0.0);            // spectrum and peak hold are empty ...
    CHECK (! rig.analyzer.update (rig.fifo, 1.0 / 60.0));     // ... and stay empty: nothing left in the windows
    CHECK_NEAR (loudest(), kAnalyzerFloorDb, 0.0);
    CHECK (rig.analyzer.getSettings() == rig.settings);       // the settings survive

    // new audio is analysed at the new rate: a 5 kHz tone sits at 5 kHz, not at 2.5 or 10 kHz
    rig.position = 0;
    rig.run (2.0, rig.tones ({ 5000.0 }, 1.0));
    CHECK_NEAR (rig.at (5000.0), 0.0, 0.1);
    CHECK (rig.at (2500.0) < -80.0);
    CHECK (rig.at (10000.0) < -80.0);
    CHECK (rig.at (300.0) < -80.0);
}

TEST_CASE ("changing the resolution neither blinks nor waits for the long windows to refill")
{
    Rig rig (48000.0, 2, 2);
    const std::vector<double> toneFreqs = { 80.0, 1000.0, 12000.0 };
    const auto signal = rig.tones (toneFreqs, 0.25);
    rig.run (3.0, signal);
    const double level = 20.0 * std::log10 (0.25);

    for (int resolution : { 3, 0, 1, 2 })
    {
        rig.settings.resolution = resolution;
        rig.analyzer.setSettings (rig.settings);
        CHECK (rig.analyzer.isActive());

        // Frame by frame for the next 2 s: the tones stay where they are. (The new analysis is
        // refilled from the remembered input; had it started empty, the 80 Hz tone would sink by
        // tens of dB until the longest window, up to 1.4 s, had filled up again.)
        double lowest = 1.0e9, highest = -1.0e9;
        for (int frame = 0; frame < 120; ++frame)
        {
            for (double f : toneFreqs)
            {
                lowest = std::min (lowest, rig.at (f));
                highest = std::max (highest, rig.at (f));
            }
            rig.run (1.0 / 60.0, signal);
        }
        CHECK_MSG (lowest >= level - 1.0 && highest <= level + 1.0, "after switching to resolution %d the tones read %.2f .. %.2f dB (level %.2f)",
                   resolution, lowest, highest, level);

        rig.run (3.0, signal);
        for (double f : toneFreqs)
            CHECK_NEAR (rig.at (f), level, 0.1);
    }

    // speed, tilt and freeze are applied without touching the picture
    const double before = rig.at (1000.0);
    rig.settings.speed = 0;
    rig.settings.freeze = true;
    rig.analyzer.setSettings (rig.settings);
    CHECK_NEAR (rig.at (1000.0), before, 0.0);
    rig.settings.tiltDbPerOctave = 0.0;
    rig.analyzer.setSettings (rig.settings);
    CHECK_NEAR (rig.at (2000.0) - rig.analyzer.getTiltDb (2000.0), rig.at (2000.0) + 4.5, 1e-6);
}

// Frames are taken at fixed positions of the sample stream, whatever the block sizes and
// whenever update() happens to run, so a steady signal gives the same picture either way.
TEST_CASE ("the picture does not depend on block sizes or on the timing of update()")
{
    const auto freqs = logGrid (20.0, 20000.0, 24.0);
    std::vector<float> regular (freqs.size()), irregular (freqs.size());
    const std::int64_t total = 3 * 48000;

    Rig a (48000.0);
    const auto signal = a.tones ({ 55.0, 440.0, 2500.0, 8000.0, 15000.0 }, 0.15);
    a.run (3.0, signal);
    a.analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), regular.data());

    Rig b (48000.0);
    std::mt19937 rng (4u);
    std::uniform_int_distribution<int> size (1, 5000);
    std::vector<float> block (5000);
    for (std::int64_t position = 0; position < total;)
    {
        const int n = (int) std::min<std::int64_t> (size (rng), total - position);
        for (int i = 0; i < n; ++i)
            block[(size_t) i] = (float) signal (position + i);
        b.fifo.push (block.data(), nullptr, n);
        position += n;
        if (rng() % 3u != 0u) // sometimes two blocks arrive before the next frame
            b.analyzer.update (b.fifo, (double) n / 48000.0);
    }
    b.analyzer.update (b.fifo, 0.01);
    b.analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), irregular.data());

    double worst = 0.0;
    for (size_t i = 0; i < freqs.size(); ++i)
        if (regular[i] > -60.0f) // where there is signal
            worst = std::max (worst, std::abs ((double) regular[i] - irregular[i]));
    CHECK_MSG (worst <= 0.05, "largest difference %.4f dB", worst);
}

TEST_CASE ("non-finite and absurdly large input does not break the display")
{
    Rig rig (48000.0);
    const auto tone = rig.tones ({ 1000.0 }, 1.0);
    rig.run (1.0, tone);

    rig.run (0.5, [&] (std::int64_t n) -> double
    {
        switch (n % 7)
        {
            case 0:  return std::numeric_limits<double>::quiet_NaN();
            case 1:  return std::numeric_limits<double>::infinity();
            case 2:  return -std::numeric_limits<double>::infinity();
            case 3:  return 1.0e30;
            default: return tone (n);
        }
    });

    const auto freqs = logGrid (10.0, 24000.0, 12.0);
    std::vector<float> db (freqs.size());
    rig.analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
    int bad = 0;
    for (float v : db)
        bad += std::isfinite (v) && v >= kAnalyzerFloorDb && v < 60.0f ? 0 : 1;
    CHECK (bad == 0);

    rig.run (3.0, tone); // and it recovers completely
    CHECK_NEAR (rig.at (1000.0), 0.0, 0.1);
    CHECK (rig.at (200.0) < -80.0);
}

TEST_CASE ("a DC offset does not show up as a hump at the left edge")
{
    for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
    {
        Rig rig (48000.0, resolution);
        rig.run (6.0, [] (std::int64_t) { return 0.5; }); // -6 dBFS of DC
        double highest = -1.0e9;
        for (double f = 10.0; f < 20000.0; f *= 1.02)
            highest = std::max (highest, rig.at (f));
        CHECK_MSG (highest < -90.0, "resolution %d: DC reads up to %.1f dB", resolution, highest);
    }
}

TEST_CASE ("after a stall the newest audio is on screen with the first update")
{
    Rig rig (48000.0);
    float block[512];

    // 3 s of a 300 Hz tone, then 1 s of a 2 kHz tone, pushed with nobody pulling (editor closed):
    // far more than the FIFO holds.
    std::int64_t n = 0;
    for (; n < 4 * 48000; n += 512)
    {
        const double f = n < 3 * 48000 ? 300.0 : 2000.0;
        for (int i = 0; i < 512; ++i)
            block[i] = (float) std::sin (kTwoPi * f / 48000.0 * (double) (n + i));
        rig.fifo.push (block, nullptr, 512);
    }

    CHECK (rig.analyzer.update (rig.fifo, 4.0)); // the editor opens: one update
    CHECK_NEAR (rig.at (2000.0), 0.0, 0.5);      // shows what is playing now ...
    CHECK (rig.at (300.0) < -60.0);              // ... and nothing of what was overwritten
    CHECK (rig.fifo.getNumReady() == 0);
}

TFW_MAIN()
