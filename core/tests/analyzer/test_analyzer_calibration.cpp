// Sine calibration of the spectrum analyzer: a sine of amplitude A must read 20*log10 (A) dB at
// its own frequency (the reference is the definition itself, nothing computed by the analyzer),
// for every resolution setting and sample rate, wherever the frequency happens to fall between
// FFT bins and between analysis points. The specification allows +/-0.5 dB; the checks hold the
// implementation to +/-0.1 dB so that a regression shows long before it matters.

#include "tfw.h"

#include "ejder/Analyzer.h"

#include <cmath>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kTwoPi = 6.283185307179586;
const double kRates[] = { 44100.0, 48000.0, 88200.0, 96000.0, 176400.0, 192000.0 };

/** An analyzer fed the way the plugin feeds it: 512-sample blocks into the FIFO, one update()
    per 60 Hz display frame. */
struct Rig
{
    Rig (double sampleRate, int resolution, double tilt = kAnalyzerNeutralTiltDbPerOctave) : rate (sampleRate)
    {
        fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));
        analyzer.prepare (rate);
        AnalyzerSettings settings;
        settings.resolution = resolution;
        settings.speed = 4;
        settings.tiltDbPerOctave = tilt;
        analyzer.setSettings (settings);
        // long enough for the longest window to fill three times and the display to settle
        settleSeconds = 3.0 * SpectrumAnalyzer::longestWindowSeconds (resolution) * (48000.0 / 44100.0) + 0.5;
    }

    /** gen (sample index) -> { left, right } */
    template <typename Generator>
    void run (double seconds, Generator&& gen)
    {
        const std::int64_t end = position + (std::int64_t) (seconds * rate);
        const double frameSamples = rate / 60.0;
        double nextFrame = (double) position + frameSamples;
        float left[512], right[512];

        while (position < end)
        {
            const int n = (int) std::min<std::int64_t> (512, end - position);
            for (int i = 0; i < n; ++i)
            {
                const auto s = gen (position + i);
                left[i] = (float) s.first;
                right[i] = (float) s.second;
            }
            fifo.push (left, right, n);
            position += n;

            for (; (double) position >= nextFrame; nextFrame += frameSamples)
                analyzer.update (fifo, 1.0 / 60.0);
        }
    }

    void runSines (const std::vector<double>& freqs, double amplitude)
    {
        run (settleSeconds, [&] (std::int64_t n)
        {
            double s = 0.0;
            for (double f : freqs)
                s += amplitude * std::sin (kTwoPi * f / rate * (double) n + 0.7 * f);
            return std::make_pair (s, s);
        });
    }

    double at (double freqHz) const
    {
        float db = 0.0f;
        analyzer.getSpectrumDb (&freqHz, 1, &db);
        return db;
    }

    void restart()
    {
        analyzer.reset();
        fifo.clear();
        position = 0;
    }

    SpectrumAnalyzer analyzer;
    AnalyzerFifo fifo;
    double rate, settleSeconds = 1.0;
    std::int64_t position = 0;
};
} // namespace

TEST_CASE ("a full-scale sine reads 0 dB at its frequency: every resolution, every sample rate")
{
    double worstOverall = 0.0;

    for (double rate : kRates)
    {
        for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
        {
            Rig rig (rate, resolution);
            // nothing here is a round number of bins at any FFT length
            std::vector<double> freqs = { 20.0, 31.7, 41.3, 55.0, 100.3, 261.63, 440.0, 1000.0, 3333.3, 7040.0, 10000.0 };
            freqs.push_back (std::min (20000.0, 0.45 * rate));
            if (rate > 50000.0)
                freqs.push_back (27000.0);

            double worst = 0.0;
            for (double f : freqs)
            {
                rig.restart();
                rig.runSines ({ f }, 1.0);
                const double db = rig.at (f);
                CHECK_MSG (std::abs (db) <= 0.1, "%.0f Hz, resolution %d: a full-scale sine at %.2f Hz reads %+.3f dB",
                           rate, resolution, f, db);
                if (std::abs (db) > std::abs (worst))
                    worst = db;
            }

            worstOverall = std::max (worstOverall, std::abs (worst));
        }
    }

    std::printf ("    worst deviation over 6 rates x 4 resolutions x 12-13 frequencies: %.3f dB\n", worstOverall);
}

// "Whether or not it falls on an FFT bin centre": three tones at once (far enough apart not to
// see each other), each stepped through a third of an octave in 1/96 octave steps. Those 32
// positions cross several bins of the FFT in charge of each tone (the long one at 60 Hz, the
// short one at 8 kHz, a cross-fade of two at 700 Hz) and several analysis points, so on-bin,
// off-bin and everything in between are all in there.
TEST_CASE ("no scalloping: the reading does not depend on where the tone sits between bins")
{
    for (double rate : { 44100.0, 96000.0 })
    {
        for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
        {
            Rig rig (rate, resolution);
            const double expected = 20.0 * std::log10 (0.25);
            double lowest = 1.0e9, highest = -1.0e9;

            for (int step = 0; step < 32; ++step)
            {
                const double shift = std::pow (2.0, (double) step / 96.0);
                const std::vector<double> freqs = { 60.0 * shift, 700.0 * shift, 8000.0 * shift };
                rig.restart();
                rig.runSines (freqs, 0.25);
                for (double f : freqs)
                {
                    const double error = rig.at (f) - expected;
                    lowest = std::min (lowest, error);
                    highest = std::max (highest, error);
                }
            }

            CHECK_MSG (lowest >= -0.1 && highest <= 0.1, "%.0f Hz, resolution %d: readings spread from %+.3f to %+.3f dB",
                       rate, resolution, lowest, highest);
            std::printf ("    %6.0f Hz, resolution %d: 96 tone positions read within %+.3f .. %+.3f dB\n",
                         rate, resolution, lowest, highest);
        }
    }
}

TEST_CASE ("levels are linear, and stereo is the mono sum (L + R) / 2")
{
    Rig rig (48000.0, 2);
    const double f = 1234.5, w = kTwoPi * f / 48000.0;

    for (double levelDb : { -6.0, -40.0, -90.0, -120.0 })
    {
        const double a = std::pow (10.0, levelDb / 20.0);
        rig.restart();
        rig.run (rig.settleSeconds, [&] (std::int64_t n) { const double s = a * std::sin (w * (double) n); return std::make_pair (s, s); });
        CHECK_NEAR (rig.at (f), levelDb, 0.1);
    }

    // left only: half the amplitude in the sum
    rig.restart();
    rig.run (rig.settleSeconds, [&] (std::int64_t n) { return std::make_pair (std::sin (w * (double) n), 0.0); });
    CHECK_NEAR (rig.at (f), 20.0 * std::log10 (0.5), 0.1);

    // out of phase: the sum is silent
    rig.restart();
    rig.run (rig.settleSeconds, [&] (std::int64_t n) { const double s = std::sin (w * (double) n); return std::make_pair (s, -s); });
    CHECK_NEAR (rig.at (f), kAnalyzerFloorDb, 0.01);
    CHECK (! rig.analyzer.isActive());
}

TEST_CASE ("the calibration is the reading before tilt: tilt rotates the display around 1 kHz")
{
    for (double tilt : { 0.0, 3.0, 4.5, 6.0 })
    {
        Rig rig (48000.0, 2, tilt);
        for (double f : { 50.0, 1000.0, 12000.0 })
        {
            rig.restart();
            rig.runSines ({ f }, 1.0);
            const double shown = rig.at (f);
            // the rotation, computed here from its definition
            const double rotation = (tilt - 4.5) * std::log2 (f / 1000.0);
            CHECK_NEAR (shown, rotation, 0.1);
            CHECK_NEAR (rig.analyzer.getTiltDb (f), rotation, 1e-9);
            CHECK_NEAR (shown - rig.analyzer.getTiltDb (f), 0.0, 0.1);
        }
    }

    // out-of-range settings are clamped to 0 .. 6
    SpectrumAnalyzer analyzer;
    AnalyzerSettings settings;
    settings.tiltDbPerOctave = 40.0;
    settings.resolution = 17;
    settings.speed = -3;
    analyzer.setSettings (settings);
    CHECK_NEAR (analyzer.getSettings().tiltDbPerOctave, 6.0, 0.0);
    CHECK (analyzer.getSettings().resolution == kNumAnalyzerResolutions - 1);
    CHECK (analyzer.getSettings().speed == 0);
}

TEST_CASE ("the ends of the axis: 10 Hz and 30 kHz")
{
    for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
    {
        Rig rig (96000.0, resolution);
        for (double f : { 10.0, 12.5, 16.0, 30000.0 })
        {
            rig.restart();
            rig.runSines ({ f }, 1.0);
            CHECK_MSG (std::abs (rig.at (f)) <= 0.5, "resolution %d: %.1f Hz reads %+.3f dB", resolution, f, rig.at (f));
        }

        // outside the axis, and above Nyquist, there is nothing
        CHECK_NEAR (rig.at (5.0), kAnalyzerFloorDb, 0.0);
        CHECK_NEAR (rig.at (31000.0), kAnalyzerFloorDb, 0.0);
    }

    Rig low (44100.0, 2);
    low.runSines ({ 15000.0 }, 1.0);
    CHECK_NEAR (low.analyzer.getMaxFrequencyHz(), 0.497 * 44100.0, 1.0);
    CHECK_NEAR (low.at (25000.0), kAnalyzerFloorDb, 0.0); // no data above Nyquist
    CHECK (low.at (21000.0) < -60.0);
}

TEST_CASE ("unusual sample rates work as well")
{
    for (double rate : { 8000.0, 22050.0, 32000.0, 64000.0, 384000.0 })
    {
        for (int resolution : { 0, 3 })
        {
            Rig rig (rate, resolution);
            rig.settleSeconds *= 3.0; // windows are up to twice as long at the odd rates
            for (double f : { 50.0, 1000.0 })
            {
                rig.restart();
                rig.runSines ({ f }, 1.0);
                CHECK_MSG (std::abs (rig.at (f)) <= 0.1, "%.0f Hz, resolution %d: %.0f Hz reads %+.3f dB", rate, resolution, f, rig.at (f));
            }
        }
    }
}

TFW_MAIN()
