// Cost of the analyzer's data path.
//
//   UI thread:    SpectrumAnalyzer::update() once per 60 Hz frame (target: well under 1 ms at the
//                 Maximum resolution), getSpectrumDb() for 1024 pixel columns (target: < 100 us),
//                 prepare() / a resolution change (allowed to allocate; should not be felt).
//   audio thread: AnalyzerFifo::push() and StereoPeakMeter::process() per 512-sample stereo block.
//
// Every number is the time of one call; "p99" and "max" show the spread over a few thousand calls.

#include "ejder/Analyzer.h"
#include "ejder/Meters.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace ejder;

namespace
{
using Clock = std::chrono::steady_clock;

double microsSince (Clock::time_point start)
{
    return std::chrono::duration<double, std::micro> (Clock::now() - start).count();
}

struct Stats
{
    void add (double v) { values.push_back (v); }

    double mean() const
    {
        double s = 0.0;
        for (double v : values)
            s += v;
        return s / (double) values.size();
    }

    double percentile (double p)
    {
        std::sort (values.begin(), values.end());
        return values[(size_t) (p * (double) (values.size() - 1))];
    }

    std::vector<double> values;
};

std::vector<float> makeNoise (size_t n, unsigned seed)
{
    std::mt19937 rng (seed);
    std::uniform_real_distribution<float> uniform (-0.5f, 0.5f);
    std::vector<float> v (n);
    for (auto& x : v)
        x = uniform (rng);
    return v;
}
} // namespace

int main()
{
    const auto noise = makeNoise (1 << 16, 7u);

    std::printf ("SpectrumAnalyzer on the UI thread, 60 updates per second of running audio (white noise)\n");
    std::printf ("   rate  res |  update(): mean     p99      max   | getSpectrumDb(1024): mean    p99  | prepare()  setSettings(res)\n");

    for (double rate : { 44100.0, 48000.0, 96000.0, 192000.0 })
    {
        for (int resolution = 0; resolution < kNumAnalyzerResolutions; ++resolution)
        {
            SpectrumAnalyzer analyzer;
            AnalyzerFifo fifo;
            fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));

            AnalyzerSettings settings;
            settings.resolution = resolution;
            analyzer.setSettings (settings);

            auto start = Clock::now();
            analyzer.prepare (rate);
            const double prepareMicros = microsSince (start);

            // a resolution change away and back: two rebuilds
            settings.resolution = (resolution + 1) % kNumAnalyzerResolutions;
            analyzer.setSettings (settings);
            settings.resolution = resolution;
            start = Clock::now();
            analyzer.setSettings (settings);
            const double settingsMicros = microsSince (start);

            // 1024 pixel columns from 10 Hz to 30 kHz
            std::vector<double> freqs (1024);
            for (size_t i = 0; i < freqs.size(); ++i)
                freqs[i] = 10.0 * std::pow (3000.0, (double) i / 1023.0);
            std::vector<float> db (freqs.size());

            Stats update, sample;
            const double samplesPerFrame = rate / 60.0;
            double owed = 0.0;
            size_t position = 0;
            float sink = 0.0f;

            for (int frame = 0; frame < 3000; ++frame)
            {
                owed += samplesPerFrame;
                while (owed >= 1.0)
                {
                    const int n = (int) std::min (512.0, owed);
                    if (position + (size_t) n > noise.size())
                        position = 0;
                    fifo.push (noise.data() + position, noise.data() + position, n);
                    position += (size_t) n;
                    owed -= n;
                }

                start = Clock::now();
                analyzer.update (fifo, 1.0 / 60.0);
                const double updateMicros = microsSince (start);

                start = Clock::now();
                analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), db.data());
                const double sampleMicros = microsSince (start);
                sink += db[frame % 1024];

                if (frame >= 200) // skip the cold start
                {
                    update.add (updateMicros);
                    sample.add (sampleMicros);
                }
            }

            std::printf (" %6.0f   %d  |      %7.1f %7.1f  %7.1f us |           %7.1f %7.1f us | %6.2f ms   %6.2f ms   (%g)\n",
                         rate, resolution, update.mean(), update.percentile (0.99), update.percentile (1.0),
                         sample.mean(), sample.percentile (0.99), prepareMicros * 1.0e-3, settingsMicros * 1.0e-3,
                         (double) sink * 0.0);
        }
    }

    std::printf ("\nupdate() after a stall: the editor was closed, the FIFO is full (Maximum resolution)\n");
    for (double rate : { 48000.0, 192000.0 })
    {
        SpectrumAnalyzer analyzer;
        AnalyzerFifo fifo;
        fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (rate));
        AnalyzerSettings settings;
        settings.resolution = 3;
        analyzer.setSettings (settings);
        analyzer.prepare (rate);

        Stats stall;
        for (int round = 0; round < 50; ++round)
        {
            for (int pushed = 0; pushed < 2 * fifo.getCapacity(); pushed += 512)
                fifo.push (noise.data() + (pushed & 0x7fff), nullptr, 512);
            const auto start = Clock::now();
            analyzer.update (fifo, 1.0);
            stall.add (microsSince (start));
        }
        std::printf (" %6.0f Hz, %6d samples waiting: mean %7.1f us, max %7.1f us\n",
                     rate, fifo.getCapacity(), stall.mean(), stall.percentile (1.0));
    }

    std::printf ("\nAudio thread, per 512-sample stereo block\n");
    {
        AnalyzerFifo fifo;
        fifo.prepare (65536);
        StereoPeakMeter meter;
        meter.prepare (48000.0);
        std::vector<float> scratch (512);

        const int blocks = 200000;
        auto start = Clock::now();
        for (int i = 0; i < blocks; ++i)
            fifo.push (noise.data() + ((i * 512) & 0x7fff), noise.data() + (((i + 7) * 512) & 0x7fff), 512);
        const double stereoNanos = microsSince (start) * 1000.0 / blocks;

        start = Clock::now();
        for (int i = 0; i < blocks; ++i)
            fifo.push (noise.data() + ((i * 512) & 0x7fff), nullptr, 512);
        const double monoNanos = microsSince (start) * 1000.0 / blocks;

        start = Clock::now();
        for (int i = 0; i < blocks; ++i)
            meter.process (noise.data() + ((i * 512) & 0x7fff), noise.data() + (((i + 7) * 512) & 0x7fff), 512);
        const double meterNanos = microsSince (start) * 1000.0 / blocks;

        int pulled = 0;
        start = Clock::now();
        for (int i = 0; i < blocks; ++i)
        {
            fifo.push (noise.data() + ((i * 512) & 0x7fff), nullptr, 512);
            pulled += fifo.pull (scratch.data(), 512);
        }
        const double pushPullNanos = microsSince (start) * 1000.0 / blocks;

        const double blockNanos = 512.0 / 48000.0 * 1.0e9;
        std::printf (" AnalyzerFifo::push, stereo (nobody pulling):  %6.1f ns   = %.5f %% of the block's duration at 48 kHz\n",
                     stereoNanos, 100.0 * stereoNanos / blockNanos);
        std::printf (" AnalyzerFifo::push, mono:                     %6.1f ns\n", monoNanos);
        std::printf (" AnalyzerFifo::push + pull, mono:              %6.1f ns   (%d samples pulled)\n", pushPullNanos, pulled);
        std::printf (" StereoPeakMeter::process:                     %6.1f ns   peak now %.3f\n",
                     meterNanos, (double) meter.read().peak[0]);
    }

    return 0;
}
