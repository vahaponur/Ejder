// How the display moves in time: fast attack, release set by the speed setting (an exponential
// approach in dB), independence from the frame rate, freeze, peak hold, and the decay to silence.

#include "tfw.h"

#include "ejder/Analyzer.h"

#include <cmath>
#include <functional>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kTwoPi = 6.283185307179586;
constexpr double kRate = 48000.0;
constexpr double kTone = 1000.0;

/** Analyzer + FIFO driven sample-accurately: audio is pushed in small blocks and update() is
    called every 1 / fps seconds of audio. The signal is a 1 kHz sine whose amplitude the test
    changes; `feeding = false` stops the audio thread altogether. */
struct Rig
{
    explicit Rig (double framesPerSecond = 60.0, int speed = 2, int resolution = 2) : fps (framesPerSecond)
    {
        fifo.prepare (SpectrumAnalyzer::recommendedFifoCapacity (kRate));
        analyzer.prepare (kRate);
        settings.speed = speed;
        settings.resolution = resolution;
        analyzer.setSettings (settings);
    }

    /** Advances by `seconds`; onFrame (time since the start of this call) runs after every update. */
    void run (double seconds, const std::function<void (double)>& onFrame = nullptr)
    {
        const std::int64_t start = position, end = position + (std::int64_t) std::llround (seconds * kRate);
        const double frameSamples = kRate / fps;
        float block[64];

        while (position < end)
        {
            const int n = (int) std::min<std::int64_t> (64, std::min (end, (std::int64_t) std::ceil (nextFrame)) - position);
            if (n > 0)
            {
                for (int i = 0; i < n; ++i)
                    block[i] = (float) (amplitude * std::sin (kTwoPi * frequency / kRate * (double) (position + i)));
                if (feeding)
                    fifo.push (block, nullptr, n);
                position += n;
            }

            if ((double) position >= nextFrame)
            {
                lastUpdateResult = analyzer.update (fifo, 1.0 / fps);
                nextFrame += frameSamples;
                if (onFrame)
                    onFrame ((double) (position - start) / kRate);
            }
        }
    }

    double at (double freqHz) const
    {
        float db = 0.0f;
        analyzer.getSpectrumDb (&freqHz, 1, &db);
        return db;
    }

    double peakAt (double freqHz) const
    {
        float db = 0.0f;
        analyzer.getPeakHoldDb (&freqHz, 1, &db);
        return db;
    }

    /** Time (within the next `seconds`) at which the display at the tone first crosses `level`
        in the given direction, interpolated between frames; -1 if it never does. */
    double timeToCross (double level, bool falling, double seconds)
    {
        double previousTime = 0.0, previousValue = at (frequency), result = -1.0;
        run (seconds, [&] (double t)
        {
            const double v = at (frequency);
            const bool crossed = falling ? (previousValue > level && v <= level) : (previousValue < level && v >= level);
            if (result < 0.0 && crossed)
                result = previousTime + (t - previousTime) * (level - previousValue) / (v - previousValue);
            previousTime = t;
            previousValue = v;
        });
        return result;
    }

    SpectrumAnalyzer analyzer;
    AnalyzerFifo fifo;
    AnalyzerSettings settings;
    double fps, amplitude = 1.0, frequency = kTone, nextFrame = 0.0;
    bool feeding = true, lastUpdateResult = false;
    std::int64_t position = 0;
};
} // namespace

// After a drop in level the display approaches the new level exponentially in dB: it covers
// 63.2 % of the way in one time constant, 86.5 % in two, 95.0 % in three. The fall cannot begin
// before the analysis has noticed the drop (a window length plus the 70 ms average, about 0.1 s
// at 1 kHz), so the first mark comes that much late; between the later marks lies exactly one
// time constant.
TEST_CASE ("release: exponential in dB with the time constant of the speed setting")
{
    const double dropDb = 30.0;
    const auto mark = [dropDb] (double timeConstants) { return -dropDb * (1.0 - std::exp (-timeConstants)); };

    for (int speed = 0; speed < kNumAnalyzerSpeeds; ++speed)
    {
        const double tau = SpectrumAnalyzer::releaseSeconds (speed);
        double crossing[3] = {};

        for (int m = 0; m < 3; ++m)
        {
            Rig rig (60.0, speed);
            rig.run (3.0);
            CHECK_NEAR (rig.at (kTone), 0.0, 0.15);
            rig.amplitude = std::pow (10.0, -dropDb / 20.0);
            crossing[m] = rig.timeToCross (mark (m + 1.0), true, 5.0 * tau + 1.0);

            if (m == 2)
            {
                rig.run (8.0 * tau + 1.0); // and it ends at the new level
                CHECK_NEAR (rig.at (kTone), -dropDb, 0.15);
            }
        }

        CHECK_MSG (crossing[0] > 0.0 && crossing[1] > crossing[0] && crossing[2] > crossing[1],
                   "speed %d: the display did not fall as expected (%.3f, %.3f, %.3f s)", speed, crossing[0], crossing[1], crossing[2]);
        CHECK_MSG (std::abs ((crossing[2] - crossing[1]) - tau) <= 0.03 * tau + 0.003,
                   "speed %d: time constant %.4f s, expected %.4f s", speed, crossing[2] - crossing[1], tau);
        CHECK_MSG (crossing[0] >= tau && crossing[0] <= tau + 0.13, "speed %d: 63 %% of the fall after %.3f s", speed, crossing[0]);
        std::printf ("    speed %d: time constant %.4f s (nominal %.3f); 63 %% of a %.0f dB drop after %.3f s\n",
                     speed, crossing[2] - crossing[1], tau, dropDb, crossing[0]);
    }

    CHECK (SpectrumAnalyzer::releaseSeconds (0) > SpectrumAnalyzer::releaseSeconds (4)); // 0 = Very Slow
    CHECK_NEAR (SpectrumAnalyzer::releaseSeconds (2), 0.5, 1e-12);
}

TEST_CASE ("attack: a tone is on screen within a few frames at every speed setting")
{
    for (int speed : { 0, 2, 4 })
    {
        Rig rig (60.0, speed);
        rig.amplitude = 0.0;
        rig.run (0.5);
        CHECK_NEAR (rig.at (kTone), kAnalyzerFloorDb, 0.0);

        rig.amplitude = 1.0;
        Rig second (60.0, speed);
        second.amplitude = 0.0;
        second.run (0.5);
        second.amplitude = 1.0;

        const double within6 = rig.timeToCross (-6.0, false, 2.0);
        const double within1 = second.timeToCross (-1.0, false, 4.0);
        CHECK_MSG (within6 > 0.0 && within6 <= 0.12, "speed %d: within 6 dB after %.3f s", speed, within6);
        CHECK_MSG (within1 > 0.0 && within1 <= 0.5, "speed %d: within 1 dB after %.3f s", speed, within1);
        std::printf ("    speed %d: from silence to within 6 dB in %.0f ms, to within 1 dB in %.0f ms\n", speed, 1000.0 * within6, 1000.0 * within1);

        second.run (3.0);
        CHECK_NEAR (second.at (kTone), 0.0, 0.1);
    }
}

TEST_CASE ("the motion does not depend on how often update() is called")
{
    // Attack from silence, then a 30 dB drop. The display is read at multiples of 1/12 s, where
    // an update has just happened at all three frame rates (the picture between two updates is
    // of course as old as the last one).
    const double probeTimes[] = { 1.0 / 12.0, 2.0 / 12.0, 4.0 / 12.0, 8.0 / 12.0 };
    std::vector<std::vector<double>> traces;

    for (double fps : { 24.0, 60.0, 144.0 })
    {
        std::vector<double> trace;
        Rig rig (fps);
        rig.amplitude = 0.0;
        rig.run (0.5);

        for (double level : { 1.0, std::pow (10.0, -30.0 / 20.0) })
        {
            rig.amplitude = level;
            double elapsed = 0.0;
            for (double t : probeTimes)
            {
                rig.run (t - elapsed);
                elapsed = t;
                trace.push_back (rig.at (kTone));
            }
            rig.run (3.0 - elapsed);
        }
        traces.push_back (trace);
    }

    for (size_t i = 0; i < traces[0].size(); ++i)
    {
        const double a = traces[0][i], b = traces[1][i], c = traces[2][i];
        // 60 and 144 fps agree closely everywhere. At 24 fps a frame lasts 42 ms, about as long
        // as the steepest part of the 150 dB rise from silence, so there (and only there) the
        // picture may trail a little further behind.
        const double allowedAt24 = i == 0 ? 2.0 : 0.5;
        CHECK_MSG (std::abs (a - b) <= allowedAt24 && std::abs (c - b) <= 0.35,
                   "%s, %.3f s after the change: %.2f dB at 24 fps, %.2f at 60 fps, %.2f at 144 fps",
                   i < 4 ? "attack" : "release", probeTimes[i % 4], a, b, c);
        std::printf ("    %s +%.3f s: %7.2f dB (24 fps) %7.2f dB (60 fps) %7.2f dB (144 fps)\n",
                     i < 4 ? "attack " : "release", probeTimes[i % 4], a, b, c);
    }
}

TEST_CASE ("freeze holds the picture; unfreezing carries on from the audio of that moment")
{
    Rig rig;
    rig.run (2.0);

    std::vector<double> freqs;
    for (double f = 10.0; f < 24000.0; f *= 1.07)
        freqs.push_back (f);
    std::vector<float> frozen (freqs.size()), frozenPeak (freqs.size()), now (freqs.size());
    rig.analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), frozen.data());
    rig.analyzer.getPeakHoldDb (freqs.data(), (int) freqs.size(), frozenPeak.data());

    rig.settings.freeze = true;
    rig.analyzer.setSettings (rig.settings);
    rig.frequency = 3000.0; // the audio changes completely ...
    int changes = 0, differences = 0;
    rig.run (2.5, [&] (double)
    {
        changes += rig.lastUpdateResult ? 1 : 0;
        rig.analyzer.getSpectrumDb (freqs.data(), (int) freqs.size(), now.data());
        for (size_t i = 0; i < freqs.size(); ++i)
            differences += now[i] != frozen[i] ? 1 : 0;
        rig.analyzer.getPeakHoldDb (freqs.data(), (int) freqs.size(), now.data());
        for (size_t i = 0; i < freqs.size(); ++i)
            differences += now[i] != frozenPeak[i] ? 1 : 0;
    });
    CHECK (changes == 0);     // ... but update() reports no change
    CHECK (differences == 0); // and spectrum and peak hold stay bit for bit
    CHECK (rig.analyzer.isActive());

    rig.settings.freeze = false;
    rig.analyzer.setSettings (rig.settings);
    rig.run (0.2);
    CHECK (rig.lastUpdateResult);
    CHECK (rig.at (3000.0) > -3.0);  // the new tone is there at once: the analysis kept running
    rig.run (4.0);
    CHECK_NEAR (rig.at (3000.0), 0.0, 0.1);
    CHECK (rig.at (1000.0) < -60.0); // the old one has gone
}

TEST_CASE ("peak hold: stays for the hold time, then falls slowly and never below the spectrum")
{
    Rig rig (60.0, 4); // Very Fast, so the spectrum itself is out of the way quickly
    rig.amplitude = 0.5;
    rig.run (1.5);
    const double held = rig.peakAt (kTone);
    CHECK_NEAR (held, 20.0 * std::log10 (0.5), 0.1);

    rig.amplitude = 0.0; // digital silence from here on
    int below = 0;
    std::vector<std::pair<double, double>> trace; // (time since the tone stopped, peak)
    rig.run (5.0, [&] (double t)
    {
        trace.emplace_back (t, rig.peakAt (kTone));
        below += rig.peakAt (kTone) < rig.at (kTone) - 1.0e-4 ? 1 : 0;
    });
    CHECK (below == 0);

    // The spectrum starts to fall about 80 ms after the tone stops (window + average); the hold
    // time counts from the last moment the spectrum touched the peak.
    const auto peakAtTime = [&] (double t)
    {
        for (const auto& p : trace)
            if (p.first >= t)
                return p.second;
        return trace.back().second;
    };

    CHECK_NEAR (peakAtTime (0.9), held, 0.01);                       // still holding
    CHECK (peakAtTime (kAnalyzerPeakHoldSeconds + 0.3) < held - 0.5); // falling by then
    const double fallPerSecond = peakAtTime (2.0) - peakAtTime (4.0);
    CHECK_NEAR (fallPerSecond / 2.0, kAnalyzerPeakFallDbPerSecond, 0.2);
    std::printf ("    peak line: held at %.2f dB, then %.2f dB per second\n", held, fallPerSecond / 2.0);

    // a new, louder tone takes the peak up again immediately; a quieter one leaves it alone
    const double before = rig.peakAt (kTone);
    rig.amplitude = 0.001;
    rig.run (0.3);
    CHECK (rig.peakAt (kTone) <= before);
    rig.amplitude = 1.0;
    rig.run (1.0);
    CHECK_NEAR (rig.peakAt (kTone), 0.0, 0.1);
}

TEST_CASE ("silence: the display decays, isActive() turns false and update() stops reporting changes")
{
    Rig rig;
    CHECK (! rig.analyzer.isActive());
    rig.run (1.0);
    CHECK (rig.analyzer.isActive());
    CHECK (rig.lastUpdateResult);

    rig.amplitude = 0.0;
    double spectrumGone = -1.0, inactiveAt = -1.0;
    int changesAfterInactive = 0;
    rig.run (20.0, [&] (double t)
    {
        if (spectrumGone < 0.0 && rig.at (kTone) < -120.0)
            spectrumGone = t;
        if (inactiveAt < 0.0 && ! rig.analyzer.isActive())
            inactiveAt = t;
        else if (inactiveAt >= 0.0)
            changesAfterInactive += rig.lastUpdateResult ? 1 : 0;
    });

    // the spectrum is gone after a few release times; the peak line needs its 1 s + 130 dB / (10 dB/s)
    CHECK_MSG (spectrumGone > 0.0 && spectrumGone < 1.5, "spectrum below -120 dB after %.2f s", spectrumGone);
    CHECK_MSG (inactiveAt > 0.0 && inactiveAt < 15.0, "inactive after %.2f s", inactiveAt);
    CHECK (changesAfterInactive == 0);
    CHECK_NEAR (rig.at (kTone), kAnalyzerFloorDb, 0.0);
    CHECK_NEAR (rig.peakAt (kTone), kAnalyzerFloorDb, 0.0);
    std::printf ("    after the audio stops: spectrum below -120 dB in %.2f s, idle (peak line gone) in %.1f s\n", spectrumGone, inactiveAt);

    rig.amplitude = 0.1; // and it wakes up again
    rig.run (1.0);
    CHECK (rig.analyzer.isActive());
    CHECK_NEAR (rig.at (kTone), -20.0, 0.2);
}

// Some hosts stop calling the plugin when the transport stops: nothing is pushed any more.
TEST_CASE ("an audio thread that stops pushing is treated as silence after half a second")
{
    Rig rig (60.0, 4);
    rig.run (1.0);
    CHECK_NEAR (rig.at (kTone), 0.0, 0.1);

    rig.feeding = false;
    rig.run (0.4);
    CHECK_NEAR (rig.at (kTone), 0.0, 0.1); // a pause shorter than that (a long host block) changes nothing
    rig.run (1.6);
    CHECK (rig.at (kTone) < -100.0);
    rig.run (15.0);
    CHECK (! rig.analyzer.isActive());

    rig.feeding = true;
    rig.frequency = 5000.0;
    rig.run (0.5);
    CHECK (rig.analyzer.isActive());
    CHECK_NEAR (rig.at (5000.0), 0.0, 0.5);
    CHECK (rig.at (kTone) < -80.0); // nothing of the old tone comes back with the new audio
}

TEST_CASE ("before prepare() the analyzer does nothing")
{
    SpectrumAnalyzer analyzer;
    AnalyzerFifo fifo;
    fifo.prepare (1024);
    float block[256] = {};
    block[3] = 1.0f;
    fifo.push (block, nullptr, 256);

    CHECK (! analyzer.update (fifo, 0.016));
    CHECK (! analyzer.isActive());
    double f = 1000.0;
    float db = 0.0f;
    analyzer.getSpectrumDb (&f, 1, &db);
    CHECK_NEAR (db, kAnalyzerFloorDb, 0.0);
    analyzer.getPeakHoldDb (&f, 1, &db);
    CHECK_NEAR (db, kAnalyzerFloorDb, 0.0);
    analyzer.reset();
    CHECK (fifo.getNumReady() == 256); // and it has not touched the FIFO
}

TFW_MAIN()
