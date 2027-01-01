// CPU measurements of the crossover (Release build, one core).
//
//   bench_crossover_cpu            all tables
//   bench_crossover_cpu quick      shorter runs (smoke test of the tool itself)
//
// Table 1  steady state, stereo, 512-sample blocks: percent of one core, per mode / slope / bands
//          and per sample rate.
// Table 2  the same while crossover frequencies are modulated (settings handed over every 32
//          samples, as the engine does): one crossover at 5 Hz, and all of them at 40 Hz.
// Table 3  single process() calls with 64-sample blocks, static and while frequencies move
//          (mean and worst), per sample rate.
// Table 4  the cost of a structural change (slope / mode switch) in linear-phase mode.

#include "ejder/Crossover.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

using namespace ejder;

namespace
{
using Clock = std::chrono::steady_clock;

double secondsSince (Clock::time_point t0)
{
    return std::chrono::duration<double> (Clock::now() - t0).count();
}

const char* slopeName (CrossoverSlope s)
{
    switch (s)
    {
        case CrossoverSlope::dB6:  return " 6";
        case CrossoverSlope::dB12: return "12";
        case CrossoverSlope::dB24: return "24";
        case CrossoverSlope::dB48: break;
    }
    return "48";
}

Crossover::Settings makeSettings (int numBands, CrossoverSlope slope, CrossoverMode mode)
{
    Crossover::Settings s;
    s.numBands = numBands;
    s.slope = slope;
    s.mode = mode;
    s.crossoverHz = { 120.0, 500.0, 2000.0, 6000.0, 12000.0 };
    return s;
}

/** Modulation of the benchmark: which crossovers move, how fast, over two octaves in total. */
struct Motion
{
    int numMoving = 0;
    double lfoHz = 0.0;
};

struct Harness
{
    Harness (double sr, int channels) : sampleRate (sr), numChannels (channels)
    {
        const int n = 1 << 16;
        std::mt19937 rng (42);
        std::uniform_real_distribution<float> dist (-0.5f, 0.5f);
        for (auto& ch : input)
        {
            ch.resize ((size_t) n);
            for (auto& v : ch)
                v = dist (rng);
        }
        for (auto& o : output)
            o.resize (8192);
        xover.prepare (sampleRate, 512, numChannels);
    }

    /** Processes one block at the current input position; returns the time of the call in seconds. */
    double processBlock (int numSamples)
    {
        if (readPos + numSamples > (int) input[0].size())
            readPos = 0;
        const float* in[2] = { input[0].data() + readPos, input[1].data() + readPos };
        float* out[kMaxBands * 2];
        for (int i = 0; i < kMaxBands * numChannels; ++i)
            out[i] = output[(size_t) i].data();
        const auto t0 = Clock::now();
        xover.process (in, numChannels, numSamples, out);
        const double dt = secondsSince (t0);
        readPos += numSamples;
        time += numSamples;
        return dt;
    }

    /** One crossover sweeps +-1 octave; several sweep +-0.3 octaves each, 72 degrees apart, which
        keeps the default frequencies legally spaced. */
    void applyMotion (const Crossover::Settings& base, const Motion& motion)
    {
        Crossover::Settings s = base;
        const double phase = 2.0 * 3.14159265358979323846 * motion.lfoHz * (double) time / sampleRate;
        const double octaves = motion.numMoving == 1 ? 1.0 : 0.3;
        for (int j = 0; j < motion.numMoving; ++j)
            s.crossoverHz[(size_t) j] = base.crossoverHz[(size_t) j] * std::pow (2.0, octaves * std::sin (phase + 1.2566370614 * j));
        xover.setSettings (s);
    }

    double sampleRate;
    int numChannels;
    std::vector<float> input[2];
    std::vector<float> output[kMaxBands * 2];
    Crossover xover;
    int readPos = 0;
    int64_t time = 0;
};

/** Percent of one core, best of several runs. */
double cpuPercent (double sampleRate, const Crossover::Settings& settings, const Motion& motion, double seconds, int blockSize = 512)
{
    double best = 1.0e9;
    for (int run = 0; run < 3; ++run)
    {
        Harness h (sampleRate, 2);
        h.xover.setSettings (settings);
        h.xover.reset();
        const int64_t total = (int64_t) (seconds * sampleRate);
        const auto t0 = Clock::now();
        while (h.time < total)
        {
            if (motion.numMoving == 0)
                h.processBlock (blockSize);
            else
                for (int done = 0; done < blockSize; done += 32)
                {
                    h.applyMotion (settings, motion);
                    h.processBlock (32);
                }
        }
        best = std::min (best, secondsSince (t0) / ((double) h.time / sampleRate) * 100.0);
    }
    return best;
}

struct CallStats
{
    double meanUs;      // over all calls of the quietest run
    double worstUs;     // slowest call of the quietest run: what the algorithm itself needs
    double disturbedUs; // slowest call of any run: includes whatever else the machine was doing
};

/** Timing of single process() calls with small blocks. While frequencies move, the settings are
    updated in front of every call and that call is timed as well: it is audio-thread work too.
    The first 100 ms after the reset are left out (cold caches; the first hop of the linear-phase
    mode has nothing prepared ahead).

    The machine is shared, so a run now and then contains a call that was interrupted. The work
    done is the same in every run (the pattern repeats with the hop and with the LFO, many times
    per run), interruptions are not: hence many short runs, and the run with the smallest
    maximum is taken as the measurement. */
CallStats callTimes (double sampleRate, const Crossover::Settings& settings, const Motion& motion, int blockSize, int numRuns)
{
    CallStats result { 0.0, 1.0e9, 0.0 };
    for (int run = 0; run < numRuns; ++run)
    {
        Harness h (sampleRate, 2);
        h.xover.setSettings (settings);
        h.xover.reset();
        const int64_t warmUp = (int64_t) (0.1 * sampleRate), total = warmUp + (int64_t) (0.5 * sampleRate);
        double sum = 0.0, worst = 0.0;
        int calls = 0;
        while (h.time < total)
        {
            const bool counts = h.time >= warmUp;
            const auto t0 = Clock::now();
            if (motion.numMoving > 0)
                h.applyMotion (settings, motion);
            h.processBlock (blockSize);
            const double us = secondsSince (t0) * 1.0e6;
            if (counts)
            {
                sum += us;
                worst = std::max (worst, us);
                ++calls;
            }
        }
        result.disturbedUs = std::max (result.disturbedUs, worst);
        if (worst < result.worstUs)
        {
            result.worstUs = worst;
            result.meanUs = sum / calls;
        }
    }
    return result;
}
} // namespace

int main (int argc, char** argv)
{
    const bool quick = argc > 1 && std::strcmp (argv[1], "quick") == 0;
    const double seconds = quick ? 2.0 : 20.0;
    const CrossoverSlope slopes[] = { CrossoverSlope::dB6, CrossoverSlope::dB12, CrossoverSlope::dB24, CrossoverSlope::dB48 };

    std::printf ("Table 1: steady state, stereo, 512-sample blocks, percent of one core\n");
    std::printf ("  mode           slope  bands |  44.1 kHz    48 kHz    96 kHz   192 kHz\n");
    for (auto mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        for (auto slope : slopes)
            for (int bands : { 2, 3, 6 })
            {
                std::printf ("  %-14s  %s     %d    |", mode == CrossoverMode::MinimumPhase ? "minimum phase" : "linear phase", slopeName (slope), bands);
                for (double sr : { 44100.0, 48000.0, 96000.0, 192000.0 })
                    std::printf ("  %7.3f ", cpuPercent (sr, makeSettings (bands, slope, mode), {}, seconds));
                std::printf ("\n");
            }

    std::printf ("\nTable 2: frequencies modulated (setSettings every 32 samples), 48 kHz stereo, 6 bands, percent of one core\n");
    std::printf ("  mode           slope |   static   1 xover, 5 Hz, 2 oct   1 xover, 40 Hz, 2 oct   5 xovers, 40 Hz, 0.6 oct\n");
    for (auto mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        for (auto slope : { CrossoverSlope::dB24, CrossoverSlope::dB48 })
        {
            const auto s = makeSettings (6, slope, mode);
            std::printf ("  %-14s  %s   |  %7.3f        %7.3f                 %7.3f                  %7.3f\n",
                         mode == CrossoverMode::MinimumPhase ? "minimum phase" : "linear phase", slopeName (slope),
                         cpuPercent (48000.0, s, {}, seconds), cpuPercent (48000.0, s, { 1, 5.0 }, seconds),
                         cpuPercent (48000.0, s, { 1, 40.0 }, seconds), cpuPercent (48000.0, s, { 5, 40.0 }, seconds));
        }

    std::printf ("\nTable 3: single process() calls of 64 samples (plus the setSettings() call in front while frequencies move), stereo, 6 bands at 48 dB/oct, microseconds\n");
    std::printf ("  mode           rate      motion                 |    mean     worst   | worst of all runs, interruptions included | duration of 64 samples\n");
    for (auto mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        for (double sr : { 48000.0, 96000.0, 192000.0, 384000.0 })
            for (const Motion motion : { Motion { 0, 0.0 }, Motion { 1, 40.0 }, Motion { 5, 40.0 } })
            {
                const auto st = callTimes (sr, makeSettings (6, CrossoverSlope::dB48, mode), motion, 64, quick ? 5 : 30);
                std::printf ("  %-14s %6.0f Hz  %-22s | %7.2f  %8.2f  |               %8.2f                    |   %.0f\n",
                             mode == CrossoverMode::MinimumPhase ? "minimum phase" : "linear phase", sr,
                             motion.numMoving == 0 ? "static" : (motion.numMoving == 1 ? "1 xover, 40 Hz, 2 oct" : "5 xovers, 40 Hz"),
                             st.meanUs, st.worstUs, st.disturbedUs, 64.0 / sr * 1.0e6);
            }

    std::printf ("\nTable 4: structural changes in linear-phase mode, stereo, 6 bands: time of the 64-sample call that carries the change, microseconds (median / 95 %% of 200 changes)\n");
    std::printf ("  rate      | slope change: 5 designs at once | switch from minimum to linear phase | an ordinary call (mean)\n");
    for (double sr : { 48000.0, 96000.0, 192000.0, 384000.0 })
    {
        Harness h (sr, 2);
        auto s = makeSettings (6, CrossoverSlope::dB24, CrossoverMode::LinearPhase);
        h.xover.setSettings (s);
        h.xover.reset();
        std::vector<double> slopeTimes, modeTimes;
        double ordinary = 0.0;
        int ordinaryCalls = 0;

        for (int i = 0; i < 200; ++i)
        {
            for (int k = 0; k < 40; ++k, ++ordinaryCalls)
                ordinary += h.processBlock (64) * 1.0e6;
            s.slope = (i % 2 == 0) ? CrossoverSlope::dB48 : CrossoverSlope::dB24;
            h.xover.setSettings (s);
            slopeTimes.push_back (h.processBlock (64) * 1.0e6);
        }
        for (int i = 0; i < 400; ++i)
        {
            for (int k = 0; k < 40; ++k)
                h.processBlock (64);
            s.mode = (i % 2 == 0) ? CrossoverMode::MinimumPhase : CrossoverMode::LinearPhase;
            s.crossoverHz[0] = 100.0 + i; // so that all the way back the filters really are designed afresh
            s.crossoverHz[1] = 400.0 + i;
            s.crossoverHz[2] = 1500.0 + i;
            s.crossoverHz[3] = 5000.0 + i;
            s.crossoverHz[4] = 11000.0 + i;
            h.xover.setSettings (s);
            const double t = h.processBlock (64) * 1.0e6;
            if (s.mode == CrossoverMode::LinearPhase)
                modeTimes.push_back (t);
        }

        std::sort (slopeTimes.begin(), slopeTimes.end());
        std::sort (modeTimes.begin(), modeTimes.end());
        std::printf ("  %6.0f Hz |        %7.1f / %7.1f        |          %7.1f / %7.1f          |   %.1f\n", sr,
                     slopeTimes[slopeTimes.size() / 2], slopeTimes[slopeTimes.size() * 95 / 100],
                     modeTimes[modeTimes.size() / 2], modeTimes[modeTimes.size() * 95 / 100], ordinary / ordinaryCalls);
    }
    return 0;
}
