// Loudness calibration of the styles.
//
//   bench_styles_calibrate            prints the compensation table for core/src/styles/StyleLevels.cpp:
//                                     minus the RMS gain of every style, uncompensated, at 33 drive
//                                     settings, for pink noise at -18 dBFS RMS (96 kHz over 48 kHz).
//   bench_styles_calibrate --check    measures what is left with the compensation in place: the
//                                     deviation of the output RMS from the input RMS at -18 dBFS for
//                                     several rate configurations, and the drift at -30 and -8 dBFS.
//
// The test signal is pink noise synthesised in the frequency domain: every FFT bin from 20 Hz to
// 20 kHz gets the magnitude 1 / sqrt (f) and a random phase, everything else is zero. It is
// therefore exactly pink, exactly band-limited to the audio band at any processing rate (what an
// ideal oversampler would deliver) and periodic, so a measurement over one period is free of
// start-up effects once the processor has been warmed up with the end of the previous period.

#include "ejder/FFT.h"
#include "ejder/Styles.h"

#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace ejder;

namespace
{
constexpr int kBlock = 512;

/** One period of pink noise (20 Hz .. 20 kHz) with the given RMS; about 5.5 seconds long. */
std::vector<float> makePinkNoise (double sampleRate, double rmsDb, uint64_t seed)
{
    int order = 18;
    while ((double) (1 << order) < sampleRate * 5.0)
        ++order;
    const int n = 1 << order;

    FFTd fft (order);
    std::vector<std::complex<double>> spectrum ((size_t) fft.numBins());
    uint64_t state = seed * 0x9E3779B97F4A7C15ull + 0x2545F4914F6CDD1Dull;
    for (int k = 1; k < fft.numBins() - 1; ++k)
    {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        const double phase = kTwoPi * (double) (state >> 11) / 9007199254740992.0;
        const double freq = (double) k * sampleRate / (double) n;
        if (freq >= 20.0 && freq <= 20000.0)
            spectrum[(size_t) k] = std::polar (1.0 / std::sqrt (freq), phase);
    }

    std::vector<double> time ((size_t) n);
    fft.inverse (spectrum.data(), time.data());

    double sumSquares = 0.0;
    for (double v : time)
        sumSquares += v * v;
    const double scale = dbToGain (rmsDb) / std::sqrt (sumSquares / (double) n);

    std::vector<float> noise ((size_t) n);
    for (int i = 0; i < n; ++i)
        noise[(size_t) i] = (float) (time[(size_t) i] * scale);
    return noise;
}

double rmsDbOf (const std::vector<float>& x)
{
    double sumSquares = 0.0;
    for (float v : x)
        sumSquares += (double) v * v;
    return 10.0 * std::log10 (std::max (sumSquares / (double) x.size(), 1.0e-30));
}

/** RMS gain in dB of a style for one period of the noise, in the steady state. */
double measureGainDb (Style style, float drive, const std::vector<float>& noise, double rate, double baseRate, bool compensated)
{
    StyleProcessor p;
    p.prepare (rate, baseRate, kBlock, 1);
    p.setStyle (style);
    p.setLevelCompensationEnabled (compensated);

    // Warm up with the last quarter of the period, then process the whole period.
    const size_t n = noise.size(), warmUp = n / 4;
    std::vector<float> signal (warmUp + n);
    std::copy (noise.end() - (long) warmUp, noise.end(), signal.begin());
    std::copy (noise.begin(), noise.end(), signal.begin() + (long) warmUp);

    for (size_t pos = 0; pos < signal.size(); pos += kBlock)
    {
        float* channel = signal.data() + pos;
        p.process (&channel, 1, (int) std::min ((size_t) kBlock, signal.size() - pos), drive, drive);
    }

    const std::vector<float> out (signal.begin() + (long) warmUp, signal.end());
    return rmsDbOf (out) - rmsDbOf (noise);
}

void printTable()
{
    const auto noise = makePinkNoise (96000.0, -18.0, 1);
    std::printf ("constexpr float kCompensationDb[kNumStyles][StyleProcessor::kCompensationPoints] = {\n");
    for (int s = 0; s < kNumStyles; ++s)
    {
        std::printf ("    // %s\n    { ", kStyleInfo[s].name);
        for (int i = 0; i < StyleProcessor::kCompensationPoints; ++i)
        {
            const float drive = (float) i / (float) (StyleProcessor::kCompensationPoints - 1);
            const double gain = measureGainDb ((Style) s, drive, noise, 96000.0, 48000.0, false);
            std::printf ("%.3ff%s", -gain, i + 1 < StyleProcessor::kCompensationPoints ? ", " : " },\n");
        }
        std::fflush (stdout);
    }
    std::printf ("};\n");
}

struct Range
{
    double low = 1.0e9, high = -1.0e9;

    void add (double v)
    {
        low = std::min (low, v);
        high = std::max (high, v);
    }
};

void check (const char* filter)
{
    struct Config
    {
        const char* name;
        double rate, base;
    };
    const Config configs[] = { { "48k/1x", 48000.0, 48000.0 }, { "96k/2x", 96000.0, 48000.0 }, { "192k/4x", 192000.0, 48000.0 }, { "88.2k/2x", 88200.0, 44100.0 } };
    constexpr int numDrives = 25; // 0, 1/24 .. 1: mostly between the points of the table

    std::printf ("Output RMS minus input RMS in dB, pink noise, range over %d drive settings (min .. max).\n", numDrives);
    std::printf ("%-13s", "style");
    for (const auto& c : configs)
        std::printf (" | %-8s -18 dBFS ", c.name);
    std::printf (" | 96k/2x  -30 dBFS   | 96k/2x   -8 dBFS\n");

    std::vector<std::vector<float>> noises;
    for (const auto& c : configs)
        noises.push_back (makePinkNoise (c.rate, -18.0, 2)); // not the realisation used for the calibration
    const auto quiet = makePinkNoise (96000.0, -30.0, 2), loud = makePinkNoise (96000.0, -8.0, 2);

    for (int s = 0; s < kNumStyles; ++s)
    {
        if (filter != nullptr && std::strstr (kStyleInfo[s].name, filter) == nullptr)
            continue;

        std::printf ("%-13s", kStyleInfo[s].name);
        for (size_t c = 0; c < std::size (configs); ++c)
        {
            Range r;
            for (int i = 0; i < numDrives; ++i)
                r.add (measureGainDb ((Style) s, (float) i / (float) (numDrives - 1), noises[c], configs[c].rate, configs[c].base, true));
            std::printf (" | %+7.2f .. %+6.2f ", r.low, r.high);
        }
        for (const auto* noise : { &quiet, &loud })
        {
            Range r;
            for (int i = 0; i < numDrives; ++i)
                r.add (measureGainDb ((Style) s, (float) i / (float) (numDrives - 1), *noise, 96000.0, 48000.0, true));
            std::printf (" | %+7.2f .. %+6.2f ", r.low, r.high);
        }
        std::printf ("\n");
        std::fflush (stdout);
    }
}
} // namespace

int main (int argc, char** argv)
{
    if (argc > 1 && std::strcmp (argv[1], "--check") == 0)
        check (argc > 2 ? argv[2] : nullptr);
    else
        printTable();
    return 0;
}
