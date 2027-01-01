// Harmonic signature of every style.
//
// For each style at drive 0.25, 0.5 and 0.85, a 100 Hz and a 1 kHz sine at -12 dBFS (peak) are
// processed at 192 kHz (base rate 48 kHz, i.e. four-times oversampling, which keeps aliasing out
// of the measurement). Printed per line: harmonics 2 .. 7 in dB relative to the fundamental,
// THD+N (everything that is not DC or fundamental, relative to the fundamental) and the output
// level in dBFS RMS.
//
// Usage: bench_styles_harmonics [style name substring, "" = all] [frequency in Hz, instead of the two defaults]
// A frequency has to fit the half-second analysis window a whole number of times: any multiple of 2 Hz does.

#include "ejder/Styles.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kRate = 192000.0, kBaseRate = 48000.0;
constexpr int kSettle = 192000;   // one second for envelopes and DC blockers to settle
constexpr int kAnalyse = 96000;   // half a second: a whole number of periods of both test tones
constexpr int kBlock = 512;

struct Spectrum
{
    double harmonicDb[8] {};  // [k]: harmonic k relative to the fundamental (k = 2 .. 7)
    double thdPercent = 0.0;
    double levelDb = 0.0;     // RMS, AC only
    double fundamentalDb = 0.0; // level of the fundamental relative to the input sine
};

/** Amplitude of the component at freqHz, by direct correlation over the buffer. */
double amplitudeAt (const std::vector<float>& x, double freqHz)
{
    double re = 0.0, im = 0.0;
    const double w = kTwoPi * freqHz / kRate;
    for (size_t n = 0; n < x.size(); ++n)
    {
        re += (double) x[n] * std::cos (w * (double) n);
        im -= (double) x[n] * std::sin (w * (double) n);
    }
    return 2.0 * std::sqrt (re * re + im * im) / (double) x.size();
}

Spectrum measure (Style style, float drive, double freqHz, double amplitude)
{
    StyleProcessor p;
    p.prepare (kRate, kBaseRate, kBlock, 1);
    p.setStyle (style);

    std::vector<float> signal ((size_t) (kSettle + kAnalyse));
    for (size_t n = 0; n < signal.size(); ++n)
        signal[n] = (float) (amplitude * std::sin (kTwoPi * freqHz * (double) n / kRate));

    for (size_t pos = 0; pos < signal.size(); pos += kBlock)
    {
        float* channel = signal.data() + pos;
        p.process (&channel, 1, (int) std::min ((size_t) kBlock, signal.size() - pos), drive, drive);
    }

    const std::vector<float> tail (signal.begin() + kSettle, signal.end());
    double sum = 0.0, sumSquares = 0.0;
    for (float v : tail)
    {
        sum += v;
        sumSquares += (double) v * v;
    }
    const double mean = sum / (double) tail.size();
    const double acPower = sumSquares / (double) tail.size() - mean * mean;

    Spectrum s;
    const double fundamental = amplitudeAt (tail, freqHz);
    for (int k = 2; k <= 7; ++k)
        s.harmonicDb[k] = gainToDb (amplitudeAt (tail, freqHz * k) / fundamental, -160.0);
    s.thdPercent = 100.0 * std::sqrt (std::max (0.0, acPower - 0.5 * fundamental * fundamental)) / (fundamental / std::sqrt (2.0));
    s.levelDb = 10.0 * std::log10 (std::max (acPower, 1.0e-30));
    s.fundamentalDb = gainToDb (fundamental / amplitude);
    return s;
}
} // namespace

int main (int argc, char** argv)
{
    const char* filter = argc > 1 ? argv[1] : nullptr;
    const double amplitude = dbToGain (-12.0);
    std::vector<double> frequencies { 100.0, 1000.0 };
    if (argc > 2)
        frequencies = { std::atof (argv[2]) };

    std::printf ("Sine at -12 dBFS, processing rate %.0f Hz. H2..H7 in dB re fundamental; level in dBFS RMS; fund = fundamental re input.\n", kRate);
    std::printf ("%-13s %5s %5s | %7s %7s %7s %7s %7s %7s | %8s %7s %6s\n", "style", "freq", "drive", "H2", "H3", "H4", "H5", "H6", "H7", "THD+N %", "level", "fund");

    for (int s = 0; s < kNumStyles; ++s)
    {
        if (filter != nullptr && std::strstr (kStyleInfo[s].name, filter) == nullptr)
            continue;

        for (double freq : frequencies)
        {
            for (float drive : { 0.25f, 0.5f, 0.85f })
            {
                const auto m = measure ((Style) s, drive, freq, amplitude);
                std::printf ("%-13s %5.0f %5.2f | %7.1f %7.1f %7.1f %7.1f %7.1f %7.1f | %8.3f %7.2f %6.2f\n",
                             kStyleInfo[s].name, freq, (double) drive,
                             m.harmonicDb[2], m.harmonicDb[3], m.harmonicDb[4], m.harmonicDb[5], m.harmonicDb[6], m.harmonicDb[7],
                             m.thdPercent, m.levelDb, m.fundamentalDb);
            }
        }
        std::printf ("\n");
    }
    return 0;
}
