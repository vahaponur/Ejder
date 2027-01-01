// Small-signal frequency response (the voicing) of every style.
//
// A sine at -60 dBFS, far below every knee, is measured at eleven frequencies for drive 0, 0.5
// and 1: gain in dB including the loudness compensation, so the figures also show how much hotter
// than nominal a quiet signal comes out once the compensation has been set for a saturating one.
// Processing rate 96 kHz over a 48 kHz base rate.
//
// Usage: bench_styles_response [style name substring]

#include "ejder/Styles.h"

#include <cstdio>
#include <cstring>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kRate = 96000.0, kBaseRate = 48000.0;
constexpr int kBlock = 512;
constexpr double kFrequencies[] = { 30.0, 60.0, 120.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0, 12000.0, 16000.0 };

double gainDbAt (Style style, float drive, double freqHz)
{
    StyleProcessor p;
    p.prepare (kRate, kBaseRate, kBlock, 1);
    p.setStyle (style);

    const double amplitude = dbToGain (-60.0), w = kTwoPi * freqHz / kRate;
    const int settle = 96000, analyse = 96000; // one second each: a whole number of periods of every test frequency
    std::vector<float> x ((size_t) (settle + analyse));
    for (size_t i = 0; i < x.size(); ++i)
        x[i] = (float) (amplitude * std::sin (w * (double) i));
    for (size_t pos = 0; pos < x.size(); pos += kBlock)
    {
        float* io = x.data() + pos;
        p.process (&io, 1, (int) std::min ((size_t) kBlock, x.size() - pos), drive, drive);
    }

    double re = 0.0, im = 0.0;
    for (int i = settle; i < settle + analyse; ++i)
    {
        re += (double) x[(size_t) i] * std::sin (w * (double) i);
        im += (double) x[(size_t) i] * std::cos (w * (double) i);
    }
    return gainToDb (2.0 * std::sqrt (re * re + im * im) / (double) analyse / amplitude, -200.0);
}
} // namespace

int main (int argc, char** argv)
{
    const char* filter = argc > 1 ? argv[1] : nullptr;

    std::printf ("Gain in dB for a -60 dBFS sine (fundamental only), processing rate %.0f Hz\n", kRate);
    std::printf ("%-13s %5s |", "style", "drive");
    for (double f : kFrequencies)
        std::printf (" %6.0f", f);
    std::printf ("\n");

    for (int s = 0; s < kNumStyles; ++s)
    {
        if (filter != nullptr && std::strstr (kStyleInfo[s].name, filter) == nullptr)
            continue;
        for (float drive : { 0.0f, 0.5f, 1.0f })
        {
            std::printf ("%-13s %5.2f |", kStyleInfo[s].name, (double) drive);
            for (double f : kFrequencies)
                std::printf (" %6.1f", gainDbAt ((Style) s, drive, f));
            std::printf ("\n");
        }
    }
    return 0;
}
