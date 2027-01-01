// Loudness of the styles: the baked compensation keeps pink noise at -18 dBFS RMS at its level
// across the whole drive range, at every oversampling factor; small signals pass at unity when
// the drive is low; and the drift of the (static) compensation at other input levels is reported.

#include "tfw.h"

#include "ejder/FFT.h"
#include "ejder/Styles.h"

#include <complex>
#include <cstdint>
#include <cstring>
#include <vector>

using namespace ejder;

namespace
{
constexpr int kBlock = 512;

/** One period of pink noise, 20 Hz .. 20 kHz, synthesised in the frequency domain (magnitude
    1 / sqrt (f), random phases): exactly pink, band-limited to the audio band at any rate - what an
    ideal oversampler delivers - and periodic. About 2.7 seconds long. */
std::vector<float> makePinkNoise (double sampleRate, double rmsDb, uint64_t seed)
{
    int order = 17;
    while ((double) (1 << order) < sampleRate * 2.5)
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

double rmsDbOf (const float* x, size_t n)
{
    double sumSquares = 0.0;
    for (size_t i = 0; i < n; ++i)
        sumSquares += (double) x[i] * x[i];
    return 10.0 * std::log10 (std::max (sumSquares / (double) n, 1.0e-30));
}

/** Steady-state RMS gain in dB for one period of a periodic signal. */
double gainDb (Style style, float drive, const std::vector<float>& signal, double rate, double baseRate)
{
    StyleProcessor p;
    p.prepare (rate, baseRate, kBlock, 1);
    p.setStyle (style);

    const size_t n = signal.size(), warmUp = n / 4;
    std::vector<float> x (warmUp + n);
    std::copy (signal.end() - (long) warmUp, signal.end(), x.begin());
    std::copy (signal.begin(), signal.end(), x.begin() + (long) warmUp);
    for (size_t pos = 0; pos < x.size(); pos += kBlock)
    {
        float* io = x.data() + pos;
        p.process (&io, 1, (int) std::min ((size_t) kBlock, x.size() - pos), drive, drive);
    }
    return rmsDbOf (x.data() + warmUp, n) - rmsDbOf (signal.data(), n);
}

/** The "analog" styles are held to +/-1.5 dB, the others to +/-3 dB. */
double toleranceFor (int style)
{
    const char* c = kStyleInfo[style].category;
    const bool wide = std::strcmp (c, "Fold") == 0 || std::strcmp (c, "Digital") == 0 || std::strcmp (c, "Broken") == 0;
    return wide ? 3.0 : 1.5;
}

struct Range
{
    double low = 1.0e9, high = -1.0e9;

    void add (double v)
    {
        low = std::min (low, v);
        high = std::max (high, v);
    }

    double magnitude() const { return std::max (std::abs (low), std::abs (high)); }
};

constexpr int kNumDrives = 17; // 0, 1/16 .. 1: half of them between the points of the baked table
float driveAt (int i) { return (float) i / (float) (kNumDrives - 1); }
} // namespace

//======================================================================================
TEST_CASE ("pink noise at -18 dBFS keeps its level across the drive range, at every oversampling factor")
{
    struct Config
    {
        const char* name;
        double rate, base;
    };
    const Config configs[] = { { "48k 1x", 48000.0, 48000.0 }, { "96k 2x", 96000.0, 48000.0 }, { "192k 4x", 192000.0, 48000.0 },
                               { "384k 8x", 384000.0, 48000.0 }, { "44.1k 1x", 44100.0, 44100.0 }, { "88.2k 2x", 88200.0, 44100.0 } };

    std::vector<std::vector<float>> noises;
    for (const auto& c : configs)
        noises.push_back (makePinkNoise (c.rate, -18.0, 77)); // not the realisation the table was calibrated with

    std::printf ("    output RMS - input RMS in dB, range over %d drive settings\n    %-13s", kNumDrives, "");
    for (const auto& c : configs)
        std::printf (" %15s", c.name);
    std::printf ("   limit\n");

    for (int s = 0; s < kNumStyles; ++s)
    {
        const double tolerance = toleranceFor (s);
        std::printf ("    %-13s", kStyleInfo[s].name);
        for (size_t c = 0; c < std::size (configs); ++c)
        {
            Range r;
            for (int i = 0; i < kNumDrives; ++i)
                r.add (gainDb ((Style) s, driveAt (i), noises[c], configs[c].rate, configs[c].base));
            std::printf (" %+6.2f .. %+5.2f", r.low, r.high);
            CHECK_MSG (r.magnitude() <= tolerance, "%s at %s: %+.2f .. %+.2f dB, allowed +/-%.1f", kStyleInfo[s].name, configs[c].name, r.low, r.high, tolerance);
        }
        std::printf ("   +/-%.1f\n", tolerance);
    }
}

TEST_CASE ("the compensation is static: its drift at -30 and -8 dBFS (reported)")
{
    // A fixed gain per drive setting cannot follow the input level: a saturator compresses a hot
    // signal more than the one the table was measured with, and a quiet one less. In the limit of
    // a fully saturated style the output level does not depend on the input at all, so the drift
    // approaches the level difference itself (+12 dB at -30 dBFS, -10 dB at -8 dBFS).
    const double rate = 96000.0, base = 48000.0;
    const auto quiet = makePinkNoise (rate, -30.0, 78), loud = makePinkNoise (rate, -8.0, 78);

    std::printf ("    output RMS - input RMS in dB, range over %d drive settings (96 kHz, 2x)\n", kNumDrives);
    std::printf ("    %-13s %19s %19s\n", "", "-30 dBFS in", "-8 dBFS in");
    for (int s = 0; s < kNumStyles; ++s)
    {
        Range q, l;
        for (int i = 0; i < kNumDrives; ++i)
        {
            q.add (gainDb ((Style) s, driveAt (i), quiet, rate, base));
            l.add (gainDb ((Style) s, driveAt (i), loud, rate, base));
        }
        std::printf ("    %-13s   %+7.2f .. %+6.2f   %+7.2f .. %+6.2f\n", kStyleInfo[s].name, q.low, q.high, l.low, l.high);

        // Whatever the style does, it cannot come out more than the level difference hotter (plus the
        // tolerance of the compensation itself) at the quiet level, or quieter at the loud one.
        CHECK_MSG (q.high <= 12.0 + toleranceFor (s) && l.low >= -10.0 - toleranceFor (s), "%s: drift beyond the level difference", kStyleInfo[s].name);
        // At the bottom of the knob every style is close to linear, so there the level must hold
        // at any input level. Fuzz and Sputter starve a quiet signal at any setting, by design.
        if ((Style) s != Style::Fuzz && (Style) s != Style::Sputter)
        {
            const double atZeroQuiet = gainDb ((Style) s, 0.0f, quiet, rate, base), atZeroLoud = gainDb ((Style) s, 0.0f, loud, rate, base);
            CHECK_MSG (std::abs (atZeroQuiet) <= 1.5, "%s: %+.2f dB at drive 0 for -30 dBFS", kStyleInfo[s].name, atZeroQuiet);
            CHECK_MSG (std::abs (atZeroLoud) <= 3.0, "%s: %+.2f dB at drive 0 for -8 dBFS", kStyleInfo[s].name, atZeroLoud);
        }
    }
}

//======================================================================================
TEST_CASE ("small signals pass at unity gain when the drive is low")
{
    // A 1 kHz sine at -50 dBFS, drive 0: measured by correlation with the input over a whole
    // number of periods, so only the fundamental counts.
    const double rate = 96000.0;
    const int settle = 48000, analyse = 48000;
    const double amplitude = dbToGain (-50.0), w = kTwoPi * 1000.0 / rate;

    std::printf ("    gain at 1 kHz for a -50 dBFS sine, drive 0 (dB):\n");
    for (int s = 0; s < kNumStyles; ++s)
    {
        StyleProcessor p;
        p.prepare (rate, 48000.0, kBlock, 1);
        p.setStyle ((Style) s);
        std::vector<float> x ((size_t) (settle + analyse));
        for (size_t i = 0; i < x.size(); ++i)
            x[i] = (float) (amplitude * std::sin (w * (double) i));
        for (size_t pos = 0; pos < x.size(); pos += kBlock)
        {
            float* io = x.data() + pos;
            p.process (&io, 1, (int) std::min ((size_t) kBlock, x.size() - pos), 0.0f, 0.0f);
        }
        double re = 0.0, im = 0.0;
        for (int i = settle; i < settle + analyse; ++i)
        {
            re += (double) x[(size_t) i] * std::sin (w * (double) i);
            im += (double) x[(size_t) i] * std::cos (w * (double) i);
        }
        const double gain = gainToDb (2.0 * std::sqrt (re * re + im * im) / (double) analyse / amplitude);
        std::printf ("      %-13s %+7.2f\n", kStyleInfo[s].name, gain);

        // Polarity: no style inverts. (Its output will be mixed with the dry signal.) re is the part of
        // the output in phase with the input; Sputter lets nothing through at this level.
        if ((Style) s != Style::Sputter)
            CHECK_MSG (re > 0.0 && std::abs (im) < re, "%s: output is %.0f degrees away from the input", kStyleInfo[s].name, std::atan2 (im, re) * 180.0 / kPi);

        // Where unity makes sense: everywhere except the amplifiers (their voicing is the point: the
        // level is balanced for a full spectrum, not at 1 kHz), Diode (its gain path adds to the clean
        // signal), and the two starved styles, which have next to no gain for a signal this small.
        const Style style = (Style) s;
        const bool voiced = std::strcmp (kStyleInfo[s].category, "Amp") == 0 || style == Style::Diode || style == Style::Fuzz || style == Style::Sputter;
        if (! voiced)
            CHECK_MSG (std::abs (gain) <= 1.0, "%s: %+.2f dB", kStyleInfo[s].name, gain);
    }
}

//======================================================================================
TEST_CASE ("the baked compensation tables are sane and compensationDb() interpolates them")
{
    for (int s = 0; s < kNumStyles; ++s)
    {
        const Style style = (Style) s;
        float previous = StyleProcessor::compensationDb (style, 0.0f);
        bool allZero = true;
        for (int i = 0; i < StyleProcessor::kCompensationPoints; ++i)
        {
            const float drive = (float) i / (float) (StyleProcessor::kCompensationPoints - 1);
            const float db = StyleProcessor::compensationDb (style, drive);
            CHECK (std::isfinite (db));
            CHECK_MSG (std::abs (db) < 45.0f, "%s: %.1f dB at drive %.3f", kStyleInfo[s].name, (double) db, (double) drive); // Lead Amp starts at -44 dB
            CHECK_MSG (std::abs (db - previous) < 2.5f, "%s: jump of %.2f dB before drive %.3f", kStyleInfo[s].name, (double) (db - previous), (double) drive);
            allZero = allZero && db == 0.0f;

            // Half way to the next point: the mean of the two.
            if (i + 1 < StyleProcessor::kCompensationPoints)
            {
                const float next = StyleProcessor::compensationDb (style, (float) (i + 1) / (float) (StyleProcessor::kCompensationPoints - 1));
                const float mid = StyleProcessor::compensationDb (style, ((float) i + 0.5f) / (float) (StyleProcessor::kCompensationPoints - 1));
                CHECK_NEAR (mid, 0.5f * (db + next), 1.0e-3);
            }
            previous = db;
        }
        CHECK_MSG (! allZero, "%s: the table has not been calibrated", kStyleInfo[s].name);

        // Out-of-range and non-finite arguments are clamped.
        CHECK_NEAR (StyleProcessor::compensationDb (style, -1.0f), StyleProcessor::compensationDb (style, 0.0f), 0.0);
        CHECK_NEAR (StyleProcessor::compensationDb (style, 2.0f), StyleProcessor::compensationDb (style, 1.0f), 0.0);
        CHECK (std::isfinite (StyleProcessor::compensationDb (style, std::nanf (""))));
    }
}

TFW_MAIN()
