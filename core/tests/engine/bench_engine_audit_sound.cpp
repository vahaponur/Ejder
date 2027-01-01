// Independent audit measurements of what the user hears, taken through the whole Engine with one
// band (ARCHITECTURE.md 4.4): aliasing against quality, level compensation, DC and low end,
// drive law. Prints tables; decides nothing.
//
//   bench_engine_audit_sound [alias|level|dc|thd|all] [sampleRate]
//   bench_engine_audit_sound law|lawfine|lowend sampleRate [style index ...]     (the voicing targets of 4.4)
//
// Sines are placed on an odd FFT bin of a 65536-point transform ("coherent sampling"), so every
// harmonic falls exactly on a bin, no window is needed, and anything that is not on a multiple of
// the fundamental's bin below Nyquist is not a harmonic: an alias product, noise or a sub-tone.

#include "audit_util.h"

using namespace audit;

namespace
{
const Style kRepresentative[] = { Style::WarmPentode, Style::HotTape, Style::Transformer, Style::CrunchAmp, Style::HardClip,
                                  Style::Foldback, Style::BitCrush, Style::Exciter, Style::Sputter };

void aliasTable (double rate, bool audibleOnly)
{
    std::printf ("\nALIASING  %.0f Hz, drive 0.7, sine at -6 dBFS. Strongest non-harmonic component %s in dB relative to the\n"
                 "fundamental (and where it sits), per quality.  thd = harmonics / fundamental at 8x.\n", rate,
                 audibleOnly ? "up to 20 kHz" : "up to Nyquist");
    std::printf ("%-13s %5s | %16s %16s %16s %16s | %7s\n", "style", "f", "1x", "2x", "4x", "8x", "thd 8x");
    for (Style style : kRepresentative)
        for (double freq : { 1000.0, 5000.0 })
        {
            std::printf ("%-13s %5.0f |", styleInfo (style).name, freq);
            double thd = 0.0;
            for (int q = 0; q < kNumQualities; ++q)
            {
                const int bin = oddBin (freq, rate);
                const auto out = renderStyle (style, 0.7, (Quality) q, rate, coherentSine (bin, dbToGain (-6.0)));
                const Spectrum s (out, bin, audibleOnly ? (int) (20000.0 * kFftSize / rate) : 0);
                std::printf (" %7.1f @%6.0f |", s.worstNonHarmonicDb, s.worstNonHarmonicBin * rate / kFftSize);
                thd = s.thdDb;
            }
            std::printf (" %7.1f\n", thd);
        }
}

void levelTable (double rate, Quality quality)
{
    const auto pink = pinkNoise (rate, -18.0, 7);
    std::printf ("\nLEVEL COMPENSATION  %.0f Hz, %dx, pink noise 20 Hz..20 kHz at -18 dBFS RMS. Output RMS minus input RMS in dB.\n",
                 rate, oversamplingFactor (quality));
    std::printf ("%-13s", "drive");
    for (int d = 1; d <= 10; ++d)
        std::printf (" %6.1f", d * 0.1);
    std::printf (" |   min    max  tol | K-weighted min max\n");
    const std::vector<float> reference (pink.begin() + kSettle, pink.begin() + kSettle + kFftSize);
    const double referenceK = kWeightedDb (reference, rate);
    for (int s = 0; s < kNumStyles; ++s)
    {
        std::printf ("%-13s", kStyleInfo[s].name);
        double lo = 1.0e9, hi = -1.0e9, loK = 1.0e9, hiK = -1.0e9;
        for (int d = 1; d <= 10; ++d)
        {
            const auto out = renderStyle ((Style) s, d * 0.1, quality, rate, pink);
            const double change = rmsDb (out) - rmsDb (reference), changeK = kWeightedDb (out, rate) - referenceK;
            loK = std::min (loK, changeK);
            hiK = std::max (hiK, changeK);
            lo = std::min (lo, change);
            hi = std::max (hi, change);
            std::printf (" %6.2f", change);
        }
        const double tolerance = isAnalog ((Style) s) ? 1.5 : 3.0;
        std::printf (" | %5.2f %6.2f  %.1f %3s | %5.2f %5.2f %s\n", lo, hi, tolerance, (lo < -tolerance || hi > tolerance) ? "OUT" : "",
                     loK, hiK, (loK < -tolerance || hiK > tolerance) ? "OUT" : "");
    }
}

void dcTable (double rate)
{
    std::printf ("\nDC AND LOW END  %.0f Hz, 2x.  dc: mean of the output for a -6 dBFS 1 kHz sine at drive 0.7 (dBFS).\n"
                 "30 Hz, 60 Hz: gain of a -30 dBFS sine at drive 0.1 relative to the gain at 1 kHz (dB).\n", rate);
    std::printf ("%-13s %8s %8s %8s %9s\n", "style", "dc", "30 Hz", "60 Hz", "1k gain");
    for (int s = 0; s < kNumStyles; ++s)
    {
        const int bin1k = oddBin (1000.0, rate);
        const Spectrum driven (renderStyle ((Style) s, 0.7, Quality::x2, rate, coherentSine (bin1k, dbToGain (-6.0))), bin1k);
        double gain[3];
        int i = 0;
        for (double f : { 30.0, 60.0, 1000.0 })
        {
            const int bin = oddBin (f, rate);
            const Spectrum sp (renderStyle ((Style) s, 0.1, Quality::x2, rate, coherentSine (bin, dbToGain (-30.0))), bin);
            gain[i++] = sp.fundamentalDb + 30.0;
        }
        std::printf ("%-13s %8.1f %8.2f %8.2f %9.2f\n", kStyleInfo[s].name, driven.dcDb, gain[0] - gain[2], gain[1] - gain[2], gain[2]);
    }
}

void thdTable (double rate, double freq, double levelDb, bool fine)
{
    const std::vector<double> drives = fine ? std::vector<double> { 0.02, 0.05, 0.1, 0.2, 0.33, 0.5, 0.66, 0.8, 0.9, 1.0 }
                                            : std::vector<double> { 0.1, 0.33, 0.66, 1.0 };
    std::printf ("\nDRIVE LAW  %.0f Hz, 4x, %.0f Hz sine at %.0f dBFS. THD in %% (harmonics / fundamental); in brackets everything\n"
                 "that is not the fundamental (THD+N) where that differs. Last column: fundamental at drive 1 re input, dB.\n", rate, freq, levelDb);
    std::printf ("%-13s", "style");
    for (double d : drives)
        std::printf (fine ? " %6.2f" : " %14.2f", d);
    std::printf (" | fund\n");
    for (int s = 0; s < kNumStyles; ++s)
    {
        std::printf ("%-13s", kStyleInfo[s].name);
        double previous = -1.0, fundamental = 0.0;
        bool monotonic = true;
        for (double drive : drives)
        {
            const int bin = oddBin (freq, rate);
            const Spectrum sp (renderStyle ((Style) s, drive, Quality::x4, rate, coherentSine (bin, dbToGain (levelDb))), bin);
            const double thd = 100.0 * dbToGain (sp.thdDb), thdn = 100.0 * dbToGain (sp.thdPlusNoiseDb);
            if (fine)
                std::printf (" %6.2f", std::min (thdn, 9999.0));
            else if (thdn > 1.3 * thd + 0.01)
                std::printf (" %6.2f (%5.1f)", thd, std::min (thdn, 9999.0));
            else
                std::printf (" %6.2f        ", std::min (thd, 9999.0));
            monotonic = monotonic && thdn > previous;
            previous = thdn;
            fundamental = sp.fundamentalDb - levelDb;
        }
        std::printf (" | %5.1f %s\n", fundamental, monotonic ? "" : "NOT MONOTONIC");
    }
}
// The voicing specification's drive law (ARCHITECTURE.md 4.4): THD in % at five drive settings and three
// input levels, measured where the style works (Transformer and Warmth at 80 Hz, Exciter at 5 kHz,
// everything else at 1 kHz) and as THD+N for the two styles whose products are not harmonics.
double lawFrequency (Style s)
{
    return (s == Style::Transformer || s == Style::Warmth) ? 80.0 : s == Style::Exciter ? 5000.0 : 1000.0;
}

double lawDistortion (Style s, double drive, double levelDb, double rate)
{
    const int bin = oddBin (lawFrequency (s), rate);
    const Spectrum sp (renderStyle (s, drive, Quality::x4, rate, coherentSine (bin, dbToGain (levelDb))), bin);
    const bool noiseLike = s == Style::BitCrush || s == Style::Decimate;
    return 100.0 * dbToGain (noiseLike ? sp.thdPlusNoiseDb : sp.thdDb);
}

void lawTable (double rate, const std::vector<int>& styles, bool fine)
{
    std::vector<double> drives { 0.02, 0.10, 0.33, 0.66, 1.00 };
    if (fine)
    {
        drives.clear();
        for (int i = 0; i <= 20; ++i)
            drives.push_back (i == 0 ? 0.02 : 0.05 * i);
    }
    std::printf ("\nDRIVE LAW  %.0f Hz, 4x. THD %% (THD+N for Bit Crush, Decimate) at -18 / -12 / -6 dBFS.\n%-13s lvl", rate, "style");
    for (double d : drives)
        std::printf (fine ? " %6.2f" : " %7.2f", d);
    std::printf ("\n");
    for (int s : styles)
        for (double level : { -18.0, -12.0, -6.0 })
        {
            std::printf ("%-13s %3.0f", level == -18.0 ? kStyleInfo[s].name : "", level);
            std::string notes;
            double previous = 0.0;
            for (size_t i = 0; i < drives.size(); ++i)
            {
                const double thd = lawDistortion ((Style) s, drives[i], level, rate);
                std::printf (fine ? " %6.2f" : " %7.2f", std::min (thd, 9999.0));
                if (thd < 0.97 * previous - 0.02)
                    notes += " FALLS";
                previous = thd;
                if (! fine && level == -12.0)
                {
                    constexpr double lo[5] = { 0.0, 0.1, 1.0, 8.0, 20.0 }, hi[5] = { 1.0, 3.0, 10.0, 35.0, 1.0e9 };
                    if (thd < lo[i] || thd > hi[i])
                        notes += " OUT@" + std::to_string (drives[i]).substr (0, 4);
                }
                if (! fine && i == 0 && thd >= 1.0)
                    notes += " ONSET";
            }
            std::printf (" |%s\n", notes.c_str());
        }
}

// Small-signal response of a style at drive 0.1 relative to its response at 1 kHz, in dB.
void lowEndTable (double rate, const std::vector<int>& styles)
{
    std::printf ("\nLOW END  %.0f Hz, 4x, -30 dBFS sine at drive 0.1: gain relative to 1 kHz in dB\n%-13s", rate, "style");
    const std::vector<double> freqs { 20.0, 30.0, 40.0, 60.0, 100.0, 200.0 };
    for (double f : freqs)
        std::printf (" %7.0f", f);
    std::printf (" | 1k gain\n");
    for (int s : styles)
    {
        auto gainAt = [&] (double f)
        {
            const int bin = oddBin (f, rate);
            return Spectrum (renderStyle ((Style) s, 0.1, Quality::x4, rate, coherentSine (bin, dbToGain (-30.0))), bin).fundamentalDb + 30.0;
        };
        const double reference = gainAt (1000.0);
        std::printf ("%-13s", kStyleInfo[s].name);
        for (double f : freqs)
            std::printf (" %7.2f", gainAt (f) - reference);
        std::printf (" | %6.2f\n", reference);
    }
}
} // namespace

int main (int argc, char** argv)
{
    const std::string what = argc > 1 ? argv[1] : "all";
    const double rate = argc > 2 ? std::atof (argv[2]) : 48000.0;
    const bool all = what == "all";

    if (all || what == "alias")
    {
        aliasTable (rate, true);
        aliasTable (rate, false);
    }
    if (all || what == "level")
    {
        levelTable (rate, Quality::x2);
        if (argc > 3)
            levelTable (rate, (Quality) std::atoi (argv[3]));
    }
    if (all || what == "dc")
        dcTable (rate);
    if (what == "law" || what == "lawfine" || what == "lowend")
    {
        std::vector<int> styles;
        for (int i = 3; i < argc; ++i)
            styles.push_back (std::atoi (argv[i]));
        if (styles.empty())
            for (int s = 0; s < kNumStyles; ++s)
                styles.push_back (s);
        if (what == "lowend")
            lowEndTable (rate, styles);
        else
            lawTable (rate, styles, what == "lawfine");
        return 0;
    }
    if (all || what == "thd")
        thdTable (rate, argc > 3 ? std::atof (argv[3]) : 1000.0, argc > 4 ? std::atof (argv[4]) : -12.0, argc > 5);
    return 0;
}
