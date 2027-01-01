// The voicing specification of ARCHITECTURE.md 4.4, measured the way it is written: through the
// Engine with one band at 48 kHz and four-times oversampling.
//
//   - the drive law: THD of a 1 kHz sine at five drive settings and three levels - never falling
//     with the drive, and at -12 dBFS inside the windows that define how the knob feels;
//   - the onset: next to nothing just above drive 0, which is exactly clean;
//   - the amplifier styles keep the low end; no style's DC blocker thins it.
//
// Transformer and Warmth are measured at 80 Hz and Exciter at 5 kHz, where they work; Bit Crush and
// Decimate by everything that is not the fundamental (their products are not harmonics).

#include "engine/audit_util.h"

using namespace audit;

namespace
{
constexpr double kRate = 48000.0;

double toneOf (Style s)
{
    return (s == Style::Transformer || s == Style::Warmth) ? 80.0 : s == Style::Exciter ? 5000.0 : 1000.0;
}

/** Distortion in per cent. */
double distortion (Style s, double drive, double levelDb)
{
    const int bin = oddBin (toneOf (s), kRate);
    const Spectrum sp (renderStyle (s, drive, Quality::x4, kRate, coherentSine (bin, dbToGain (levelDb))), bin);
    return 100.0 * dbToGain ((s == Style::BitCrush || s == Style::Decimate) ? sp.thdPlusNoiseDb : sp.thdDb);
}

/** Small-signal gain at freqHz relative to 1 kHz at drive 0.1, dB. */
double responseDb (Style s, double freqHz)
{
    auto gainAt = [s] (double f)
    {
        const int bin = oddBin (f, kRate);
        return Spectrum (renderStyle (s, 0.1, Quality::x4, kRate, coherentSine (bin, dbToGain (-30.0))), bin).fundamentalDb;
    };
    return gainAt (freqHz) - gainAt (1000.0);
}

constexpr double kDrives[5] = { 0.02, 0.10, 0.33, 0.66, 1.00 };
} // namespace

TEST_CASE ("drive law: never falling with the drive at -18, -12 and -6 dBFS, inside the windows at -12 dBFS")
{
    std::printf ("    THD %% at -12 dBFS, drive     0.02    0.10    0.33    0.66    1.00\n");

    for (int s = 0; s < kNumStyles; ++s)
    {
        const Style style = (Style) s;
        const char* name = kStyleInfo[s].name;

        for (double level : { -18.0, -12.0, -6.0 })
        {
            double thd[5];

            for (int i = 0; i < 5; ++i)
            {
                thd[i] = distortion (style, kDrives[i], level);
                // On these five settings. (Between them a wavefolder's THD is not monotonic once its
                // fundamental has passed through zero: Foldback, Sine Fold and Shred at the top.)
                if (i > 0)
                    CHECK_MSG (thd[i] >= 0.97 * thd[i - 1] - 0.02, "%s at %.0f dBFS: %.2f %% at drive %.2f after %.2f %%", name, level, thd[i],
                               kDrives[i], thd[i - 1]);
            }

            if (level != -12.0)
                continue;

            std::printf ("    %-13s             %7.2f %7.2f %7.2f %7.2f %7.2f\n", name, thd[0], thd[1], thd[2], thd[3], std::min (thd[4], 9999.0));
            CHECK_MSG (thd[0] < 1.0, "%s: %.2f %% at drive 0.02", name, thd[0]);
            CHECK_MSG (thd[1] >= 0.1 && thd[1] <= 3.0, "%s: %.2f %% at drive 0.10 (subtle colour: 0.1 .. 3)", name, thd[1]);
            CHECK_MSG (thd[2] >= 1.0 && thd[2] <= 10.0, "%s: %.2f %% at drive 0.33 (1 .. 10)", name, thd[2]);
            CHECK_MSG (thd[3] >= 8.0 && thd[3] <= 35.0, "%s: %.2f %% at drive 0.66 (clearly distorted: 8 .. 35)", name, thd[3]);
            // Worn Tape tops out lower by nature: its de-emphasis and worn top end take the harmonics away again.
            CHECK_MSG (thd[4] >= (style == Style::WornTape ? 17.0 : 20.0), "%s: %.2f %% at drive 1", name, thd[4]);
            CHECK_MSG (thd[4] >= 1.25 * thd[3], "%s: %.2f %% at drive 1 is not clearly more than %.2f %% at 0.66", name, thd[4], thd[3]);
        }
    }
}

TEST_CASE ("onset: the distortion falls away towards drive 0")
{
    for (int s = 0; s < kNumStyles; ++s)
    {
        const double atBottom = distortion ((Style) s, 0.002, -12.0), early = distortion ((Style) s, 0.02, -12.0);
        CHECK_MSG (atBottom < 0.15, "%s: %.3f %% at drive 0.002", kStyleInfo[s].name, atBottom);
        CHECK_MSG (atBottom <= early + 0.01, "%s: %.3f %% at drive 0.002, %.3f %% at 0.02", kStyleInfo[s].name, atBottom, early);
    }
}

TEST_CASE ("low end: the amplifiers keep it, and nobody's DC blocker thins it")
{
    for (Style style : { Style::CleanAmp, Style::CrunchAmp, Style::LeadAmp })
    {
        const double at20 = responseDb (style, 20.0), at40 = responseDb (style, 40.0), at80 = responseDb (style, 80.0);
        std::printf ("    %-11s 20 / 40 / 80 Hz against 1 kHz: %6.2f %6.2f %6.2f dB\n", styleInfo (style).name, at20, at40, at80);
        CHECK_MSG (at20 > -12.0, "%s: %.1f dB at 20 Hz", styleInfo (style).name, at20);
        CHECK_MSG (at40 > -6.0 && at80 > -6.0, "%s: %.1f dB at 40 Hz, %.1f dB at 80 Hz", styleInfo (style).name, at40, at80);
    }

    // Decimate's high-pass sat at 20 Hz and took 0.76 dB off a 30 Hz tone.
    CHECK_MSG (std::abs (responseDb (Style::Decimate, 30.0)) < 0.5, "Decimate: %.2f dB at 30 Hz", responseDb (Style::Decimate, 30.0));
}

TFW_MAIN()
