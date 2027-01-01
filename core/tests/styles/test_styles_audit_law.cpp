// Audit regression tests of two things that were measured wrong and corrected in the styles:
//   - Exciter and Warmth: turning the drive up must not take harmonics away (the amount used to
//     fall while the drive rose, which cost a full-scale source 12 dB of harmonics between half
//     and full drive);
//   - DC blocking must not thin out the bass: 30 Hz within 0.5 dB of 1 kHz at low drive for the
//     styles whose only low cut is their DC blocker (Hot Stack lost 1.3 dB, Fuzz 1.5, Rectify 0.8).

#include "tfw.h"
#include "ejder/Styles.h"

#include <vector>

using namespace ejder;

namespace
{
constexpr double kRate = 96000.0; // 2x over 48 kHz
constexpr int kLength = 96000, kSettle = 48000;

/** Amplitude of the component at freqHz in the second half of the processed tone. */
struct Tone
{
    std::vector<float> y;

    Tone (Style style, float drive, double freqHz, double amplitude)
    {
        StyleProcessor p;
        p.prepare (kRate, 48000.0, 512, 1);
        p.setStyle (style);
        y.resize ((size_t) kLength);
        for (int i = 0; i < kLength; ++i)
            y[(size_t) i] = (float) (amplitude * std::sin (kTwoPi * freqHz * i / kRate));
        float* io = y.data();
        p.process (&io, 1, kLength, drive, drive);
    }

    double at (double freqHz) const // whole numbers of periods fit: freqHz is a multiple of 2 Hz
    {
        double re = 0.0, im = 0.0;
        for (int i = kSettle; i < kLength; ++i)
        {
            re += y[(size_t) i] * std::cos (kTwoPi * freqHz * i / kRate);
            im += y[(size_t) i] * std::sin (kTwoPi * freqHz * i / kRate);
        }
        return 2.0 * std::sqrt (re * re + im * im) / (kLength - kSettle);
    }

    /** Harmonics 2 .. 4 relative to the fundamental, dB. */
    double harmonicsDb (double freqHz) const
    {
        double sum = 0.0;
        for (int h = 2; h <= 4; ++h)
            sum += at (h * freqHz) * at (h * freqHz);
        return gainToDb (std::sqrt (sum) / at (freqHz), -300.0);
    }
};
} // namespace

TEST_CASE ("Exciter and Warmth: more drive never means clearly fewer harmonics")
{
    struct Case
    {
        Style style;
        double freqHz;
    };
    for (const Case& c : { Case { Style::Exciter, 5000.0 }, Case { Style::Warmth, 80.0 } })
    {
        // A source at -12 dBFS and below: strictly rising along the whole knob.
        for (double levelDb : { -30.0, -12.0 })
        {
            double previous = -400.0;
            for (int d = 1; d <= 10; ++d)
            {
                const double h = Tone (c.style, 0.1f * (float) d, c.freqHz, dbToGain (levelDb)).harmonicsDb (c.freqHz);
                CHECK_MSG (h > previous, "%s at %.0f dBFS: harmonics fall from %.1f to %.1f dB at drive %.1f", styleInfo (c.style).name, levelDb, previous, h, 0.1 * d);
                previous = h;
            }
        }
        // A full-scale source saturates the generator (its second harmonic turns into odd ones):
        // what is left at full drive stays within 6 dB of the most the knob ever gives.
        double most = -400.0, atFull = -400.0;
        for (int d = 1; d <= 10; ++d)
        {
            atFull = Tone (c.style, 0.1f * (float) d, c.freqHz, 1.0).harmonicsDb (c.freqHz);
            most = std::max (most, atFull);
        }
        CHECK_MSG (atFull > most - 6.0, "%s at 0 dBFS: %.1f dB at full drive, %.1f dB at best", styleInfo (c.style).name, atFull, most);
    }
}

TEST_CASE ("DC blockers leave the bass alone: 30 Hz within 0.5 dB of 1 kHz at low drive")
{
    // -30 dBFS at drive 0.1: the linear range of each of these styles. (Decimate's 20 Hz
    // second-order high-pass costs 0.8 dB at 30 Hz; it is left as it is, see the audit report.)
    for (Style style : { Style::SoftTriode, Style::WarmPentode, Style::HotStack, Style::Console, Style::Transformer, Style::OpAmp,
                         Style::SoftClip, Style::HardClip, Style::Fuzz, Style::Foldback, Style::SineFold, Style::Rectify, Style::BitCrush,
                         Style::Exciter, Style::Warmth, Style::Shred })
    {
        const double low = gainToDb (Tone (style, 0.1f, 30.0, dbToGain (-30.0)).at (30.0));
        const double mid = gainToDb (Tone (style, 0.1f, 1000.0, dbToGain (-30.0)).at (1000.0));
        CHECK_MSG (std::abs (low - mid) < 0.5, "%s: 30 Hz is %+.2f dB against 1 kHz", styleInfo (style).name, low - mid);
    }
}

TFW_MAIN()
