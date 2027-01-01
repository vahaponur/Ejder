// The character of the styles: each one's harmonic signature and voicing is measured and held
// to what its description promises, the memoryless styles are compared sample by sample with
// their defining formulas (written out again here, independently of the implementation), and
// the static transfer() curves are checked.

#include "tfw.h"

#include "ejder/Styles.h"

#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kRate = 192000.0, kBaseRate = 48000.0; // four-times oversampling keeps aliasing out of the spectra
constexpr int kSettle = 192000, kAnalyse = 96000;       // half a second of analysis: whole periods of every multiple of 2 Hz
constexpr int kBlock = 512;

struct Setup
{
    Style style;
    float drive = 0.5f;
    bool compensated = true;
    double bandLow = 0.0, bandHigh = 0.0; // 0 = leave the default band range
};

std::vector<float> sine (double freqHz, double amplitude, int numSamples = kSettle + kAnalyse, double rate = kRate)
{
    std::vector<float> x ((size_t) numSamples);
    for (size_t i = 0; i < x.size(); ++i)
        x[i] = (float) (amplitude * std::sin (kTwoPi * freqHz * (double) i / rate));
    return x;
}

std::vector<float> process (const Setup& setup, std::vector<float> x, double rate = kRate, double baseRate = kBaseRate)
{
    StyleProcessor p;
    p.prepare (rate, baseRate, kBlock, 1);
    p.setStyle (setup.style);
    p.setLevelCompensationEnabled (setup.compensated);
    if (setup.bandLow > 0.0)
        p.setBandRange (setup.bandLow, setup.bandHigh);
    for (size_t pos = 0; pos < x.size(); pos += kBlock)
    {
        float* io = x.data() + pos;
        p.process (&io, 1, (int) std::min ((size_t) kBlock, x.size() - pos), setup.drive, setup.drive);
    }
    return x;
}

/** Amplitude of the component at freqHz in the last kAnalyse samples: plain correlation (a DFT bin). */
double amplitudeAt (const std::vector<float>& x, double freqHz, double rate = kRate)
{
    const size_t start = x.size() - (size_t) kAnalyse;
    const double w = kTwoPi * freqHz / rate;
    double re = 0.0, im = 0.0;
    for (size_t n = start; n < x.size(); ++n)
    {
        re += (double) x[n] * std::cos (w * (double) n);
        im += (double) x[n] * std::sin (w * (double) n);
    }
    return 2.0 * std::sqrt (re * re + im * im) / (double) kAnalyse;
}

struct Spectrum
{
    double fundamental = 0.0;     // amplitude
    double h[10] {};              // h[k]: harmonic k in dB relative to the fundamental (k = 2 .. 9), floor -140
    double thd = 0.0;             // everything that is neither DC nor fundamental, relative to the fundamental
    double gainDb = 0.0;          // fundamental relative to the input amplitude

    /** The strongest harmonic among 2 .. 9. */
    int dominant() const
    {
        int best = 2;
        for (int k = 3; k <= 9; ++k)
            if (h[k] > h[best])
                best = k;
        return best;
    }
};

Spectrum spectrumOf (const Setup& setup, double freqHz, double levelDb)
{
    const double amplitude = dbToGain (levelDb);
    const auto y = process (setup, sine (freqHz, amplitude));

    Spectrum s;
    s.fundamental = amplitudeAt (y, freqHz);
    for (int k = 2; k <= 9; ++k)
        s.h[k] = gainToDb (amplitudeAt (y, freqHz * k) / std::max (s.fundamental, 1.0e-30), -140.0);

    double sum = 0.0, sumSquares = 0.0;
    for (size_t n = y.size() - (size_t) kAnalyse; n < y.size(); ++n)
    {
        sum += y[n];
        sumSquares += (double) y[n] * y[n];
    }
    const double mean = sum / kAnalyse, acPower = sumSquares / kAnalyse - mean * mean;
    s.thd = std::sqrt (std::max (0.0, acPower - 0.5 * s.fundamental * s.fundamental)) / std::max (s.fundamental / std::sqrt (2.0), 1.0e-30);
    s.gainDb = gainToDb (s.fundamental / amplitude, -200.0);
    return s;
}

/** Gain in dB of a signal far below every knee: the style's linear response at one frequency. */
double smallSignalGainDb (const Setup& setup, double freqHz, double levelDb = -60.0)
{
    return spectrumOf (setup, freqHz, levelDb).gainDb;
}

constexpr float kDrives[] = { 0.25f, 0.5f, 0.85f };
constexpr double kTones[] = { 100.0, 1000.0 };
constexpr double kLevel = -12.0;
} // namespace

//======================================================================================
// Tube
//======================================================================================
TEST_CASE ("Soft Triode: the second harmonic dominates at every drive")
{
    for (double f : kTones)
        for (float d : kDrives)
        {
            const auto s = spectrumOf ({ Style::SoftTriode, d }, f, kLevel);
            CHECK_MSG (s.dominant() == 2, "%.0f Hz, drive %.2f: harmonic %d dominates", f, (double) d, s.dominant());
            CHECK_MSG (s.h[2] >= s.h[3] + 10.0, "%.0f Hz, drive %.2f: H2 %.1f dB, H3 %.1f dB", f, (double) d, s.h[2], s.h[3]);
        }
    // Gentle: a few per cent at a quarter of the knob, mostly H2.
    const auto mild = spectrumOf ({ Style::SoftTriode, 0.25f }, 1000.0, kLevel);
    CHECK_MSG (mild.thd > 0.01 && mild.thd < 0.06, "THD at drive 0.25: %.2f %%", 100.0 * mild.thd);
}

TEST_CASE ("Warm Pentode: push-pull - nearly clean at first, then odd harmonics; lows pushed harder")
{
    const auto mild = spectrumOf ({ Style::WarmPentode, 0.25f }, 1000.0, kLevel);
    CHECK_MSG (mild.thd < 0.02, "THD at drive 0.25: %.2f %%", 100.0 * mild.thd);
    CHECK (mild.thd < spectrumOf ({ Style::SoftTriode, 0.25f }, 1000.0, kLevel).thd);

    for (double f : kTones)
    {
        const auto hot = spectrumOf ({ Style::WarmPentode, 0.85f }, f, kLevel);
        CHECK_MSG (hot.dominant() == 3 && hot.h[3] >= hot.h[2] + 10.0, "%.0f Hz: H2 %.1f, H3 %.1f", f, hot.h[2], hot.h[3]);
        CHECK_MSG (hot.h[2] > -60.0, "%.0f Hz: the mismatch of the halves should leave a trace of H2, got %.1f dB", f, hot.h[2]);
    }
    // The low shelf in front of the stage: a low note distorts more than a high one.
    CHECK (spectrumOf ({ Style::WarmPentode, 0.85f }, 100.0, kLevel).thd > 1.5 * spectrumOf ({ Style::WarmPentode, 0.85f }, 1000.0, kLevel).thd);
    // The rounder top: the high end falls as the drive rises.
    const double topAtLowDrive = smallSignalGainDb ({ Style::WarmPentode, 0.0f }, 12000.0) - smallSignalGainDb ({ Style::WarmPentode, 0.0f }, 1000.0);
    const double topAtFullDrive = smallSignalGainDb ({ Style::WarmPentode, 1.0f }, 12000.0) - smallSignalGainDb ({ Style::WarmPentode, 1.0f }, 1000.0);
    CHECK_MSG (topAtLowDrive > -1.0 && topAtFullDrive < -3.0, "12 kHz re 1 kHz: %.2f dB at drive 0, %.2f dB at drive 1", topAtLowDrive, topAtFullDrive);
}

TEST_CASE ("Hot Stack: dense - even and odd harmonics together, more of them than a single stage makes")
{
    for (double f : kTones)
    {
        const auto mid = spectrumOf ({ Style::HotStack, 0.5f }, f, kLevel);
        CHECK_MSG (mid.h[2] > -30.0 && mid.h[3] > -40.0 && mid.h[4] > -45.0, "%.0f Hz: H2 %.1f, H3 %.1f, H4 %.1f", f, mid.h[2], mid.h[3], mid.h[4]);

        const auto hot = spectrumOf ({ Style::HotStack, 0.85f }, f, kLevel);
        int strong = 0;
        for (int k = 2; k <= 9; ++k)
            strong += hot.h[k] > -40.0 ? 1 : 0;
        CHECK_MSG (strong >= 6, "%.0f Hz: only %d of the harmonics 2 .. 9 are above -40 dB", f, strong);

        // Denser than the single triode at the same setting: more energy in harmonics 4 and up.
        const auto triode = spectrumOf ({ Style::SoftTriode, 0.5f }, f, kLevel);
        CHECK (mid.h[4] > triode.h[4] + 10.0 && mid.h[5] > triode.h[5] + 10.0);
    }
}

//======================================================================================
// Tape
//======================================================================================
TEST_CASE ("Smooth and Hot Tape: odd harmonics only, the top end compresses first, head bump when pushed")
{
    for (Style style : { Style::SmoothTape, Style::HotTape })
    {
        double previous = 0.0;
        for (float d : kDrives)
        {
            const auto s = spectrumOf ({ style, d }, 1000.0, kLevel);
            CHECK_MSG (s.dominant() == 3, "%s: harmonic %d dominates", styleInfo (style).name, s.dominant());
            CHECK_MSG (s.h[2] < -90.0 && s.h[4] < -90.0, "%s: even harmonics at %.1f / %.1f dB", styleInfo (style).name, s.h[2], s.h[4]);
            CHECK (s.thd > previous);
            previous = s.thd;
        }

        // Pre-emphasis: a hot high tone is compressed more than an equally hot low-mid tone.
        // (Both relative to the same tones at a level where the tape is linear.)
        const float d = 0.85f;
        const double lowMid = spectrumOf ({ style, d }, 400.0, kLevel).gainDb - smallSignalGainDb ({ style, d }, 400.0);
        const double high = spectrumOf ({ style, d }, 8000.0, kLevel).gainDb - smallSignalGainDb ({ style, d }, 8000.0);
        CHECK_MSG (high < lowMid - 2.0, "%s: compression %.2f dB at 400 Hz, %.2f dB at 8 kHz", styleInfo (style).name, lowMid, high);
    }

    // Both follow the same drive law (ARCHITECTURE.md 4.4); Smooth is never the hotter of the two.
    for (float d : kDrives)
        CHECK (spectrumOf ({ Style::SmoothTape, d }, 1000.0, kLevel).thd < 1.05 * spectrumOf ({ Style::HotTape, d }, 1000.0, kLevel).thd);
    CHECK (spectrumOf ({ Style::SmoothTape, 0.5f }, 1000.0, kLevel).thd < 0.08);

    // Head bump: the response around 65 - 70 Hz rises above the mid band as the drive goes up.
    auto bump = [] (Style style, float drive, double freq) { return smallSignalGainDb ({ style, drive }, freq) - smallSignalGainDb ({ style, drive }, 1000.0); };
    CHECK_MSG (std::abs (bump (Style::SmoothTape, 0.0f, 70.0)) < 0.2, "Smooth Tape, drive 0: %.2f dB", bump (Style::SmoothTape, 0.0f, 70.0));
    CHECK_MSG (bump (Style::SmoothTape, 1.0f, 70.0) > 1.0 && bump (Style::SmoothTape, 1.0f, 70.0) < 2.5, "Smooth Tape, drive 1: %.2f dB", bump (Style::SmoothTape, 1.0f, 70.0));
    CHECK_MSG (bump (Style::HotTape, 1.0f, 66.0) > 2.5 && bump (Style::HotTape, 1.0f, 66.0) < 4.5, "Hot Tape, drive 1: %.2f dB", bump (Style::HotTape, 1.0f, 66.0));
}

TEST_CASE ("Hot Tape: hysteresis - the magnetisation lags, the more the hotter the signal")
{
    // A memoryless curve between linear filters cannot shift the phase of the fundamental: whatever
    // phase the filters give a tone, they give it at every level. Hysteresis can: its loop makes the
    // output lag, and the loop only opens at high level. So: phase of the fundamental for a hot
    // tone minus the phase for a tone 50 dB further down.
    auto lagDegrees = [] (Style style, float drive, double levelDb)
    {
        const double freq = 400.0;
        auto phaseOf = [&] (double level)
        {
            const auto y = process ({ style, drive, false }, sine (freq, dbToGain (level)));
            const double w = kTwoPi * freq / kRate;
            double inPhase = 0.0, quadrature = 0.0;
            for (size_t n = y.size() - (size_t) kAnalyse; n < y.size(); ++n)
            {
                inPhase += (double) y[n] * std::sin (w * (double) n);
                quadrature += (double) y[n] * std::cos (w * (double) n);
            }
            return std::atan2 (quadrature, inPhase) * 180.0 / kPi;
        };
        return phaseOf (levelDb - 50.0) - phaseOf (levelDb); // positive: the hot tone lags
    };

    for (float d : { 0.4f, 0.7f, 1.0f })
    {
        const double hot = lagDegrees (Style::HotTape, d, -6.0);
        CHECK_MSG (hot > 0.3 && hot < 20.0, "Hot Tape, drive %.1f: a -6 dBFS tone lags by %.2f degrees", (double) d, hot);
        const double plain = lagDegrees (Style::SmoothTape, d, -6.0);
        CHECK_MSG (std::abs (plain) < 0.02, "Smooth Tape, drive %.1f: phase moves by %.3f degrees with the level", (double) d, plain);
    }
    // No loop where a biased tape is clean: at low level the phase does not move.
    CHECK_MSG (std::abs (lagDegrees (Style::HotTape, 0.2f, -40.0)) < 0.02, "low level: %.3f degrees", lagDegrees (Style::HotTape, 0.2f, -40.0));
}

TEST_CASE ("Worn Tape: dull top end, uneven bias (even harmonics), grain")
{
    auto top = [] (float drive) { return smallSignalGainDb ({ Style::WornTape, drive }, 10000.0) - smallSignalGainDb ({ Style::WornTape, drive }, 1000.0); };
    CHECK_MSG (top (0.0f) < -3.0, "10 kHz re 1 kHz at drive 0: %.2f dB", top (0.0f));
    CHECK_MSG (top (1.0f) < top (0.0f) - 4.0, "10 kHz re 1 kHz: %.2f dB at drive 0, %.2f dB at drive 1", top (0.0f), top (1.0f));

    for (float d : kDrives)
    {
        const auto s = spectrumOf ({ Style::WornTape, d }, 1000.0, kLevel);
        CHECK_MSG (s.h[2] > -40.0, "drive %.2f: H2 at %.1f dB", (double) d, s.h[2]);
    }

    // Grain: noise that rides on the signal. Around a steady tone there is a noise floor that the
    // clean tapes do not have - and none at all without a signal (see the silence test).
    auto floorDb = [] (Style style)
    {
        const auto y = process ({ style, 0.7f }, sine (1000.0, dbToGain (kLevel)));
        double worst = 0.0;
        for (double f : { 1100.0, 1350.0, 1700.0, 2500.0 }) // between the harmonics
            worst = std::max (worst, amplitudeAt (y, f));
        return gainToDb (worst / amplitudeAt (y, 1000.0), -200.0);
    };
    CHECK_MSG (floorDb (Style::WornTape) > -90.0 && floorDb (Style::WornTape) < -40.0, "noise between the harmonics: %.1f dB", floorDb (Style::WornTape));
    CHECK_MSG (floorDb (Style::SmoothTape) < -120.0, "Smooth Tape: %.1f dB between the harmonics", floorDb (Style::SmoothTape));
}

//======================================================================================
// Iron
//======================================================================================
TEST_CASE ("Console: a clean third harmonic that follows the cubic law, low THD at low drive")
{
    // Curve: u - u^3 / (3 K^2) with K = 1.5. For a sine of amplitude A below K:
    //   HD3 = (a^2 / 12) / (1 - a^2 / 4),  a = A / K.
    const Setup bare { Style::Console, 0.0f, false };
    for (float d : kDrives)
    {
        Setup setup = bare;
        setup.drive = d;
        const double gain = dbToGain (smallSignalGainDb (setup, 1000.0, -80.0)); // the drive gain itself
        const double a = gain * dbToGain (kLevel) / 1.5;
        if (a >= 1.0)
            continue; // the top of the knob runs a -12 dBFS tone into the ceiling: no cubic law there
        CHECK (d < 0.6f);
        const double expected = (a * a / 12.0) / (1.0 - a * a / 4.0);

        for (double f : kTones)
        {
            const auto s = spectrumOf (setup, f, kLevel);
            CHECK_MSG (std::abs (dbToGain (s.h[3]) / expected - 1.0) < 0.01, "drive %.2f, %.0f Hz: HD3 %.5f %%, cubic law %.5f %%", (double) d, f, 100.0 * dbToGain (s.h[3]), 100.0 * expected);
            CHECK_MSG (s.h[2] < -110.0 && s.h[4] < -110.0 && s.h[5] < -100.0, "drive %.2f: H2 %.1f, H4 %.1f, H5 %.1f", (double) d, s.h[2], s.h[4], s.h[5]);
        }
    }
    CHECK (spectrumOf ({ Style::Console, 0.25f }, 1000.0, kLevel).thd < 0.02);
    CHECK (spectrumOf ({ Style::Console, 0.5f }, 1000.0, kLevel).thd < 0.08);  // still on the cubic
    CHECK (spectrumOf ({ Style::Console, 0.85f }, 1000.0, kLevel).thd > 0.2);  // into the ceiling
}

TEST_CASE ("Transformer: the low end distorts first, the highs stay clean, the response stays flat")
{
    for (float d : kDrives)
    {
        const auto low = spectrumOf ({ Style::Transformer, d }, 100.0, kLevel), high = spectrumOf ({ Style::Transformer, d }, 1000.0, kLevel);
        CHECK_MSG (low.thd > 50.0 * high.thd, "drive %.2f: THD %.3f %% at 100 Hz, %.4f %% at 1 kHz", (double) d, 100.0 * low.thd, 100.0 * high.thd);
        CHECK_MSG (low.dominant() == 3 && low.h[2] < -100.0, "drive %.2f: dominant %d, H2 %.1f", (double) d, low.dominant(), low.h[2]);
        CHECK_MSG (high.thd < 0.005, "drive %.2f: %.4f %% at 1 kHz", (double) d, 100.0 * high.thd);
    }
    // Lower still means more: 50 Hz against 100 Hz.
    CHECK (spectrumOf ({ Style::Transformer, 0.5f }, 50.0, kLevel).thd > 2.0 * spectrumOf ({ Style::Transformer, 0.5f }, 100.0, kLevel).thd);

    // The flux filter and its inverse cancel: flat for small signals.
    const double reference = smallSignalGainDb ({ Style::Transformer, 0.5f }, 1000.0);
    for (double f : { 30.0, 60.0, 250.0, 4000.0, 16000.0 })
        CHECK_NEAR (smallSignalGainDb ({ Style::Transformer, 0.5f }, f), reference, 0.02);
}

TEST_CASE ("Op-Amp: exactly clean below the rails, hard clipping above, slew-limited edges")
{
    // Below the knee (which is wide at low drive: from 0.78 of the rails at a quarter of the knob).
    CHECK_MSG (spectrumOf ({ Style::OpAmp, 0.25f }, 1000.0, -24.0).thd < 1.0e-5, "THD below the rails: %.6f %%", 100.0 * spectrumOf ({ Style::OpAmp, 0.25f }, 1000.0, -24.0).thd);
    const auto low = spectrumOf ({ Style::OpAmp, 1.0f }, 100.0, -6.0), high = spectrumOf ({ Style::OpAmp, 1.0f }, 1000.0, -6.0);
    CHECK (low.thd > 0.25 && high.thd > 0.2);
    CHECK_MSG (low.h[2] > -60.0, "unequal rails should give some even harmonics, H2 = %.1f dB", low.h[2]);
    // The slew limit eats the upper harmonics of a high note, not of a low one.
    CHECK_MSG (high.h[7] < low.h[7] - 3.0 && high.h[9] < low.h[9] - 6.0, "H7 %.1f / %.1f dB, H9 %.1f / %.1f dB at 100 Hz / 1 kHz", low.h[7], high.h[7], low.h[9], high.h[9]);

    // Directly: without compensation the rails are at +1 / -0.9 and no step exceeds the slew rate of
    // 2 pi * 4000 rails per second (plus the little the DC blocker adds).
    const auto y = process ({ Style::OpAmp, 1.0f, false }, sine (3000.0, 1.0));
    double steepest = 0.0, highest = -10.0, lowest = 10.0;
    for (size_t i = y.size() - 9600; i < y.size(); ++i)
    {
        steepest = std::max (steepest, (double) std::abs (y[i] - y[i - 1]));
        highest = std::max (highest, (double) y[i]);
        lowest = std::min (lowest, (double) y[i]);
    }
    const double maxStep = kTwoPi * 4000.0 / kRate;
    CHECK_MSG (steepest <= 1.02 * maxStep && steepest >= 0.9 * maxStep, "steepest step %.5f, slew limit %.5f", steepest, maxStep);
    CHECK_MSG (highest - lowest <= 1.9 + 0.02 && highest - lowest > 1.2, "swing %.3f", highest - lowest);
}

//======================================================================================
// Amp
//======================================================================================
TEST_CASE ("Amps: Clean, Crunch and Lead differ in voicing, not just in gain")
{
    auto response = [] (Style style, double freq) { return smallSignalGainDb ({ style, 0.0f }, freq); };

    // Speaker roll-off: Clean is the most open, Lead the darkest.
    auto top = [&] (Style style) { return response (style, 6000.0) - response (style, 1000.0); };
    CHECK_MSG (top (Style::CleanAmp) > top (Style::CrunchAmp) + 6.0 && top (Style::CrunchAmp) > top (Style::LeadAmp) + 3.0,
               "6 kHz re 1 kHz: Clean %.1f, Crunch %.1f, Lead %.1f dB", top (Style::CleanAmp), top (Style::CrunchAmp), top (Style::LeadAmp));
    CHECK (response (Style::CrunchAmp, 10000.0) - response (Style::CrunchAmp, 1000.0) < -20.0);

    // Clean: bright and scooped. Crunch: mid-forward.
    CHECK_MSG (response (Style::CleanAmp, 4000.0) - response (Style::CleanAmp, 500.0) > 6.0, "Clean, 4 kHz re 500 Hz: %.1f dB", response (Style::CleanAmp, 4000.0) - response (Style::CleanAmp, 500.0));
    const double crunchMid = response (Style::CrunchAmp, 800.0) - 0.5 * (response (Style::CrunchAmp, 150.0) + response (Style::CrunchAmp, 4000.0));
    CHECK_MSG (crunchMid > 4.0, "Crunch, 800 Hz above the mean of 150 Hz and 4 kHz: %.1f dB", crunchMid);
    const double cleanMid = response (Style::CleanAmp, 800.0) - 0.5 * (response (Style::CleanAmp, 150.0) + response (Style::CleanAmp, 4000.0));
    CHECK_MSG (cleanMid < -2.0, "Clean, 800 Hz against the mean of 150 Hz and 4 kHz: %.1f dB", cleanMid);

    // Gain structure. All three follow the same drive law (ARCHITECTURE.md 4.4), so the knob position
    // no longer tells them apart; what does is how far the preamp can go: Clean stays the mildest
    // from the middle of the knob up, and the two high-gain voicings end well above it.
    for (float d : { 0.5f, 0.85f, 1.0f })
    {
        const double clean = spectrumOf ({ Style::CleanAmp, d }, 1000.0, kLevel).thd, crunch = spectrumOf ({ Style::CrunchAmp, d }, 1000.0, kLevel).thd,
                     lead = spectrumOf ({ Style::LeadAmp, d }, 1000.0, kLevel).thd;
        CHECK_MSG (clean < crunch && clean < lead, "drive %.2f: THD %.1f / %.1f / %.1f %%", (double) d, 100.0 * clean, 100.0 * crunch, 100.0 * lead);
    }
    CHECK (spectrumOf ({ Style::CleanAmp, 0.25f }, 1000.0, kLevel).thd < 0.05); // "at the edge of break-up"
    CHECK (spectrumOf ({ Style::LeadAmp, 1.0f }, 1000.0, kLevel).thd > 0.3);    // "high gain"

    // Tight low end: Crunch and Lead keep the lows out of the clipping stages, Clean does not.
    for (Style style : { Style::CrunchAmp, Style::LeadAmp })
        CHECK_MSG (spectrumOf ({ style, 0.5f }, 110.0, kLevel).thd < 0.5 * spectrumOf ({ style, 0.5f }, 1000.0, kLevel).thd, "%s", styleInfo (style).name);

    // Long sustain: at full drive Lead holds its level while the input falls by 30 dB.
    const double loud = spectrumOf ({ Style::LeadAmp, 1.0f }, 1000.0, -12.0).fundamental, soft = spectrumOf ({ Style::LeadAmp, 1.0f }, 1000.0, -42.0).fundamental;
    CHECK_MSG (gainToDb (loud / soft) < 6.0, "output falls by %.1f dB for 30 dB less input", gainToDb (loud / soft));
}

//======================================================================================
// Clip, Fold, Digital: the memoryless ones against their formulas
//======================================================================================
namespace
{
/** The knee of Hard Clip and Foldback along the knob: 0.45 at drive 0, narrowing linearly to 0.08 at 0.6. */
double kneeAt (double drive)
{
    return drive >= 0.6 ? 0.08 : 0.45 + (0.08 - 0.45) * drive / 0.6;
}
double softClipReference (double u, double)
{
    // Linear to 0.5, then a cubic knee of width 0.75 that lands on 1 with zero slope.
    const double a = std::abs (u), z = clampTo ((a - 0.5) / 0.75, 0.0, 1.0);
    return std::copysign (std::min (a, 0.5) + 0.75 * (z - z * z * z / 3.0), u);
}

double roundedClipReference (double u, double low, double high, double knee)
{
    // Parabolic corners: within +/-knee of a limit the output is limit -/+ (distance to the far edge)^2 / (4 knee).
    if (u >= high + knee) return high;
    if (u <= low - knee)  return low;
    if (u > high - knee)  return high - (high + knee - u) * (high + knee - u) / (4.0 * knee);
    if (u < low + knee)   return low + (u - (low - knee)) * (u - (low - knee)) / (4.0 * knee);
    return u;
}

double hardClipReference (double u, double drive) { return roundedClipReference (u, -1.0, 1.0, kneeAt (drive)); }
double consoleReference (double u, double)
{
    const double v = clampTo (u / 1.5, -1.0, 1.0);
    return 1.5 * (v - v * v * v / 3.0);
}

double roundedFoldReference (double u, double knee)
{
    // Reflect at +/-1 until inside, then round the corners over the last `knee`.
    double t = std::fmod (u + 1.0, 4.0);
    if (t < 0.0)
        t += 4.0;
    const double triangle = t <= 2.0 ? t - 1.0 : 3.0 - t;
    const double into = std::max (std::abs (triangle) - (1.0 - knee), 0.0);
    return triangle - std::copysign (into * into / (2.0 * knee), triangle);
}
double foldbackReference (double u, double drive)
{
    // Beyond the first summit (|u| = 1): (1 - depth) * summit + depth * reflection, depth = drive^4.
    const double knee = kneeAt (drive), held = roundedFoldReference (clampTo (u, -1.0, 1.0), knee);
    return held + drive * drive * drive * drive * (roundedFoldReference (u, knee) - held);
}
double sineFoldReference (double u, double) { return std::sin (u); }
struct StaticStyle
{
    Style style;
    double (*reference) (double, double drive);
};

/** Worst deviation of process() from reference (gain * x) for a slow, large sine; the gain is the
    style's own small-signal gain at that drive, measured with a tiny signal. */
double worstDeviation (const StaticStyle& s, float drive)
{
    const Setup setup { s.style, drive, false };
    const double gain = dbToGain (smallSignalGainDb (setup, 1000.0, -80.0));
    const auto x = sine (220.0, 0.9, 19200);
    const auto y = process (setup, x);
    double worst = 0.0;
    for (size_t i = 0; i < x.size(); ++i)
        worst = std::max (worst, std::abs ((double) y[i] - s.reference (gain * (double) x[i], (double) drive)));
    return worst;
}
} // namespace

TEST_CASE ("Soft Clip, Hard Clip, Console, Foldback and Sine Fold reproduce their formulas")
{
    const StaticStyle styles[] = {
        { Style::SoftClip, softClipReference },
        { Style::HardClip, hardClipReference },
        { Style::Console, consoleReference },
        { Style::Foldback, foldbackReference },
        { Style::SineFold, sineFoldReference },
    };
    // From an eighth of the travel on; below it the onset (Styles.h) turns the signal down in front of the curve.
    for (const auto& s : styles)
        for (float d : { 0.125f, 0.3f, 0.6f, 0.9f, 1.0f })
        {
            const double worst = worstDeviation (s, d);
            CHECK_MSG (worst < 2.0e-5, "%s, drive %.1f: off by %.3g", styleInfo (s.style).name, (double) d, worst);
        }
}

TEST_CASE ("Soft Clip and Hard Clip: nothing below the threshold, odd harmonics above")
{
    for (Style style : { Style::SoftClip, Style::HardClip })
    {
        // -24 dBFS near the bottom of the knob stays below the knee: not approximately clean, clean.
        CHECK_MSG (spectrumOf ({ style, 0.1f }, 1000.0, -24.0).thd < 1.0e-6, "%s: THD %.2g", styleInfo (style).name, spectrumOf ({ style, 0.1f }, 1000.0, -24.0).thd);
        const auto hot = spectrumOf ({ style, 0.85f }, 1000.0, kLevel);
        CHECK (hot.dominant() == 3 && hot.h[2] < -110.0 && hot.h[4] < -110.0);
    }
    // Driven this far past its knee the soft clipper has flat tops as well: the upper harmonics of the two agree.
    const auto soft = spectrumOf ({ Style::SoftClip, 0.85f }, 1000.0, kLevel), hard = spectrumOf ({ Style::HardClip, 0.85f }, 1000.0, kLevel);
    CHECK_MSG (hard.h[7] > soft.h[7] - 1.0 && hard.h[9] > soft.h[9] - 1.0, "H7 %.1f / %.1f, H9 %.1f / %.1f (soft / hard)", soft.h[7], hard.h[7], soft.h[9], hard.h[9]);

    CHECK_MSG (hard.h[3] > -12.0 && hard.h[3] < -8.0, "Hard Clip H3 at %.1f dB", hard.h[3]);
}

TEST_CASE ("Diode: clean at drive 0, asymmetric clipping above, lows stay cleaner than mids")
{
    // Drive 0: the gain path is faded out with the onset - 3 % of a path with a gain of 0.9 is left.
    const auto x = sine (1000.0, 0.5, 9600);
    const auto y = process ({ Style::Diode, 0.0f, false }, x);
    double worst = 0.0;
    for (size_t i = 0; i < x.size(); ++i)
        worst = std::max (worst, (double) std::abs (y[i] - x[i]));
    CHECK_MSG (worst < 0.03 * 0.5, "drive 0 changes the signal by %.3g", worst);
    CHECK_MSG (spectrumOf ({ Style::Diode, 0.0f }, 1000.0, -6.0).thd < 1.0e-4, "THD at drive 0: %.3g", spectrumOf ({ Style::Diode, 0.0f }, 1000.0, -6.0).thd);

    const auto mid = spectrumOf ({ Style::Diode, 0.5f }, 1000.0, kLevel);
    CHECK_MSG (mid.h[2] > -30.0 && mid.h[3] > -30.0, "H2 %.1f, H3 %.1f", mid.h[2], mid.h[3]);
    for (float d : { 0.25f, 0.5f })
        CHECK (spectrumOf ({ Style::Diode, d }, 100.0, kLevel).thd < 0.5 * spectrumOf ({ Style::Diode, d }, 1000.0, kLevel).thd);

    // Unequal thresholds (two diodes one way, one the other): even harmonics stay when it clips hard.
    const auto hot = spectrumOf ({ Style::Diode, 0.85f }, 1000.0, kLevel);
    CHECK_MSG (hot.dominant() == 3 && hot.h[2] > -40.0, "drive 0.85: dominant %d, H2 %.1f dB", hot.dominant(), hot.h[2]);
}

TEST_CASE ("Fuzz: very asymmetric, and gated - a quiet signal finds no gain")
{
    // The stage is starved with the cube of the drive: properly biased (and mild) at the bottom,
    // lopsided in the middle, one-sided pulses at the top.
    CHECK (spectrumOf ({ Style::Fuzz, 0.25f }, 1000.0, kLevel).thd < 0.03);
    for (float d : { 0.75f, 0.85f, 1.0f })
    {
        const auto s = spectrumOf ({ Style::Fuzz, d }, 1000.0, kLevel);
        CHECK_MSG (s.h[2] > -14.0, "drive %.2f: H2 at %.1f dB", (double) d, s.h[2]);
        CHECK (s.thd > 0.3);
    }
    CHECK (spectrumOf ({ Style::Fuzz, 1.0f }, 1000.0, kLevel).thd > 1.5 * spectrumOf ({ Style::Fuzz, 0.75f }, 1000.0, kLevel).thd);
    // Gate: at the top of the knob a quiet signal finds far less gain than a loud one - the opposite
    // of what a plain clipper does, and of what this stage does while it is still properly biased.
    auto quietOverLoud = [] (float d)
    {
        return spectrumOf ({ Style::Fuzz, d, false }, 1000.0, -70.0).gainDb - spectrumOf ({ Style::Fuzz, d, false }, 1000.0, -12.0).gainDb;
    };
    CHECK_MSG (quietOverLoud (1.0f) < -10.0, "drive 1: a -70 dBFS tone has %.1f dB more gain than a -12 dBFS tone", quietOverLoud (1.0f));
    CHECK_MSG (quietOverLoud (0.5f) > 0.0, "drive 0.5: a -70 dBFS tone has %.1f dB more gain than a -12 dBFS tone", quietOverLoud (0.5f));
}

TEST_CASE ("Foldback and Sine Fold: the fundamental gives way as the wave folds over")
{
    const auto folded = spectrumOf ({ Style::Foldback, 1.0f }, 1000.0, kLevel);
    CHECK_MSG (folded.thd > 1.0, "the fundamental still outweighs its harmonics: THD %.0f %%, H3 %.1f, H5 %.1f", 100.0 * folded.thd, folded.h[3], folded.h[5]);
    CHECK (folded.h[2] < -100.0); // odd symmetry
    CHECK (spectrumOf ({ Style::Foldback, 0.25f }, 1000.0, -24.0).thd < 1.0e-6);

    // Sine fold of a sine is phase modulation: sin (b sin wt) = 2 sum J_n (b) sin (n wt), n odd.
    // J_n by numerical integration of its defining integral, J_n (b) = 1/pi * int_0^pi cos (n t - b sin t) dt.
    auto bessel = [] (int order, double b)
    {
        const int steps = 20000;
        double sum = 0.0;
        for (int i = 0; i < steps; ++i)
        {
            const double t = kPi * ((double) i + 0.5) / steps;
            sum += std::cos (order * t - b * std::sin (t));
        }
        return sum / steps;
    };
    for (float d : { 0.5f, 0.75f, 1.0f })
    {
        const Setup setup { Style::SineFold, d, false };
        const double b = dbToGain (smallSignalGainDb (setup, 1000.0, -80.0)) * dbToGain (kLevel); // modulation index
        const auto y = process (setup, sine (1000.0, dbToGain (kLevel)));
        for (int n : { 1, 3, 5, 7 })
            CHECK_MSG (std::abs (amplitudeAt (y, 1000.0 * n) - 2.0 * std::abs (bessel (n, b))) < 2.0e-5,
                       "drive %.2f (index %.2f), harmonic %d: %.6f, 2 J_n = %.6f", (double) d, b, n, amplitudeAt (y, 1000.0 * n), 2.0 * std::abs (bessel (n, b)));
    }
}

TEST_CASE ("Rectify: from the signal to its full-wave rectified version - even harmonics, then the octave")
{
    CHECK (spectrumOf ({ Style::Rectify, 0.0f }, 1000.0, kLevel).thd < 1.0e-5);

    double previous = -200.0;
    for (float d : { 0.1f, 0.25f, 0.5f, 0.75f })
    {
        const auto s = spectrumOf ({ Style::Rectify, d }, 1000.0, kLevel);
        CHECK_MSG (s.dominant() == 2 && s.h[3] < -80.0 && s.h[5] < -80.0, "drive %.2f: dominant %d, H3 %.1f", (double) d, s.dominant(), s.h[3]);
        CHECK (s.h[2] > previous);
        previous = s.h[2];
    }

    // Fully rectified: |sin| = 2/pi - 4/pi * sum cos (2k wt) / (4k^2 - 1). No fundamental; the octave
    // at 4 / (3 pi) of the input amplitude, the fourth harmonic at a fifth of that.
    const double amplitude = dbToGain (kLevel);
    const auto y = process ({ Style::Rectify, 1.0f, false }, sine (1000.0, amplitude));
    CHECK_MSG (amplitudeAt (y, 1000.0) < 1.0e-4 * amplitude, "fundamental left: %.2g", amplitudeAt (y, 1000.0) / amplitude);
    CHECK_NEAR (amplitudeAt (y, 2000.0) / amplitude, 4.0 / (3.0 * kPi), 2.0e-3);
    CHECK_NEAR (amplitudeAt (y, 4000.0) / amplitude, 4.0 / (15.0 * kPi), 2.0e-3);
}

//======================================================================================
namespace
{
/** The onset of Styles.h: 0.03 at drive 0, 1 from an eighth of the travel on. */
double onsetReference (double drive)
{
    const double remaining = std::max (0.0, 1.0 - drive / 0.125);
    return 1.0 - 0.97 * remaining * remaining;
}
/** Word length of Bit Crush: from 10 bits to 3.25, approaching the end like exp (-3 drive). */
double crushBitsReference (double drive)
{
    return 3.25 + 6.75 * (std::exp (-3.0 * drive) - std::exp (-3.0)) / (1.0 - std::exp (-3.0));
}
/** The Bit Crush quantiser as documented: that word length over -1 .. +1, mid-tread, clipping at
    full scale, each riser a ramp over the last 1/16 step to either side; blended in from the
    clean signal by the onset. */
double crushReference (double x, double drive)
{
    const double steps = std::pow (2.0, crushBitsReference (drive) - 1.0);
    const double v = clampTo (x, -1.0, 1.0) * steps;
    const double level = std::floor (v + 0.5), t = v - level;
    const double into = std::max (std::abs (t) - (0.5 - 1.0 / 16.0), 0.0);
    return x + onsetReference (drive) * ((level + std::copysign (into * 8.0, t)) / steps - x);
}
} // namespace

TEST_CASE ("Bit Crush: clean at drive 0, 3.25 bits at drive 1, the documented staircase in between")
{
    // A slow ramp over the whole range.
    std::vector<float> ramp (48000);
    for (size_t i = 0; i < ramp.size(); ++i)
        ramp[i] = -1.2f + 2.4f * (float) i / (float) (ramp.size() - 1);

    for (float d : { 0.0f, 0.2f, 0.5f, 0.8f, 1.0f })
    {
        const auto y = process ({ Style::BitCrush, d, false }, ramp);
        double worst = 0.0;
        for (size_t i = 0; i < ramp.size(); ++i)
            worst = std::max (worst, std::abs ((double) y[i] - crushReference ((double) ramp[i], (double) d)));
        CHECK_MSG (worst < 2.0e-5, "drive %.1f: off the documented staircase by %.3g", (double) d, worst);
    }

    // 3.25 bits: 4.76 steps per unit, so eleven levels from -5 to +5 steps, and most samples sit exactly on one.
    const auto coarse = process ({ Style::BitCrush, 1.0f, false }, ramp);
    const double stepsPerUnit = std::pow (2.0, 2.25);
    int onLevel = 0, levelsSeen = 0;
    bool seen[11] {};
    for (float v : coarse)
    {
        const double scaled = (double) v * stepsPerUnit, nearest = std::round (scaled);
        if (std::abs (scaled - nearest) < 1.0e-5 && std::abs (nearest) <= 5.0)
        {
            ++onLevel;
            seen[(int) nearest + 5] = true;
        }
    }
    for (bool s : seen)
        levelsSeen += s ? 1 : 0;
    CHECK (levelsSeen == 11);
    CHECK_MSG (onLevel > (int) (0.85 * (double) coarse.size()), "%d of %d samples on a level", onLevel, (int) coarse.size());
    // Drive 0: 3 % of a 10 bit quantiser's error is all that is left - transparent to within a 16 bit step.
    const auto fine = process ({ Style::BitCrush, 0.0f, false }, ramp);
    for (size_t i = 0; i < ramp.size(); i += 97)
        if (std::abs (ramp[i]) <= 1.0f)
            CHECK_NEAR (fine[i], ramp[i], 1.0 / 32768.0);

    // Moving the drive does not click: while the word length sweeps from 10 bits to 3.25 the output is
    // at every sample a valid quantisation of the (steady) input at the current word length, never
    // more than half a step away from it.
    StyleProcessor p;
    p.prepare (48000.0, 48000.0, 512, 1);
    p.setStyle (Style::BitCrush);
    p.setLevelCompensationEnabled (false);
    const float level = 0.37f;
    std::vector<float> steady (48000, level);
    float* io = steady.data();
    p.process (&io, 1, (int) steady.size(), 0.0f, 1.0f);
    double worstError = 0.0;
    for (size_t i = 0; i < steady.size(); ++i)
    {
        const double drive = (double) i / (double) steady.size();
        const double step = std::pow (2.0, 1.0 - crushBitsReference (drive));
        worstError = std::max (worstError, std::abs ((double) steady[i] - (double) level) / step);
    }
    CHECK_MSG (worstError <= 0.5 + 1.0e-3, "furthest from the input while the drive sweeps: %.4f steps", worstError);
    CHECK (std::abs (steady.back() - 0.4204f) < 0.01f); // 0.37 at 3.25 bits: the second level, 2 / 4.757
}

namespace
{
/** The hold rate of Decimate along the knob: from 28 kHz to 250 Hz, slowly at first. */
double decimateRateReference (double drive)
{
    return 28000.0 * std::pow (250.0 / 28000.0, drive * (0.138 + 0.862 * drive * drive));
}
} // namespace
TEST_CASE ("Decimate: a sample-and-hold in absolute time, the same at every oversampling factor")
{
    // (1) Drive 0: the clean signal, one processing-rate sample late (the staircase's observation
    // window), with 3 % of the 28 kHz staircase's deviation from it blended in (the onset). The
    // 14 Hz high-pass behind the hold is applied to the expectation with an independent filter
    // implementation.
    {
        std::vector<float> x (20000);
        uint32_t seed = 12345u;
        double lp = 0.0;
        for (auto& v : x)
        {
            seed = seed * 1664525u + 1013904223u;
            lp += 0.05 * ((double) (int32_t) seed / 2147483648.0 - lp); // band-limited noise
            v = (float) (4.0 * lp);
        }
        const auto y = process ({ Style::Decimate, 0.0f, false }, x, 192000.0, 48000.0);

        const auto highpass = BiquadCoeffs::highpass (192000.0, 14.0, 0.7071);
        BiquadState state;
        double worst = 0.0, steepest = 0.0;
        for (size_t n = 0; n < x.size(); ++n)
        {
            const double late = n >= 1 ? (double) x[n - 1] : 0.0;
            worst = std::max (worst, std::abs (state.process (highpass, late) - (double) y[n]));
            if (n >= 1)
                steepest = std::max (steepest, std::abs ((double) x[n] - (double) x[n - 1]));
        }
        // The staircase is at most one hold period (192 / 28 samples) behind the signal.
        CHECK_MSG (worst < 0.03 * steepest * 192.0 / 28.0 + 1.0e-5, "worst deviation from the late input: %.3g", worst);
    }

    // (2) An arbitrary rate, against the definition evaluated directly (no phase accumulator):
    // ticks at t_k = k * fs / rate; the value held from t_k on is the input, linearly interpolated,
    // at t_k; output sample i is the mean of that staircase over (i, i+1], input sample i sitting
    // at time i + 1. Rate = 28000 * (250 / 28000)^(d (0.138 + 0.862 d^2)) Hz, at 96 kHz and at 48 kHz.
    for (double rate : { 96000.0, 48000.0 })
    {
        const float drive = 0.37f;
        const auto x = sine (1234.0, 0.5, 30000, rate);
        const auto y = process ({ Style::Decimate, drive, false }, x, rate, 48000.0);
        const double ticksPerSample = decimateRateReference ((double) drive) / rate;

        auto inputAt = [&] (double t) // linear interpolation, x[i] at time i + 1, silence before time 0
        {
            const double pos = t - 1.0;
            const long i = (long) std::floor (pos);
            const double frac = pos - (double) i;
            const double a = i >= 0 ? (double) x[(size_t) i] : 0.0, b = i + 1 >= 0 ? (double) x[(size_t) (i + 1)] : 0.0;
            return a + frac * (b - a);
        };

        const auto highpass = BiquadCoeffs::highpass (rate, 14.0, 0.7071);
        BiquadState state;
        double worst = 0.0, held = 0.0;
        for (size_t i = 0; i + 1 < x.size(); ++i)
        {
            const double ticksBefore = std::floor ((double) i * ticksPerSample), ticksAfter = std::floor ((double) (i + 1) * ticksPerSample);
            double out = held;
            if (ticksAfter > ticksBefore)
            {
                const double tickTime = ticksAfter / ticksPerSample, tau = tickTime - (double) i;
                const double captured = inputAt (tickTime);
                out = tau * held + (1.0 - tau) * captured;
                held = captured;
            }
            worst = std::max (worst, std::abs (state.process (highpass, out) - (double) y[i]));
        }
        CHECK_MSG (worst < 2.0e-5, "%.0f Hz: worst deviation from the definition %.3g", rate, worst);
    }

    // (3) The same sound at every oversampling factor: a 1 kHz tone decimated to about 5 kHz
    // produces the same components below 20 kHz whether the processing rate is 48, 96 or 192 kHz.
    {
        const float drive = 0.68f;
        const double holdRate = decimateRateReference ((double) drive);
        double reference[3] {};
        for (double rate : { 48000.0, 96000.0, 192000.0 })
        {
            const int length = (int) (rate * 1.5);
            auto y = process ({ Style::Decimate, drive }, sine (1000.0, 0.25, length, rate), rate, 48000.0);
            // amplitudeAt() analyses the last kAnalyse samples at kRate; here the rate varies, so correlate by hand over the last second.
            auto component = [&] (double freq)
            {
                const size_t count = (size_t) rate, start = y.size() - count;
                double re = 0.0, im = 0.0;
                for (size_t n = start; n < y.size(); ++n)
                {
                    re += (double) y[n] * std::cos (kTwoPi * freq * (double) n / rate);
                    im += (double) y[n] * std::sin (kTwoPi * freq * (double) n / rate);
                }
                return 2.0 * std::sqrt (re * re + im * im) / (double) count;
            };
            const double parts[3] = { component (1000.0), component (holdRate - 1000.0), component (holdRate + 1000.0) };
            for (int k = 0; k < 3; ++k)
            {
                if (rate == 48000.0)
                    reference[k] = parts[k];
                else
                    CHECK_MSG (std::abs (gainToDb (parts[k] / reference[k])) < 0.5, "%.0f Hz, component %d: %.2f dB off the 48 kHz result", rate, k, gainToDb (parts[k] / reference[k]));
            }
            CHECK_MSG (parts[1] > 0.1 * parts[0], "the first image is missing at %.0f Hz (%.4f against %.4f)", rate, parts[1], parts[0]);
        }
    }
}

//======================================================================================
// Enhance, Broken
//======================================================================================
TEST_CASE ("Exciter and Warmth: harmonics from one part of the band, added to the untouched signal")
{
    // Exciter: nothing happens to a low tone; a high tone gets harmonics, and keeps its own level.
    const auto lowTone = sine (200.0, dbToGain (kLevel));
    const auto excitedLow = process ({ Style::Exciter, 0.7f, false }, lowTone);
    double worst = 0.0;
    for (size_t i = (size_t) kSettle; i < lowTone.size(); ++i)
        worst = std::max (worst, (double) std::abs (excitedLow[i] - lowTone[i]));
    CHECK_MSG (worst < 1.0e-4 * dbToGain (kLevel), "a 200 Hz tone is changed by %.2g of its amplitude", worst / dbToGain (kLevel));

    double previous = -200.0;
    for (float d : kDrives)
    {
        const auto s = spectrumOf ({ Style::Exciter, d, false }, 6000.0, kLevel);
        CHECK_MSG (s.h[2] > previous && s.dominant() == 2, "drive %.2f: H2 %.1f dB, dominant %d", (double) d, s.h[2], s.dominant());
        CHECK_MSG (std::abs (s.gainDb) < 0.3, "drive %.2f: the fundamental moved by %.2f dB", (double) d, s.gainDb);
        previous = s.h[2];
    }
    CHECK (spectrumOf ({ Style::Exciter, 0.5f, false }, 6000.0, kLevel).h[2] > -40.0);

    // Warmth: the mirror image, and the harmonics are of low order only.
    const auto highTone = sine (3000.0, dbToGain (kLevel));
    const auto warmedHigh = process ({ Style::Warmth, 0.7f, false }, highTone);
    worst = 0.0;
    for (size_t i = (size_t) kSettle; i < highTone.size(); ++i)
        worst = std::max (worst, (double) std::abs (warmedHigh[i] - highTone[i]));
    CHECK_MSG (worst < 1.0e-4 * dbToGain (kLevel), "a 3 kHz tone is changed by %.2g of its amplitude", worst / dbToGain (kLevel));

    previous = -200.0;
    for (float d : kDrives)
    {
        const auto s = spectrumOf ({ Style::Warmth, d, false }, 80.0, kLevel);
        CHECK_MSG (s.h[2] > previous && s.dominant() == 2, "drive %.2f: H2 %.1f dB, dominant %d", (double) d, s.h[2], s.dominant());
        CHECK_MSG (s.h[9] < s.h[2] - 30.0, "drive %.2f: H9 only %.1f dB below H2", (double) d, s.h[2] - s.h[9]);
        CHECK_MSG (std::abs (s.gainDb) < 1.0, "drive %.2f: the fundamental moved by %.2f dB", (double) d, s.gainDb);
        previous = s.h[2];
    }
    CHECK (spectrumOf ({ Style::Warmth, 0.5f, false }, 80.0, kLevel).h[2] > -35.0);
}

TEST_CASE ("Exciter and Warmth follow the band range")
{
    // In a 100 Hz .. 800 Hz band the top is around 475 Hz: a 700 Hz tone is now excited, where
    // in the default full-range band (corner 3.6 kHz) it is left alone.
    CHECK (spectrumOf ({ Style::Exciter, 0.6f, false }, 700.0, kLevel).h[2] < -70.0);
    CHECK_MSG (spectrumOf ({ Style::Exciter, 0.6f, false, 100.0, 800.0 }, 700.0, kLevel).h[2] > -40.0, "H2 %.1f dB", spectrumOf ({ Style::Exciter, 0.6f, false, 100.0, 800.0 }, 700.0, kLevel).h[2]);

    // In a 2 kHz .. 6 kHz band the bottom is around 2.8 kHz: Warmth works on a 2.2 kHz tone there.
    CHECK (spectrumOf ({ Style::Warmth, 0.6f, false }, 2200.0, kLevel).h[2] < -70.0);
    CHECK_MSG (spectrumOf ({ Style::Warmth, 0.6f, false, 2000.0, 6000.0 }, 2200.0, kLevel).h[2] > -40.0, "H2 %.1f dB", spectrumOf ({ Style::Warmth, 0.6f, false, 2000.0, 6000.0 }, 2200.0, kLevel).h[2]);

    // Moving the range while audio runs neither clicks nor resets anything: sweeping the band
    // edge in small steps during a steady tone leaves the output free of jumps.
    StyleProcessor p;
    p.prepare (96000.0, 48000.0, 512, 1);
    p.setStyle (Style::Exciter);
    auto x = sine (5000.0, 0.25, 96000, 96000.0);
    double high = 20000.0;
    for (size_t pos = 0; pos < x.size(); pos += 64)
    {
        high *= 0.9995; // 20 kHz down to about 9.4 kHz
        p.setBandRange (20.0, high);
        float* io = x.data() + pos;
        p.process (&io, 1, 64, 0.6f, 0.6f);
    }
    double steepest = 0.0;
    for (size_t i = 4801; i < x.size(); ++i)
        steepest = std::max (steepest, (double) std::abs (x[i] - x[i - 1]));
    // A 5 kHz sine of amplitude 0.25 at 96 kHz moves by at most 0.082 per sample; the harmonics add to that.
    CHECK_MSG (steepest < 0.2, "largest sample-to-sample step while the band moves: %.3f", steepest);
    CHECK (p.getFaultCount() == 0);
}

TEST_CASE ("Sputter: crossover distortion that grows as the level falls, and a gate that chokes the tail")
{
    // Crossover distortion is the opposite of clipping: the quieter the signal, the worse it gets.
    // (Both levels stay below the supply's ceiling, which is where the opposite happens.)
    const double loud = spectrumOf ({ Style::Sputter, 0.4f, false }, 1000.0, -14.0).thd, quieter = spectrumOf ({ Style::Sputter, 0.4f, false }, 1000.0, -22.0).thd;
    CHECK_MSG (quieter > 1.5 * loud, "THD %.1f %% at -14 dBFS, %.1f %% at -22 dBFS", 100.0 * loud, 100.0 * quieter);
    const auto s = spectrumOf ({ Style::Sputter, 0.5f }, 1000.0, kLevel);
    CHECK (s.h[3] > -25.0 && s.h[5] > -35.0 && s.h[7] > -45.0); // the slowly falling odd series of a dead zone
    CHECK_MSG (s.h[2] > -45.0, "lopsided zone: H2 at %.1f dB", s.h[2]);

    // A decaying tone (60 dB per second) breaks off instead of fading: half a second before the
    // end the input is still at -40 dB of its start, the output is gone.
    const int length = 192000;
    std::vector<float> x ((size_t) length);
    for (int i = 0; i < length; ++i)
        x[(size_t) i] = (float) (0.5 * std::pow (10.0, -3.0 * (double) i / length) * std::sin (kTwoPi * 440.0 * (double) i / kRate));
    const auto y = process ({ Style::Sputter, 0.6f, false }, x);
    auto rmsOf = [] (const std::vector<float>& v, int from, int count)
    {
        double sum = 0.0;
        for (int i = from; i < from + count; ++i)
            sum += (double) v[(size_t) i] * v[(size_t) i];
        return std::sqrt (sum / count);
    };
    const double inDrop = gainToDb (rmsOf (x, 120000, 9600) / rmsOf (x, 0, 9600)), outDrop = gainToDb (rmsOf (y, 120000, 9600) / rmsOf (y, 4800, 9600), -300.0);
    CHECK_MSG (outDrop < inDrop - 40.0, "input down by %.1f dB, output by %.1f dB", -inDrop, -outDrop);
}

TEST_CASE ("Shred: destruction")
{
    const auto mild = spectrumOf ({ Style::Shred, 0.0f }, 1000.0, kLevel);
    CHECK_MSG (mild.thd < 0.02, "drive 0: THD %.2f %%", 100.0 * mild.thd);
    double previous = 0.0;
    for (float d : kDrives)
    {
        const double thd = spectrumOf ({ Style::Shred, d }, 1000.0, kLevel).thd;
        CHECK (thd > previous);
        previous = thd;
    }
    CHECK_MSG (previous > 1.0, "THD at drive 0.85: %.0f %%", 100.0 * previous);
}

//======================================================================================
TEST_CASE ("every style has its own signature")
{
    // A fingerprint per style: harmonics 2 .. 7 of a 100 Hz and a 1 kHz tone at two drive settings
    // (floored at -70 dB) and the small-signal response at four frequencies relative to 1 kHz.
    // Any two styles must differ by at least 6 dB somewhere.
    constexpr int kSize = 28;
    std::vector<std::vector<double>> prints;
    for (int s = 0; s < kNumStyles; ++s)
    {
        std::vector<double> print;
        for (double f : kTones)
            for (float d : { 0.5f, 0.85f })
            {
                const auto sp = spectrumOf ({ (Style) s, d }, f, kLevel);
                for (int k = 2; k <= 7; ++k)
                    print.push_back (std::max (sp.h[k], -70.0));
            }
        const double reference = smallSignalGainDb ({ (Style) s, 0.5f }, 1000.0, -30.0);
        for (double f : { 60.0, 300.0, 5000.0, 12000.0 })
            print.push_back (clampTo (smallSignalGainDb ({ (Style) s, 0.5f }, f, -30.0) - reference, -40.0, 40.0));
        CHECK ((int) print.size() == kSize);
        prints.push_back (print);
    }

    double closest = 1.0e9;
    int closestA = 0, closestB = 0;
    for (int a = 0; a < kNumStyles; ++a)
        for (int b = a + 1; b < kNumStyles; ++b)
        {
            double distance = 0.0;
            for (int i = 0; i < kSize; ++i)
                distance = std::max (distance, std::abs (prints[(size_t) a][(size_t) i] - prints[(size_t) b][(size_t) i]));
            if (distance < closest)
            {
                closest = distance;
                closestA = a;
                closestB = b;
            }
            CHECK_MSG (distance >= 6.0, "%s and %s differ by only %.1f dB", kStyleInfo[a].name, kStyleInfo[b].name, distance);
        }
    std::printf ("    the two most similar styles are %s and %s: largest difference in their fingerprints %.1f dB\n",
                 kStyleInfo[closestA].name, kStyleInfo[closestB].name, closest);
}

//======================================================================================
// transfer()
//======================================================================================
TEST_CASE ("transfer(): finite, within -1 .. +1, zero at zero, filling the range, monotone where the style is")
{
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    constexpr int kPoints = 2001;

    for (int s = 0; s < kNumStyles; ++s)
    {
        const Style style = (Style) s;
        for (int di = 0; di <= 20; ++di)
        {
            const float drive = (float) di / 20.0f;
            CHECK_MSG (StyleProcessor::transfer (style, drive, 0.0f) == 0.0f, "%s, drive %.2f: transfer (0) = %g", kStyleInfo[s].name, (double) drive, (double) StyleProcessor::transfer (style, drive, 0.0f));

            float peak = 0.0f, previous = -2.0f;
            bool finite = true, monotone = true;
            for (int i = 0; i < kPoints; ++i)
            {
                const float x = -1.0f + 2.0f * (float) i / (float) (kPoints - 1);
                const float y = StyleProcessor::transfer (style, drive, x);
                finite = finite && std::isfinite (y) && std::abs (y) <= 1.0f;
                monotone = monotone && y >= previous - 2.0e-6f; // never falling, give or take the rounding of a flat stretch
                previous = y;
                peak = std::max (peak, std::abs (y));
            }
            CHECK_MSG (finite, "%s, drive %.2f: outside -1 .. +1 or not finite", kStyleInfo[s].name, (double) drive);
            // Normalised: the curve reaches 1 somewhere in the box (the coarse scan for folding curves may miss the exact summit by a little).
            CHECK_MSG (peak > (StyleProcessor::isMonotonic (style) ? 0.9999f : 0.98f), "%s, drive %.2f: peak %.4f", kStyleInfo[s].name, (double) drive, (double) peak);
            if (StyleProcessor::isMonotonic (style))
                CHECK_MSG (monotone, "%s, drive %.2f: not monotone", kStyleInfo[s].name, (double) drive);
        }

        // Hostile arguments.
        for (float x : { nan, inf, -inf, 1.0e30f, -1.0e30f, 31.0f, -100.0f })
            for (float drive : { nan, inf, -inf, -3.0f, 0.0f, 0.5f, 1.0f, 9.0f })
            {
                const float y = StyleProcessor::transfer (style, drive, x);
                CHECK_MSG (std::isfinite (y) && std::abs (y) <= 1.0f, "%s: transfer (%g, %g) = %g", kStyleInfo[s].name, (double) drive, (double) x, (double) y);
            }
        CHECK (StyleProcessor::transfer ((Style) 1234, 0.5f, 0.5f) == StyleProcessor::transfer (Style::WarmPentode, 0.5f, 0.5f));
    }

    // The folding styles really are the non-monotone ones.
    for (Style style : { Style::Foldback, Style::SineFold, Style::Rectify, Style::Shred })
    {
        CHECK (! StyleProcessor::isMonotonic (style));
        bool turnsBack = false;
        float previous = StyleProcessor::transfer (style, 1.0f, -1.0f);
        for (int i = 1; i < kPoints; ++i)
        {
            const float y = StyleProcessor::transfer (style, 1.0f, -1.0f + 2.0f * (float) i / (float) (kPoints - 1));
            turnsBack = turnsBack || y < previous - 1.0e-4f;
            previous = y;
        }
        CHECK_MSG (turnsBack, "%s is declared non-monotone but its curve never turns back", styleInfo (style).name);
    }
}

TEST_CASE ("transfer() is the curve process() applies, for the memoryless styles")
{
    // Feed a ramp over -1 .. +1 with the compensation off: the output, scaled so that its largest
    // magnitude is 1, must be transfer() (which is normalised the same way).
    std::vector<float> ramp (4001);
    for (size_t i = 0; i < ramp.size(); ++i)
        ramp[i] = -1.0f + 2.0f * (float) i / (float) (ramp.size() - 1);

    for (Style style : { Style::SoftClip, Style::HardClip, Style::Console, Style::Foldback, Style::SineFold, Style::BitCrush })
        for (float d : { 0.0f, 0.2f, 0.45f, 0.7f, 1.0f })
        {
            const auto y = process ({ style, d, false }, ramp);
            float peak = 0.0f;
            for (float v : y)
                peak = std::max (peak, std::abs (v));
            double worst = 0.0;
            for (size_t i = 0; i < ramp.size(); ++i)
                worst = std::max (worst, (double) std::abs (y[i] / peak - StyleProcessor::transfer (style, d, ramp[i])));
            // The folding curves are normalised by a coarse scan for their summit: allow for it.
            CHECK_MSG (worst < (StyleProcessor::isMonotonic (style) ? 1.0e-4 : 0.02), "%s, drive %.2f: differs by %.3g", styleInfo (style).name, (double) d, worst);
        }
}

TFW_MAIN()
