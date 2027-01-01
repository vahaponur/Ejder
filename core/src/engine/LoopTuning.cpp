#include "LoopTuning.h"

#include "ejder/Basics.h"
#include "ejder/FFT.h"
#include "ejder/Styles.h"

#include <complex>

#include <cmath>
#include <vector>

namespace ejder::engine
{

namespace
{
// Without oversampling the styles' filters sit close to Nyquist and their phase differs from the
// oversampled case (by 30 cents of tuning at 4 kHz), so both are measured. Every test frequency
// has a whole number of samples per period at both rates (16 kHz: 3 and 6).
constexpr double kReferenceRate[2] = { 48000.0, 96000.0 };
constexpr double kRateBoundary = 68000.0;
constexpr float kProbeLevel = 0.05f;        // in front of the nonlinearity: well inside every style's linear range
constexpr double kDrive[2] = { 0.25, 0.75 };

// One trip around the feedback path takes 1.075 periods of its resonance (FeedbackPath.h): a
// change of the path's tuning by the factor x turns its phase at a fixed frequency by
// 2 pi 1.075 (x - 1), to first order.
constexpr double kPathPhasePerDetune = kTwoPi * 1.075;

// A style whose loop delay depends this much on the drive between the two measurements, anywhere
// up to 4 kHz, has no tuning to speak of (Decimate: the delay is its hold time) and is left alone.
// Where a style's phase leaves the range the correction follows (the amplifiers above 2 kHz), the
// correction simply stops growing: pathFrequencyFor() clamps it.
constexpr double kMaxDriveDependence = 0.6;
constexpr int kPointsJudged = 8;

/** Phase of the style's response to a sine fed into its feedback input, relative to that sine. */
double measurePhase (StyleProcessor& style, double drive, int period)
{
    constexpr int block = 256;
    const int settle = std::max (2 * period, 1024) / period * period;
    const int measure = std::max (2 * period, 960) / period * period;
    const double w = kTwoPi / (double) period;

    style.reset();
    float silence[block], probe[block];
    double inPhase = 0.0, quadrature = 0.0;
    for (int done = 0; done < settle + measure;)
    {
        const int n = std::min (block, settle + measure - done);
        for (int i = 0; i < n; ++i)
        {
            silence[i] = 0.0f;
            probe[i] = kProbeLevel * (float) std::sin (w * (double) (done + i));
        }
        float* io[1] = { silence };
        const float* feedback[1] = { probe };
        style.processPrecise (io, 1, n, drive, drive, feedback);
        for (int i = 0; i < n; ++i)
            if (done + i >= settle)
            {
                inPhase += (double) silence[i] * std::sin (w * (double) (done + i));
                quadrature += (double) silence[i] * std::cos (w * (double) (done + i));
            }
        done += n;
    }
    const double magnitude = 2.0 * std::sqrt (inPhase * inPhase + quadrature * quadrature) / (double) measure;
    return magnitude > 1.0e-4 * kProbeLevel ? std::atan2 (quadrature, inPhase) : 0.0; // no small-signal path: nothing to tune
}
/** Largest magnitude, between 20 Hz and 20 kHz, of the style's small-signal response from its feedback
    input to its output before the level compensation. */
double measurePeakGain (StyleProcessor& style, double drive, double rate)
{
    constexpr int block = 256;
    constexpr float impulse = 0.2f * kProbeLevel;
    const int order = rate < kRateBoundary ? 12 : 13, length = 1 << order; // 85 ms: 12 Hz between the bins
    style.reset();
    style.setLevelCompensationEnabled (false);
    std::vector<double> response ((size_t) length);
    float silence[block], probe[block];

    for (int done = 0; done < length; done += block)
    {
        for (int i = 0; i < block; ++i)
            silence[i] = probe[i] = 0.0f;

        if (done == 0)
            probe[0] = impulse;

        float* io[1] = { silence };
        const float* feedback[1] = { probe };
        style.processPrecise (io, 1, block, drive, drive, feedback);

        for (int i = 0; i < block; ++i)
            response[(size_t) (done + i)] = (double) silence[i];
    }

    style.setLevelCompensationEnabled (true);
    FFTd fft (order);
    std::vector<std::complex<double>> bins ((size_t) fft.numBins());
    fft.forward (response.data(), bins.data());
    double peak = 0.0;

    for (int k = 0; k < fft.numBins(); ++k)
    {
        const double freq = (double) k * rate / (double) length;

        if (freq >= 20.0 && freq <= 20000.0)
            peak = std::max (peak, std::abs (bins[(size_t) k]));
    }

    return peak / (double) impulse;
}
} // namespace

LoopTuning::LoopTuning()
{
    for (int r = 0; r < 2; ++r)
    {
        StyleProcessor style;
        style.prepare (kReferenceRate[r], 48000.0, 256, 1);
        for (int s = 0; s < kNumStyles; ++s)
        {
            style.setStyle ((Style) s);

            for (int d = 0; d < kNumGainDrives; ++d)
                peakGain[r][s][d] = (float) measurePeakGain (style, (double) d / (double) (kNumGainDrives - 1), kReferenceRate[r]);

            bool tunable = true;
            for (int d = 0; d < 2; ++d)
            {
                double previous = 0.0;
                for (int p = 0; p < kNumPoints; ++p)
                {
                    const int period = (int) std::lround (kReferenceRate[r] / (kLowestHz * (double) (1 << p)));
                    double value = measurePhase (style, kDrive[d], period);
                    // Unwrapped from the bottom up: from one octave to the next the phase moves by less than half a turn.
                    value -= kTwoPi * std::round ((value - previous) / kTwoPi);
                    phase[r][s][d][p] = (float) value;
                    previous = value;
                }
            }
            for (int p = 0; p < kPointsJudged; ++p)
                tunable = tunable && std::abs (phase[r][s][1][p] - phase[r][s][0][p]) <= kMaxDriveDependence;
            if (! tunable)
                for (auto& perDrive : phase[r][s])
                    for (float& value : perDrive)
                        value = 0.0f;
        }
    }
}

const LoopTuning& LoopTuning::get()
{
    static const LoopTuning table;
    return table;
}

double LoopTuning::pathFrequencyFor (Style style, double drive, double freqHz, double processingRate) const noexcept
{
    const int s = clampTo ((int) style, 0, kNumStyles - 1), r = processingRate < kRateBoundary ? 0 : 1;
    const double position = clampTo (std::log2 (std::max (freqHz, 1.0) / kLowestHz), 0.0, (double) (kNumPoints - 1));
    const int index = std::min ((int) position, kNumPoints - 2);
    const double fraction = position - (double) index;
    auto at = [&] (int d) { return (double) phase[r][s][d][index] + fraction * (double) (phase[r][s][d][index + 1] - phase[r][s][d][index]); };

    // Linear in the drive through the two measurements, also beyond them.
    const double low = at (0), high = at (1);
    const double stylePhase = clampTo (low + (high - low) * (clampTo (drive, 0.0, 1.0) - kDrive[0]) / (kDrive[1] - kDrive[0]), -kMaxPhase, kMaxPhase);
    return freqHz / (1.0 + stylePhase / kPathPhasePerDetune);
}

double LoopTuning::loopGainScaleFor (Style style, double drive, double processingRate) const noexcept
{
    const int s = clampTo ((int) style, 0, kNumStyles - 1), r = processingRate < kRateBoundary ? 0 : 1;
    const double position = clampTo (drive, 0.0, 1.0) * (double) (kNumGainDrives - 1);
    const int index = std::min ((int) position, kNumGainDrives - 2);
    const double fraction = position - (double) index;
    // The factor only ever turns down, and a core without gain of its own (most styles) is left
    // exactly alone. Where there is gain, a margin of up to 2 % covers what lies between the
    // measured frequencies and drive settings; it grows from nothing over the first 2 % of excess.
    const double gain = (double) peakGain[r][s][index] + fraction * (double) (peakGain[r][s][index + 1] - peakGain[r][s][index]);
    const double margin = 1.0 + 0.02 * clampTo ((gain - 1.0) / 0.02, 0.0, 1.0);
    return 1.0 / std::max (1.0, margin * gain);
}

} // namespace ejder::engine
