#pragma once

// Per-band dynamics in front of the distortion: one bipolar control.
//
//   amount > 0   compression: evens out how hard the style is hit
//   amount < 0   downward expansion / gating: cleans up noise and tails between notes
//   amount = 0   exactly neutral (once settled, process() does not touch the audio)
//
// The stage is feed-forward and has no latency. Levels below are dBFS of the PEAK detector
// described further down; L is the detected level, a the amount.
//
// STATIC CURVE, COMPRESSION (a > 0)
//     slope      s (a) = a (107 - 44 a) / 72        ratio = 1 / (1 - s):
//                                                    1.5:1 at 25 %, 2.4:1 at 50 %, 4.4:1 at 75 %, 8:1 at 100 %
//     threshold  T (a) = -12 - 18 a                 -16.5 dB at 25 % ... -30 dB at 100 %
//     knee       12 dB wide, quadratic:             K (x) = 0                 for x <= -6
//                                                          (x + 6)^2 / 24    for -6 < x < 6
//                                                          x                 for x >= 6
//     reduction  C (L) = s K (L - T)
//     make-up    M (a) = s K (-12 - T)              = the reduction of a signal at -12 dBFS
//     gain (dB)  M - C (L)
//   The make-up is partial by design: it restores a signal peaking at -12 dBFS, the "pivot", and
//   nothing more. Whatever the amount, a band peaking at the pivot keeps its level; louder
//   signals are turned down towards it and quieter ones are lifted towards it (by at most M,
//   15.75 dB at 100 %). The level that reaches the distortion is squeezed around the pivot
//   instead of dropping as the control is turned up, so the drive setting keeps its meaning.
//
// STATIC CURVE, EXPANSION (a < 0, e = -a)
//     threshold  Te (e) = -60 + 36 e                -51 dB at 25 % ... -24 dB at 100 %
//     range      R (e) = 48 e dB                    the limited maximum attenuation
//     gain (dB)  -R S ((Te - L) / 12),              S (u) = 0 for u <= 0, u^2 (3 - 2 u), 1 for u >= 1
//   Above the threshold nothing happens. Below it the gain falls along a smooth S-curve and
//   reaches the full range 12 dB under the threshold; the steepest part of the curve has a slope
//   of 6 e dB per dB (an expansion ratio of 1:7 at 100 %, a soft 1:2.5 at 25 %).
//   The expander has 3 dB of hysteresis: the level it looks at follows the detected level
//   upwards immediately, but downwards only once the level has fallen by 3 dB. The curve above
//   is what a rising or steady signal gets; a signal that has dropped to a level L from above is
//   treated like L + 3 dB, i.e. the gate closes 3 dB lower than it opens.
//
// DETECTOR
//   Stereo-linked sample peak, max (|L|, |R|), including an estimate of the peak between two
//   samples (4-point mid-point interpolation, so that tones near a quarter of the sample rate
//   do not make the gain wander with their phase), followed by a peak HOLD: the detector output
//   is the maximum over the last H seconds,
//       H = 1.05 * max (1 / lowHz, 12.5 ms)         52.5 ms for a band that starts at 20 Hz,
//                                                   13.1 ms for any band starting at 80 Hz or above
//   A full period of the lowest frequency of the band always lies inside that window (and half a
//   period of 40 Hz in every band), so for a steady tone, however asymmetric, the detector output
//   is a constant: the gain does not ripple at the signal frequency and bass waveforms are not
//   distorted, without having to make attack and release slow. (Measured: the THD of a 40 Hz
//   sine stays at the rounding floor of float audio, about 1e-6 %, at every amount; a peak
//   follower with the same attack and release but no hold gives 0.8 % to 2 %.) The hold is not
//   a look-ahead: attacks are not delayed.
//
// TIMING
//   The detected level goes through the static curve; the resulting gain (in dB) is smoothed
//   with one-pole filters whose time constants follow the centre fc = sqrt (lowHz * highHz) of
//   the band, so low bands react more slowly:
//       attack   20 ms * (49 / fc)^0.65, limited to 0.3 .. 25 ms     20 ms at 49 Hz, 3.8 ms at 630 Hz, 0.5 ms at 15 kHz
//       release  200 ms * (49 / fc)^0.3, limited to 30 .. 250 ms     200 ms at 49 Hz, 93 ms at 630 Hz, 36 ms at 15 kHz
//   The release is program dependent. A measure q of how sustained the compression has been
//   (0 .. 1; it follows min (C / 6 dB, 1), rising with a time constant of 2 * release and falling
//   with 8 * release) blends the release rate:
//       rate = (1 - q) / release + q / (4 * release)
//   After a single transient the gain is back quickly; after a long loud passage it recovers
//   up to four times more slowly and does not pump.
//   Expansion uses the same detector; the gate opens with attack / 4 and closes with the release
//   time, after the hold. Hold, hysteresis, slow closing and the smooth curve are what keeps it
//   from chattering on a signal that hovers around the threshold.
//
// The amount itself is ramped linearly over 20 ms, so it can be automated or modulated freely.
//
// Threading: prepare / reset / set* / process belong to one thread; getGainDb() may be called
// from any thread.

#include "ejder/Basics.h"

#include <atomic>
#include <vector>

namespace ejder
{

class BandDynamics
{
public:
    static constexpr double kPivotDb = -12.0;       // level that every compression setting leaves alone
    static constexpr double kKneeDb = 12.0;         // width of the compressor's knee
    static constexpr double kExpanderZoneDb = 12.0; // from the expander's threshold down to full attenuation
    static constexpr double kMaxExpansionDb = 48.0; // attenuation limit at amount = -1
    static constexpr double kGateHysteresisDb = 3.0; // the gate closes this much lower than it opens

    /** The static curve documented above: gain in dB (make-up included) that a steady signal
        with the given detected peak level receives. amount is clamped to -1 .. +1. Pure. */
    static double staticGainDb (double amount, double levelDb) noexcept;

    /** Time constants in seconds for a band, as documented above. Pure. */
    struct Timing
    {
        double attack, release, slowRelease, hold, open, close;
    };
    static Timing timingFor (double lowHz, double highHz) noexcept;

    //----------------------------------------------------------------------------------
    /** Allocates. numChannels is 1 or 2. Keeps amount and band range, and calls reset(). */
    void prepare (double sampleRate, int numChannels);

    /** Clears detector and gain state; the amount jumps to its target. */
    void reset() noexcept;

    /** -1 .. +1 (clamped; a non-finite value counts as 0). Ramped internally over 20 ms. */
    void setAmount (double dynamics) noexcept;

    /** The band's frequency range in Hz; selects hold, attack and release (see above). */
    void setBandRange (double lowHz, double highHz) noexcept;

    /** In place; any block size; uses min (numChannels, prepared channels) channels, which share
        one detector and one gain. */
    void process (float* const* io, int numChannels, int numSamples) noexcept;

    /** Gain in dB applied to the last processed sample, make-up included: negative while the
        stage is reducing the level, positive while the make-up is lifting a quiet signal,
        0 when neutral. Lock-free; for meters. */
    float getGainDb() const noexcept { return meterGainDb.load (std::memory_order_relaxed); }

    /** True when the amount is 0 and everything has settled: process() is then a bit-exact
        pass-through (it returns without reading the audio). */
    bool isNeutral() const noexcept { return neutral; }

private:
    void updateTiming() noexcept;
    void clearDetector() noexcept;
    void closeSubBlock() noexcept;
    void detect (const float* const* in, int numCh, int numSamples, float* envelope) noexcept;

    static constexpr int kChunk = 128;

    double sampleRate = 48000.0;
    double bandLowHz = 20.0, bandHighHz = 20000.0;
    int channels = 2;

    // amount ramp
    double amount = 0.0, amountTarget = 0.0, amountStep = 0.0;
    int amountSamplesLeft = 0, amountRampSamples = 960;

    // detector: mid-point interpolation history, then a sliding maximum built from sub-blocks
    float history[2][3] = { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } };
    std::vector<float> interpolationScratch;
    std::vector<float> queueValue;   // maxima of completed sub-blocks, decreasing from head to tail
    std::vector<int> queueSerial;    // which sub-block each of them came from
    int queueMask = 0, queueHead = 0, queueCount = 0;
    int subBlockLength = 24, subBlockLeft = 24, subBlockSerial = 0, holdSubBlocks = 27;
    float runningPeak = 0.0f, heldPeak = 0.0f;
    float gateLevelDb = -200.0f;     // detected level after the gate's hysteresis

    // gain smoothing (dB)
    double gainDb = 0.0, sustain = 0.0;
    double attackCoeff = 0.0, releaseCoeff = 0.0, slowReleaseCoeff = 0.0;
    double sustainChargeCoeff = 0.0, sustainDischargeCoeff = 0.0;
    double openCoeff = 0.0, closeCoeff = 0.0, neutralCoeff = 0.0;

    bool neutral = true;
    std::atomic<float> meterGainDb { 0.0f };
};

} // namespace ejder
