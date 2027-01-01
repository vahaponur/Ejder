#pragma once

// The resonant feedback path around a band's distortion style: a short tuned delay that feeds
// the style's output back to its input. It lives inside the oversampled section, so it runs at
// the processing rate. The engine closes the loop chunk by chunk:
//
//     n = min (remaining, feedback.maxChunk());
//     feedback.read (fb, numChannels, n);            // what to add in front of the nonlinearity
//     style.process (io, numChannels, n, ..., fb);
//     feedback.write (io, numChannels, n);           // the style's output for those n samples
//
// THE LOOP
//     style output -> delay line (fractional, 4-point Lagrange) -> high-pass (one pole, f / 4)
//                  -> low-pass (one pole, 4 f, at most 0.45 * rate) -> loop gain -> soft limiter
//                  -> fed back
//
//   * Tuning. The delay line is set so that the whole path, filters and interpolator included,
//     has a phase delay of exactly one period of freqHz at freqHz: the first resonance sits on
//     the dial (measured: within 0.05 % from 20 Hz to 8 kHz at a processing rate of 48 kHz, and
//     up to 20 kHz from 96 kHz on), and the further ones on its harmonics.
//   * Tone. The low-pass makes every harmonic ring shorter than the one below it, as in a
//     string or a pipe; the high-pass removes the resonance a plain comb has at 0 Hz, which
//     would otherwise blow up sub-bass and let an asymmetric style latch up on its own DC.
//     With the corners at f / 4 and 4 f the loop gain is highest at f itself.
//   * Amount. The loop gain AT the resonance (the losses of filters and interpolator there are
//     made up) is
//         g (amount) = 1 - 0.02^amount            0 at 0 %, 0.86 at 50 %, 0.98 at 100 %
//     so each quarter of the control triples the ring time, and 100 % stays just under
//     self-oscillation for a style with unity gain. One trip around the loop takes its group
//     delay, 1.075 periods (the filters add 7.5 % to the period), hence
//         T60 = (1.075 / freqHz) * ln (1000) / -ln (g)     15.7 periods at 25 %, 49 at 50 %,
//                                                          136 at 75 %, 367 at 100 %
//     The make-up is limited to a factor of 1.6. That only matters when the loop is three
//     samples long or shorter, i.e. without oversampling: at a processing rate of 44.1 / 48 kHz
//     the resonance is at full strength up to 16 kHz, and weaker and flat at 18 and 20 kHz
//     (at worst, 20 kHz at 44.1 kHz: 41 % of the loop gain, 8 % flat).
//   * Limiter. The last stage is  L (v) = v for |v| <= 0.5, a parabola from there to |v| = 1.5,
//     and exactly +/-1 beyond. Whatever the style does, the fed-back signal never exceeds 1.0,
//     so the loop is bounded-input / bounded-output stable with any bounded nonlinearity in it:
//     a style with gain makes it howl at a fixed level instead of running away (such a
//     saturated howl sits about 1.5 % below freqHz, because its square wave carries harmonics
//     that the low-pass delays). Below 0.5 the path is exactly linear.
//
// SMOOTHING
//   amount ramps linearly over 20 ms and freqHz glides over 5 ms on a logarithmic scale. The
//   loop is re-tuned at control rate (three times per millisecond, from a sample counter) and
//   delay and gain move linearly in between, per sample, so sweeps are free of clicks and the
//   resonance stays tuned and normalised while it moves.
//
// ACTIVITY
//   With amount at 0 and the gain ramp finished the path empties itself and isActive() turns
//   false: read() then returns exact zeros and write() does nothing, so the engine may skip
//   both. Raising the amount starts again from silence.
//
// Threading: everything belongs to the audio thread; prepare() and reset() while audio is stopped.

#include "ejder/Basics.h"

#include <array>
#include <vector>

namespace ejder
{

class FeedbackPath
{
public:
    static constexpr double kMaxLoopGain = 0.98;        // loop gain at the resonance at amount = 1
    static constexpr double kLimiterLinearRange = 0.5;  // |v| up to here passes the limiter unchanged
    static constexpr double kMinFreqHz = 20.0, kMaxFreqHz = 20000.0;

    /** Loop gain at the resonance for an amount of 0 .. 1 (see above). Pure. */
    static double loopGainFor (double amount) noexcept;

    /** The soft limiter at the end of the path (see above). Pure. */
    static float limit (float v) noexcept;

    //----------------------------------------------------------------------------------
    /** Allocates. processingRate is the (oversampled) rate the style runs at, maxBlockSize the
        largest numSamples that read() / write() will see, numChannels 1 or 2. Keeps the current
        parameters and calls reset(). */
    void prepare (double processingRate, int maxBlockSize, int numChannels);

    /** Empties the delay line and the filters; parameters jump to their targets. */
    void reset() noexcept;

    /** amount 0 .. 1, freqHz 20 .. 20000 (both clamped; non-finite values count as the lower
        bound; the resonance cannot go above 0.49 * processingRate). Cheap when nothing changed.
        Call it between a write() and the next maxChunk() / read(), never between a read() and
        its write(). */
    void setParams (double amount, double freqHz) noexcept;

    /** How many samples may be read before the matching write() is required: at least 1, at
        most maxBlockSize, about one period of the (current or coming, whichever is shorter)
        resonance. Valid until the next setParams(). */
    int maxChunk() const noexcept;

    /** Writes the fed-back signal for the next numSamples (<= maxChunk()) into fbOut. Every
        value is within -1 .. +1. Channels beyond the prepared count receive zeros. */
    void read (float* const* fbOut, int numChannels, int numSamples) noexcept;

    /** Takes the style's output for the numSamples that were just read. NaN is stored as silence
        and everything else is limited to +/-32 (+30 dBFS). */
    void write (const float* const* styleOut, int numChannels, int numSamples) noexcept;

    /** False when the amount is 0 and the path has emptied itself (see ACTIVITY). */
    bool isActive() const noexcept { return active; }

private:
    struct Loop
    {
        double delay = 2.0;          // read position behind the sample being produced, in samples
        double highpassCoeff = 0.0;  // one-pole coefficients
        double lowpassCoeff = 1.0;
        double normalisation = 1.0;  // makes up what filters and interpolator lose at the resonance
    };

    Loop designLoop (double freqHz) const noexcept;
    void controlTick() noexcept;
    void activate() noexcept;
    void deactivate() noexcept;
    void clearSignal() noexcept;

    double sampleRate = 96000.0;
    int channels = 2, maxBlock = 512;

    // parameters and their control-rate ramps
    double amount = 0.0, amountTarget = 0.0, amountStep = 0.0;
    double logFreq = 5.521460917862246, logFreqTarget = 5.521460917862246, logFreqStep = 0.0; // ln (250)
    int amountTicksLeft = 0, freqTicksLeft = 0;
    int amountRampTicks = 1, freqRampTicks = 1;
    int tickInterval = 32, samplesToTick = 0;

    // the loop as it is now, and where delay and gain will be at the next tick
    Loop loop;
    double delayNow = 2.0, delayEnd = 2.0, delayStep = 0.0;
    double gainNow = 0.0, gainEnd = 0.0, gainStep = 0.0;
    bool gliding = false;
    bool active = false;

    // signal state
    std::array<std::vector<float>, 2> ring; // power-of-two length plus 3 mirrored guard samples
    int ringMask = 0, writePos = 0, readAhead = 0;
    double highpassState[2] = { 0.0, 0.0 }, lowpassState[2] = { 0.0, 0.0 };
};

} // namespace ejder
