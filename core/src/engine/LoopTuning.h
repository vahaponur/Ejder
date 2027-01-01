#pragma once
// Tuning of the feedback loop around a style. Private to the engine module.
//
// FeedbackPath tunes itself so that ITS phase delay is one period of the dial frequency. The
// loop also contains the style, and most styles are not just a curve: DC blockers lead in phase
// at the bottom, tone and de-emphasis filters lag at the top. Left alone, the resonance of a
// tape or stacked-valve style sits 25 .. 60 cents flat at 1 kHz, 90 .. 200 cents flat at 4 kHz
// and 40 .. 110 cents sharp at 60 Hz (audit measurements).
//
// The style's small-signal phase, from the point where it adds the feedback to its output, is
// therefore measured once per process (25 styles, two drive settings, ten frequencies, with and
// without oversampling; some tens of milliseconds inside the first prepare()), and the path is
// asked for the frequency at which path and style TOGETHER turn the phase by one period at the
// dial frequency.
//
// The correction follows the style's phase up to kMaxPhase and no further. That covers every
// style up to 4 kHz except the amplifiers, whose speaker filters lag by more than that from
// about 2 kHz (Crunch, Lead) or 3.5 kHz (Clean) on: up to there their resonance sits on the dial
// like everybody else's, above it it falls progressively flat.
// Not covered at all, and left exactly as FeedbackPath tunes it: Decimate, whose delay is its hold
// time and moves with the drive, and styles without a small-signal path from the feedback input
// to the output (Exciter, Warmth, Sputter), which have no linear resonance to tune.
//
// THE LOOP GAIN. FeedbackPath's amount is the loop gain for a style whose core has unity gain. A
// style with a voicing in its core has more than that somewhere: the amplifiers 5 to 8 dB around
// their mid push and presence peak, Hot Tape 3 dB on its head bump. With the loop closed at
// 100 % such a style did not ring, it oscillated by itself (Crunch Amp at +2.6 dBFS RMS, for
// ever). The largest small-signal gain of every style between 20 Hz and 20 kHz is therefore
// measured as well (impulse response from the feedback input, without level compensation, at
// three drive settings), and the engine divides the fed-back signal by it wherever it exceeds 1:
// at 100 % the small-signal loop gain is FeedbackPath::kMaxLoopGain at the frequency where the
// style is loudest and lower everywhere else - a long ring, never a howl out of nothing.

#include "ejder/Params.h"

namespace ejder::engine
{
class LoopTuning
{
public:
    /** Measures on first use (not real-time safe); afterwards returns the same table at once. */
    static const LoopTuning& get();

    /** The frequency to give FeedbackPath::setParams() so that the loop resonates at freqHz.
        Real-time safe. Within a factor of 1.22 of freqHz. */
    double pathFrequencyFor (Style style, double drive, double freqHz, double processingRate) const noexcept;

    /** The factor, at most 1, by which the fed-back signal has to be turned down so that the style's
        largest small-signal gain becomes 1 (see above). Real-time safe. */
    double loopGainScaleFor (Style style, double drive, double processingRate) const noexcept;

    static constexpr int kNumGainDrives = 3;     // drive 0, 0.5 and 1
    static constexpr int kNumPoints = 10;        // 31.25 Hz .. 16 kHz in octaves
    static constexpr double kLowestHz = 31.25;
    static constexpr double kMaxPhase = 1.2;     // radians: the most the correction follows

private:
    LoopTuning();
    // radians (negative: lag) at drive 0.25 and 0.75, at a processing rate of 48 kHz and of 96 kHz
    float phase[2][kNumStyles][2][kNumPoints] {};
    // largest gain from the feedback input to the uncompensated output, 20 Hz .. 20 kHz, per rate and drive
    float peakGain[2][kNumStyles][kNumGainDrives] {};
};
} // namespace ejder::engine
