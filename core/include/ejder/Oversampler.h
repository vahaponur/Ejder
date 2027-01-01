#pragma once

// 2x / 4x / 8x oversampling for the nonlinear stages: one instance per audio channel.
//
// Structure
//   A cascade of linear-phase half-band FIR stages, each doubling (up) or halving (down) the
//   rate. Stage 1 sits next to the base rate and is the steep one; stages 2 and 3 work where the
//   signal is already oversampled, so their transition bands are wide and they are short:
//
//     stage   rates          taps (non-zero)   stop-band      delay at its high rate
//       1     1x <-> 2x      143 (73)          -108.8 dB      71
//       2     2x <-> 4x       23 (13)          -115.9 dB      11
//       3     4x <-> 8x       15 (9)           -130.3 dB       7
//
//   All three are equiripple designs with the pass-band edge at 20/44.1 of the base rate
//   (20 kHz in a 44.1 kHz host, 21.8 kHz at 48 kHz, ...). Because a half-band filter is
//   anti-symmetric about a quarter of its sampling rate, that makes each stop-band start exactly
//   where frequencies begin to fold back below the pass-band edge: everything that could alias or
//   image into the pass-band is attenuated by at least the figure above, and the pass-band ripple
//   of one filter equals its stop-band ripple (3.6e-6, i.e. 0.00003 dB, for stage 1). What folds
//   into the band between the pass-band edge and the base Nyquist frequency (20 .. 22.05 kHz at
//   44.1 kHz) goes through the transition band and is only partly attenuated, as in any
//   half-band design. The round trip itself rolls off up there: with H the response of stage 1,
//   a component comes back as H^2 (the direct path) plus (1 - H)^2 (its own image, folded back
//   onto it), which is -0.7 dB at 21 kHz and 1/2 (-6.02 dB, not -12 dB) at 22.05 kHz. The
//   filters are defined relative to the rate, so nothing here depends on the host sample rate.
//
// Latency
//   Every half-band has an odd delay at its own (high) rate, so the up + down round trip of the
//   4x and 8x cascades would end on a fraction of a base-rate sample. The down-sampler therefore
//   delays its input by a few extra high-rate samples (2 at 4x, 6 at 8x), which makes the round
//   trip an exact integer: 71, 77 and 79 base-rate samples for 2x, 4x and 8x.
//
// Levels
//   upsample() interpolates with unity gain: the high-rate signal has the same amplitude as the
//   input, so a nonlinearity sees the true level. downsample() has unity gain as well.
//
// Determinism
//   Every output sample is computed by the same sequence of floating-point operations wherever
//   it falls inside a block, so the output is bit-identical for any way of chopping the stream
//   into blocks (and for the SIMD and the portable code path).
//
// Threading: prepare() allocates and must not run concurrently with anything else. All other
// methods are real-time safe (no allocation, no locks, bounded work) and are meant to be called
// from one thread at a time.

#include <vector>

namespace ejder
{

class Oversampler
{
public:
    static constexpr int kMaxFactor = 8;
    static constexpr int kNumStages = 3;

    /** Pass-band edge of every stage as a fraction of the base sample rate (20 kHz at 44.1 kHz). */
    static constexpr double kPassbandEdge = 20000.0 / 44100.0;

    //==================================================================================
    /** Allocates the state for every factor up to maxFactor (1, 2, 4 or 8; other values are
        rounded down to the nearest of these) and clears it. The selected factor is kept if it
        is still available, otherwise it becomes maxFactor. A new object has factor 1.

        maxBaseBlockSize is the largest numBaseSamples the caller normally passes. It only sizes
        the internal buffers (at most 24 kB per instance, reached at 8x from 256 samples on):
        larger blocks are legal and are processed in several passes. */
    void prepare (int maxFactor, int maxBaseBlockSize);

    /** Selects 1, 2, 4 or 8 (rounded down to the nearest of these and limited to the maxFactor
        given to prepare()). Changing the factor clears the filter state; setting the factor
        that is already selected does nothing. Real-time safe. */
    void setFactor (int factor) noexcept;

    int getFactor() const noexcept { return factor; }
    int getMaxFactor() const noexcept { return maxFactor; }

    /** Clears the filter state (as after prepare()). Real-time safe. */
    void reset() noexcept;

    //==================================================================================
    /** Reads numBaseSamples from in and writes numBaseSamples * getFactor() samples to outHigh.
        Any numBaseSamples >= 0. The buffers must not overlap (at factor 1 they may be the same
        buffer; the call is then a plain copy). */
    void upsample (const float* in, float* outHigh, int numBaseSamples) noexcept;

    /** Reads numBaseSamples * getFactor() samples from inHigh and writes numBaseSamples to out.
        out may be the same buffer as inHigh (in place); other overlaps are not allowed. */
    void downsample (const float* inHigh, float* out, int numBaseSamples) noexcept;

    //==================================================================================
    /** Delay of an upsample() + downsample() round trip at the current factor, in base-rate
        samples: an exact integer, the same at every host sample rate. */
    int getLatencySamples() const noexcept { return latencyFor (factor); }

    /** The same for any factor: 0, 71, 77, 79 for 1, 2, 4, 8 (other values are rounded down to
        the nearest of these). */
    static constexpr int latencyFor (int factor) noexcept
    {
        const int stages = numStagesFor (factor);
        return (filterDelayAtTopRate (stages) + paddingAtTopRate (stages)) >> stages;
    }

    //==================================================================================
    // Design data, for tests, tools and documentation.

    /** 0, 1, 2 or 3 half-band stages for factor 1, 2, 4 or 8. */
    static constexpr int numStagesFor (int factor) noexcept
    {
        return factor >= 8 ? 3 : (factor >= 4 ? 2 : (factor >= 2 ? 1 : 0));
    }

    /** Length of the half-band filter of a stage (1, 2 or 3): 143, 23, 15; 0 for any other
        stage. Its delay is (length - 1) / 2 samples at the stage's high rate. */
    static constexpr int halfbandLength (int stage) noexcept
    {
        return stage >= 1 && stage <= kNumStages ? 4 * kPairs[stage - 1] - 1 : 0;
    }

    /** The complete impulse response of a stage's half-band low-pass exactly as it is applied
        (single-precision taps): halfbandLength (stage) values, symmetric, unity gain at DC,
        centre tap exactly 0.5, every second tap on either side of the centre exactly 0.
        downsample() convolves with this kernel and keeps every second sample; upsample()
        inserts zeros and convolves with twice this kernel. Allocates: not for the audio thread. */
    static std::vector<float> halfbandKernel (int stage);

    /** Extra delay, in samples at the oversampled rate, that downsample() adds in front of its
        filters so that the round trip is a whole number of base-rate samples: 0, 0, 2, 6. */
    static constexpr int paddingFor (int factor) noexcept { return paddingAtTopRate (numStagesFor (factor)); }

private:
    // Number of symmetric pairs of non-zero taps around the centre tap, per stage. A stage's
    // polyphase FIR branch has 2 * kPairs taps: a multiple of four in every stage, which the
    // processing kernel relies on.
    static constexpr int kPairs[kNumStages] = { 36, 6, 4 };

    // Sum of the up- and down-sampling filter delays of a cascade, in samples at its top rate.
    static constexpr int filterDelayAtTopRate (int stages) noexcept
    {
        int delay = 0;
        for (int s = 0; s < stages; ++s)
            delay += (2 * (2 * kPairs[s] - 1)) << (stages - 1 - s);
        return delay;
    }

    // Smallest delay that completes it to a whole number of base-rate samples. Always even,
    // because the filter delay above is even: half of it is a whole sample at the rate below the
    // top one, which is where the top down-sampling stage applies it.
    static constexpr int paddingAtTopRate (int stages) noexcept
    {
        const int top = 1 << stages;
        return (top - filterDelayAtTopRate (stages) % top) % top;
    }

    // Input of an up-sampling stage: a contiguous window over the stream. The newest `history`
    // samples before writePos stay readable; the window slides through the buffer and is moved
    // back to the front when it reaches the end.
    struct UpStage
    {
        std::vector<float> input;
        int history = 0, writePos = 0, capacity = 0;

        float* beginWrite (int numSamples) noexcept;
        void endWrite (int numSamples) noexcept { writePos += numSamples; }
    };

    // Input of a down-sampling stage, split into its even and odd samples (the two polyphase
    // branches read one each).
    struct DownStage
    {
        std::vector<float> even, odd;
        int history = 0, writePos = 0, capacity = 0;

        void beginWrite (int numSamples) noexcept;
        void endWrite (int numSamples) noexcept { writePos += numSamples; }
    };

    void upsampleChunk (const float* in, float* outHigh, int numBaseSamples) noexcept;
    void downsampleChunk (const float* inHigh, float* out, int numBaseSamples) noexcept;

    UpStage up[kNumStages];
    DownStage down[kNumStages];
    int maxFactor = 1, factor = 1, numStages = 0;
    int chunkSize = 1; // base-rate samples processed per internal pass
};

} // namespace ejder
