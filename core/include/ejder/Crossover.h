#pragma once

// Band splitter of the multiband distortion: 1 to 6 bands at the base sample rate, in one of
// two modes.
//
//   Minimum phase   Recursive filters, no latency. 6 dB/oct uses first-order low/high pairs,
//                   12 / 24 / 48 dB/oct are Linkwitz-Riley crossovers of order 2 / 4 / 8. The
//                   signal is split sequentially from the bottom and every lower band runs through
//                   the all-pass (low + high) of each crossover above it, so all bands stay phase
//                   aligned and their sum is the input through a cascade of all-passes: flat
//                   magnitude for any number of bands. (6 dB/oct pairs sum to the input itself.)
//
//   Linear phase    Zero-phase FIR low-passes with the same magnitude responses; band k is the
//                   difference of two neighbouring low-passes and the top band is the delayed
//                   input minus the highest low-pass, so the bands sum to the delayed input
//                   exactly, by construction. Uniformly partitioned FFT convolution, one input
//                   spectrum shared by all filters. The latency is a constant per sample rate.
//
// Crossover frequencies are modulation targets. They are smoothed internally in the
// log-frequency domain (2 ms) and may move continuously without clicks or zipper noise in both
// modes. The minimum-phase filters follow the smoothed frequency sample by sample; the
// linear-phase filters are redesigned once per block of the convolution (2.7 ms) and blended
// smoothly from design to design, which puts them about 8 ms behind a sudden change.
// Changes of the band count, the slope or the mode are structural: they take effect at the next
// sample and may step the individual bands (the engine wraps them in a short fade).
//
// All of this is scheduled on the sample clock of the stream, never on another thread and never
// on block boundaries: the output does not depend on how the stream is cut into blocks.
//
// Threading: an instance is used from one thread at a time. prepare() allocates. Nothing else
// does, and nothing ever locks or blocks, so everything else may be called on the audio thread;
// reset() takes a moment in linear-phase mode (it designs the filters). The static members are
// pure functions and may be called from any thread.

#include "ejder/Params.h"

#include <array>
#include <memory>

namespace ejder
{

class Crossover
{
public:
    struct Settings
    {
        int numBands = 1;                                   // 1 .. kMaxBands
        std::array<double, kMaxCrossovers> crossoverHz {};  // the first numBands-1 are used
        CrossoverSlope slope = CrossoverSlope::dB24;
        CrossoverMode mode = CrossoverMode::MinimumPhase;

        bool operator== (const Settings&) const = default;
    };

    Crossover();
    ~Crossover();

    Crossover (const Crossover&) = delete;
    Crossover& operator= (const Crossover&) = delete;

    /** Allocates everything for this configuration and resets. Not real-time safe.
        numChannels is 1 or 2. maxBlockSize is only a hint: process() accepts any block length. */
    void prepare (double sampleRate, int maxBlockSize, int numChannels);

    /** Clears all signal state (filters, delay lines, sample counter) and jumps to the current
        settings without smoothing. Settings are kept. Never allocates, but in linear-phase mode
        it designs the filters afresh, so call it while audio is stopped. */
    void reset() noexcept;

    /** Hands over new settings. Cheap; may be called every 32 samples with moving frequencies.
        The settings are never trusted: numBands, slope and mode are clamped to their legal ranges
        and the frequencies are sanitised as described at sanitised(). Frequency changes glide.
        Changes of numBands, slope or mode are applied at the start of the next process() call
        without any glide: the recursive filters restart from rest, the linear-phase filters are
        designed on the spot (a one-off cost of about 50 microseconds at 48 kHz, 0.4 ms at
        384 kHz) and applied to the input history, which is kept in both modes, so that a switch
        to linear phase starts with a full delay line. */
    void setSettings (const Settings&) noexcept;

    /** Offline-render hint. All filter design in this class is scheduled on the sample clock of
        the audio stream, never on a background thread, so real-time and offline renders are
        already identical: the flag is stored and changes nothing audible. */
    void setNonRealtime (bool isNonRealtime) noexcept;

    /** Splits numSamples of in[ch] into bands.

        in holds numChannels pointers, bandOut holds kMaxBands * numChannels pointers with
        index = band * numChannels + ch. Bands >= numBands are filled with zeros. Any
        numSamples >= 0 is accepted. numChannels should be the count given to prepare(): if it
        is smaller, the missing channels are treated as silence; channels beyond the prepared
        count get zeros in every band.

        A bandOut buffer may be the very same buffer as one of the inputs (in-place use);
        partially overlapping buffers are not allowed.

        Input samples that are not finite, or larger in magnitude than kMaxInputMagnitude, are
        treated as zero, so they can never poison the filter state. Otherwise, with one band in
        minimum-phase mode the output is the input bit for bit. */
    void process (const float* const* in, int numChannels, int numSamples, float* const* bandOut) noexcept;

    /** Latency in samples of the mode selected by the last setSettings():
        latencyFor (mode, sample rate given to prepare()). */
    int getLatencySamples() const noexcept;

    /** 0 for MinimumPhase. For LinearPhase a constant per sample-rate family:
          below 30 kHz 1024, below 60 kHz 2048, below 120 kHz 4096, below 240 kHz 8192, above 16384
        samples (about 43 ms at 44.1 / 48 kHz and their multiples). It does not depend on the
        number of bands, the slope or the frequencies. */
    static int latencyFor (CrossoverMode mode, double sampleRate) noexcept;

    /** The sanitised target frequencies of the last setSettings() (what the filters glide
        towards): entries 0 .. numBands-2 are the active crossovers, ascending. The remaining
        entries are unused; they hold the requested values clamped to the legal range. */
    std::array<double, kMaxCrossovers> getEffectiveCrossovers() const noexcept;

    /** Magnitude response (linear gain) of one band at a frequency for the given settings, for
        the UI and for tests. The settings are sanitised first; a band index outside
        0 .. numBands-1 gives 0.

        The underlying low-pass magnitude at crossover frequency fc is, with the frequency ratio
        w = tan (pi f / fs) / tan (pi fc / fs) of the bilinear transform,
            6 dB/oct: 1 / sqrt (1 + w^2)      12 / 24 / 48 dB/oct: 1 / (1 + w^n), n = 2 / 4 / 8
        MinimumPhase: band k = lowpass_k * product of the high-passes of all crossovers below it
                      (high-pass = the low-pass formula with 1/w in place of w).
        LinearPhase:  band k = lowpass_k - lowpass_(k-1)   (lowpass_0 = 0, lowpass_numBands = 1).

        Two things to know about the linear-phase curves. They are the design targets: the
        realised FIR deviates from them at the lowest crossover frequencies, where it is too
        short for the slope (within 0.5 dB down to -40 dB from 45 Hz at 24 dB/oct and from 80 Hz at
        48 dB/oct; always at 6 and 12 dB/oct). And bands that are differences of zero-phase
        low-passes are not the minimum-phase shapes: for the Linkwitz-Riley slopes they differ by
        a constant factor only (two bands: not at all), but at 6 dB/oct the upper side of a
        crossover is 1 - lowpass, which is 10.7 dB down at the crossover frequency and falls at
        12 dB/oct below it. */
    static double bandMagnitude (const Settings&, int band, double freqHz, double sampleRate) noexcept;

    //----------------------------------------------------------------------------------
    // Additions to the required interface

    /** What setSettings() makes of a request: numBands clamped to 1 .. kMaxBands, slope and mode
        clamped to valid enumerators, and the first numBands-1 frequencies clamped to
        kMinCrossoverHz .. min (kMaxCrossoverHz, 0.45 * sampleRate) (a NaN counts as the minimum),
        sorted ascending and spaced by at least kMinCrossoverRatio: a frequency too close to its
        lower neighbour is pushed up, and the whole set is pushed back down where it would leave
        the legal range at the top. The result depends continuously on the request, so modulated
        frequencies may cross each other without causing a jump. Unused entries are only clamped. */
    static Settings sanitised (const Settings&, double sampleRate) noexcept;

    /** How the linear-phase mode is laid out at a sample rate. */
    struct LinearPhaseLayout
    {
        int latencySamples;  // = latencyFor (CrossoverMode::LinearPhase, sampleRate)
        int firLength;       // taps of each low-pass FIR (odd, symmetric): 2 * (latency - block) - 1
        int blockSize;       // partition size and hop of the convolution; a new filter design is blended in over two hops
        int numPartitions;
    };
    static LinearPhaseLayout linearPhaseLayout (double sampleRate) noexcept;

    /** Input samples above this magnitude (and non-finite ones) are replaced by zero. */
    static constexpr float kMaxInputMagnitude = 1.0e15f;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

} // namespace ejder
