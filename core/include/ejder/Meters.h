#pragma once

// Level metering between the audio thread and the UI thread: no locks, no allocation.
//
//   audio thread:  meter.process (left, right, numSamples);     once per block
//   UI thread:     auto r = meter.read();                       once per frame
//
// read() returns, per channel, the largest absolute sample value since the previous read (the
// classic "peak since last look", so no peak can fall between two frames) and a smoothed
// mean-square level for an RMS-style bar. Display ballistics (fall-back, peak hold) belong to
// the UI, which knows its frame rate.

#include <atomic>

namespace ejder
{

class StereoPeakMeter
{
public:
    /** Linear values (1.0 = full scale). Index 0 = left, 1 = right. */
    struct Reading
    {
        float peak[2] = { 0.0f, 0.0f };   // max |x| since the previous read()
        float rms[2] = { 0.0f, 0.0f };    // square root of the smoothed mean square
    };

    /** Integration time of the RMS value (a one-pole average of the squared signal). */
    static constexpr double kRmsSeconds = 0.3;

    /** What a block containing NaN or infinity reports as its peak: +80 dBFS, i.e. "far over",
        instead of a non-finite number. Such a block does not enter the RMS value. */
    static constexpr float kNonFinitePeak = 1.0e4f;

    StereoPeakMeter() = default;
    StereoPeakMeter (const StereoPeakMeter&) = delete;
    StereoPeakMeter& operator= (const StereoPeakMeter&) = delete;

    /** Sets the sample rate (for the RMS integration time) and clears the meter.
        Call while process() is not running. */
    void prepare (double sampleRate) noexcept;

    /** Clears peaks and RMS. Safe from any thread at any time: a block that is being processed
        concurrently may leave its own contribution behind, nothing else. */
    void reset() noexcept;

    /** Audio thread. Feeds one block; pass nullptr as rightOrNull for a mono signal (both
        channels then report the same values). Wait-free apart from one compare-and-swap loop per
        channel that can only repeat when a read() or reset() hits it at that very moment. */
    void process (const float* left, const float* rightOrNull, int numSamples) noexcept;

    /** UI thread (one reader). Returns the peaks since the previous read() and resets them; the
        RMS value is the current one. While process() is not being called the RMS value keeps
        its last value: call reset() when the audio stops, or let the UI fade it out. */
    Reading read() noexcept;

private:
    float accumulate (int channel, const float* samples, int numSamples) noexcept;
    void publish (int channel, float blockPeak) noexcept;

    std::atomic<float> peak[2] { 0.0f, 0.0f };          // producer raises, reader exchanges with 0
    std::atomic<float> meanSquare[2] { 0.0f, 0.0f };    // published copy of the smoothed mean square
    std::atomic<unsigned> resetCount { 0 };             // bumped by reset(); the producer restarts its average

    // audio thread only
    double smoothed[2] = { 0.0, 0.0 };
    unsigned seenReset = 0;
    double decayPerSample = 0.0;                         // ln of the one-pole coefficient per sample (<= 0)
};

} // namespace ejder
