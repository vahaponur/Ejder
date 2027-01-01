#include "ejder/Meters.h"

#include <Accelerate/Accelerate.h>
#include <algorithm>
#include <cmath>

namespace ejder
{

static_assert (std::atomic<float>::is_always_lock_free, "StereoPeakMeter must be lock-free");

namespace
{
// The mean square is averaged in pieces of this many samples (a one-pole step per piece with the
// matching coefficient). Short against kRmsSeconds, so the result does not depend on how the
// host cuts the stream into blocks.
constexpr int kPiece = 256;
} // namespace

void StereoPeakMeter::prepare (double sampleRate) noexcept
{
    const double rate = std::isfinite (sampleRate) && sampleRate > 1.0 ? sampleRate : 48000.0;
    decayPerSample = -1.0 / (rate * kRmsSeconds);
    smoothed[0] = smoothed[1] = 0.0;
    seenReset = resetCount.load (std::memory_order_relaxed);
    for (int c = 0; c < 2; ++c)
    {
        peak[c].store (0.0f, std::memory_order_relaxed);
        meanSquare[c].store (0.0f, std::memory_order_relaxed);
    }
}

void StereoPeakMeter::reset() noexcept
{
    // The running average lives on the audio thread; it is asked to restart rather than touched.
    resetCount.fetch_add (1, std::memory_order_relaxed);
    for (int c = 0; c < 2; ++c)
    {
        peak[c].store (0.0f, std::memory_order_relaxed);
        meanSquare[c].store (0.0f, std::memory_order_relaxed);
    }
}

void StereoPeakMeter::process (const float* left, const float* rightOrNull, int numSamples) noexcept
{
    if (numSamples <= 0)
        return;

    const unsigned resets = resetCount.load (std::memory_order_relaxed);
    if (resets != seenReset)
    {
        seenReset = resets;
        smoothed[0] = smoothed[1] = 0.0;
    }

    const float leftPeak = accumulate (0, left, numSamples);
    publish (0, leftPeak);

    if (rightOrNull != nullptr)
    {
        publish (1, accumulate (1, rightOrNull, numSamples));
    }
    else
    {
        smoothed[1] = smoothed[0]; // mono: the right channel mirrors the left one
        publish (1, leftPeak);
    }
}

float StereoPeakMeter::accumulate (int channel, const float* samples, int numSamples) noexcept
{
    float blockPeak = 0.0f;
    double ms = smoothed[channel];

    for (int done = 0; done < numSamples;)
    {
        const int n = std::min (kPiece, numSamples - done);
        float piecePeak = 0.0f, pieceEnergy = 0.0f;
        vDSP_maxmgv (samples + done, 1, &piecePeak, (vDSP_Length) n);
        vDSP_svesq (samples + done, 1, &pieceEnergy, (vDSP_Length) n);

        if (std::isfinite (pieceEnergy) && std::isfinite (piecePeak))
        {
            blockPeak = std::max (blockPeak, piecePeak);
            const double keep = std::exp (decayPerSample * n);
            ms = keep * ms + (1.0 - keep) * ((double) pieceEnergy / n);
        }
        else
        {
            blockPeak = kNonFinitePeak;
        }

        done += n;
    }

    smoothed[channel] = ms;
    return blockPeak;
}

void StereoPeakMeter::publish (int channel, float blockPeak) noexcept
{
    meanSquare[channel].store ((float) smoothed[channel], std::memory_order_relaxed);

    // Raise the shared peak, never lower it: the reader takes it with exchange (0), and a plain
    // "load, max, store" here could put back a value that the reader has just collected.
    float current = peak[channel].load (std::memory_order_relaxed);
    while (blockPeak > current
           && ! peak[channel].compare_exchange_weak (current, blockPeak, std::memory_order_relaxed))
    {
    }
}

StereoPeakMeter::Reading StereoPeakMeter::read() noexcept
{
    Reading r;
    for (int c = 0; c < 2; ++c)
    {
        r.peak[c] = peak[c].exchange (0.0f, std::memory_order_relaxed);
        r.rms[c] = std::sqrt (std::max (0.0f, meanSquare[c].load (std::memory_order_relaxed)));
    }
    return r;
}

} // namespace ejder
