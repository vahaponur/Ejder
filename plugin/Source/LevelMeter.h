#pragma once

// Peak meter for the plugin's input and output: written by the audio thread once per block, read
// by the editor at its own pace. Same ballistics as the band meters of ejder::Engine (instant
// attack, ~300 ms release, dBFS with a floor of -100), so the editor can treat all meters alike.

#include <array>
#include <atomic>
#include <cmath>

class LevelMeter
{
public:
    static constexpr int maxChannels = 2;
    static constexpr float floorDb = -100.0f;
    static constexpr float ceilingDb = 60.0f; // what a non-finite or absurd sample is reported as

    /** Call before audio starts. */
    void prepare (double sampleRate) noexcept
    {
        releasePerSample = sampleRate > 0.0 ? 1.0 / (0.3 * sampleRate) : 0.0;
        reset();
    }

    /** Clears levels and peak holds. Not concurrently with process(). */
    void reset() noexcept
    {
        for (int ch = 0; ch < maxChannels; ++ch)
        {
            envelope[(size_t) ch] = 0.0f;
            heldPeak[(size_t) ch] = 0.0f;
            level[(size_t) ch].store (0.0f, std::memory_order_relaxed);
            hold[(size_t) ch].store (0.0f, std::memory_order_relaxed);
        }
    }

    /** Audio thread. Returns false if the block contained a NaN or an infinity. Wait-free. */
    bool process (const float* const* channels, int numChannels, int numSamples) noexcept
    {
        if (numSamples <= 0)
            return true;

        const bool clearHold = holdResetRequested.exchange (false, std::memory_order_acquire);
        const float decay = (float) std::exp (-(double) numSamples * releasePerSample);
        bool allFinite = true;

        for (int ch = 0; ch < maxChannels; ++ch)
        {
            // a mono signal is shown on both meter channels
            const float* data = channels[ch < numChannels ? ch : numChannels - 1];
            bool finite = true;
            float peak = peakOf (data, numSamples, finite);

            if (! finite)
            {
                allFinite = false;
                peak = ceilingGain;
            }

            auto& env = envelope[(size_t) ch];
            env = peak > env * decay ? peak : env * decay;
            level[(size_t) ch].store (env, std::memory_order_relaxed);

            auto& held = heldPeak[(size_t) ch];
            held = clearHold ? peak : (peak > held ? peak : held);
            hold[(size_t) ch].store (held, std::memory_order_relaxed);
        }

        return allFinite;
    }

    /** Current level in dBFS (decaying peak). Any thread. */
    float getLevelDb (int channel) const noexcept { return toDb (level[index (channel)].load (std::memory_order_relaxed)); }

    /** Highest peak since the last resetPeakHold(), in dBFS. Any thread. */
    float getPeakHoldDb (int channel) const noexcept { return toDb (hold[index (channel)].load (std::memory_order_relaxed)); }

    /** Any thread (normally the editor, when the user clicks the meter). Takes effect at once when
        audio is stopped and with the next block otherwise. */
    void resetPeakHold() noexcept
    {
        for (auto& h : hold)
            h.store (0.0f, std::memory_order_relaxed);

        holdResetRequested.store (true, std::memory_order_release);
    }

    /** Largest magnitude of a block; `finite` is cleared if a NaN or an infinity was seen. */
    static float peakOf (const float* data, int numSamples, bool& finite) noexcept
    {
        float peak = 0.0f;
        float poison = 0.0f; // 0 * x is 0 for every finite x and NaN for NaN and infinity

        for (int i = 0; i < numSamples; ++i)
        {
            const float magnitude = std::abs (data[i]);
            peak = magnitude > peak ? magnitude : peak;
            poison += data[i] * 0.0f;
        }

        if (std::isnan (poison))
            finite = false;

        return peak;
    }

private:
    static constexpr float ceilingGain = 1000.0f; // +60 dB

    static size_t index (int channel) noexcept { return channel <= 0 ? 0 : (size_t) (maxChannels - 1); }

    static float toDb (float gain) noexcept
    {
        if (! (gain > 1.0e-5f))
            return floorDb;
        return gain >= ceilingGain ? ceilingDb : 20.0f * std::log10 (gain);
    }

    double releasePerSample = 0.0;
    std::array<float, maxChannels> envelope {}, heldPeak {}; // audio thread only
    std::array<std::atomic<float>, maxChannels> level {}, hold {};
    std::atomic<bool> holdResetRequested { false };
};
