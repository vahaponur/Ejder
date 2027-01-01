#pragma once

// The data path of the spectrum display.
//
//   audio thread                         UI thread
//   ------------                         ---------
//   AnalyzerFifo::push()   ---------->   SpectrumAnalyzer::update (fifo, elapsedSeconds)
//   (lock-free, wait-free)               SpectrumAnalyzer::getSpectrumDb (pixel frequencies ...)
//
// AnalyzerFifo carries a mono copy of the signal from the audio thread to the UI thread.
// SpectrumAnalyzer turns that stream into a calibrated, smooth spectrum that can be sampled at
// arbitrary frequencies (one value per pixel column of a logarithmic axis).
//
// What the analyzer shows (the "calibrated spectrum")
//   The power in a band of constant relative width (1/3, 1/6, 1/12 or 1/24 octave, by the
//   resolution setting) centred on each frequency, measured with a multi-resolution analysis:
//   short windows for the highs, long ones for the lows. It is scaled so that a sine reads its
//   peak level: a full-scale sine reads 0 dB at its frequency, at every frequency, resolution
//   and sample rate. Because the band width grows with frequency, pink noise (equal power per
//   octave) reads as a horizontal line and white noise rises by 3.01 dB per octave. At the very
//   bottom of the range the band cannot be narrower than what the longest window resolves; see
//   getNoiseBandwidthHz().
//
// Tilt
//   The display is rotated around 1 kHz:
//       shown dB = calibrated dB + (tiltDbPerOctave - kAnalyzerNeutralTiltDbPerOctave) * log2 (f / 1 kHz)
//   The scale is anchored where the product specification puts it: at the default of 4.5 dB/oct
//   pink noise reads flat, i.e. 4.5 is the neutral setting at which the calibrated spectrum is
//   shown unchanged. White noise reads flat at 1.5. getTiltDb() returns the rotation that is
//   currently applied at a frequency, for read-outs of true levels.
//
// Motion
//   Band powers are averaged over 70 ms; the display then follows the level in dB with a fast
//   attack (a tone out of silence is within 6 dB after about 80 ms) and a release time constant
//   set by the speed setting. A peak-hold trace keeps the maximum for a second and then falls
//   slowly. All of it is tied to the elapsed time handed to update(), not to the call rate.
//
// Drawing
//   The curve is band-limited by construction: no feature is narrower than the band width of the
//   resolution setting, so one sample per pixel column is enough to draw it. A peak that falls
//   between two columns is read a little low; with 4 columns per band (96 per octave, i.e. about
//   1100 pixels from 10 Hz to 30 kHz, at the Maximum resolution) by less than 0.25 dB.

#include <atomic>
#include <cstdint>
#include <memory>

namespace ejder
{

inline constexpr double kAnalyzerMinFreqHz = 10.0;      // the display axis: 10 Hz .. 30 kHz
inline constexpr double kAnalyzerMaxFreqHz = 30000.0;
inline constexpr float kAnalyzerFloorDb = -150.0f;      // "silence": nothing is ever reported below this (before tilt)
inline constexpr double kAnalyzerTiltPivotHz = 1000.0;
inline constexpr double kAnalyzerNeutralTiltDbPerOctave = 4.5;  // tilt setting that shows the calibrated spectrum as it is

inline constexpr double kAnalyzerPeakHoldSeconds = 1.0;         // the peak line stays for this long ...
inline constexpr double kAnalyzerPeakFallDbPerSecond = 10.0;    // ... and then falls at this rate

inline constexpr int kNumAnalyzerResolutions = 4;       // Low, Medium, High, Maximum
inline constexpr int kNumAnalyzerSpeeds = 5;            // Very Slow, Slow, Medium, Fast, Very Fast

struct AnalyzerSettings
{
    int resolution = 2;             // 0 = Low .. 3 = Maximum (frequency resolution vs. time response)
    int speed = 2;                  // 0 = Very Slow .. 4 = Very Fast (how quickly the display falls)
    double tiltDbPerOctave = 4.5;   // 0 .. 6, pivot at 1 kHz; 4.5 shows the calibrated spectrum unchanged
    bool freeze = false;            // hold the picture

    bool operator== (const AnalyzerSettings&) const = default;
};

//======================================================================================
/** Lock-free single-producer / single-consumer audio FIFO with overwrite semantics.

    The audio thread pushes blocks, the UI thread pulls them. push() never blocks, allocates,
    waits or fails: it always writes, and when the consumer is not pulling (editor closed) the
    oldest audio is simply overwritten. A consumer that comes back therefore finds the most
    recent audio rather than whatever was current when it left, and the display is up to date on
    its first frame.

    Threading
      prepare()   any thread, while neither push() nor pull() can run. Allocates.
      push()      the one producer thread (audio). Wait-free: a bounded copy and three atomic stores.
      pull()      the one consumer thread (UI). Lock-free, bounded.
      clear()     any thread, at any time. Wait-free.

    How the overwrite is made safe: the ring is an array of relaxed std::atomic<float> (plain
    loads and stores on every relevant CPU, but without a data race in the language's sense), and
    the producer announces how far it is going to write before it writes (a seqlock in spirit).
    After copying, the consumer checks that announcement and discards what the producer may have
    been overwriting meanwhile, so it never returns torn or mixed-up audio.
*/
class AnalyzerFifo
{
public:
    AnalyzerFifo() = default;
    ~AnalyzerFifo();

    AnalyzerFifo (const AnalyzerFifo&) = delete;
    AnalyzerFifo& operator= (const AnalyzerFifo&) = delete;

    /** Allocates room so that at least capacitySamples of unread audio survive between two pulls,
        and empties the FIFO. Before the first prepare() push() and pull() do nothing. */
    void prepare (int capacitySamples);

    /** Audio thread. Appends numSamples samples; a stereo pair is summed to mono as (L + R) / 2,
        pass nullptr as rightOrNull for mono. Never blocks; overwrites the oldest audio when the
        consumer is behind. */
    void push (const float* left, const float* rightOrNull, int numSamples) noexcept;

    /** UI thread. Copies up to maxSamples of the oldest unread audio to dest and returns how many
        were copied (0 when there is nothing new). The returned samples are always one contiguous
        run of the pushed stream.

        *gapBefore is set to true if audio was lost since the previous pull, i.e. what this call
        returns (or the next call, if this one returns 0) does not continue the stream where the
        previous pull left off: the producer overwrote unread samples, or clear() was called.
        Otherwise it is set to false. After an overrun the stream continues with the most recent
        getCapacity() samples. */
    int pull (float* dest, int maxSamples, bool* gapBefore = nullptr) noexcept;

    /** Discards everything pushed so far (the consumer sees it as a gap). Safe from any thread;
        call it when the stream restarts, e.g. from prepareToPlay() on a sample-rate change. */
    void clear() noexcept;

    /** UI thread. Number of samples a pull() could return right now. */
    int getNumReady() const noexcept;

    /** Number of unread samples that are guaranteed to survive (>= the value given to prepare()). */
    int getCapacity() const noexcept { return usable; }

private:
    std::unique_ptr<std::atomic<float>[]> ring;
    int size = 0;       // power of two; 0 before prepare()
    int usable = 0;     // unread samples kept: 3/4 of size, so a block being written rarely collides

    // Stream positions are counted in samples since prepare(); 2^64 samples never wrap.
    // Written by the producer:
    alignas (64) std::atomic<std::uint64_t> writeEnd { 0 };  // everything below is completely written
    std::atomic<std::uint64_t> writeIntent { 0 };            // announced before a block is written: its end

    // Written by clear() (any thread):
    alignas (64) std::atomic<std::uint64_t> clearedUpTo { 0 };

    // Owned by the consumer:
    alignas (64) std::uint64_t readPos = 0;
};

//======================================================================================
/** Spectrum processing for the display. Everything here runs on the UI thread.

    Typical use, once per display frame:

        if (analyzer.update (fifo, secondsSinceLastFrame))
        {
            analyzer.getSpectrumDb (pixelFrequencies, numPixels, dB);     // then draw
            analyzer.getPeakHoldDb (pixelFrequencies, numPixels, peakDb);
        }

    prepare() and setSettings() may allocate; update(), get*() and reset() never do.
    Not thread-safe: one thread at a time. */
class SpectrumAnalyzer
{
public:
    SpectrumAnalyzer();
    ~SpectrumAnalyzer();

    SpectrumAnalyzer (const SpectrumAnalyzer&) = delete;
    SpectrumAnalyzer& operator= (const SpectrumAnalyzer&) = delete;

    /** Sets the sample rate (any rate from 8 kHz up; 44.1 .. 192 kHz is the tested range), builds
        all tables and clears every trace of earlier audio and of the earlier picture; the
        settings stay. Audio still queued in the FIFO belongs to the old stream: clear() the FIFO
        as well. Allocates (0.6 .. 0.8 MB at 48 kHz, up to 1.9 MB at 192 kHz); takes under a millisecond. */
    void prepare (double sampleRate);

    /** Values are clamped to their ranges (tilt: 0 .. 6). Changing the resolution rebuilds the
        analysis: it allocates and takes about half a millisecond; the picture is carried over and
        the new analysis is refilled from the last 1.4 s of input, which the analyzer keeps for
        this purpose, so the display does not blink. Speed, tilt and freeze take effect
        immediately, without allocating. May be called before prepare(). */
    void setSettings (const AnalyzerSettings&);
    const AnalyzerSettings& getSettings() const noexcept;

    /** Pulls all new audio from the FIFO, runs the analysis and advances the display ballistics
        by elapsedSeconds (wall-clock time since the previous call, so the motion does not depend
        on the frame rate). Returns true if the picture changed and needs repainting; always
        false while frozen. Does nothing and returns false before prepare().

        If the FIFO delivers nothing for more than half a second of elapsed time (a host that
        stops calling the plugin when its transport stops), the input is taken to be silent and
        the display decays. After a stall (the FIFO overflowed) only the newest audio is shown. */
    bool update (AnalyzerFifo&, double elapsedSeconds);

    /** The displayed spectrum in dB (0 dB = full-scale sine), including the tilt, sampled at
        arbitrary frequencies: smooth (cubic) interpolation between the analysis points on a
        logarithmic frequency axis. Before the tilt no value is below kAnalyzerFloorDb; frequencies
        outside 10 Hz .. getMaxFrequencyHz() read exactly kAnalyzerFloorDb. freqsHz need not be
        sorted. About 5 microseconds per 1000 frequencies. */
    void getSpectrumDb (const double* freqsHz, int numFreqs, float* outDb) const;

    /** The slowly falling maximum of the displayed spectrum, same conventions. */
    void getPeakHoldDb (const double* freqsHz, int numFreqs, float* outDb) const;

    /** False once the display (including the peak hold) has decayed to silence and no audio is
        arriving, so the UI can stop repainting. */
    bool isActive() const noexcept;

    /** Clears the audio history and the picture; settings and tables stay. No allocation. */
    void reset();

    //----------------------------------------------------------------------------------
    double getSampleRate() const noexcept;

    /** The rotation in dB that the current tilt setting adds at freqHz. Subtract it from a
        get*Db() value to obtain the calibrated level. */
    double getTiltDb (double freqHz) const noexcept;

    /** Highest frequency that carries data: min (30 kHz, just below Nyquist). */
    double getMaxFrequencyHz() const noexcept;

    /** Equivalent noise bandwidth of the analysis at freqHz with the current settings: noise with
        a (one-sided) power density of N per Hz reads 10*log10 (2 * N * bandwidth) dB. It equals
        the fractional-octave band, freqHz * (2^(1/2n) - 2^(-1/2n)), except at the bottom of the
        range, where it cannot fall below what the longest window resolves. */
    double getNoiseBandwidthHz (double freqHz) const noexcept;

    /** Bands per octave (3, 6, 12, 24) of a resolution setting. */
    static int bandsPerOctave (int resolution) noexcept;

    /** Length in seconds of the longest (low-frequency) analysis window of a resolution setting
        at 48 kHz and its multiples (8.8 % longer at 44.1 kHz and its multiples). */
    static double longestWindowSeconds (int resolution) noexcept;

    /** Release time constant in seconds of a speed setting: after the level drops, the display
        covers 63 % of the remaining distance (in dB) in this time. */
    static double releaseSeconds (int speed) noexcept;

    /** A FIFO capacity (in samples) that survives UI stalls of half a second at this rate. */
    static int recommendedFifoCapacity (double sampleRate) noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

} // namespace ejder
