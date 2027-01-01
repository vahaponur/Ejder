#include "ejder/Analyzer.h"

#include "ejder/Basics.h"
#include "ejder/FFT.h"

#include <Accelerate/Accelerate.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

// SpectrumAnalyzer: a multi-resolution, constant-relative-bandwidth spectrum for the display.
//
// Signal path (all on the UI thread, driven by update()):
//
//   FIFO --> level 0: the signal as it is                         short window, the top of the range
//        --> halfband decimators (2:1 each) --> level 1, 2, ...   the same window length in samples,
//                                                                 so twice as long in time per level
//
// Every level runs a Hann-windowed, 2x zero-padded FFT on its own stream at its own cadence
// (75 % overlap, and at least one frame every 10.7 ms so that the motion is fluid at 60 fps).
// Level l is responsible for one octave, the one just below `topFraction` of its sample rate;
// level 0 also takes everything above, the deepest level everything below. Neighbouring levels
// are cross-faded over a quarter of an octave, so there is no seam where the window length
// changes.
//
// The display is defined on a grid of analysis points, 4 per band width on a logarithmic axis.
// A point's value is the band power around its frequency: a Gaussian-weighted sum of FFT bin
// powers ("row"). Two properties of that sum are what the calibration rests on:
//
//   * Sine: the weights are scaled by 1 / sum_k g(k) |W(k - kc)|^2 (W = transform of the window,
//     kc = the point's own, generally fractional, bin position), so a full-scale sine at the
//     point's frequency reads exactly 1 whether or not it sits on a bin. A sum over a smooth
//     kernel at least two (padded) bins wide has no scalloping.
//
//   * Noise: the reading is density * B, with B the equivalent noise bandwidth of the whole
//     kernel (Gaussian convolved with the window's own response). The Gaussian's width is solved
//     per point so that B is exactly the fractional-octave band, f * (2^(1/2n) - 2^(-1/2n)).
//     Only where even a one-bin Gaussian is wider than that (the bottom of the deepest level)
//     the window sets the limit.
//
// Because every length is defined in seconds (the window lengths scale with the sample rate in
// factors of two), the picture is the same at 44.1 .. 192 kHz.
//
// Display ballistics work on the band levels in dB: a 70 ms moving average of each row's power
// (in stream time, so it does not depend on how update() is called; a moving average rather
// than an exponential one because it forgets completely, so the fall of the display is governed
// by the release setting and not by a tail of the average), then fast attack / slow release and
// the peak hold in wall-clock time (elapsedSeconds).

namespace ejder
{

namespace
{
//======================================================================================
// Tuning constants

constexpr int kBandsPerOctave[kNumAnalyzerResolutions] = { 3, 6, 12, 24 };

// Window length in samples of every level (at 44.1 / 48 kHz; level 0 scales with the rate).
constexpr int kWindowLength[kNumAnalyzerResolutions] = { 256, 256, 256, 512 };

// Number of levels; the deepest one runs at (base rate) / 2^(levels - 1) and so has the longest
// window: 0.17, 0.34, 0.68 and 1.37 s. That is what keeps the band 1/n octave wide down to 40 Hz.
constexpr int kNumLevels[kNumAnalyzerResolutions] = { 6, 7, 8, 8 };

constexpr double kReleaseSeconds[kNumAnalyzerSpeeds] = { 2.0, 1.0, 0.5, 0.25, 0.125 };

constexpr double kAttackSeconds = 0.015;        // time constant of the rise, in dB, for a big jump
constexpr double kAttackKneeDb = 10.0;          // rises smaller than this are eased in (see runBallistics)
constexpr int kRiseTableSize = 32;
constexpr double kBallisticsStepSeconds = 0.004;
constexpr int kMaxBallisticsSteps = 16;         // frame rates below 16 fps get coarser steps
constexpr double kPowerAverageSeconds = 0.07;   // integration time of the band power (moving average)
constexpr float kSilenceMarginDb = 20.0f;       // below floor + margin the display counts as silent

constexpr double kCrossfadeOctaves = 0.25;      // width of the blend between two levels
constexpr double kKernelSupportSigmas = 4.5;    // Gaussian truncated here (and shifted to end at 0)
constexpr double kPassbandFraction = 0.32;      // of a level's sample rate: flat and alias-free below
constexpr int kMaxFramePeriodBaseSamples = 512; // 10.7 ms at 48 kHz
constexpr int kChunk = 1024;                    // samples pulled from the FIFO at a time
constexpr double kCatchUpSeconds = 0.08;        // after a stall only the newest audio is analysed
constexpr double kStarvationSeconds = 0.5;      // no new audio for this long: the input counts as silent
constexpr float kInputClip = 64.0f;             // +36 dBFS: keeps float FFTs finite on garbage input
constexpr int kHannTableOversampling = 32;
constexpr int kGuardPoints = 2;                 // analysis points beyond each end of the axis

// Halfband decimator: flat to 0.16, stop band from 0.34 of the input rate (the mirror image of
// kPassbandFraction of the output rate), 111 dB.
constexpr int kDecimatorTaps = 43;
constexpr double kDecimatorKaiserBeta = 11.6;

double besselI0 (double x) noexcept
{
    double sum = 1.0, term = 1.0;
    for (int k = 1; k < 64; ++k)
    {
        term *= (x / (2.0 * k)) * (x / (2.0 * k));
        sum += term;
        if (term < 1.0e-17 * sum)
            break;
    }
    return sum;
}

/** Kaiser-windowed halfband low-pass: every second tap is exactly zero and the DC gain is
    exactly 1, so the levels of the pyramid see the pass band unchanged. */
std::vector<float> designHalfband()
{
    const int centre = (kDecimatorTaps - 1) / 2;
    std::vector<double> h ((size_t) kDecimatorTaps, 0.0);
    double oddSum = 0.0;

    for (int i = 0; i < kDecimatorTaps; ++i)
    {
        const int d = i - centre;
        if (d % 2 == 0)
            continue;

        const double r = (double) d / (double) (centre + 1);
        const double window = besselI0 (kDecimatorKaiserBeta * std::sqrt (std::max (0.0, 1.0 - r * r)))
                              / besselI0 (kDecimatorKaiserBeta);
        h[(size_t) i] = std::sin (0.5 * kPi * d) / (kPi * d) * window;
        oddSum += h[(size_t) i];
    }

    std::vector<float> taps ((size_t) kDecimatorTaps, 0.0f);
    for (int i = 0; i < kDecimatorTaps; ++i)
        taps[(size_t) i] = (float) (h[(size_t) i] * 0.5 / oddSum);
    taps[(size_t) centre] = 0.5f;
    return taps;
}

//======================================================================================
/** One 2:1 stage of the pyramid. Block based: keeps the unconsumed tail between calls. */
struct Decimator
{
    void prepare (const std::vector<float>* filterTaps, int maxInputSamples)
    {
        taps = filterTaps;
        buffer.assign ((size_t) (kDecimatorTaps + maxInputSamples + 2), 0.0f);
        reset();
    }

    void reset() noexcept
    {
        std::fill (buffer.begin(), buffer.end(), 0.0f);
        fill = kDecimatorTaps - 1;
    }

    /** Appends n samples and writes the outputs that became available. Returns their number. */
    int process (const float* in, int n, float* out) noexcept
    {
        std::memcpy (buffer.data() + fill, in, (size_t) n * sizeof (float));
        fill += n;

        if (fill < kDecimatorTaps)
            return 0;

        const int numOut = (fill - kDecimatorTaps) / 2 + 1;
        vDSP_desamp (buffer.data(), 2, taps->data(), out, (vDSP_Length) numOut, (vDSP_Length) kDecimatorTaps);

        const int consumed = 2 * numOut;
        fill -= consumed;
        std::memmove (buffer.data(), buffer.data() + consumed, (size_t) fill * sizeof (float));
        return numOut;
    }

    const std::vector<float>* taps = nullptr;
    std::vector<float> buffer;
    int fill = 0;
};

//======================================================================================
/** |W(d)|^2 / |W(0)|^2 of a periodic Hann window of `length` samples, d in bins of a transform
    twice as long (the 2x zero-padded FFT). Exact (sum of three Dirichlet kernels), tabulated. */
struct HannResponse
{
    void prepare (int length, int maxOffsetBins)
    {
        const double n = (double) length;
        const auto dirichlet = [n] (double x)
        {
            const double s = std::sin (0.5 * x);
            return std::abs (s) < 1.0e-12 ? n : std::sin (0.5 * n * x) / s;
        };

        const double shift = kTwoPi / n, c = std::cos (kPi / n), s = std::sin (kPi / n);
        table.resize ((size_t) (maxOffsetBins * kHannTableOversampling + 2));

        for (size_t i = 0; i < table.size(); ++i)
        {
            const double w = kPi * ((double) i / kHannTableOversampling) / n; // rad/sample
            const double d0 = dirichlet (w), dm = dirichlet (w - shift), dp = dirichlet (w + shift);
            const double re = 0.5 * d0 + 0.25 * c * (dm + dp);
            const double im = 0.25 * s * (dp - dm);
            table[i] = (re * re + im * im) / (0.25 * n * n);
        }
    }

    double operator() (double offsetBins) const noexcept
    {
        const double x = std::abs (offsetBins) * kHannTableOversampling;
        const size_t i = (size_t) x;
        if (i + 1 >= table.size())
            return 0.0;
        const double frac = x - (double) i;
        return table[i] + frac * (table[i + 1] - table[i]);
    }

    std::vector<double> table;
};

/** A band-power kernel: a weighted sum over FFT bin powers that belongs to one analysis point. */
struct Row
{
    int point = 0;       // index of the analysis point it contributes to
    int firstBin = 0;
    int numTaps = 0;
    int weightOffset = 0;
    float blend = 1.0f;  // share of this row in the point (cross-fade between levels)
};

struct Level
{
    double sampleRate = 0.0;
    int windowLength = 0, fftSize = 0, hop = 0;
    int writePos = 0, untilFrame = 0;
    int firstRow = 0, numRows = 0;
    int averageLength = 1, averageIndex = 0;   // moving average over this many frames
    std::vector<float> recentPowers;  // averageLength x numRows: the row powers of the last frames
    RealFFT<float>* fft = nullptr;
    float* frame = nullptr;           // FFT input of fftSize samples; its second half stays zero
    const HannResponse* response = nullptr;
    std::vector<float> history;       // 2 * windowLength: every sample is written twice, so the
                                      // newest windowLength samples are always contiguous
    std::vector<float> window;
};
} // namespace

//======================================================================================
struct SpectrumAnalyzer::Impl
{
    //----------------------------------------------------------------------------------
    // configuration
    bool prepared = false;
    double sampleRate = 48000.0;
    AnalyzerSettings settings;
    int rateFactor = 1;               // 1, 2, 4 ...: sample rate relative to the 44.1 / 48 kHz family
    int bandsPerOctave = 12;
    int pointsPerOctave = 48;
    int numPoints = 0;
    double gridStartHz = kAnalyzerMinFreqHz;
    double maxFrequencyHz = 20000.0;
    double log2GridStart = 0.0;

    // signal path
    std::vector<float> halfband;
    std::vector<Decimator> decimators;
    std::vector<Level> levels;
    std::vector<Row> rows;
    std::vector<float> weights;
    std::vector<double> rowSum;       // per row: sum of its powers over the last averageLength frames
    std::vector<float> rowPower;      // per row: that sum as a mean; 1 = full-scale sine
    std::unique_ptr<RealFFT<float>> fftTop, fftRest;
    HannResponse responseTop, responseRest;
    std::vector<float> chunk, scratchA, scratchB, frameTop, frameRest, re, im, power;
    double dcIn = 0.0, dcOut = 0.0, dcPole = 0.0, dcGain = 1.0;   // DC blocker in front of the deepest level
    bool framesEnabled = true;

    // The input of the last 1.4 s (the longest window of any resolution), kept so that a change
    // of resolution can refill the new analysis at once instead of starting with empty windows.
    std::vector<float> recentInput;   // ring, power-of-two size
    int recentWritePos = 0, recentCount = 0;
    double secondsWithoutAudio = 0.0;
    bool starved = false;

    // picture (per analysis point)
    std::vector<float> pointPower, levelDb, previousLevelDb, displayDb, peakDb, peakTimer;
    std::vector<double> pointBandwidthHz;
    bool active = false;

    //----------------------------------------------------------------------------------
    double pointFrequency (int index) const noexcept
    {
        return gridStartHz * std::exp2 ((double) index / pointsPerOctave);
    }

    void allocateRecentInput();
    void rememberInput (const float* samples, int n) noexcept;
    void replayRecentInput() noexcept;
    void build();
    void buildRows();
    void addRow (int levelIndex, int point, double freqHz, double blend);
    void resetSignalPath() noexcept;
    void clearAverages() noexcept;
    void resetPicture() noexcept;

    int drain (AnalyzerFifo&) noexcept;
    void analyse (const float* samples, int n, int& samplesToSkip) noexcept;
    void feed (const float* samples, int n) noexcept;
    void feedLevel (Level&, const float* samples, int n) noexcept;
    void runFrame (Level&) noexcept;
    void computeLevels() noexcept;
    bool runBallistics (double dt) noexcept;
    void sample (const std::vector<float>& table, const double* freqsHz, int numFreqs, float* out) const noexcept;
};

//======================================================================================
void SpectrumAnalyzer::Impl::build()
{
    const int resolution = settings.resolution;
    bandsPerOctave = kBandsPerOctave[resolution];
    pointsPerOctave = std::max (24, 4 * bandsPerOctave);

    // Everything is laid out for the 44.1 / 48 kHz family. Multiples of it get a top window that
    // is as many times longer and extra decimation stages, so all lengths stay the same in
    // seconds; rates far below it get fewer levels instead.
    rateFactor = 1;
    while (sampleRate / rateFactor > 66000.0)
        rateFactor *= 2;

    const int baseWindow = kWindowLength[resolution];
    int numLevels = kNumLevels[resolution];
    for (double rate = sampleRate; rate < 33000.0 && numLevels > 3; rate *= 2.0)
        --numLevels;
    const int topWindow = baseWindow * rateFactor;

    const auto orderOf = [] (int n)
    {
        int order = 0;
        while ((1 << order) < n)
            ++order;
        return order;
    };

    fftTop = std::make_unique<RealFFT<float>> (orderOf (2 * topWindow));
    fftRest = std::make_unique<RealFFT<float>> (orderOf (2 * baseWindow));
    frameTop.assign ((size_t) (2 * topWindow), 0.0f);
    frameRest.assign ((size_t) (2 * baseWindow), 0.0f);

    // Decimation chain: log2 (rateFactor) stages down to the base rate, then one per level.
    int stagesToBase = 0;
    while ((1 << stagesToBase) < rateFactor)
        ++stagesToBase;

    halfband = designHalfband();
    decimators.resize ((size_t) (stagesToBase + numLevels - 1));
    for (size_t s = 0; s < decimators.size(); ++s)
        decimators[s].prepare (&halfband, (kChunk >> s) + 1);

    levels.clear();
    levels.resize ((size_t) numLevels);

    for (int l = 0; l < numLevels; ++l)
    {
        auto& level = levels[(size_t) l];
        level.sampleRate = l == 0 ? sampleRate : sampleRate / (double) (rateFactor << l);
        level.windowLength = l == 0 ? topWindow : baseWindow;
        level.fftSize = 2 * level.windowLength;
        level.fft = l == 0 ? fftTop.get() : fftRest.get();
        level.frame = l == 0 ? frameTop.data() : frameRest.data();
        level.response = l == 0 ? &responseTop : &responseRest;

        // 75 % overlap (the squared Hann windows then add up to a constant, so every sample
        // counts equally), but never fewer than one frame per 10.7 ms.
        const int periodCap = l == 0 ? kMaxFramePeriodBaseSamples * rateFactor
                                     : std::max (1, kMaxFramePeriodBaseSamples >> l);
        level.hop = std::min (level.windowLength / 4, periodCap);
        level.averageLength = std::max (1, (int) std::lround (kPowerAverageSeconds * level.sampleRate / level.hop));

        level.history.assign ((size_t) (2 * level.windowLength), 0.0f);
        level.window.resize ((size_t) level.windowLength);
        for (int i = 0; i < level.windowLength; ++i)
            level.window[(size_t) i] = (float) (0.5 - 0.5 * std::cos (kTwoPi * i / level.windowLength));
    }

    // 1 Hz first-order high-pass in front of the deepest level, whose band reaches down to a few
    // bins above DC: an offset in the signal must not show up as a hump at the left edge.
    // (1 - z^-1) / (1 - pole z^-1), scaled to unity gain above the corner: -0.04 dB at 10 Hz.
    dcPole = std::exp (-kTwoPi * 1.0 / levels.back().sampleRate);
    dcGain = 0.5 * (1.0 + dcPole);

    const int maxFft = 2 * topWindow;
    chunk.assign ((size_t) kChunk, 0.0f);
    scratchA.assign ((size_t) kChunk, 0.0f);
    scratchB.assign ((size_t) kChunk, 0.0f);
    re.assign ((size_t) (maxFft / 2 + 1), 0.0f);
    im.assign ((size_t) (maxFft / 2 + 1), 0.0f);
    power.assign ((size_t) (maxFft / 2 + 1), 0.0f);

    // The analysis grid: logarithmic, from just below 10 Hz to just above 30 kHz or just below
    // Nyquist, whichever is lower.
    maxFrequencyHz = std::min (kAnalyzerMaxFreqHz, 0.497 * sampleRate);
    gridStartHz = kAnalyzerMinFreqHz * std::exp2 (-(double) kGuardPoints / pointsPerOctave);
    log2GridStart = std::log2 (gridStartHz);
    const double gridEndHz = std::min (kAnalyzerMaxFreqHz * std::exp2 ((double) kGuardPoints / pointsPerOctave),
                                       0.497 * sampleRate);
    numPoints = 1 + (int) std::ceil (pointsPerOctave * std::log2 (gridEndHz / gridStartHz));
    while (numPoints > 1 && pointFrequency (numPoints - 1) > 0.4985 * sampleRate)
        --numPoints;

    buildRows();

    pointPower.assign ((size_t) numPoints, 0.0f);
    levelDb.assign ((size_t) numPoints, kAnalyzerFloorDb);
    previousLevelDb.assign ((size_t) numPoints, kAnalyzerFloorDb);
    displayDb.assign ((size_t) numPoints, kAnalyzerFloorDb);
    peakDb.assign ((size_t) numPoints, kAnalyzerFloorDb);
    peakTimer.assign ((size_t) numPoints, 0.0f);

    resetSignalPath();
    resetPicture();
    prepared = true;
}

void SpectrumAnalyzer::Impl::buildRows()
{
    const double bandFactor = std::exp2 (0.5 / bandsPerOctave) - std::exp2 (-0.5 / bandsPerOctave);

    // Half-width of a kernel relative to its centre frequency: the Gaussian is cut at
    // kKernelSupportSigmas, and a Gaussian of equivalent noise bandwidth B has sigma = B / sqrt (2 pi).
    const double relativeSupport = kKernelSupportSigmas * bandFactor / std::sqrt (kTwoPi);

    // A level may be used up to this fraction of its sample rate: kernel and cross-fade included,
    // nothing may reach beyond the flat, alias-free part of what its decimator delivers.
    const double topFraction = kPassbandFraction / ((1.0 + relativeSupport) * std::exp2 (0.5 * kCrossfadeOctaves));

    const int numLevels = (int) levels.size();
    const double maxPointHz = pointFrequency (numPoints - 1);
    responseTop.prepare (levels[0].windowLength,
                         8 + (int) std::ceil (2.0 * relativeSupport * maxPointHz / (levels[0].sampleRate / levels[0].fftSize)));
    responseRest.prepare (levels.back().windowLength,
                          8 + (int) std::ceil (2.0 * relativeSupport * kPassbandFraction * levels.back().fftSize));

    rows.clear();
    weights.clear();
    pointBandwidthHz.assign ((size_t) numPoints, 0.0);

    for (int l = 0; l < numLevels; ++l)
    {
        auto& level = levels[(size_t) l];
        level.firstRow = (int) rows.size();

        // boundaries (in Hz) towards the next finer and the next coarser level
        const double upperEdge = l == 0 ? 0.0 : topFraction * level.sampleRate;
        const double lowerEdge = l == numLevels - 1 ? 0.0 : topFraction * levels[(size_t) l + 1].sampleRate;

        for (int p = 0; p < numPoints; ++p)
        {
            const double f = pointFrequency (p);
            double blend = 1.0;

            if (l > 0)
            {
                // position in the cross-fade with the finer level: 0 = all ours, 1 = all theirs
                const double t = clampTo (std::log2 (f / upperEdge) / kCrossfadeOctaves + 0.5, 0.0, 1.0);
                blend *= 1.0 - t * t * (3.0 - 2.0 * t);
            }

            if (l < numLevels - 1)
            {
                const double t = clampTo (std::log2 (f / lowerEdge) / kCrossfadeOctaves + 0.5, 0.0, 1.0);
                blend *= t * t * (3.0 - 2.0 * t);
            }

            if (blend > 0.0)
                addRow (l, p, f, blend);
        }

        level.numRows = (int) rows.size() - level.firstRow;
        level.recentPowers.assign ((size_t) (level.averageLength * level.numRows), 0.0f);
        level.averageIndex = 0;
    }

    rowSum.assign (rows.size(), 0.0);
    rowPower.assign (rows.size(), 0.0f);
}

void SpectrumAnalyzer::Impl::addRow (int levelIndex, int point, double freqHz, double blend)
{
    const auto& level = levels[(size_t) levelIndex];
    const auto& response = *level.response;

    const double binHz = level.sampleRate / level.fftSize;          // bins of the padded transform
    const double centre = freqHz / binHz;
    const int lastBin = level.fftSize / 2 - 1;

    const double target = freqHz * (std::exp2 (0.5 / bandsPerOctave) - std::exp2 (-0.5 / bandsPerOctave));
    const double windowBandwidth = 1.5 * level.sampleRate / level.windowLength;   // Hann
    const double minGaussian = level.sampleRate / level.windowLength;             // two padded bins: no scalloping

    // Bandwidths of a Gaussian and of the window response add (almost exactly) in squares.
    // That gives the first guess; a few fixed-point steps on the exactly computed bandwidth
    // remove the "almost". The width is solved for the complete kernel: where the kernel is cut
    // off by the ends of the spectrum (next to DC and Nyquist) it keeps its shape rather than
    // being widened to make up for the missing half.
    const double edgeValue = std::exp (-0.5 * kKernelSupportSigmas * kKernelSupportSigmas);
    const auto gaussianAt = [edgeValue] (double sigmas) { return std::max (0.0, std::exp (-0.5 * sigmas * sigmas) - edgeValue); };

    double gaussian2 = std::max (target * target - windowBandwidth * windowBandwidth, minGaussian * minGaussian);
    double sigma = 1.0;

    for (int iteration = 0; iteration < 6; ++iteration)
    {
        sigma = std::sqrt (gaussian2 / kTwoPi) / binHz;

        double sumG = 0.0, sumGH = 0.0;
        for (int k = (int) std::ceil (centre - kKernelSupportSigmas * sigma),
                 end = (int) std::floor (centre + kKernelSupportSigmas * sigma); k <= end; ++k)
        {
            const double g = gaussianAt ((k - centre) / sigma);
            sumG += g;
            sumGH += g * response (k - centre);
        }

        const double bandwidth = windowBandwidth * sumG / sumGH;
        const bool atMinimum = gaussian2 <= minGaussian * minGaussian * (1.0 + 1.0e-12);
        if (std::abs (bandwidth / target - 1.0) < 2.0e-4 || (atMinimum && bandwidth >= target))
            break;

        gaussian2 = std::max (gaussian2 + target * target - bandwidth * bandwidth, minGaussian * minGaussian);
    }

    // The bins that exist: 1 .. lastBin (DC and Nyquist themselves are left out).
    const int first = clampTo ((int) std::ceil (centre - kKernelSupportSigmas * sigma), 1, lastBin);
    const int last = clampTo ((int) std::floor (centre + kKernelSupportSigmas * sigma), first, lastBin);

    double sumG = 0.0, sumGH = 0.0;
    for (int k = first; k <= last; ++k)
    {
        const double g = gaussianAt ((k - centre) / sigma);
        sumG += g;
        sumGH += g * response (k - centre);
    }

    Row row;
    row.point = point;
    row.firstBin = first;
    row.numTaps = last - first + 1;
    row.weightOffset = (int) weights.size();
    row.blend = (float) blend;
    rows.push_back (row);

    // A full-scale sine at the centre gives bin powers (L/4)^2 * response (k - centre), L = window
    // length. Dividing by their weighted sum makes it read exactly 1.
    const double sinePower = 0.0625 * (double) level.windowLength * (double) level.windowLength;
    for (int k = first; k <= last; ++k)
        weights.push_back ((float) (gaussianAt ((k - centre) / sigma) / (sinePower * sumGH)));

    // Noise of unit power per bin reads sumG / sumGH times what a single bin of the window does.
    const double bandwidth = windowBandwidth * sumG / sumGH;
    pointBandwidthHz[(size_t) point] += blend * bandwidth;
}

void SpectrumAnalyzer::Impl::resetSignalPath() noexcept
{
    for (auto& d : decimators)
        d.reset();

    for (auto& level : levels)
    {
        std::fill (level.history.begin(), level.history.end(), 0.0f);
        level.writePos = 0;
        level.untilFrame = level.hop;
    }

    dcIn = dcOut = 0.0;
    framesEnabled = true;
}

void SpectrumAnalyzer::Impl::clearAverages() noexcept
{
    for (auto& level : levels)
    {
        std::fill (level.recentPowers.begin(), level.recentPowers.end(), 0.0f);
        level.averageIndex = 0;
    }

    std::fill (rowSum.begin(), rowSum.end(), 0.0);
    std::fill (rowPower.begin(), rowPower.end(), 0.0f);
}

void SpectrumAnalyzer::Impl::resetPicture() noexcept
{
    clearAverages();
    std::fill (pointPower.begin(), pointPower.end(), 0.0f);
    std::fill (levelDb.begin(), levelDb.end(), kAnalyzerFloorDb);
    std::fill (previousLevelDb.begin(), previousLevelDb.end(), kAnalyzerFloorDb);
    std::fill (displayDb.begin(), displayDb.end(), kAnalyzerFloorDb);
    std::fill (peakDb.begin(), peakDb.end(), kAnalyzerFloorDb);
    std::fill (peakTimer.begin(), peakTimer.end(), 0.0f);
    active = false;
    secondsWithoutAudio = 0.0;
    starved = false;
}

//======================================================================================
int SpectrumAnalyzer::Impl::drain (AnalyzerFifo& fifo) noexcept
{
    int total = 0;

    // After a stall there may be a lot of audio waiting. All of it goes through the pyramid (the
    // long windows need their history), but spectra are only computed for the newest part: the
    // display cannot show the past anyway, and the cost of one update stays bounded.
    const int backlog = fifo.getNumReady();
    int toSkip = std::max (0, backlog - (int) (kCatchUpSeconds * sampleRate));

    // Normally the loop ends when the FIFO is empty. The limit only matters if the audio thread
    // were to push faster than this loop can pull.
    for (int pulls = backlog / kChunk + 8; pulls > 0; --pulls)
    {
        bool gap = false;
        const int n = fifo.pull (chunk.data(), kChunk, &gap);

        if (gap)
        {
            resetSignalPath(); // what is in the windows does not continue into the new audio
            recentCount = 0;
        }

        if (n == 0)
            break;

        total += n;

        // Non-finite or absurdly large input must not poison the transforms.
        float energy = 0.0f;
        vDSP_svesq (chunk.data(), 1, &energy, (vDSP_Length) n);
        if (! std::isfinite (energy))
            for (int i = 0; i < n; ++i)
                if (! std::isfinite (chunk[(size_t) i]))
                    chunk[(size_t) i] = 0.0f;

        const float lo = -kInputClip, hi = kInputClip;
        vDSP_vclip (chunk.data(), 1, &lo, &hi, chunk.data(), 1, (vDSP_Length) n);

        rememberInput (chunk.data(), n);
        analyse (chunk.data(), n, toSkip);
    }

    return total;
}

/** Runs samples through the pyramid; the first samplesToSkip of them without computing spectra. */
void SpectrumAnalyzer::Impl::analyse (const float* samples, int n, int& samplesToSkip) noexcept
{
    const int skipped = std::min (n, samplesToSkip);
    if (skipped > 0)
    {
        framesEnabled = false;
        feed (samples, skipped);
        framesEnabled = true;
        samplesToSkip -= skipped;
    }

    if (skipped < n)
        feed (samples + skipped, n - skipped);
}

void SpectrumAnalyzer::Impl::allocateRecentInput()
{
    // the longest window of any resolution setting, at this sample rate
    int longest = 0;
    for (int r = 0; r < kNumAnalyzerResolutions; ++r)
        longest = std::max (longest, kWindowLength[r] << (kNumLevels[r] - 1));

    int size = 1;
    while (size < longest * rateFactor)
        size <<= 1;

    recentInput.assign ((size_t) size, 0.0f);
    recentWritePos = recentCount = 0;
}

void SpectrumAnalyzer::Impl::rememberInput (const float* samples, int n) noexcept
{
    const int size = (int) recentInput.size();
    const int firstPart = std::min (n, size - recentWritePos);
    std::memcpy (recentInput.data() + recentWritePos, samples, (size_t) firstPart * sizeof (float));
    std::memcpy (recentInput.data(), samples + firstPart, (size_t) (n - firstPart) * sizeof (float));
    recentWritePos = (recentWritePos + n) & (size - 1);
    recentCount = std::min (size, recentCount + n);
}

void SpectrumAnalyzer::Impl::replayRecentInput() noexcept
{
    const int size = (int) recentInput.size();
    int position = (recentWritePos - recentCount) & (size - 1);
    int toSkip = std::max (0, recentCount - (int) (kCatchUpSeconds * sampleRate));

    for (int remaining = recentCount; remaining > 0;)
    {
        const int n = std::min ({ remaining, kChunk, size - position });
        analyse (recentInput.data() + position, n, toSkip);
        position = (position + n) & (size - 1);
        remaining -= n;
    }
}

void SpectrumAnalyzer::Impl::feed (const float* samples, int n) noexcept
{
    feedLevel (levels[0], samples, n);

    const int numLevels = (int) levels.size();
    const int stagesToBase = (int) decimators.size() - (numLevels - 1);

    const float* in = samples;
    float* out = scratchA.data();
    float* other = scratchB.data();

    for (int s = 0; s < (int) decimators.size() && n > 0; ++s)
    {
        n = decimators[(size_t) s].process (in, n, out);

        const int levelIndex = s - stagesToBase + 1;
        if (levelIndex >= 1 && n > 0)
        {
            if (levelIndex == numLevels - 1)
            {
                for (int i = 0; i < n; ++i)
                {
                    const double x = dcGain * out[i];
                    dcOut = x - dcIn + dcPole * dcOut;
                    dcIn = x;
                    if (std::abs (dcOut) < 1.0e-30)
                        dcOut = 0.0; // after the signal has gone: no endless tail of denormals
                    out[i] = (float) dcOut;
                }
            }

            feedLevel (levels[(size_t) levelIndex], out, n);
        }

        in = out;
        std::swap (out, other);
    }
}

void SpectrumAnalyzer::Impl::feedLevel (Level& level, const float* samples, int n) noexcept
{
    const int length = level.windowLength;

    while (n > 0)
    {
        const int m = std::min ({ n, level.untilFrame, length - level.writePos });
        std::memcpy (level.history.data() + level.writePos, samples, (size_t) m * sizeof (float));
        std::memcpy (level.history.data() + level.writePos + length, samples, (size_t) m * sizeof (float));

        level.writePos += m;
        if (level.writePos == length)
            level.writePos = 0;

        samples += m;
        n -= m;
        level.untilFrame -= m;

        if (level.untilFrame == 0)
        {
            level.untilFrame = level.hop;
            if (framesEnabled)
                runFrame (level);
        }
    }
}

void SpectrumAnalyzer::Impl::runFrame (Level& level) noexcept
{
    const int length = level.windowLength;
    const int bins = level.fftSize / 2 + 1;

    // FFT input = newest `length` samples * window, followed by zeros (the 2x zero padding;
    // that half of the buffer is never written to)
    vDSP_vmul (level.history.data() + level.writePos, 1, level.window.data(), 1, level.frame, 1, (vDSP_Length) length);
    level.fft->forwardSplit (level.frame, re.data(), im.data());

    DSPSplitComplex split { re.data(), im.data() };
    vDSP_zvmags (&split, 1, power.data(), 1, (vDSP_Length) bins);

    // Band powers of this frame, and the moving average over the last averageLength frames as
    // a running sum: add the new frame, drop the one it replaces.
    float* const replaced = level.recentPowers.data() + (size_t) level.averageIndex * (size_t) level.numRows;
    const double scale = 1.0 / level.averageLength;

    for (int i = 0; i < level.numRows; ++i)
    {
        const size_t r = (size_t) (level.firstRow + i);
        const Row& row = rows[r];
        float p = 0.0f;
        vDSP_dotpr (power.data() + row.firstBin, 1, weights.data() + row.weightOffset, 1, &p, (vDSP_Length) row.numTaps);

        rowSum[r] += (double) p - (double) replaced[i];
        replaced[i] = p;
        rowPower[r] = (float) std::max (0.0, rowSum[r] * scale);
    }

    if (++level.averageIndex == level.averageLength)
    {
        // Once per round the sums are rebuilt from the stored frames, so rounding errors cannot
        // accumulate in them (after a loud passage silence must read as silence again).
        level.averageIndex = 0;
        for (int i = 0; i < level.numRows; ++i)
        {
            double sum = 0.0;
            for (int k = 0; k < level.averageLength; ++k)
                sum += level.recentPowers[(size_t) k * (size_t) level.numRows + (size_t) i];
            rowSum[(size_t) (level.firstRow + i)] = sum;
        }
    }
}

void SpectrumAnalyzer::Impl::computeLevels() noexcept
{
    std::fill (pointPower.begin(), pointPower.end(), 0.0f);
    for (size_t r = 0; r < rows.size(); ++r)
        pointPower[(size_t) rows[r].point] += rows[r].blend * rowPower[r];

    // dB with the floor built in: 10 * log10 (p + 10^(floor / 10))
    const float floorPower = 1.0e-15f;
    const float ten = 10.0f;
    const int n = numPoints;
    vDSP_vsadd (pointPower.data(), 1, &floorPower, levelDb.data(), 1, (vDSP_Length) n);
    vvlog10f (levelDb.data(), levelDb.data(), &n);
    vDSP_vsmul (levelDb.data(), 1, &ten, levelDb.data(), 1, (vDSP_Length) n);
}

bool SpectrumAnalyzer::Impl::runBallistics (double dt) noexcept
{
    // The display follows the level (in dB) like a first-order lag whose rate depends on the
    // direction and on the distance:
    //
    //   falling   the release rate of the speed setting;
    //   rising    the further the level is above the display, the faster: a jump of
    //             kAttackKneeDb or more is taken at the full attack rate, the last few dB, and
    //             the small ups and downs of a steady noise, are eased in at a rate that
    //             approaches the release rate. This keeps onsets quick, keeps noise from
    //             boiling, and makes the average reading of noise (which a plain fast attack
    //             would pull up towards its peaks) come out at its mean power.
    //
    // The time since the last call is covered in steps of at most 4 ms, during which the level
    // is taken to move evenly from where it was to where it is now. So the motion is the same
    // whether update() runs 24 or 144 times a second.
    const int steps = clampTo ((int) std::ceil (dt / kBallisticsStepSeconds), 1, kMaxBallisticsSteps);
    const double stepSeconds = dt / steps;
    const double releaseRate = 1.0 / kReleaseSeconds[settings.speed], attackRate = 1.0 / kAttackSeconds;

    // 1 - exp (-rate * step) over the position in the knee
    float riseTable[kRiseTableSize + 2];
    for (int i = 0; i < kRiseTableSize + 2; ++i)
    {
        const double position = std::min (1.0, (double) i / kRiseTableSize);
        const double rate = releaseRate + position * position * (3.0 - 2.0 * position) * (attackRate - releaseRate);
        riseTable[i] = (float) (1.0 - std::exp (-stepSeconds * rate));
    }
    const float release = riseTable[0];
    const float kneeScale = (float) (kRiseTableSize / kAttackKneeDb);

    const float peakFall = (float) (kAnalyzerPeakFallDbPerSecond * dt);
    const float seconds = (float) dt;
    const float silence = kAnalyzerFloorDb + kSilenceMarginDb;
    float largestChange = 0.0f, highest = kAnalyzerFloorDb;

    for (int i = 0; i < numPoints; ++i)
    {
        const float from = previousLevelDb[(size_t) i], to = levelDb[(size_t) i];
        const float before = displayDb[(size_t) i];
        float shown = before;

        for (int step = 1; step <= steps; ++step)
        {
            const float target = from + (to - from) * ((float) step / (float) steps);
            const float difference = target - shown;
            float coefficient = release;
            if (difference > 0.0f)
            {
                const float position = std::min (difference * kneeScale, (float) kRiseTableSize);
                const int index = (int) position;
                coefficient = riseTable[index] + (position - (float) index) * (riseTable[index + 1] - riseTable[index]);
            }
            shown += difference * coefficient;
        }

        displayDb[(size_t) i] = shown;
        previousLevelDb[(size_t) i] = to;

        float peak = peakDb[(size_t) i];
        const float peakBefore = peak;
        if (shown >= peak)
        {
            peak = shown;
            peakTimer[(size_t) i] = (float) kAnalyzerPeakHoldSeconds;
        }
        else
        {
            peakTimer[(size_t) i] -= seconds;
            if (peakTimer[(size_t) i] < 0.0f)
                peak = std::max (shown, peak - peakFall);
        }
        peakDb[(size_t) i] = peak;

        largestChange = std::max ({ largestChange, std::abs (shown - before), std::abs (peak - peakBefore) });
        highest = std::max ({ highest, to, shown, peak });
    }

    const bool wasActive = active;
    active = highest > silence;

    if (! active)
    {
        // Everything has sunk far below anything a display shows: park the picture at the floor
        // so that the next sound starts from a clean slate, and report one last change.
        std::fill (displayDb.begin(), displayDb.end(), kAnalyzerFloorDb);
        std::fill (peakDb.begin(), peakDb.end(), kAnalyzerFloorDb);
        return wasActive;
    }

    return largestChange > 1.0e-3f;
}

void SpectrumAnalyzer::Impl::sample (const std::vector<float>& table, const double* freqsHz, int numFreqs,
                                     float* out) const noexcept
{
    const double tilt = settings.tiltDbPerOctave - kAnalyzerNeutralTiltDbPerOctave;
    const double log2Pivot = std::log2 (kAnalyzerTiltPivotHz);
    const double lastIndex = (double) (numPoints - 1);
    const float* const v = table.data();

    for (int i = 0; i < numFreqs; ++i)
    {
        const double f = freqsHz[i];
        if (! (f >= kAnalyzerMinFreqHz * 0.999 && f <= maxFrequencyHz * 1.001))
        {
            out[i] = kAnalyzerFloorDb;
            continue;
        }

        const double log2f = std::log2 (f);
        const double position = clampTo ((log2f - log2GridStart) * pointsPerOctave, 0.0, lastIndex);
        const int i1 = std::min ((int) position, numPoints - 2);
        const float t = (float) (position - i1);

        const float p0 = v[std::max (i1 - 1, 0)], p1 = v[i1], p2 = v[i1 + 1], p3 = v[std::min (i1 + 2, numPoints - 1)];

        // Catmull-Rom spline through the analysis points (in dB over log frequency): continuous
        // slope, and exact for the parabola that a band-limited peak is near its top, so a tone
        // between two points still reads its true level. The clamp only acts next to a cliff
        // (data next to digital silence), where a cubic would overshoot, and keeps the result
        // from dipping below the floor there.
        float value = p1 + 0.5f * t * ((p2 - p0) + t * ((2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3)
                                                         + t * (3.0f * (p1 - p2) + p3 - p0)));
        value = clampTo (value, std::max (kAnalyzerFloorDb, std::min (p1, p2) - 3.0f), std::max (p1, p2) + 3.0f);

        out[i] = value + (float) (tilt * (log2f - log2Pivot));
    }
}

//======================================================================================
SpectrumAnalyzer::SpectrumAnalyzer() : impl (std::make_unique<Impl>()) {}
SpectrumAnalyzer::~SpectrumAnalyzer() = default;

void SpectrumAnalyzer::prepare (double sampleRate)
{
    impl->sampleRate = std::isfinite (sampleRate) ? clampTo (sampleRate, 8000.0, 1.0e6) : 48000.0;
    impl->build();
    impl->allocateRecentInput();
}

void SpectrumAnalyzer::setSettings (const AnalyzerSettings& newSettings)
{
    auto& s = *impl;
    AnalyzerSettings clamped = newSettings;
    clamped.resolution = clampTo (clamped.resolution, 0, kNumAnalyzerResolutions - 1);
    clamped.speed = clampTo (clamped.speed, 0, kNumAnalyzerSpeeds - 1);
    clamped.tiltDbPerOctave = std::isfinite (clamped.tiltDbPerOctave) ? clampTo (clamped.tiltDbPerOctave, 0.0, 6.0)
                                                                      : kAnalyzerNeutralTiltDbPerOctave;

    const bool rebuild = s.prepared && clamped.resolution != s.settings.resolution;

    if (! rebuild)
    {
        s.settings = clamped;
        return;
    }

    // The analysis grid changes with the resolution. The picture (display and peak hold) is
    // carried over to the new grid, and the new analysis is refilled from the remembered input,
    // so the display neither blinks nor has to wait for the long windows to fill up again.
    const int oldPoints = s.numPoints, oldPerOctave = s.pointsPerOctave;
    const double oldStart = s.gridStartHz;
    const std::vector<float> oldDisplay = s.displayDb, oldPeak = s.peakDb;
    const bool wasActive = s.active;

    s.settings = clamped;
    s.build();

    for (int i = 0; i < s.numPoints; ++i)
    {
        const double position = std::log2 (s.pointFrequency (i) / oldStart) * oldPerOctave;
        const int nearest = clampTo ((int) std::lround (position), 0, oldPoints - 1);
        s.displayDb[(size_t) i] = oldDisplay[(size_t) nearest];
        s.peakDb[(size_t) i] = oldPeak[(size_t) nearest];
    }
    s.active = wasActive;

    s.replayRecentInput();
    s.computeLevels();
    s.previousLevelDb = s.levelDb;

    // What the new analysis already shows is on screen at once (a peak that was narrow becomes
    // wide without first sagging); what it shows less of than before falls at the release rate.
    for (int i = 0; i < s.numPoints; ++i)
    {
        s.displayDb[(size_t) i] = std::max (s.displayDb[(size_t) i], s.levelDb[(size_t) i]);
        s.peakDb[(size_t) i] = std::max (s.peakDb[(size_t) i], s.displayDb[(size_t) i]);
    }
}

const AnalyzerSettings& SpectrumAnalyzer::getSettings() const noexcept { return impl->settings; }

bool SpectrumAnalyzer::update (AnalyzerFifo& fifo, double elapsedSeconds)
{
    auto& s = *impl;
    if (! s.prepared)
        return false;

    const double dt = elapsedSeconds > 0.0 ? std::min (elapsedSeconds, 60.0) : 0.0;

    if (s.drain (fifo) > 0)
    {
        s.secondsWithoutAudio = 0.0;
        s.starved = false;
    }
    else if (! s.starved)
    {
        // Some hosts stop calling the plugin when the transport stops. Without new audio the
        // analysis would stand still and show its last spectrum for ever; instead, what has not
        // been refreshed for a while (longer than any host block lasts) counts as silence. The
        // old audio is dropped from the windows as well, so it cannot reappear on restart.
        s.secondsWithoutAudio += dt;
        if (s.secondsWithoutAudio > kStarvationSeconds)
        {
            s.resetSignalPath();
            s.clearAverages();
            s.recentCount = 0;
            s.starved = true;
        }
    }

    s.computeLevels();

    if (s.settings.freeze)
    {
        s.previousLevelDb = s.levelDb; // same size: no allocation. Unfreezing starts from "now".
        return false;
    }

    return s.runBallistics (dt);
}

void SpectrumAnalyzer::getSpectrumDb (const double* freqsHz, int numFreqs, float* outDb) const
{
    if (impl->prepared)
        impl->sample (impl->displayDb, freqsHz, numFreqs, outDb);
    else
        std::fill (outDb, outDb + std::max (0, numFreqs), kAnalyzerFloorDb);
}

void SpectrumAnalyzer::getPeakHoldDb (const double* freqsHz, int numFreqs, float* outDb) const
{
    if (impl->prepared)
        impl->sample (impl->peakDb, freqsHz, numFreqs, outDb);
    else
        std::fill (outDb, outDb + std::max (0, numFreqs), kAnalyzerFloorDb);
}

bool SpectrumAnalyzer::isActive() const noexcept { return impl->active; }

void SpectrumAnalyzer::reset()
{
    if (! impl->prepared)
        return;

    impl->resetSignalPath();
    impl->resetPicture();
    impl->recentCount = 0;
}

double SpectrumAnalyzer::getSampleRate() const noexcept { return impl->sampleRate; }

double SpectrumAnalyzer::getTiltDb (double freqHz) const noexcept
{
    return (impl->settings.tiltDbPerOctave - kAnalyzerNeutralTiltDbPerOctave)
           * std::log2 (std::max (freqHz, 1.0e-3) / kAnalyzerTiltPivotHz);
}

double SpectrumAnalyzer::getMaxFrequencyHz() const noexcept { return impl->maxFrequencyHz; }

double SpectrumAnalyzer::getNoiseBandwidthHz (double freqHz) const noexcept
{
    const auto& s = *impl;
    if (! s.prepared || ! (freqHz > 0.0))
        return 0.0;

    const double position = clampTo ((std::log2 (freqHz) - s.log2GridStart) * s.pointsPerOctave,
                                     0.0, (double) (s.numPoints - 1));
    const int i0 = std::min ((int) position, s.numPoints - 2);
    const double t = position - i0;
    return s.pointBandwidthHz[(size_t) i0] + t * (s.pointBandwidthHz[(size_t) i0 + 1] - s.pointBandwidthHz[(size_t) i0]);
}

int SpectrumAnalyzer::bandsPerOctave (int resolution) noexcept
{
    return kBandsPerOctave[clampTo (resolution, 0, kNumAnalyzerResolutions - 1)];
}

double SpectrumAnalyzer::longestWindowSeconds (int resolution) noexcept
{
    const int r = clampTo (resolution, 0, kNumAnalyzerResolutions - 1);
    return (double) (kWindowLength[r] << (kNumLevels[r] - 1)) / 48000.0;
}

double SpectrumAnalyzer::releaseSeconds (int speed) noexcept
{
    return kReleaseSeconds[clampTo (speed, 0, kNumAnalyzerSpeeds - 1)];
}

int SpectrumAnalyzer::recommendedFifoCapacity (double sampleRate) noexcept
{
    const double rate = std::isfinite (sampleRate) ? clampTo (sampleRate, 8000.0, 1.0e6) : 48000.0;
    return (int) std::ceil (0.5 * rate);
}

} // namespace ejder
