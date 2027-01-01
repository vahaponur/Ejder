// StyleProcessor: the part every style shares. It chops the stream into fixed-size chunks,
// sanitises the input, hands each chunk to the selected style kernel, then applies the baked
// loudness compensation and the safety limiter and keeps the heat meter up to date.

#include "ejder/Styles.h"

#include <Accelerate/Accelerate.h>
#include <array>
#include <atomic>

namespace ejder
{

using namespace styles;

namespace
{
enum class Category
{
    Tube,
    Tape,
    Iron,
    Amp,
    Clip,
    Fold,
    Digital,
    Enhance,
    Broken
};

constexpr Category categoryOf (Style s) noexcept
{
    switch (s)
    {
        case Style::SoftTriode:
        case Style::WarmPentode:
        case Style::HotStack:    return Category::Tube;
        case Style::SmoothTape:
        case Style::HotTape:
        case Style::WornTape:    return Category::Tape;
        case Style::Console:
        case Style::Transformer:
        case Style::OpAmp:       return Category::Iron;
        case Style::CleanAmp:
        case Style::CrunchAmp:
        case Style::LeadAmp:     return Category::Amp;
        case Style::SoftClip:
        case Style::HardClip:
        case Style::Diode:
        case Style::Fuzz:        return Category::Clip;
        case Style::Foldback:
        case Style::SineFold:
        case Style::Rectify:     return Category::Fold;
        case Style::BitCrush:
        case Style::Decimate:    return Category::Digital;
        case Style::Exciter:
        case Style::Warmth:      return Category::Enhance;
        case Style::Sputter:
        case Style::Shred:       return Category::Broken;
    }
    return Category::Clip;
}

std::unique_ptr<Kernel> makeKernel (Style s)
{
    switch (categoryOf (s))
    {
        case Category::Tube:    return makeTubeKernel (s);
        case Category::Tape:    return makeTapeKernel (s);
        case Category::Iron:    return makeIronKernel (s);
        case Category::Amp:     return makeAmpKernel (s);
        case Category::Clip:    return makeClipKernel (s);
        case Category::Fold:    return makeFoldKernel (s);
        case Category::Digital: return makeDigitalKernel (s);
        case Category::Enhance: return makeEnhanceKernel (s);
        case Category::Broken:  return makeBrokenKernel (s);
    }
    return nullptr;
}

constexpr Style sanitiseStyle (Style s) noexcept
{
    return ((int) s >= 0 && (int) s < kNumStyles) ? s : Style::WarmPentode;
}

double sanitiseDrive (double d) noexcept
{
    return d == d ? clampTo (d, 0.0, 1.0) : 0.0;
}

/** Clamps to +/-limit, turns NaN into 0 and removes values too small to matter (they would only
    become denormals further down). src and dst may be the same buffer. */
void sanitise (const float* src, float* dst, int numSamples, float limit) noexcept
{
    for (int i = 0; i < numSamples; ++i)
    {
        float v = src[i];
        v = v == v ? v : 0.0f;
        v = std::min (std::max (v, -limit), limit);
        dst[i] = std::abs (v) < 1.0e-15f ? 0.0f : v;
    }
}

constexpr double kLnPerDb = 0.11512925464970228; // ln (10) / 20

/** The safety limiter's curve above its threshold: tanh-shaped approach to the ceiling, continuous
    in value and slope at the threshold. */
float limitSample (float v) noexcept
{
    constexpr float threshold = StyleProcessor::kLimiterThreshold;
    constexpr float span = 0.999f * StyleProcessor::kOutputCeiling - threshold; // stay strictly below the ceiling after rounding
    const float mag = std::abs (v);
    if (mag <= threshold)
        return v;
    return std::copysign (threshold + span * std::tanh ((mag - threshold) / span), v);
}

// Heat meter: deviation-to-signal ratio mapped from -50 dB .. 0 dB onto 0 .. 1.
constexpr double kHeatSeconds = 0.06;
constexpr double kHeatRangeDb = 50.0;
constexpr double kHeatReferenceFloor = 1.0e-10; // (-100 dB)^2: below this the band counts as silent
} // namespace

//======================================================================================
struct StyleProcessor::Impl
{
    Impl()
    {
        for (int s = 0; s < kNumStyles; ++s)
            kernels[(size_t) s] = makeKernel ((Style) s);
    }

    Kernel& kernel() noexcept { return *kernels[(size_t) style]; }

    void prepareKernels() noexcept
    {
        for (auto& k : kernels)
        {
            k->prepare (rates, band);
            k->reset();
        }
    }

    void resetMeter() noexcept
    {
        deviation = reference = 0.0;
        heat.store (0.0f, std::memory_order_relaxed);
    }

    void compensate (bool driveIsConstant, float* const* io, int numChannels, int n) noexcept;
    void applyOnset (Chunk&, bool driveIsConstant, bool before) noexcept;
    bool limit (float* samples, int n) const noexcept;
    void updateMeter (const Chunk&) noexcept;

    Rates rates;
    BandRange band, appliedBand;
    Style style = Style::WarmPentode;
    bool compensationEnabled = true;
    std::array<std::unique_ptr<Kernel>, kNumStyles> kernels;

    double deviation = 0.0, reference = 0.0; // smoothed mean energies per sample
    std::atomic<float> heat { 0.0f };
    std::atomic<int> faults { 0 };

    // Working memory, all of it fixed size.
    alignas (16) double drive[kMaxChunk];
    alignas (16) double wide[kMaxChunk];
    alignas (16) float gain[kMaxChunk];
    alignas (16) float feedback[kMaxChannels][kMaxChunk];
    alignas (16) float scratch[kNumScratch][kMaxChunk];
    alignas (16) float control[kNumControl][kMaxChunk];
};

//======================================================================================
StyleProcessor::StyleProcessor() : impl (std::make_unique<Impl>())
{
    impl->prepareKernels();
}

StyleProcessor::~StyleProcessor() = default;
StyleProcessor::StyleProcessor (StyleProcessor&&) noexcept = default;
StyleProcessor& StyleProcessor::operator= (StyleProcessor&&) noexcept = default;

void StyleProcessor::prepare (double processingRate, double baseRate, int /*maxBlockSize*/, int /*numChannels*/)
{
    // Both hints are unnecessary: the working memory has a fixed size and both channels always exist.
    auto finiteOr = [] (double v, double fallback) { return (v == v && v > 0.0 && v < 1.0e9) ? v : fallback; };
    impl->rates.processing = std::max (1000.0, finiteOr (processingRate, 48000.0));
    impl->rates.base = clampTo (finiteOr (baseRate, impl->rates.processing), 1000.0, impl->rates.processing);
    impl->appliedBand = impl->band;
    impl->prepareKernels();
    impl->resetMeter();
    impl->faults.store (0, std::memory_order_relaxed);
}

void StyleProcessor::reset() noexcept
{
    for (auto& k : impl->kernels)
        k->reset();
    impl->resetMeter();
}

void StyleProcessor::setStyle (Style newStyle) noexcept
{
    newStyle = sanitiseStyle (newStyle);
    if (newStyle == impl->style)
        return;
    impl->style = newStyle;
    impl->kernel().reset();
}

Style StyleProcessor::getStyle() const noexcept { return impl->style; }

void StyleProcessor::setBandRange (double lowHz, double highHz) noexcept
{
    if (! (lowHz == lowHz && highHz == highHz))
        return;
    lowHz = clampTo (lowHz, 10.0, 30000.0);
    highHz = clampTo (highHz, lowHz, 30000.0);
    impl->band = { lowHz, highHz };

    // Redesigning filters costs a few trigonometric calls, so a crossover that is being modulated
    // only triggers it once it has moved by half a percent (inaudible, and far below the size of a
    // step that could click).
    auto moved = [] (double a, double b) { return std::abs (a - b) > 0.005 * b; };
    if (! (moved (lowHz, impl->appliedBand.lowHz) || moved (highHz, impl->appliedBand.highHz)))
        return;

    impl->appliedBand = impl->band;
    for (auto& k : impl->kernels)
        if (k->usesBandRange())
            k->prepare (impl->rates, impl->band);
}

void StyleProcessor::setLevelCompensationEnabled (bool enabled) noexcept { impl->compensationEnabled = enabled; }

float StyleProcessor::getHeat() const noexcept { return impl->heat.load (std::memory_order_relaxed); }

int StyleProcessor::getFaultCount() const noexcept { return impl->faults.load (std::memory_order_relaxed); }

//======================================================================================
void StyleProcessor::process (float* const* io, int numChannels, int numSamples, float driveStart, float driveEnd,
                              const float* const* feedbackIn) noexcept
{
    processPrecise (io, numChannels, numSamples, (double) driveStart, (double) driveEnd, feedbackIn);
}

void StyleProcessor::processPrecise (float* const* io, int numChannels, int numSamples, double driveStart, double driveEnd,
                                     const float* const* feedbackIn) noexcept
{
    numChannels = std::min (numChannels, kMaxChannels);
    if (io == nullptr || numChannels <= 0 || numSamples <= 0)
        return;

    auto& s = *impl;
    const double d0 = sanitiseDrive (driveStart), d1 = sanitiseDrive (driveEnd);
    const bool constantDrive = d0 == d1;
    // Every sample's drive is a function of its position in the call only, so the ramp, and with
    // it the output, does not depend on where the chunk boundaries fall.
    const double driveStep = (d1 - d0) / (double) numSamples;

    for (int offset = 0; offset < numSamples; offset += kMaxChunk)
    {
        const int n = std::min (kMaxChunk, numSamples - offset);

        Chunk chunk;
        chunk.numChannels = numChannels;
        chunk.numSamples = n;
        chunk.drive = s.drive;
        chunk.wide = s.wide;
        chunk.driveIsConstant = constantDrive;
        for (int i = 0; i < kNumScratch; ++i)
            chunk.scratch[i] = s.scratch[i];
        for (int i = 0; i < kNumControl; ++i)
            chunk.control[i] = s.control[i];

        for (int i = 0; i < n; ++i)
            s.drive[i] = constantDrive ? d0 : d0 + driveStep * (double) (offset + i);

        for (int ch = 0; ch < numChannels; ++ch)
        {
            chunk.io[ch] = io[ch] + offset;
            sanitise (chunk.io[ch], chunk.io[ch], n, kInputClamp);

            if (feedbackIn != nullptr && feedbackIn[ch] != nullptr)
            {
                sanitise (feedbackIn[ch] + offset, s.feedback[ch], n, kFeedbackClamp);
                chunk.feedback[ch] = s.feedback[ch];
            }
        }

        // The onset (Styles.h): quieter into the style and louder out of it by the same factor.
        const bool padded = usesOnsetPad (s.style) && std::min (d0, d1) < kOnsetEnd;

        if (padded)
            s.applyOnset (chunk, constantDrive, true);

        s.kernel().process (chunk);

        if (padded)
            s.applyOnset (chunk, constantDrive, false);

        if (s.compensationEnabled)
            s.compensate (constantDrive, chunk.io, numChannels, n);

        bool healthy = true;
        for (int ch = 0; ch < numChannels; ++ch)
            healthy = s.limit (chunk.io[ch], n) && healthy;

        if (! healthy)
        {
            // Cannot happen with the sanitised input, but a non-finite value must never survive in a
            // state variable: drop the chunk and start the style from scratch.
            for (int ch = 0; ch < numChannels; ++ch)
                vDSP_vclr (chunk.io[ch], 1, (vDSP_Length) n);
            s.kernel().reset();
            chunk.deviationEnergy = chunk.referenceEnergy = 0.0;
            s.faults.fetch_add (1, std::memory_order_relaxed);
        }

        s.updateMeter (chunk);
    }

    const double ratio = s.deviation / (s.reference + kHeatReferenceFloor);
    const double heat = ratio > 0.0 ? 1.0 + 10.0 * std::log10 (ratio) / kHeatRangeDb : 0.0;
    s.heat.store ((float) clampTo (heat, 0.0, 1.0), std::memory_order_relaxed);
}

/** before: io and feedback times onsetOf (drive). Afterwards: io divided by it. */
void StyleProcessor::Impl::applyOnset (Chunk& chunk, bool driveIsConstant, bool before) noexcept
{
    const int n = chunk.numSamples;

    if (driveIsConstant)
    {
        const double onset = onsetOf (drive[0]);
        const float factor = (float) (before ? onset : 1.0 / onset);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            vDSP_vsmul (chunk.io[ch], 1, &factor, chunk.io[ch], 1, (vDSP_Length) n);

            if (before && chunk.feedback[ch] != nullptr)
                vDSP_vsmul (feedback[ch], 1, &factor, feedback[ch], 1, (vDSP_Length) n);
        }

        return;
    }

    for (int i = 0; i < n; ++i)
    {
        const double onset = onsetOf (drive[i]);
        gain[i] = (float) (before ? onset : 1.0 / onset);
    }

    for (int ch = 0; ch < chunk.numChannels; ++ch)
    {
        vDSP_vmul (chunk.io[ch], 1, gain, 1, chunk.io[ch], 1, (vDSP_Length) n);

        if (before && chunk.feedback[ch] != nullptr)
            vDSP_vmul (feedback[ch], 1, gain, 1, feedback[ch], 1, (vDSP_Length) n);
    }
}

void StyleProcessor::Impl::compensate (bool driveIsConstant, float* const* io, int numChannels, int n) noexcept
{
    if (driveIsConstant)
    {
        const float g = (float) dbToGain ((double) StyleProcessor::compensationDb (style, (float) drive[0]));
        for (int ch = 0; ch < numChannels; ++ch)
            vDSP_vsmul (io[ch], 1, &g, io[ch], 1, (vDSP_Length) n);
        return;
    }

    const float* table = compensationTable (style);
    constexpr int last = StyleProcessor::kCompensationPoints - 1;
    for (int i = 0; i < n; ++i)
    {
        const double pos = drive[i] * (double) last;
        const int index = std::min ((int) pos, last - 1);
        const double frac = pos - (double) index;
        wide[i] = kLnPerDb * ((double) table[index] + frac * (double) (table[index + 1] - table[index]));
    }
    vvexp (wide, wide, &n);
    for (int i = 0; i < n; ++i)
        gain[i] = (float) wide[i];
    for (int ch = 0; ch < numChannels; ++ch)
        vDSP_vmul (io[ch], 1, gain, 1, io[ch], 1, (vDSP_Length) n);
}

/** Applies the safety limiter in place. Returns false if the chunk contains a non-finite value. */
bool StyleProcessor::Impl::limit (float* samples, int n) const noexcept
{
    float peak = 0.0f, sum = 0.0f;
    vDSP_maxmgv (samples, 1, &peak, (vDSP_Length) n);
    vDSP_sve (samples, 1, &sum, (vDSP_Length) n); // NaN and infinity both survive a sum
    if (! (std::abs (sum) < 1.0e30f))
        return false;

    // The calibration measures the bare style: without compensation its level can be anything.
    if (compensationEnabled && peak > StyleProcessor::kLimiterThreshold)
        for (int i = 0; i < n; ++i)
            samples[i] = limitSample (samples[i]);
    return true;
}

void StyleProcessor::Impl::updateMeter (const Chunk& chunk) noexcept
{
    // One-pole smoothing of the two mean energies, advanced by a whole chunk at a time.
    const double samples = (double) chunk.numSamples * (double) chunk.numChannels;
    const double keep = std::exp (-(double) chunk.numSamples / (kHeatSeconds * rates.processing));
    deviation = tidy (keep * deviation + (1.0 - keep) * chunk.deviationEnergy / samples);
    reference = tidy (keep * reference + (1.0 - keep) * chunk.referenceEnergy / samples);
}

//======================================================================================
namespace
{
/** The style's static curve in its own, arbitrary scale. */
float rawCurve (Style style, float drive, float x) noexcept
{
    if (usesOnsetPad (style))
        x *= (float) onsetOf ((double) drive); // the curve's scale is arbitrary: the factor behind the style is left out
    switch (categoryOf (style))
    {
        case Category::Tube:    return transferTube (style, drive, x);
        case Category::Tape:    return transferTape (style, drive, x);
        case Category::Iron:    return transferIron (style, drive, x);
        case Category::Amp:     return transferAmp (style, drive, x);
        case Category::Clip:    return transferClip (style, drive, x);
        case Category::Fold:    return transferFold (style, drive, x);
        case Category::Digital: return transferDigital (style, drive, x);
        case Category::Enhance: return transferEnhance (style, drive, x);
        case Category::Broken:  return transferBroken (style, drive, x);
    }
    return x;
}

/** Largest magnitude of the curve for x in -1 .. +1. */
float curvePeak (Style style, float drive) noexcept
{
    float peak = std::max (std::abs (rawCurve (style, drive, 1.0f)), std::abs (rawCurve (style, drive, -1.0f)));
    if (! StyleProcessor::isMonotonic (style))
    {
        // A curve that folds can peak anywhere. The scan is coarse (the curve is only drawn, and a
        // fold's summit is flat), so it stays cheap enough to repeat for every point of a plot.
        constexpr int steps = 64;
        for (int i = 1; i < steps; ++i)
            peak = std::max (peak, std::abs (rawCurve (style, drive, -1.0f + 2.0f * (float) i / (float) steps)));
    }
    return peak;
}
} // namespace

float StyleProcessor::transfer (Style style, float drive, float x) noexcept
{
    style = sanitiseStyle (style);
    drive = (float) sanitiseDrive ((double) drive);
    x = x == x ? clampTo (x, -kInputClamp, kInputClamp) : 0.0f;

    // Normalised so that the curve fills the range -1 .. +1 for inputs in -1 .. +1 at every drive
    // setting: what is drawn is the shape, which is what the drive changes once the loudness
    // compensation has taken care of the level.
    const float peak = curvePeak (style, drive);
    const float y = peak > 1.0e-9f ? rawCurve (style, drive, x) / peak : 0.0f;
    return y == y ? clampTo (y, -1.0f, 1.0f) : 0.0f;
}

bool StyleProcessor::isMonotonic (Style style) noexcept
{
    switch (sanitiseStyle (style))
    {
        case Style::Foldback:
        case Style::SineFold:
        case Style::Rectify:
        case Style::Shred:
            return false;
        default:
            return true;
    }
}

float StyleProcessor::compensationDb (Style style, float drive) noexcept
{
    const float* table = compensationTable (sanitiseStyle (style));
    constexpr int last = kCompensationPoints - 1;
    const float pos = (float) sanitiseDrive ((double) drive) * (float) last;
    const int index = std::min ((int) pos, last - 1);
    const float frac = pos - (float) index;
    return table[index] + frac * (table[index + 1] - table[index]);
}

} // namespace ejder
