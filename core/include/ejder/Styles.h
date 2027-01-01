#pragma once

// The 25 distortion styles (ARCHITECTURE.md 4.4).
//
// A StyleProcessor is one band's nonlinear section. It runs at the OVERSAMPLED rate, in place, on
// one or two channels, and contains everything a style needs: the drive mapping, the nonlinearity
// with its filters and state, DC blocking for the asymmetric styles, the loudness compensation
// (calibrated with pink noise at -18 dBFS RMS, see core/src/styles/StyleLevels.cpp) and a final
// safety limiter that keeps the output below +12 dBFS whatever the input does.
//
// Threading: construction and prepare() are for the setup phase, while no audio runs. Everything
// marked noexcept below is real-time safe (no allocation, locks or system calls) and belongs to the
// audio thread, except getHeat(), getFaultCount() and the static functions, which may be called
// from any thread at any time.

#include "ejder/Basics.h"
#include "ejder/Params.h"

#include <memory>

namespace ejder
{

class StyleProcessor
{
public:
    /** Peak magnitude the output can never exceed (+11.1 dBFS), for any input and any feedback. */
    static constexpr float kOutputCeiling = 3.6f;

    /** Output samples below this magnitude (+6 dBFS) pass the safety limiter bit-exactly. */
    static constexpr float kLimiterThreshold = 2.0f;

    /** Input samples are clamped to +/- this value (+30 dBFS) before processing; NaN becomes 0. */
    static constexpr float kInputClamp = 32.0f;

    /** Feedback samples are clamped to +/- this value; NaN becomes 0. */
    static constexpr float kFeedbackClamp = 4.0f;

    /** Number of points (drive = 0, 1/32 .. 1) in each style's baked level-compensation curve. */
    static constexpr int kCompensationPoints = 33;

    /** Usable straight away: the constructor prepares for 48 kHz / 48 kHz, two channels, Warm Pentode.
        Movable, not copyable; a moved-from processor may only be destroyed or assigned to. */
    StyleProcessor();
    ~StyleProcessor();
    StyleProcessor (StyleProcessor&&) noexcept;
    StyleProcessor& operator= (StyleProcessor&&) noexcept;

    /** processingRate = host rate * oversampling factor; baseRate = host rate. Styles whose character is
        defined in absolute time or frequency (Decimate, the slew limit, every filter) sound the same at
        every oversampling factor. maxBlockSize is only a hint: process() accepts any block size.
        numChannels is 1 or 2. Clears all state; keeps the style and the band range. */
    void prepare (double processingRate, double baseRate, int maxBlockSize, int numChannels);

    /** Clears all signal state (filters, envelopes, hold registers, the heat meter). */
    void reset() noexcept;

    /** Immediate. Clears the state of the new style; does nothing if the style is already selected,
        so it may be called every block. The engine cross-fades two processors for click-free changes.
        A value outside the enum selects Warm Pentode. */
    void setStyle (Style) noexcept;
    Style getStyle() const noexcept;

    /** Optional hint: the frequency range of the band this processor sits in (defaults to 20 Hz .. 20 kHz).
        Only Exciter and Warmth use it, to find "the top" and "the bottom" of the band. Cheap enough to
        call every block while a crossover moves; it retunes filters without clearing their state. */
    void setBandRange (double lowHz, double highHz) noexcept;

    /** In place, any block size. numChannels is 1 or 2 and may be smaller than the prepared count.
        drive ramps linearly across the block: sample i uses
            driveStart + (driveEnd - driveStart) * i / numSamples          (clamped to 0 .. 1),
        so consecutive blocks join seamlessly when each block's driveStart is the previous driveEnd.
        feedbackIn (may be null): one pointer per channel with a signal that is added after the style's
        drive gain, right in front of its (first) nonlinearity. It is clamped to +/-kFeedbackClamp.
        The output is level-compensated and bounded by kOutputCeiling. */
    void process (float* const* io, int numChannels, int numSamples, float driveStart, float driveEnd,
                  const float* const* feedbackIn = nullptr) noexcept;

    /** The same as process(), with the drive ramp given in double precision.
        Why it exists: when a block with a ramping drive is split in two, the drive at the split has
        to be rounded to a float, so the two halves no longer describe exactly the ramp of the
        whole. For 24 of the styles that last-bit difference stays below -100 dB in the output. The
        Decimate style integrates its hold clock from the drive, so there it accumulates over the
        length of a block (about -50 dB after 8192 samples of a moving drive). A caller that needs
        its output to be independent of block boundaries while the drive moves should keep its drive
        in double precision and use this function: then all 25 styles are. With a fixed drive
        (driveStart == driveEnd) both functions are exactly independent of the block size. */
    void processPrecise (float* const* io, int numChannels, int numSamples, double driveStart, double driveEnd,
                         const float* const* feedbackIn = nullptr) noexcept;

    /** 0 .. 1: how hard the nonlinearity has been working recently (0 = effectively clean). It is the
        energy of the deviation of the style's core nonlinearity from its own small-signal (linear)
        behaviour, relative to the signal entering it, on a dB scale: -50 dB -> 0, 0 dB -> 1, smoothed
        with a 60 ms time constant. Lock-free; updated once per process() call. */
    float getHeat() const noexcept;

    /** Static, memoryless picture of the style's curve at a drive setting, for drawing: x is the input
        sample (nominally -1 .. +1, where 1 = 0 dBFS) and the result is the style's nonlinearity at
        that drive, scaled so that the curve's largest magnitude over x in -1 .. +1 is exactly 1 (the
        curve fills the box at every drive setting; what it shows is the shape, not the level, so the
        loudness compensation plays no part). transfer (s, d, 0) is 0. Outside -1 .. +1 the result is
        clamped to +/-1. Styles with memory are shown without it: Decimate is the identity,
        Transformer is drawn as it treats the lowest notes, Fuzz and Sputter with their envelope
        followers at rest (gate open), Exciter and Warmth as if the whole signal lay in the part of
        the band they work on, Amp styles without their filters. Always finite: NaN counts as 0.
        Cost: three evaluations of the curve for monotonic styles, about 65 for the others. */
    static float transfer (Style, float drive, float x) noexcept;

    /** True if transfer (style, drive, x) never decreases with x, for every drive. */
    static bool isMonotonic (Style) noexcept;

    /** The baked loudness compensation of a style at a drive setting, in dB. */
    static float compensationDb (Style, float drive) noexcept;

    /** Diagnostic for tests: how many times the processor had to drop a chunk and reset the style
        because it produced a non-finite value. A healthy processor never does, whatever its input:
        the count stays 0. (prepare() clears it.) */
    int getFaultCount() const noexcept;

    /** Calibration aid for bench_styles_calibrate: with false, process() applies neither the loudness
        compensation nor the safety limiter, so the output is the bare style (and no longer bounded
        by kOutputCeiling). Leave it enabled everywhere else. */
    void setLevelCompensationEnabled (bool) noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

//======================================================================================
// Everything below is the private interface between the style source files
// (core/src/styles/*.cpp). It is not part of the public API and may change at any time.
//======================================================================================
namespace styles
{

inline constexpr int kMaxChannels = 2;

/** process() works through its input in chunks of at most this many samples, so every scratch
    buffer has a fixed size and stays in the first-level cache. */
inline constexpr int kMaxChunk = 256;

inline constexpr int kNumScratch = 5;   // per-channel working buffers
inline constexpr int kNumControl = 4;   // per-sample control vectors shared by the channels

struct Rates
{
    double processing = 48000.0;
    double base = 48000.0;
};

struct BandRange
{
    double lowHz = 20.0;
    double highHz = 20000.0;
};

/** One chunk of work handed to a kernel.

    The drive, and the gains and step sizes a kernel derives from it, are computed in double
    precision. The reason is block-size independence: when a host chops a block with a ramping
    drive in two, the drive at the cut is rounded to a float once more, so the two halves no longer
    describe exactly the ramp of the whole. A wavefolder or a quantiser behind 30 dB of gain turns
    that last-bit difference into something measurable; whatever single-precision arithmetic in
    here added to it would push the difference between two ways of chopping the same stream
    above -100 dB. */
struct Chunk
{
    int numChannels = 0;
    int numSamples = 0;
    float* io[kMaxChannels] {};                 // in: sanitised input. out: the style's output before level compensation
    const float* feedback[kMaxChannels] {};     // sanitised feedback input, or null
    const double* drive = nullptr;              // per-sample drive, 0 .. 1
    bool driveIsConstant = true;                // every drive[i] equals drive[0]
    float* scratch[kNumScratch] {};
    float* control[kNumControl] {};
    double* wide = nullptr;                     // one double-precision working buffer
    double deviationEnergy = 0.0;               // heat meter accumulators, see meter()
    double referenceEnergy = 0.0;

    /** Heat metering: linear is the signal entering the style's core nonlinearity, shaped the signal
        leaving it, scaled so that shaped == linear for small signals. */
    void meter (const float* linear, const float* shaped) noexcept;

    /** Heat metering for a style whose "work" is not a deviation from a linear path: reports the
        signal together with a deviation that is the given fraction of its energy. */
    void meterAs (const float* signal, double deviationPerSignal) noexcept;
};

/** One style's signal chain for up to two channels. All 25 are created with the StyleProcessor and
    live as long as it does, so switching styles on the audio thread never allocates. */
class Kernel
{
public:
    virtual ~Kernel() = default;

    /** Designs the filters. Not real-time safe in general, but it must not allocate: it is also
        called from setBandRange() on the audio thread for the kernels that use the band range. */
    virtual void prepare (const Rates&, const BandRange&) noexcept = 0;
    virtual void reset() noexcept = 0;
    virtual void process (Chunk&) noexcept = 0;

    /** True if prepare() depends on the band range (Exciter, Warmth). */
    virtual bool usesBandRange() const noexcept { return false; }
};

std::unique_ptr<Kernel> makeTubeKernel (Style);
std::unique_ptr<Kernel> makeTapeKernel (Style);
std::unique_ptr<Kernel> makeIronKernel (Style);
std::unique_ptr<Kernel> makeAmpKernel (Style);
std::unique_ptr<Kernel> makeClipKernel (Style);
std::unique_ptr<Kernel> makeFoldKernel (Style);
std::unique_ptr<Kernel> makeDigitalKernel (Style);
std::unique_ptr<Kernel> makeEnhanceKernel (Style);
std::unique_ptr<Kernel> makeBrokenKernel (Style);

/** A style that is nothing but its drive gain in front of a memoryless curve with slope 1 at the
    origin. The curve works block-wise from one buffer into another. */
using ShapeBlock = void (*) (const float* in, float* out, int numSamples) noexcept;
struct DriveGain;
std::unique_ptr<Kernel> makeMemorylessKernel (const DriveGain&, ShapeBlock);
/** The same for a curve with a knee that follows the knob (KneeLaw): knee[i] belongs to in[i]. */
using KneeShapeBlock = void (*) (const float* in, const float* knee, float* out, int numSamples) noexcept;
struct KneeLaw;
std::unique_ptr<Kernel> makeMemorylessKernel (const DriveGain&, const KneeLaw&, KneeShapeBlock);

// The static curves behind StyleProcessor::transfer(), before normalisation: any scale, slope >= 0 at 0.
float transferTube (Style, float drive, float x) noexcept;
float transferTape (Style, float drive, float x) noexcept;
float transferIron (Style, float drive, float x) noexcept;
float transferAmp (Style, float drive, float x) noexcept;
float transferClip (Style, float drive, float x) noexcept;
float transferFold (Style, float drive, float x) noexcept;
float transferDigital (Style, float drive, float x) noexcept;
float transferEnhance (Style, float drive, float x) noexcept;
float transferBroken (Style, float drive, float x) noexcept;

/** The baked level-compensation curve of a style: kCompensationPoints values in dB. */
const float* compensationTable (Style) noexcept;

//======================================================================================
// Drive mapping
//======================================================================================
/** THE ONSET. Drive 0 is exactly clean by specification, so the distortion has to fall to nothing
    as the knob approaches 0: leaving 0 must not be a jump in tone. Over the first eighth of the
    travel the signal (and the feedback) is therefore turned down in front of the style and up
    again by the same factor behind it - onsetOf (drive), from 0.03 at drive 0 to exactly 1 at
    kOnsetEnd and beyond, with no corner where it arrives. Seen from the style the input is that
    much quieter, so a level-dependent nonlinearity relaxes into its linear range; the small-signal
    gain, the loop gain of the feedback and the loudness compensation are not affected.
    (30 dB is as far as it goes for a reason: the styles work in single precision, and a signal
    that sits another 30 dB further down next to a bias point would come back with its rounding
    noise raised to -80 dB. At -30 dB a style's second harmonic is down to a thirtieth and its
    third to a thousandth of what the bottom of the drive range would otherwise give.)
    StyleProcessor applies it around every kernel for which usesOnsetPad() is true. The others
    have nothing level-dependent to relax (Rectify, Bit Crush, Decimate) and fade their effect in
    with the same function instead. */
inline constexpr double kOnsetEnd = 0.125;
inline constexpr double kOnsetFloor = 0.03;

inline double onsetOf (double drive) noexcept
{
    if (drive >= kOnsetEnd)
        return 1.0;

    const double remaining = 1.0 - drive / kOnsetEnd;
    return 1.0 - (1.0 - kOnsetFloor) * remaining * remaining;
}

constexpr bool usesOnsetPad (Style style) noexcept
{
    return ! (style == Style::Rectify || style == Style::BitCrush || style == Style::Decimate);
}
/** A style's drive gain: dbAt0 .. dbAt1 along the knob, linear in dB plus an optional bend:
        dB (drive) = dbAt0 + (dbAt1 - dbAt0) * drive + bendDb * 4 drive (1 - drive).
    bendDb is what the middle of the knob has more (or, negative, less) than the straight line. The
    drive law of ARCHITECTURE.md 4.4 is voiced with these three numbers per style. */
struct DriveGain
{
    float dbAt0 = 0.0f, dbAt1 = 0.0f, bendDb = 0.0f;

    double dbAt (double drive) const noexcept
    {
        return (double) dbAt0 + (double) (dbAt1 - dbAt0) * drive + 4.0 * (double) bendDb * drive * (1.0 - drive);
    }

    float at (double drive) const noexcept { return (float) dbToGain (dbAt (drive)); }

    /** Fills out[0 .. numSamples) with the gain for every sample of the chunk. */
    void fill (const Chunk&, float* out) const noexcept;
};

/** Fills out with at0 + (at1 - at0) * drive for every sample of the chunk. */
void fillLinear (const Chunk&, float at0, float at1, float* out) noexcept;

/** The knee of a clipping style along the knob: wide at the bottom, narrowing linearly to the
    style's own hard corner at `hardFrom` and staying there.
    Why: a curve that is exactly linear below a threshold does nothing at all until the driven
    signal gets there, and then everything within a few dB - how much of the knob that takes
    depends entirely on the level of the programme. With a wide knee at low drive the corner is
    approached gradually (a quiet signal starts to round off early, a loud one is not slammed
    at once), and by the middle of the travel the corner is as hard as the style is meant to be. */
struct KneeLaw
{
    float at0, hard, hardFrom;
    float at (double drive) const noexcept
    {
        return drive >= (double) hardFrom ? hard : (float) ((double) at0 + (double) (hard - at0) * drive / (double) hardFrom);
    }
    void fill (const Chunk&, float* out) const noexcept;
};

/** out = in * gain + feedback (feedback may be null). in and out may be the same buffer. */
void applyDrive (const float* in, const float* gain, const float* feedback, float* out, int numSamples) noexcept;

//======================================================================================
// Filters. Coefficients come from ejder::BiquadCoeffs; the state is double precision and the
// loop is direct form I, whose recursion is a single fused multiply-add per sample.
//======================================================================================
struct FilterMemory
{
    double x1 = 0.0, x2 = 0.0, y1 = 0.0, y2 = 0.0;

    void reset() noexcept { x1 = x2 = y1 = y2 = 0.0; }
};

/** in and out may be the same buffer. Flushes vanishing and non-finite state at the end of the block. */
void runFilter (const BiquadCoeffs&, FilterMemory&, const float* in, float* out, int numSamples) noexcept;

/** First-order shelf with unity gain at DC: H(s) = (1 + s/wz) / (1 + s/wp). Its high-frequency gain
    is poleHz / zeroHz, so zeroHz < poleHz boosts the top and zeroHz > poleHz cuts it. */
BiquadCoeffs firstOrderShelf (double sampleRate, double zeroHz, double poleHz) noexcept;

/** The exact inverse of a minimum-phase filter (numerator and denominator swapped). */
BiquadCoeffs inverseOf (const BiquadCoeffs&) noexcept;

/** The same filter with its output multiplied by gain. */
BiquadCoeffs scaledBy (const BiquadCoeffs&, double gain) noexcept;

/** Keeps a design frequency clear of Nyquist, so one-times processing at 44.1 kHz stays well behaved. */
double belowNyquist (double sampleRate, double freqHz) noexcept;

/** DC blocker: first-order high-pass. */
BiquadCoeffs dcBlocker (double sampleRate, double cornerHz = 10.0) noexcept;

/** Peak follower with separate attack and release time constants: env tracks |in|. */
struct Follower
{
    double attack = 1.0, release = 1.0;   // one-pole coefficients per sample

    void set (double sampleRate, double attackSeconds, double releaseSeconds) noexcept;
    void run (double& state, const float* in, float* env, int numSamples) const noexcept;
};

/** Zeroes a state value that has decayed into irrelevance (so silence in gives exact silence out
    and nothing ever runs on denormals) or has become non-finite. */
inline double tidy (double v) noexcept
{
    return (std::abs (v) > 1.0e-15 && std::abs (v) < 1.0e15) ? v : 0.0;
}

//======================================================================================
// Shapers shared by several categories. Each scalar function is the definition; the block
// versions compute exactly the same thing on a buffer.
//======================================================================================
/** Valve curve S(w): slope 1 at 0, limits +/-1. The positive side (towards grid conduction) is the
    gentle algebraic sigmoid w / sqrt (1 + w^2); the negative side (towards cut-off) has the firmer
    knee w / (1 + w^4)^(1/4). The two meet with continuous curvature. */
inline float valveCurve (float w) noexcept
{
    const float w2 = w * w;
    const float soft = std::sqrt (1.0f + w2);
    const float firm = std::sqrt (std::sqrt (1.0f + w2 * w2));
    return w / (w >= 0.0f ? soft : firm);
}

/** Slope of valveCurve at a non-negative operating point. */
inline float valveSlope (float bias) noexcept
{
    const float s = 1.0f / std::sqrt (1.0f + bias * bias);
    return s * s * s;
}

/** S (u + bias) - S (bias) for bias >= 0; biasRoot is sqrt (1 + bias^2).
    Not computed as that difference: a signal far below the bias (the bottom of the drive range,
    and the onset on top of it) would be rounded to the grid of numbers near the bias when it is
    added to it - a quantiser of 24 bits below the BIAS, not below the signal. Instead, with
    x = u + bias and r (x) = sqrt (1 + x^2):
        soft side (x >= 0)   u (x + bias) / ( (x r (bias) + bias r (x)) r (x) r (bias) )
        firm side (x < 0)    (x r (bias) - bias f (x)) / (f (x) r (bias)),     f (x) = (1 + x^4)^(1/4)
    The first is the same difference with the common factor u taken out (exact for any u); on
    the firm side the two terms have opposite signs and there is nothing to cancel. */
inline float valveDifference (float u, float bias, float biasRoot) noexcept
{
    const float x = u + bias, x2 = x * x;
    const float soft = std::sqrt (1.0f + x2);
    const float firm = std::sqrt (std::sqrt (1.0f + x2 * x2));
    const bool softSide = x >= 0.0f;
    const float numerator = softSide ? u * (x + bias) : x * biasRoot - bias * firm;
    const float denominator = softSide ? (x * biasRoot + bias * soft) * soft * biasRoot : firm * biasRoot;
    return numerator / std::max (denominator, 1.0e-30f);
}

/** A valve stage working around a bias point: (S (u + bias) - S (bias)) / S'(restBias).
    Subtracting S (bias) analytically keeps the output centred while the bias moves, so a
    level-dependent bias shift changes the wave shape without thumping. bias >= 0. */
inline float valveStage (float u, float bias, float restBias) noexcept
{
    return valveDifference (u, bias, std::sqrt (1.0f + bias * bias)) / valveSlope (restBias);
}

/** Block version of valveStage with a per-sample bias (bias >= 0). in and out may be the same. */
void valveStageBlock (const float* in, const float* bias, float restBias, float* out, int numSamples) noexcept;

/** Block version of valveStage with a fixed bias. */
void valveStageBlock (const float* in, float bias, float* out, int numSamples) noexcept;

/** Push-pull pair of tanh devices biased b apart, with a slight mismatch m between the halves:
        P (v) = ( (1+m) tanh (v + b) + (1-m) tanh (v - b) ) / 2  -  m tanh (b),     scaled to slope 1 at 0.
    The two halves cancel each other's even harmonics (m leaves a trace) and, for b near 0.66, the
    cubic term as well: a wide clean region that runs into soft, symmetric compression.

    It is evaluated in the equivalent form, with T = tanh (v),
        P (v) = T (A - B T) / (A + C T^2),     A = 1 + cosh 2b,   B = m sinh 2b,   C = 1 - cosh 2b:
    one transcendental instead of two, a denominator that never falls below 2, full precision
    for small signals, and P (0) exactly 0 rather than the rounding error of two large terms that
    should cancel. */
struct PushPull
{
    float bias = 0.5f, mismatch = 0.0f;

    float operator() (float v) const noexcept;

    /** in and out may be the same buffer. */
    void run (const float* in, float* out, int numSamples) const noexcept;
};

/** Hard clip to low .. high whose corners are rounded by a parabola reaching knee to either side of
    each limit: exactly linear in between, exactly flat beyond, continuous slope everywhere. */
inline float kneeClip (float u, float low, float high, float knee) noexcept
{
    const float intoTop = std::min (std::max (u - (high - knee), 0.0f), 2.0f * knee);
    const float intoBottom = std::min (std::max ((low + knee) - u, 0.0f), 2.0f * knee);
    const float scale = 0.25f / knee;
    return std::min (std::max (u, low - knee), high + knee) - scale * intoTop * intoTop + scale * intoBottom * intoBottom;
}

/** Wave folding: the input is reflected at +1 and -1 as often as it takes - a triangle wave of
    period 4 through (0, 0), (1, 1) and (3, -1).
    Computed as "the part inside +/-1, minus what the excess folds back": for |u| <= 1 the excess
    is zero and the result is u itself, bit for bit, where wrapping the whole input into one
    period would leave a quiet signal with the absolute precision of a number near 1. */
inline float triangleFold (float u) noexcept
{
    const float inside = std::min (std::max (u, -1.0f), 1.0f);
    const float excess = std::abs (u - inside);
    const float wrapped = excess - 4.0f * std::floor (excess * 0.25f);  // 0 .. 4
    const float foldedBack = 2.0f - std::abs (wrapped - 2.0f);          // 0 .. 2 .. 0
    return inside - std::copysign (foldedBack, u);
}

/** Mid-tread quantiser with stepsPerUnit steps per unit, saturating at +/-1 like fixed-point
    arithmetic. The risers of the staircase are not vertical: each is a ramp reaching `riser`
    steps to either side of the point where an ideal quantiser would jump. The treads stay flat
    and the sound stays stepped, but the curve is continuous, which matters when the step size
    moves: a rounding difference in the last bit of a control can then change the output by a few
    last bits only (the riser's slope, 1 / (2 riser), times as many), not by a whole step. */
inline float quantise (float x, float stepsPerUnit, float riser) noexcept
{
    const float v = std::min (std::max (x, -1.0f), 1.0f) * stepsPerUnit;
    const float level = std::floor (v + 0.5f);
    const float t = v - level; // -0.5 .. +0.5: position on the tread
    const float intoRiser = std::max (std::abs (t) - (0.5f - riser), 0.0f);
    return (level + std::copysign (intoRiser * (0.5f / riser), t)) / stepsPerUnit;
}

/** out = tanh (in). in and out may be the same buffer. */
void tanhBlock (const float* in, float* out, int numSamples) noexcept;

/** The gentlest sigmoid in the collection: w / sqrt (1 + w^2). in and out may be the same buffer. */
inline float softSigmoid (float w) noexcept
{
    const float w2 = w * w; // a statement of its own, as in valveCurve: both then round identically
    return w / std::sqrt (1.0f + w2);
}
void softSigmoidBlock (const float* in, float* out, int numSamples) noexcept;

} // namespace styles
} // namespace ejder
