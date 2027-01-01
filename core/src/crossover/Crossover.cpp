// Crossover: minimum-phase (recursive) and linear-phase (FIR) band splitting.
//
// Layout of this file
//   1. Shared helpers       sample-rate layout, sanitising, prototype magnitudes
//   2. MinimumPhaseBank     trapezoidal state-variable filters, all-pass compensated topology
//   3. LinearPhaseEngine    FIR design by frequency sampling + partitioned FFT convolution
//   4. Crossover::Impl      smoothing, the event lattice on the sample clock, process()
//
// Everything that happens at "control rate" is driven by one absolute sample counter: the stream
// is cut into chunks at multiples of Layout::slotSize, and smoothing ticks, convolution hops and
// slices of filter-design work are attached to those positions. The output therefore does not
// depend on how the host chops the stream into blocks, and nothing is ever handed to another
// thread: a render is reproducible sample for sample, in real time or offline.

#include "ejder/Crossover.h"

#include "ejder/Basics.h"
#include "ejder/FFT.h"

#include <Accelerate/Accelerate.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <new>
#include <vector>

#if defined (__SSE2__)
 #include <xmmintrin.h>
#endif

namespace ejder
{
namespace
{

//======================================================================================
// 1. Shared helpers
//======================================================================================

/** Longest run of samples processed without looking at the event lattice. */
constexpr int kMaxChunk = 32;

/** Time constant of the one-pole smoother that every crossover frequency runs through, in the
    log-frequency domain. Short enough to follow a 40 Hz LFO (-1 dB of depth), long enough to
    turn a stepped control signal into a glide. */
constexpr double kSmoothingSeconds = 0.002;

/** The smoother snaps to its target inside this distance (in nepers: about 0.0002 cents). */
constexpr double kSnapDistance = 1.0e-7;

/** The linear-phase FIRs span this many partitions of Layout::blockSize samples. */
constexpr int kNumPartitions = 30;

/** A filter design is cut into this many slices of work (see LinearPhaseEngine::runDesignUnit). */
constexpr int kDesignUnits = 8;

/** Fraction of each half of the FIR that is tapered to zero (Tukey window). Measured: tapering
    more than this smears the pass-band of the low-pass, which is the stop-band of the band above
    it; not tapering at all leaves a step at the ends of long (low-frequency) responses. */
constexpr double kWindowTaper = 0.1;

/** Sizes that scale with the sample-rate family, so that everything lasts the same time in
    milliseconds at 44.1 / 48 kHz and at their multiples. */
struct Layout
{
    int blockSize = 128;       // B: FFT partition size = hop of the convolution and of the filter blend
    int controlInterval = 32;  // samples between smoothing ticks (B / 4)
    int slotSize = 32;         // granularity of the event lattice (at most kMaxChunk)
    int halfLength = 1920;     // index of the FIR's centre tap = taps on either side of it, plus one
    int latency = 2048;        // halfLength + blockSize
    int designPoints = 4096;   // frequency samples of a filter design (length of its cosine transform)
    int blockFftOrder = 8;     // log2 (2 * blockSize)
};

Layout layoutFor (double sampleRate) noexcept
{
    int shift = 0; // 0: 22.05 / 24 kHz, 1: 44.1 / 48, 2: 88.2 / 96, 3: 176.4 / 192, 4: 352.8 / 384
    for (double limit = 30000.0; shift < 4 && sampleRate >= limit; limit *= 2.0)
        ++shift;

    Layout l;
    l.blockSize = 64 << shift;
    l.controlInterval = l.blockSize / 4;
    l.slotSize = std::min (l.controlInterval, kMaxChunk);
    l.halfLength = l.blockSize * (kNumPartitions / 2);
    l.latency = l.halfLength + l.blockSize;
    l.designPoints = 32 * l.blockSize;
    l.blockFftOrder = 7 + shift;
    return l;
}

/** Clamp that maps NaN to the lower bound instead of passing it on. */
double clampFinite (double v, double lo, double hi) noexcept
{
    return v >= lo ? (v <= hi ? v : hi) : lo;
}

double maxCrossoverHzFor (double sampleRate) noexcept
{
    // 0.45 fs keeps the prewarped gain tan (pi f / fs) below 6.4 at low sample rates.
    return std::max (kMinCrossoverHz * 4.0, std::min (kMaxCrossoverHz, 0.45 * sampleRate));
}

/** The frequency ratio of the bilinear transform: the analog prototype is evaluated at
    s = j w with w = tan (pi f / fs) / tan (pi fc / fs). Infinite at the Nyquist frequency. */
double warpedRatio (double freqHz, double crossoverHz, double sampleRate) noexcept
{
    const double f = clampFinite (freqHz, 0.0, 0.5 * sampleRate);
    if (f >= 0.5 * sampleRate)
        return std::numeric_limits<double>::infinity();
    return std::tan (kPi * f / sampleRate) / std::tan (kPi * crossoverHz / sampleRate);
}

/** |low-pass| of the prototype: first order, or Linkwitz-Riley = squared Butterworth.
    Exact at both ends: 1 for w = 0, 0 for w = infinity. */
double lowpassMagnitude (CrossoverSlope slope, double w) noexcept
{
    const double w2 = w * w;
    switch (slope)
    {
        case CrossoverSlope::dB6:  return 1.0 / std::sqrt (1.0 + w2);
        case CrossoverSlope::dB12: return 1.0 / (1.0 + w2);
        case CrossoverSlope::dB24: return 1.0 / (1.0 + w2 * w2);
        case CrossoverSlope::dB48: break;
    }
    return 1.0 / (1.0 + w2 * w2 * w2 * w2);
}

/** |high-pass| of the prototype: the low-pass mirrored on the logarithmic frequency axis. */
double highpassMagnitude (CrossoverSlope slope, double w) noexcept
{
    return w > 0.0 ? lowpassMagnitude (slope, 1.0 / w) : 0.0;
}

void copySanitised (const float* source, float* dest, int numSamples) noexcept
{
    for (int i = 0; i < numSamples; ++i)
    {
        const float v = source[i];
        dest[i] = std::abs (v) <= Crossover::kMaxInputMagnitude ? v : 0.0f; // false for NaN and Inf too
    }
}

/** Makes the processor flush denormals to zero for the lifetime of the object: decaying filter
    tails then end in true zeros instead of crawling through the (on some CPUs much slower)
    denormal range, and no denormal float ever reaches the band outputs. */
class ScopedFlushDenormals
{
public:
    ScopedFlushDenormals() noexcept : saved (read()) { write (saved | flushBits); }
    ~ScopedFlushDenormals() noexcept { write (saved); }

    ScopedFlushDenormals (const ScopedFlushDenormals&) = delete;
    ScopedFlushDenormals& operator= (const ScopedFlushDenormals&) = delete;

private:
   #if defined (__aarch64__)
    static constexpr uint64_t flushBits = 1ull << 24; // FPCR.FZ
    static uint64_t read() noexcept { return __builtin_arm_rsr64 ("fpcr"); }
    static void write (uint64_t v) noexcept { __builtin_arm_wsr64 ("fpcr", v); }
   #elif defined (__SSE2__)
    static constexpr uint64_t flushBits = 0x8040; // MXCSR flush-to-zero | denormals-are-zero
    static uint64_t read() noexcept { return _mm_getcsr(); }
    static void write (uint64_t v) noexcept { _mm_setcsr ((unsigned int) v); }
   #else
    static constexpr uint64_t flushBits = 0;
    static uint64_t read() noexcept { return 0; }
    static void write (uint64_t) noexcept {}
   #endif

    const uint64_t saved;
};

//======================================================================================
// 2. Minimum-phase filter bank
//======================================================================================
//
// Every filter is a trapezoidal-integrator ("TPT" / zero-delay-feedback) structure with the
// prewarped gain g = tan (pi fc / fs). Its transfer functions are exactly the bilinear transforms
// of the analog prototypes, so the algebra of the analog crossover carries over to the digital
// one without approximation:
//
//   first order        L = 1/(1+s),         H = s/(1+s),           L + H = 1
//   Linkwitz-Riley 2   L = 1/(1+s)^2,       H = -s^2/(1+s)^2,      L + H = (1-s)/(1+s)
//   Linkwitz-Riley 4   L = 1/B2(s)^2,       H = s^4/B2(s)^2,       L + H = B2(-s)/B2(s)
//   Linkwitz-Riley 8   L = 1/B4(s)^2,       H = s^8/B4(s)^2,       L + H = B4(-s)/B4(s)
//
// (Bn = Butterworth polynomial of order n; Bn(s) Bn(-s) = 1 + (-1)^n s^2n is what makes the sums
// collapse to all-passes of half the order.) Splitting sequentially from the bottom,
//
//   band k = [ product of A_j, j > k ]  L_k  [ product of H_j, j < k ]  x,     A_j = L_j + H_j,
//
// telescopes to   sum of bands = [ product of all A_j ] x :  an all-pass, whatever the band count.
//
// The structure was chosen over direct-form biquads for two reasons. Its coefficients may change
// every sample without the filter misbehaving, which is what a modulated crossover needs; and in
// double precision it has no trouble with a 30 Hz corner at 384 kHz, where g is 0.00025.
//
// Both channels are processed at once in the two lanes of a 128-bit vector (a mono stream leaves
// the second lane at zero).

typedef double Vec2 __attribute__ ((vector_size (16)));

inline Vec2 splat (double v) noexcept { return Vec2 { v, v }; }

constexpr double kSqrt2 = 1.4142135623730951;
/** Damping (1/Q) of the two second-order sections of a 4th-order Butterworth filter. */
constexpr double kButter4DampA = 1.8477590650225735; // 2 cos (pi / 8)
constexpr double kButter4DampB = 0.7653668647301796; // 2 cos (3 pi / 8)

struct Svf
{
    Vec2 ic1 { 0.0, 0.0 }, ic2 { 0.0, 0.0 };
};

/** Coefficients of one second-order section with damping k = 1/Q:
    a1 = 1 / (1 + g (g + k)), a2 = g a1, a3 = g a2, plus two values derived from them. */
struct SvfCoefs
{
    Vec2 a1 { 1.0, 1.0 }, a2 { 0.0, 0.0 }, a3 { 0.0, 0.0 };
    Vec2 oneMinusA3 { 1.0, 1.0 };  // 1 - a3
    Vec2 allpassGain { 1.0, 1.0 }; // 1 - 2 k a2

    void set (double g, double damping) noexcept
    {
        const double c1 = 1.0 / (1.0 + g * (g + damping));
        const double c2 = g * c1;
        const double c3 = g * c2;
        a1 = splat (c1);
        a2 = splat (c2);
        a3 = splat (c3);
        oneMinusA3 = splat (1.0 - c3);
        allpassGain = splat (1.0 - 2.0 * damping * c2);
    }
};

// The state-variable filter (A. Simper's trapezoidal formulation) computes, per sample,
//     band = a1 ic1 + a2 (x - ic2)            low = ic2 + a2 ic1 + a3 (x - ic2)
//     ic1 <- 2 band - ic1                     ic2 <- 2 low - ic2
// and its outputs are  low = 1/(s^2 + k s + 1),  band = s/(...),  high = x - k band - low,
// all-pass = x - 2 k band.
//
// The functions below evaluate the same equations with the state-only part ("base": the outputs
// for x = 0) separated from the part that depends on the input, so that every output is a single
// multiply-add away from x:
//     band = base.band + a2 x      low = base.low + a3 x
//     high = a1 x - (k base.band + base.low)              (because 1 - k a2 - a3 = a1)
//     all-pass = (1 - 2 k a2) x - 2 k base.band
// This matters because a sample runs through a chain of up to 20 sections before the top band
// is known: with the textbook ordering the processor waits for that chain, three or four
// operations per section, and cannot start on the next sample in the meantime.

struct SvfBase
{
    Vec2 band, low;
};

inline SvfBase svfBase (const Svf& s, const SvfCoefs& c) noexcept
{
    return { c.a1 * s.ic1 - c.a2 * s.ic2, c.oneMinusA3 * s.ic2 + c.a2 * s.ic1 };
}

inline void svfUpdate (Svf& s, const SvfCoefs& c, const SvfBase& base, Vec2 x) noexcept
{
    s.ic1 = 2.0 * (base.band + c.a2 * x) - s.ic1;
    s.ic2 = 2.0 * (base.low + c.a3 * x) - s.ic2;
}

inline Vec2 svfLow (Svf& s, const SvfCoefs& c, Vec2 x) noexcept
{
    const SvfBase base = svfBase (s, c);
    svfUpdate (s, c, base, x);
    return base.low + c.a3 * x;
}

inline Vec2 svfHigh (Svf& s, const SvfCoefs& c, double damping, Vec2 x) noexcept
{
    const SvfBase base = svfBase (s, c);
    svfUpdate (s, c, base, x);
    return c.a1 * x - (damping * base.band + base.low);
}

inline Vec2 svfAllpass (Svf& s, const SvfCoefs& c, double damping, Vec2 x) noexcept
{
    const SvfBase base = svfBase (s, c);
    svfUpdate (s, c, base, x);
    return c.allpassGain * x - (2.0 * damping) * base.band;
}

struct LowHigh
{
    Vec2 low, high;
};

/** Both sides of one section at once. */
inline LowHigh svfSplit (Svf& s, const SvfCoefs& c, double damping, Vec2 x) noexcept
{
    const SvfBase base = svfBase (s, c);
    svfUpdate (s, c, base, x);
    return { base.low + c.a3 * x, c.a1 * x - (damping * base.band + base.low) };
}

/** First-order low-pass 1/(1+s) with gain G = g / (1 + g):  low = G x + (1 - G) state. */
struct OnePoleCoefs
{
    Vec2 gain { 0.0, 0.0 }, oneMinusGain { 1.0, 1.0 };

    void set (double g) noexcept
    {
        const double c = g / (1.0 + g);
        gain = splat (c);
        oneMinusGain = splat (1.0 - c);
    }
};

inline Vec2 onePoleLow (Vec2& state, const OnePoleCoefs& c, Vec2 x) noexcept
{
    const Vec2 low = c.oneMinusGain * state + c.gain * x;
    state = 2.0 * low - state;
    return low;
}

struct CrossoverCoefs
{
    SvfCoefs svf[2];
    OnePoleCoefs onePole;

    void set (CrossoverSlope slope, double g) noexcept
    {
        switch (slope)
        {
            case CrossoverSlope::dB6:
                onePole.set (g);
                break;
            case CrossoverSlope::dB12:
                svf[0].set (g, 2.0);
                onePole.set (g);
                break;
            case CrossoverSlope::dB24:
                svf[0].set (g, kSqrt2);
                break;
            case CrossoverSlope::dB48:
                svf[0].set (g, kButter4DampA);
                svf[1].set (g, kButter4DampB);
                break;
        }
    }
};

/** The path of one prewarped gain g between control ticks: a uniform cubic B-spline through the
    values handed over at the ticks, evaluated per sample by forward differences (three additions).

    Why not a straight line between ticks: its corners recur at the tick rate (1.4 .. 1.5 kHz) and
    put side-bands at that spacing around every partial near the crossover. The cubic B-spline is
    twice continuously differentiable and rejects those images with sinc^4 instead of sinc^2.
    Measured with test_crossover_modulation (40 Hz sweep over two octaves, residue above 6 kHz
    relative to the signal): coefficients stepped at the ticks -55 dB, straight lines -97 dB,
    this spline -150 dB, which is the noise floor of the float outputs.
    The spline never leaves the range spanned by its control points, so g stays positive, and it
    settles on the last value exactly three ticks after the values stop changing. The price is
    two ticks (1.3 ms) of lag. */
struct Glide
{
    double p[4] { 0.0, 0.0, 0.0, 0.0 }; // control points, oldest first
    double g = 0.0, d1 = 0.0, d2 = 0.0, d3 = 0.0;
    bool moving = false;

    void snap (double value) noexcept
    {
        p[0] = p[1] = p[2] = p[3] = g = value;
        d1 = d2 = d3 = 0.0;
        moving = false;
    }

    /** Appends the value of a new tick and starts the next spline segment; h = 1 / samples per tick. */
    void push (double value, double h) noexcept
    {
        p[0] = p[1];
        p[1] = p[2];
        p[2] = p[3];
        p[3] = value;
        moving = ! (p[0] == p[1] && p[1] == p[2] && p[2] == p[3]);

        if (! moving)
        {
            g = value;
            d1 = d2 = d3 = 0.0;
            return;
        }

        // Segment polynomial c0 + c1 u + c2 u^2 + c3 u^3, u = 0 .. 1.
        const double c0 = (p[0] + 4.0 * p[1] + p[2]) / 6.0;
        const double c1 = (p[2] - p[0]) * 0.5;
        const double c2 = (p[0] - 2.0 * p[1] + p[2]) * 0.5;
        const double c3 = (p[3] - p[0] + 3.0 * (p[1] - p[2])) / 6.0;
        const double h2 = h * h, h3 = h2 * h;
        g = c0;
        d1 = c1 * h + c2 * h2 + c3 * h3;
        d2 = 2.0 * c2 * h2 + 6.0 * c3 * h3;
        d3 = 6.0 * c3 * h3;
    }

    void step() noexcept
    {
        g += d1;
        d1 += d2;
        d2 += d3;
    }
};

class MinimumPhaseBank
{
public:
    void setControlInterval (int samplesPerTick) noexcept { tickStep = 1.0 / (double) samplesPerTick; }

    void clearState() noexcept
    {
        for (auto& crossover : split)
            for (auto& s : crossover)
                s = Svf {};
        for (auto& band : compensation)
            for (auto& crossover : band)
                for (auto& s : crossover)
                    s = Svf {};
    }

    /** Jumps a crossover to a prewarped gain without gliding. */
    void snap (int crossover, CrossoverSlope slope, double g) noexcept
    {
        glides[crossover].snap (g);
        coefs[crossover].set (slope, g);
    }

    bool isMoving (int crossover) const noexcept { return glides[crossover].moving; }
    double lastTarget (int crossover) const noexcept { return glides[crossover].p[3]; }

    /** Control tick: the next value of a crossover's prewarped gain. */
    void pushTarget (int crossover, CrossoverSlope slope, double g) noexcept
    {
        Glide& glide = glides[crossover];
        glide.push (g, tickStep);
        if (! glide.moving)
            coefs[crossover].set (slope, glide.g); // settled: exact coefficients from now on
    }

    /** Call after the pushTarget() calls of a tick. */
    void finishTick (int numCrossovers) noexcept
    {
        anyMoving = false;
        for (int j = 0; j < numCrossovers; ++j)
            anyMoving = anyMoving || glides[j].moving;
    }

    /** Splits one chunk. in1 must be valid (silence for a mono stream); out0 / out1 hold one
        pointer per band for the two channels. */
    void process (CrossoverSlope slope, int numCrossovers, const float* in0, const float* in1, int numSamples,
                  float* const* out0, float* const* out1) noexcept
    {
        switch (slope)
        {
            case CrossoverSlope::dB6:  run<CrossoverSlope::dB6> (numCrossovers, in0, in1, numSamples, out0, out1); break;
            case CrossoverSlope::dB12: run<CrossoverSlope::dB12> (numCrossovers, in0, in1, numSamples, out0, out1); break;
            case CrossoverSlope::dB24: run<CrossoverSlope::dB24> (numCrossovers, in0, in1, numSamples, out0, out1); break;
            case CrossoverSlope::dB48: run<CrossoverSlope::dB48> (numCrossovers, in0, in1, numSamples, out0, out1); break;
        }
    }

private:
    template <CrossoverSlope slope>
    void run (int numCrossovers, const float* in0, const float* in1, int numSamples,
              float* const* out0, float* const* out1) noexcept
    {
        Vec2 probe { 0.0, 0.0 };

        for (int i = 0; i < numSamples; ++i)
        {
            if (anyMoving)
                for (int j = 0; j < numCrossovers; ++j)
                    if (glides[j].moving)
                    {
                        coefs[j].set (slope, glides[j].g);
                        glides[j].step();
                    }

            Vec2 rest { (double) in0[i], (double) in1[i] };
            Vec2 band[kMaxBands];

            // Sequential split from the bottom: band j takes the low side, the rest moves on.
            for (int j = 0; j < numCrossovers; ++j)
            {
                const CrossoverCoefs& c = coefs[j];
                Svf* const s = split[j];

                if constexpr (slope == CrossoverSlope::dB6)
                {
                    const Vec2 low = onePoleLow (s[0].ic1, c.onePole, rest);
                    band[j] = low;
                    rest = rest - low;
                }
                else if constexpr (slope == CrossoverSlope::dB12)
                {
                    // One section with damping 2 (two coincident real poles) yields 1/(1+s)^2 and
                    // s^2/(1+s)^2 together. The high side is taken inverted.
                    const LowHigh t = svfSplit (s[0], c.svf[0], 2.0, rest);
                    band[j] = t.low;
                    rest = -t.high;
                }
                else if constexpr (slope == CrossoverSlope::dB24)
                {
                    // The first Butterworth section is shared by the low and the high path.
                    const LowHigh t = svfSplit (s[0], c.svf[0], kSqrt2, rest);
                    band[j] = svfLow (s[1], c.svf[0], t.low);
                    rest = svfHigh (s[2], c.svf[0], kSqrt2, t.high);
                }
                else
                {
                    const LowHigh t = svfSplit (s[0], c.svf[0], kButter4DampA, rest);
                    Vec2 low = t.low, high = t.high;
                    low = svfLow (s[1], c.svf[1], low);
                    low = svfLow (s[2], c.svf[0], low);
                    low = svfLow (s[3], c.svf[1], low);
                    high = svfHigh (s[4], c.svf[1], kButter4DampB, high);
                    high = svfHigh (s[5], c.svf[0], kButter4DampA, high);
                    high = svfHigh (s[6], c.svf[1], kButter4DampB, high);
                    band[j] = low;
                    rest = high;
                }
            }

            band[numCrossovers] = rest;

            // Phase compensation: band k through the all-pass of every crossover above it.
            // (First-order pairs sum to the input itself and need none.)
            if constexpr (slope != CrossoverSlope::dB6)
            {
                for (int k = 0; k + 1 < numCrossovers; ++k)
                {
                    Vec2 v = band[k];
                    for (int j = k + 1; j < numCrossovers; ++j)
                    {
                        const CrossoverCoefs& c = coefs[j];
                        Svf* const s = compensation[k][j];

                        if constexpr (slope == CrossoverSlope::dB12)
                        {
                            v = 2.0 * onePoleLow (s[0].ic1, c.onePole, v) - v; // (1-s)/(1+s)
                        }
                        else if constexpr (slope == CrossoverSlope::dB24)
                        {
                            v = svfAllpass (s[0], c.svf[0], kSqrt2, v);
                        }
                        else
                        {
                            v = svfAllpass (s[0], c.svf[0], kButter4DampA, v);
                            v = svfAllpass (s[1], c.svf[1], kButter4DampB, v);
                        }
                    }
                    band[k] = v;
                }
            }

            for (int b = 0; b <= numCrossovers; ++b)
            {
                out0[b][i] = (float) band[b][0];
                out1[b][i] = (float) band[b][1];
            }

            if (i == numSamples - 1)
                for (int b = 0; b <= numCrossovers; ++b)
                    probe += band[b];
        }

        // Second line of defence (the input is sanitised before it gets here): should a
        // non-finite value ever reach the state, every band shows it at once. Flush.
        if (! std::isfinite (probe[0] + probe[1]))
            clearState();
    }

    // split[j]: the sections of crossover j (1 for 6 / 12 dB, 3 for 24 dB, 7 for 48 dB per octave).
    // compensation[k][j]: the all-pass of crossover j in the path of band k (j > k).
    Svf split[kMaxCrossovers][7];
    Svf compensation[kMaxCrossovers - 1][kMaxCrossovers][2];
    CrossoverCoefs coefs[kMaxCrossovers];
    Glide glides[kMaxCrossovers];
    double tickStep = 1.0 / 32.0;
    bool anyMoving = false;
};

//======================================================================================
// 3. Linear-phase engine
//======================================================================================
//
// FIR design. The target of a low-pass is the zero-phase magnitude L(f) of section 1. It is
// sampled at the designPoints frequencies (k + 1/2) fs / (2 designPoints), which a single cosine
// transform (DCT-II) turns into one half of the symmetric impulse response:
//     h[m] ~ sum_k L(f_k) cos (pi m (2k + 1) / (2 designPoints)).
// That is the inverse DFT of the full, even spectrum, at half the cost. The response is then cut
// to +-halfLength taps with a Tukey window and scaled to unit DC gain (so every band above the
// lowest has an exact zero at DC). Sampling the spectrum makes the impulse response periodic in
// 2 * designPoints samples, more than twice the FIR length, which keeps that time aliasing far
// below the truncation error.
// What limits the accuracy is the FIR length alone: 2 * halfLength - 1 = 3839 taps (80 ms) at
// 48 kHz. Responses that have rung out within +-40 ms are reproduced to float precision; steep
// slopes at the lowest frequencies are truncated and come out shallower than the target (the
// test and bench programs print the numbers).
//
// Convolution. Uniformly partitioned overlap-save: every blockSize input samples one forward FFT
// of the last 2 * blockSize samples joins a ring of kNumPartitions spectra (shared by all
// low-passes); a low-pass block is the inverse FFT of sum_p X[t-p] H[p]. Block processing delays
// the result by blockSize samples; the FIR's centre sits at halfLength; the dry path for the top
// band is delayed by latency = blockSize + halfLength, so the total is exact.
// The engine has no recursive state, so a new filter is valid from its first block.
//
// Spreading the load. All terms of that sum except the newest (p = 0) involve spectra that are
// already there when a hop begins. For the filters that are certain to be needed at the next
// boundary they are accumulated ahead of time, a few partitions per slot of the event lattice,
// so that the boundary itself only has to add one partition and run the inverse FFT. (A filter
// that has just been designed, and all filters after a structural change, are summed in one go
// at the boundary. Both ways add the terms in the same order, so the result does not depend on
// which one was taken.)
//
// Moving a frequency. At a hop boundary, a crossover whose smoothed frequency differs from the
// one its newest filter was designed for starts a new design. The work is cut into kDesignUnits
// slices which run at fixed positions of the event lattice during that hop. From the next
// boundary on the new filter takes part in the output: every hop blends the outputs of the last
// three designs with the weights of a quadratic B-spline,
//
//     (1-u)^2 / 2,     1/2 + u - u^2,     u^2 / 2          (u = 0 .. 1 across the hop),
//
// which sum to one and join from hop to hop in value and in slope. A single change of frequency
// thus becomes an S-shaped cross-fade over two hops; a frequency that keeps moving is followed
// the way a smoothing spline follows its control points, about 2.5 hops (7 ms) behind.
// Why not simply cross-fade linearly from each design to the next: that has a corner at every
// hop boundary. The spline has none, and it rejects the images of the control signal at
// multiples of the hop rate with sinc^3 instead of sinc^2.
// Only designs that differ are convolved: one when nothing moves, two for a single change,
// three while a frequency keeps moving.

class LinearPhaseEngine
{
public:
    LinearPhaseEngine() = default;

    ~LinearPhaseEngine()
    {
        if (designTransform != nullptr)
            vDSP_DFT_DestroySetup (designTransform);
    }

    LinearPhaseEngine (const LinearPhaseEngine&) = delete;
    LinearPhaseEngine& operator= (const LinearPhaseEngine&) = delete;

    void prepare (const Layout& newLayout, double newSampleRate, int newNumChannels)
    {
        layout = newLayout;
        sampleRate = newSampleRate;
        numChannels = newNumChannels;

        const int B = layout.blockSize, N = layout.designPoints, Lh = layout.halfLength;
        bins = B + 1;

        blockFft = std::make_unique<FFTf> (layout.blockFftOrder);

        if (designTransform != nullptr)
            vDSP_DFT_DestroySetup (designTransform);
        designTransform = vDSP_DCT_CreateSetup (nullptr, (vDSP_Length) N, vDSP_DCT_II);
        if (designTransform == nullptr)
            throw std::bad_alloc();

        tanSquared.resize ((size_t) N);
        for (int k = 0; k < N; ++k)
        {
            const double t = std::tan (kPi * ((double) k + 0.5) / (double) (2 * N));
            tanSquared[(size_t) k] = (float) (t * t);
        }

        window.resize ((size_t) Lh + 1);
        for (int m = 0; m <= Lh; ++m)
        {
            const double u = (double) m / (double) Lh;
            window[(size_t) m] = (float) (u <= 1.0 - kWindowTaper ? 1.0
                                                                   : 0.5 + 0.5 * std::cos (kPi * (u - (1.0 - kWindowTaper)) / kWindowTaper));
        }
        window[(size_t) Lh] = 0.0f;

        grid.assign ((size_t) N, 0.0f);
        impulse.assign ((size_t) N, 0.0f);
        segment.assign ((size_t) (2 * B), 0.0f);
        frame.assign ((size_t) (2 * B), 0.0f);
        for (auto& t : time)
            t.assign ((size_t) (2 * B), 0.0f);
        accRe.assign ((size_t) bins, 0.0f);
        accIm.assign ((size_t) bins, 0.0f);

        blendOld.resize ((size_t) B);
        blendNew.resize ((size_t) B);
        for (int i = 0; i < B; ++i)
        {
            const double u = (double) (i + 1) / (double) B;
            blendOld[(size_t) i] = (float) (0.5 * (1.0 - u) * (1.0 - u));
            blendNew[(size_t) i] = (float) (0.5 * u * u);
        }

        alternating.resize ((size_t) bins);
        for (int k = 0; k < bins; ++k)
            alternating[(size_t) k] = (k & 1) != 0 ? -1.0f : 1.0f;

        int ringSize = 1;
        while (ringSize < layout.latency + 2 * B)
            ringSize <<= 1;
        ringMask = ringSize - 1;

        channels.assign ((size_t) numChannels, Channel {});
        for (auto& c : channels)
        {
            c.ring.assign ((size_t) ringSize, 0.0f);
            c.fdlRe.assign ((size_t) (kNumPartitions * bins), 0.0f);
            c.fdlIm.assign ((size_t) (kNumPartitions * bins), 0.0f);
            c.low.assign ((size_t) (kMaxCrossovers * B), 0.0f);
            c.tailRe.assign ((size_t) (kMaxCrossovers * 2 * bins), 0.0f);
            c.tailIm.assign ((size_t) (kMaxCrossovers * 2 * bins), 0.0f);
        }

        for (auto& f : filters)
        {
            for (auto& set : f.sets)
            {
                set.re.assign ((size_t) (kNumPartitions * bins), 0.0f);
                set.im.assign ((size_t) (kNumPartitions * bins), 0.0f);
                set.valid = false;
            }
            f.settleOn (0);
            f.designing = false;
        }

        slotsPerHop = B / layout.slotSize;
        fdlHead = 0;
        tailProgress = -1;
    }

    /** Forgets the signal history (not the filters). */
    void clearSignal() noexcept
    {
        for (auto& c : channels)
        {
            std::fill (c.ring.begin(), c.ring.end(), 0.0f);
            std::fill (c.fdlRe.begin(), c.fdlRe.end(), 0.0f);
            std::fill (c.fdlIm.begin(), c.fdlIm.end(), 0.0f);
            std::fill (c.low.begin(), c.low.end(), 0.0f);
        }
        fdlHead = 0;
        tailProgress = -1;
    }

    /** Drops any design in progress and any blend under way: every crossover is left with its
        newest finished filter alone. */
    void settle() noexcept
    {
        for (auto& f : filters)
        {
            f.designing = false;
            f.settleOn (f.blend[2]);
        }
        tailProgress = -1; // whatever was summed ahead belongs to the old state of affairs
    }

    /** Makes sure crossover c has a finished filter for this slope and frequency, designing it
        on the spot if necessary, and uses it alone. For structural changes and reset(), not for
        moving frequencies. Call settle() first. */
    void designNow (int crossover, CrossoverSlope slope, double logHz) noexcept
    {
        Filter& f = filters[crossover];
        const FilterSet& newest = f.sets[f.blend[2]];
        if (newest.valid && newest.slope == slope && newest.logHz == logHz)
            return;

        beginDesign (crossover, slope, logHz);
        for (int unit = 0; unit < kDesignUnits; ++unit)
            runDesignUnit (crossover, unit);
        f.designing = false;
        f.settleOn (f.designSet);
    }

    /** Stores a chunk of input. Runs in both modes, so the history is already there when the
        mode switches to linear phase. */
    void pushInput (int channel, const float* x, int numSamples, int64_t counter) noexcept
    {
        float* const ring = channels[(size_t) channel].ring.data();
        const int start = (int) (counter & ringMask);
        const int first = std::min (numSamples, ringMask + 1 - start);
        std::memcpy (ring + start, x, (size_t) first * sizeof (float));
        std::memcpy (ring, x + first, (size_t) (numSamples - first) * sizeof (float));
    }

    /** Hop boundary (counter is a multiple of blockSize; all samples before it are in the ring).
        Always analyses the newest block. With numCrossovers >= 0 the engine is live: designs that
        were finished during the last hop join the blend, the low-pass blocks of the next hop are
        computed, and new designs are started for the crossovers whose smoothed frequency has
        moved. With numCrossovers < 0 (minimum-phase mode) only the spectrum ring is kept up to
        date, so that a switch to linear phase finds its history complete. */
    void finishHop (int64_t counter, int numCrossovers, CrossoverSlope slope, const double* smoothedLogHz) noexcept
    {
        const int B = layout.blockSize;
        fdlHead = (fdlHead + 1) % kNumPartitions;

        for (auto& c : channels)
        {
            const int start = (int) ((counter - 2 * B) & ringMask);
            const int first = std::min (2 * B, ringMask + 1 - start);
            std::memcpy (frame.data(), c.ring.data() + start, (size_t) first * sizeof (float));
            std::memcpy (frame.data() + first, c.ring.data(), (size_t) (2 * B - first) * sizeof (float));
            blockFft->forwardSplit (frame.data(), c.fdlRe.data() + fdlHead * bins, c.fdlIm.data() + fdlHead * bins);
        }

        if (numCrossovers < 0)
        {
            tailProgress = -1;
            return;
        }

        // a design finished during the last hop joins the blend; the oldest member leaves
        for (int j = 0; j < numCrossovers; ++j)
        {
            Filter& f = filters[j];
            const int newest = f.designing && f.unitsDone == kDesignUnits ? f.designSet : f.blend[2];
            f.blend[0] = f.blend[1];
            f.blend[1] = f.blend[2];
            f.blend[2] = newest;
            f.designing = false;
        }

        for (auto& c : channels)
            for (int j = 0; j < numCrossovers; ++j)
                renderLow (c, j, c.low.data() + j * B);

        for (int j = 0; j < numCrossovers; ++j)
            if (smoothedLogHz[j] != filters[j].sets[filters[j].blend[2]].logHz)
                beginDesign (j, slope, smoothedLogHz[j]);

        // The two newer members of every blend are certain to be needed at the next boundary,
        // as its oldest and its middle member: start summing their older partitions ahead.
        tailProgress = 0;
        tailCrossovers = numCrossovers;
        for (int j = 0; j < numCrossovers; ++j)
        {
            const Filter& f = filters[j];
            tailSet[j][0] = f.blend[1] != f.blend[2] ? f.blend[1] : -1; // one sum is enough while nothing moves
            tailSet[j][1] = f.blend[2];
        }
    }

    /** Recomputes the low-pass blocks of the hop in progress with the newest filters, so that a
        structural change is audible from the next sample on and not only from the next hop. */
    void renderCurrentBlock (int numCrossovers) noexcept
    {
        const int B = layout.blockSize;
        for (auto& c : channels)
            for (int j = 0; j < numCrossovers; ++j)
            {
                convolve (c, filters[j].sets[filters[j].blend[2]], time[1].data());
                std::memcpy (c.low.data() + j * B, time[1].data() + B, (size_t) B * sizeof (float));
            }
    }

    /** The share of this slot in the work that is spread over a hop: slices of filter design and
        the partitions summed ahead for the next boundary. Each of the kMaxCrossovers *
        kDesignUnits design slices has a fixed slot, whether its crossover is being redesigned or
        not, so the work is spread evenly and deterministically. The first slot of a hop is left
        to finishHop(). */
    void runSlotWork (int slotInHop) noexcept
    {
        if (slotInHop == 0)
            return;

        constexpr int numUnits = kMaxCrossovers * kDesignUnits;
        const int slots = slotsPerHop - 1;
        const int begin = ((slotInHop - 1) * numUnits + slots - 1) / slots;
        const int end = (slotInHop * numUnits + slots - 1) / slots;
        for (int u = begin; u < end; ++u)
            if (filters[u / kDesignUnits].designing)
                runDesignUnit (u / kDesignUnits, u % kDesignUnits);

        if (tailProgress < 0)
            return;

        // The spectrum of the hop in progress will go into the slot after fdlHead; partitions
        // 1 .. kNumPartitions-1 pair with the spectra before it, which exist already.
        const int target = ((kNumPartitions - 1) * slotInHop) / slots;
        for (auto& c : channels)
            for (int j = 0; j < tailCrossovers; ++j)
                for (int member = 0; member < 2; ++member)
                    if (tailSet[j][member] >= 0)
                        accumulate (c, filters[j].sets[tailSet[j][member]], fdlHead + 1, tailProgress + 1, target, tailOf (c, j, member));
        tailProgress = target;
    }

    /** Writes the bands of one chunk for one channel: differences of neighbouring low-passes,
        the top band against the delayed input. */
    void renderBands (int channel, int numBands, int64_t counter, int numSamples, float* const* out) const noexcept
    {
        const Channel& c = channels[(size_t) channel];
        const int B = layout.blockSize;
        const int pos = (int) (counter % B);

        float delayed[kMaxChunk];
        const int64_t readStart = counter - layout.latency;
        for (int i = 0; i < numSamples; ++i)
            delayed[i] = c.ring[(size_t) ((readStart + i) & ringMask)];

        const int numCrossovers = numBands - 1;
        for (int b = 0; b < numBands; ++b)
        {
            const float* const upper = b < numCrossovers ? c.low.data() + b * B + pos : delayed;
            if (b == 0)
                std::memcpy (out[b], upper, (size_t) numSamples * sizeof (float));
            else
                vDSP_vsub (c.low.data() + (b - 1) * B + pos, 1, upper, 1, out[b], 1, (vDSP_Length) numSamples); // upper - lower
        }
    }

private:
    struct FilterSet
    {
        std::vector<float> re, im; // kNumPartitions spectra of bins values each
        double logHz = 0.0;
        CrossoverSlope slope = CrossoverSlope::dB24;
        bool valid = false;
    };

    struct Filter
    {
        FilterSet sets[4];        // up to three are audible at once; the fourth takes the next design
        int blend[3] { 0, 0, 0 }; // the sets blended during the hop in progress, oldest first
        int designSet = 0;        // the set being designed
        bool designing = false;
        int unitsDone = 0;

        void settleOn (int set) noexcept { blend[0] = blend[1] = blend[2] = set; }

        /** A set the blend does not use (three indices cannot occupy four sets). */
        int spareSet() const noexcept
        {
            int set = 0;
            while (set == blend[0] || set == blend[1] || set == blend[2])
                ++set;
            return set;
        }
    };

    struct Channel
    {
        std::vector<float> ring;         // input history: delay line and source of the FFT frames
        std::vector<float> fdlRe, fdlIm; // the last kNumPartitions input spectra
        std::vector<float> low;          // low-pass output blocks of the hop in progress
        std::vector<float> tailRe, tailIm; // per crossover, two filters each: partitions 1 .. tailProgress summed ahead for the next hop
    };

    DSPSplitComplex tailOf (const Channel& c, int crossover, int member) const noexcept
    {
        const int offset = (2 * crossover + member) * bins;
        return { const_cast<float*> (c.tailRe.data()) + offset, const_cast<float*> (c.tailIm.data()) + offset };
    }

    /** block[B .. 2B) = the newest block of the input convolved with one filter of a crossover,
        from the sum prepared ahead if there is one for this filter, in one go otherwise. */
    void convolveMember (const Channel& c, int crossover, int set, float* block) noexcept
    {
        if (tailProgress == kNumPartitions - 1 && crossover < tailCrossovers)
            for (int member = 0; member < 2; ++member)
                if (tailSet[crossover][member] == set)
                {
                    finishConvolution (c, filters[crossover].sets[set], tailOf (c, crossover, member), block);
                    return;
                }

        convolve (c, filters[crossover].sets[set], block);
    }

    void beginDesign (int crossover, CrossoverSlope slope, double logHz) noexcept
    {
        Filter& f = filters[crossover];
        f.designSet = f.spareSet();
        FilterSet& set = f.sets[f.designSet];
        set.valid = false;
        set.slope = slope;
        set.logHz = logHz;
        f.designing = true;
        f.unitsDone = 0;
    }

    /** One hop of a low-pass output: the quadratic B-spline blend of the last three designs. */
    void renderLow (const Channel& c, int crossover, float* out) noexcept
    {
        const Filter& f = filters[crossover];
        const int B = layout.blockSize;
        const int oldest = f.blend[0], middle = f.blend[1], newest = f.blend[2];

        convolveMember (c, crossover, middle, time[1].data());
        const float* const mid = time[1].data() + B;
        std::memcpy (out, mid, (size_t) B * sizeof (float));

        if (oldest != middle)
        {
            convolveMember (c, crossover, oldest, time[0].data());
            const float* const y = time[0].data() + B;
            const float* const w = blendOld.data();
            for (int i = 0; i < B; ++i)
                out[i] += w[i] * (y[i] - mid[i]);
        }

        if (newest != middle)
        {
            convolveMember (c, crossover, newest, time[2].data());
            const float* const y = time[2].data() + B;
            const float* const w = blendNew.data();
            for (int i = 0; i < B; ++i)
                out[i] += w[i] * (y[i] - mid[i]);
        }
    }

    /** One slice of a design. Slices 0 and 1 sample the target magnitude, 2 is the cosine
        transform to the time domain, 3 .. 7 window the taps and transform three pairs of
        partitions each. The scratch buffers are shared: the slices of one design must run in
        order and must not be interleaved with another design (the schedule and designNow()
        guarantee both). */
    void runDesignUnit (int crossover, int unit) noexcept
    {
        Filter& f = filters[crossover];
        FilterSet& set = f.sets[f.designSet];
        const int halfGrid = layout.designPoints / 2;
        constexpr int pairsPerUnit = (kNumPartitions / 2) / (kDesignUnits - 3);

        if (unit == 0)
            evaluateGrid (set.slope, set.logHz, 0, halfGrid);
        else if (unit == 1)
            evaluateGrid (set.slope, set.logHz, halfGrid, layout.designPoints);
        else if (unit == 2)
            vDSP_DCT_Execute (designTransform, grid.data(), impulse.data());
        else
        {
            if (unit == 3)
                windowAndNormalise();
            const int firstPair = (unit - 3) * pairsPerUnit;
            for (int p = firstPair; p < firstPair + pairsPerUnit; ++p)
                transformPartitionPair (set, p);
        }

        f.unitsDone = unit + 1;
        if (f.unitsDone == kDesignUnits)
            set.valid = true;
    }

    /** Samples the zero-phase low-pass magnitude at the design frequencies [begin, end). */
    void evaluateGrid (CrossoverSlope slope, double logHz, int begin, int end) noexcept
    {
        const double g = std::tan (kPi * std::exp (logHz) / sampleRate);
        const float invG2 = (float) (1.0 / (g * g));
        const float* const t2 = tanSquared.data();
        float* const out = grid.data();

        // x = w^2 with the warped frequency ratio w; clamped so that x^4 stays finite in float.
        constexpr float maxX = 1.0e9f;

        switch (slope)
        {
            case CrossoverSlope::dB6:
                for (int k = begin; k < end; ++k)
                    out[k] = 1.0f / std::sqrt (1.0f + std::min (t2[k] * invG2, maxX));
                break;
            case CrossoverSlope::dB12:
                for (int k = begin; k < end; ++k)
                    out[k] = 1.0f / (1.0f + std::min (t2[k] * invG2, maxX));
                break;
            case CrossoverSlope::dB24:
                for (int k = begin; k < end; ++k)
                {
                    const float x = std::min (t2[k] * invG2, maxX);
                    out[k] = 1.0f / (1.0f + x * x);
                }
                break;
            case CrossoverSlope::dB48:
                for (int k = begin; k < end; ++k)
                {
                    const float x = std::min (t2[k] * invG2, maxX);
                    const float x2 = x * x;
                    out[k] = 1.0f / (1.0f + x2 * x2);
                }
                break;
        }
    }

    /** Windows and normalises impulse[0 .. halfLength], which holds one half of the symmetric
        response, centre tap first. */
    void windowAndNormalise() noexcept
    {
        const int Lh = layout.halfLength;
        float* const h = impulse.data();
        vDSP_vmul (h, 1, window.data(), 1, h, 1, (vDSP_Length) (Lh + 1));

        // DC gain = centre tap + twice the rest, accumulated in double. Four partial sums, so
        // that the additions do not have to wait for one another.
        double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0;
        int m = 1;
        for (; m + 3 <= Lh; m += 4)
        {
            s0 += (double) h[m];
            s1 += (double) h[m + 1];
            s2 += (double) h[m + 2];
            s3 += (double) h[m + 3];
        }
        for (; m <= Lh; ++m)
            s0 += (double) h[m];
        const double sum = (double) h[0] + 2.0 * ((s0 + s1) + (s2 + s3));

        const float scale = sum > 0.25 ? (float) (1.0 / sum) : 1.0f; // a low-pass sums to about 1
        vDSP_vsmul (h, 1, &scale, h, 1, (vDSP_Length) (Lh + 1));
    }

    /** Spectra of partition p (first half of the FIR) and of its mirror image kNumPartitions-1-p.

        With the centre tap at index halfLength = (kNumPartitions / 2) * B the FIR is
        fir[i] = h[|halfLength - i|], and fir[0] = 0 thanks to the window. Partition p holds
        s[n] = fir[pB + n]. Its mirror holds  m[0] = fir[(p+1)B]  and  m[n] = s[B - n]  for
        n = 1 .. B-1: the time-reversed partition, shifted by half the 2B-point FFT frame, except
        for the two end points. Hence, with S = FFT (s):
            FFT (m)[k] = (-1)^k (conj (S[k]) - s[0]) + fir[(p+1)B],
        which is far cheaper than a second FFT. */
    void transformPartitionPair (FilterSet& set, int p) noexcept
    {
        const int B = layout.blockSize, Lh = layout.halfLength;
        const float* const h = impulse.data();
        float* const s = segment.data(); // the upper half stays zero

        const int top = Lh - p * B; // h index of s[0]
        for (int n = 0; n < B; ++n)
            s[n] = h[top - n];

        float* const re = set.re.data() + p * bins;
        float* const im = set.im.data() + p * bins;
        blockFft->forwardSplit (s, re, im);

        float* const mirrorRe = set.re.data() + (kNumPartitions - 1 - p) * bins;
        float* const mirrorIm = set.im.data() + (kNumPartitions - 1 - p) * bins;
        const float first = s[0], next = h[top - B];
        const float* const sign = alternating.data();
        for (int k = 0; k < bins; ++k)
        {
            mirrorRe[k] = sign[k] * (re[k] - first) + next;
            mirrorIm[k] = -sign[k] * im[k];
        }
    }

    /** sum (+)= X[newestSlot - p] H[p] for the partitions p = first .. last (first >= 1; partition 1
        starts the sum). newestSlot is the place in the spectrum ring that partition 0 pairs with. */
    void accumulate (const Channel& c, const FilterSet& set, int newestSlot, int first, int last, const DSPSplitComplex& sum) noexcept
    {
        for (int p = first; p <= last; ++p)
        {
            const int slot = (newestSlot - p + 2 * kNumPartitions) % kNumPartitions;
            const DSPSplitComplex x { const_cast<float*> (c.fdlRe.data()) + slot * bins, const_cast<float*> (c.fdlIm.data()) + slot * bins };
            const DSPSplitComplex h { const_cast<float*> (set.re.data()) + p * bins, const_cast<float*> (set.im.data()) + p * bins };

            if (p == 1)
                vDSP_zvmul (&x, 1, &h, 1, &sum, 1, (vDSP_Length) bins, 1);
            else
                vDSP_zvma (&x, 1, &h, 1, &sum, 1, &sum, 1, (vDSP_Length) bins);
        }
    }

    /** Adds partition 0 (the newest spectrum) to the sum of the others and goes back to the time
        domain: block[B .. 2B) = the block of (input * FIR) that the newest hop completed. */
    void finishConvolution (const Channel& c, const FilterSet& set, const DSPSplitComplex& olderPartitions, float* block) noexcept
    {
        const DSPSplitComplex x { const_cast<float*> (c.fdlRe.data()) + fdlHead * bins, const_cast<float*> (c.fdlIm.data()) + fdlHead * bins };
        const DSPSplitComplex h { const_cast<float*> (set.re.data()), const_cast<float*> (set.im.data()) };
        const DSPSplitComplex total { accRe.data(), accIm.data() };
        vDSP_zvma (&x, 1, &h, 1, &olderPartitions, 1, &total, 1, (vDSP_Length) bins);
        blockFft->inverseSplit (accRe.data(), accIm.data(), block);
    }

    /** The whole convolution of the newest hop in one go. */
    void convolve (const Channel& c, const FilterSet& set, float* block) noexcept
    {
        const DSPSplitComplex sum { accRe.data(), accIm.data() };
        accumulate (c, set, fdlHead, 1, kNumPartitions - 1, sum);
        finishConvolution (c, set, sum, block);
    }

    Layout layout;
    double sampleRate = 48000.0;
    int numChannels = 0;
    int bins = 129;
    int ringMask = 0;
    int slotsPerHop = 4;
    int fdlHead = 0;                 // place of the newest spectrum in the ring
    int tailProgress = -1;           // partitions 1 .. tailProgress are summed ahead; -1: not until the next hop
    int tailCrossovers = 0;          // number of crossovers being summed ahead
    int tailSet[kMaxCrossovers][2] {}; // ... and their filter sets: next hop's oldest (-1: same as the middle) and middle

    std::unique_ptr<FFTf> blockFft;
    vDSP_DFT_Setup designTransform = nullptr; // DCT-II of designPoints values
    std::vector<float> tanSquared;  // tan^2 (pi f_k / fs) at the design frequencies: the warped frequency axis
    std::vector<float> window;      // one half of the Tukey window, centre first
    std::vector<float> grid, impulse, segment;               // design scratch
    std::vector<float> frame, time[3], accRe, accIm;        // convolution scratch
    std::vector<float> blendOld, blendNew;                   // B-spline weights of the oldest / newest design
    std::vector<float> alternating;                          // (-1)^k

    std::vector<Channel> channels;
    Filter filters[kMaxCrossovers];
};

} // namespace

//======================================================================================
// 4. Crossover::Impl
//======================================================================================
struct Crossover::Impl
{
    void prepare (double newSampleRate, int newNumChannels)
    {
        sampleRate = newSampleRate > 1000.0 ? newSampleRate : 48000.0; // also catches NaN
        numChannels = clampTo (newNumChannels, 1, 2);
        layout = layoutFor (sampleRate);
        smoothingCoeff = 1.0 - std::exp (-(double) layout.controlInterval / (sampleRate * kSmoothingSeconds));

        minimum.setControlInterval (layout.controlInterval);
        linear.prepare (layout, sampleRate, numChannels);
        prepared = true;

        setTarget (requested); // the legal frequency range depends on the sample rate
        reset();
    }

    void reset() noexcept
    {
        if (! prepared)
            return;

        // same floating-point mode as in process(): a filter designed here must come out bit
        // for bit like the same filter designed there
        const ScopedFlushDenormals flushDenormals;
        sampleCounter = 0;
        linear.clearSignal();
        applyStructure();
    }

    void setTarget (const Settings& request) noexcept
    {
        requested = request;
        const Settings clean = sanitised (request, sampleRate);
        structureDirty = structureDirty || clean.numBands != target.numBands || clean.slope != target.slope || clean.mode != target.mode;
        target = clean;
        for (int j = 0; j < kMaxCrossovers; ++j)
            targetLogHz[j] = std::log (clean.crossoverHz[(size_t) j]);
    }

    double prewarp (double logHz) const noexcept { return std::tan (kPi * std::exp (logHz) / sampleRate); }

    /** Brings everything to the target structure at once: no glide, no state left over from the
        previous structure. The linear-phase input history is kept (it is independent of the
        structure), so a switch to linear phase starts with a full delay line. */
    void applyStructure() noexcept
    {
        structureDirty = false;
        numBands = target.numBands;
        slope = target.slope;
        mode = target.mode;

        const int numCrossovers = numBands - 1;
        for (int j = 0; j < numCrossovers; ++j)
            smoothedLogHz[j] = targetLogHz[j];

        minimum.clearState();
        linear.settle();

        if (mode == CrossoverMode::MinimumPhase)
        {
            for (int j = 0; j < numCrossovers; ++j)
                minimum.snap (j, slope, prewarp (smoothedLogHz[j]));
            minimum.finishTick (numCrossovers);
        }
        else
        {
            for (int j = 0; j < numCrossovers; ++j)
                linear.designNow (j, slope, smoothedLogHz[j]);
            linear.renderCurrentBlock (numCrossovers);
        }
    }

    /** Smoothing tick: every active frequency moves one step towards its target. */
    void tick() noexcept
    {
        const int numCrossovers = numBands - 1;
        for (int j = 0; j < numCrossovers; ++j)
        {
            const bool wasSmoothing = smoothedLogHz[j] != targetLogHz[j];
            if (wasSmoothing)
            {
                smoothedLogHz[j] += smoothingCoeff * (targetLogHz[j] - smoothedLogHz[j]);
                if (std::abs (targetLogHz[j] - smoothedLogHz[j]) < kSnapDistance)
                    smoothedLogHz[j] = targetLogHz[j];
            }

            // The minimum-phase filters follow through a spline that needs a value per tick
            // until it has settled; the linear-phase filters read smoothedLogHz at their hops.
            if (mode == CrossoverMode::MinimumPhase && (wasSmoothing || minimum.isMoving (j)))
                minimum.pushTarget (j, slope, wasSmoothing ? prewarp (smoothedLogHz[j]) : minimum.lastTarget (j));
        }

        if (mode == CrossoverMode::MinimumPhase)
            minimum.finishTick (numCrossovers);
    }

    /** Everything that is tied to a position of the sample clock. Called at multiples of slotSize. */
    void runEvents() noexcept
    {
        const bool linearPhase = mode == CrossoverMode::LinearPhase;

        if (sampleCounter % layout.controlInterval == 0)
            tick();

        const int posInHop = (int) (sampleCounter % layout.blockSize);
        if (posInHop == 0)
            linear.finishHop (sampleCounter, linearPhase ? numBands - 1 : -1, slope, smoothedLogHz);

        if (linearPhase)
            linear.runSlotWork (posInHop / layout.slotSize);
    }

    void process (const float* const* in, int numInChannels, int numSamples, float* const* bandOut) noexcept
    {
        if (! prepared)
        {
            for (int i = 0; i < kMaxBands * numInChannels; ++i)
                std::fill_n (bandOut[i], numSamples, 0.0f);
            return;
        }

        const ScopedFlushDenormals flushDenormals;

        if (structureDirty)
            applyStructure();

        const int usedChannels = std::min (numInChannels, numChannels);
        int done = 0;

        while (done < numSamples)
        {
            const int posInSlot = (int) (sampleCounter % layout.slotSize);
            if (posInSlot == 0)
                runEvents();

            const int n = std::min (numSamples - done, layout.slotSize - posInSlot);

            // The chunk is copied before anything is written, which makes in-place use safe.
            float x[2][kMaxChunk];
            std::fill_n (x[1], n, 0.0f);
            for (int ch = 0; ch < numChannels; ++ch)
            {
                if (ch < usedChannels)
                    copySanitised (in[ch] + done, x[ch], n);
                else
                    std::fill_n (x[ch], n, 0.0f);
                linear.pushInput (ch, x[ch], n, sampleCounter);
            }

            float unused[kMaxChunk]; // sink for a prepared channel the caller did not ask for
            float* dest[2][kMaxBands];
            for (int ch = 0; ch < 2; ++ch)
                for (int b = 0; b < kMaxBands; ++b)
                    dest[ch][b] = ch < usedChannels ? bandOut[b * numInChannels + ch] + done : unused;

            if (mode == CrossoverMode::LinearPhase)
            {
                for (int ch = 0; ch < numChannels; ++ch)
                    linear.renderBands (ch, numBands, sampleCounter, n, dest[ch]);
            }
            else if (numBands == 1)
            {
                for (int ch = 0; ch < usedChannels; ++ch)
                    std::memcpy (dest[ch][0], x[ch], (size_t) n * sizeof (float));
            }
            else
            {
                minimum.process (slope, numBands - 1, x[0], x[1], n, dest[0], dest[1]);
            }

            for (int ch = 0; ch < numInChannels; ++ch)
                for (int b = ch < usedChannels ? numBands : 0; b < kMaxBands; ++b)
                    std::fill_n (bandOut[b * numInChannels + ch] + done, n, 0.0f);

            sampleCounter += n;
            done += n;
        }
    }

    // configuration
    double sampleRate = 48000.0;
    int numChannels = 0;
    bool prepared = false;
    bool nonRealtime = false;
    Layout layout;

    // settings: as requested, as sanitised (the target), and the structure that is running
    Settings requested, target;
    bool structureDirty = false;
    int numBands = 1;
    CrossoverSlope slope = CrossoverSlope::dB24;
    CrossoverMode mode = CrossoverMode::MinimumPhase;

    // frequency smoothing (natural log of Hz)
    double targetLogHz[kMaxCrossovers] {};
    double smoothedLogHz[kMaxCrossovers] {};
    double smoothingCoeff = 1.0;

    int64_t sampleCounter = 0;
    MinimumPhaseBank minimum;
    LinearPhaseEngine linear;
};

//======================================================================================
// Public interface
//======================================================================================
Crossover::Crossover() : impl (std::make_unique<Impl>())
{
    impl->setTarget (Settings {});
    impl->structureDirty = false;
}

Crossover::~Crossover() = default;

void Crossover::prepare (double sampleRate, int /*maxBlockSize*/, int numChannels)
{
    impl->prepare (sampleRate, numChannels);
}

void Crossover::reset() noexcept
{
    impl->reset();
}

void Crossover::setSettings (const Settings& settings) noexcept
{
    impl->setTarget (settings);
}

void Crossover::setNonRealtime (bool isNonRealtime) noexcept
{
    impl->nonRealtime = isNonRealtime;
}

void Crossover::process (const float* const* in, int numChannels, int numSamples, float* const* bandOut) noexcept
{
    if (numSamples > 0 && numChannels > 0)
        impl->process (in, numChannels, numSamples, bandOut);
}

int Crossover::getLatencySamples() const noexcept
{
    return latencyFor (impl->target.mode, impl->sampleRate);
}

int Crossover::latencyFor (CrossoverMode mode, double sampleRate) noexcept
{
    return mode == CrossoverMode::LinearPhase ? layoutFor (sampleRate).latency : 0;
}

std::array<double, kMaxCrossovers> Crossover::getEffectiveCrossovers() const noexcept
{
    return impl->target.crossoverHz;
}

Crossover::LinearPhaseLayout Crossover::linearPhaseLayout (double sampleRate) noexcept
{
    const Layout l = layoutFor (sampleRate);
    return { l.latency, 2 * l.halfLength - 1, l.blockSize, kNumPartitions };
}

Crossover::Settings Crossover::sanitised (const Settings& request, double sampleRate) noexcept
{
    Settings s;
    s.numBands = clampTo (request.numBands, 1, kMaxBands);
    s.slope = (CrossoverSlope) clampTo ((int) request.slope, 0, kNumCrossoverSlopes - 1);
    s.mode = (CrossoverMode) clampTo ((int) request.mode, 0, kNumCrossoverModes - 1);

    const double lo = kMinCrossoverHz, hi = maxCrossoverHzFor (sampleRate);
    auto& f = s.crossoverHz;
    for (size_t i = 0; i < f.size(); ++i)
        f[i] = clampFinite (request.crossoverHz[i], lo, hi);

    const auto active = f.begin() + (s.numBands - 1);
    std::sort (f.begin(), active);

    // Upwards: push a frequency away from a lower neighbour that is too close. Downwards: pull the
    // set back below the top of the range. Both passes are a max / min against the neighbour, so
    // the result is a continuous function of the request. (The downward pass tests with the same
    // product the upward pass wrote, so that it leaves exactly spaced frequencies untouched.)
    for (auto it = f.begin(); it != active; ++it)
        if (it != f.begin())
            *it = std::max (*it, *(it - 1) * kMinCrossoverRatio);
    for (auto it = active; it != f.begin();)
    {
        --it;
        if (it + 1 == active)
            *it = std::min (*it, hi);
        else if (*it * kMinCrossoverRatio > *(it + 1))
            *it = *(it + 1) / kMinCrossoverRatio;
    }
    return s;
}

double Crossover::bandMagnitude (const Settings& settings, int band, double freqHz, double sampleRate) noexcept
{
    if (! (sampleRate > 0.0))
        return 0.0;

    const Settings s = sanitised (settings, sampleRate);
    if (band < 0 || band >= s.numBands)
        return 0.0;

    const int top = s.numBands - 1;
    const auto lowpass = [&] (int crossover) { return lowpassMagnitude (s.slope, warpedRatio (freqHz, s.crossoverHz[(size_t) crossover], sampleRate)); };

    if (s.mode == CrossoverMode::LinearPhase)
    {
        const double upper = band < top ? lowpass (band) : 1.0;
        const double lower = band > 0 ? lowpass (band - 1) : 0.0;
        return std::max (0.0, upper - lower);
    }

    double magnitude = band < top ? lowpass (band) : 1.0;
    for (int j = 0; j < band; ++j)
        magnitude *= highpassMagnitude (s.slope, warpedRatio (freqHz, s.crossoverHz[(size_t) j], sampleRate));
    return magnitude;
}

} // namespace ejder
