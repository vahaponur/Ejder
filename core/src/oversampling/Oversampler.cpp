#include "ejder/Oversampler.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>

// The filters run on NEON where there is NEON, on SSE2 on Intel, and on a plain C++ version of the
// same operations elsewhere. The plain version gives the same output as NEON, bit for bit; defining
// EJDER_OVERSAMPLER_PORTABLE selects it on any machine, which is how it is tested. The SSE2 version
// rounds the product and the sum separately (fused operations would need a newer processor than the
// oldest ones supported): it differs in the last bit, but is just as independent of the block size.
#if defined (__ARM_NEON) && ! defined (EJDER_OVERSAMPLER_PORTABLE)
 #define EJDER_OS_NEON 1
 #include <arm_neon.h>
#else
 #define EJDER_OS_NEON 0
#endif

#if defined (__SSE2__) && ! defined (EJDER_OVERSAMPLER_PORTABLE)
 #define EJDER_OS_SSE2 1
 #include <emmintrin.h>
#else
 #define EJDER_OS_SSE2 0
#endif

// The convolution kernels must be inlined into their callers together with the lambdas they
// are given, in every build type: that is what turns the small arrays of vectors below into
// registers.
#define EJDER_OS_INLINE inline __attribute__ ((always_inline))

namespace ejder
{
namespace
{
//======================================================================================
// Filter tables
//======================================================================================
// Output of core/tests/oversampling/bench_oversampling_design.cpp (equiripple half-band designs,
// Remez exchange in double precision; the tool also checks that these tables are up to date).
// Entry k - 1 is g_k = 2 h[centre +/- (2k - 1)], k = 1 .. K: the non-zero taps from the centre
// outwards, scaled so that they sum to 1 (up to the ripple). The centre tap itself is 1/2.

// Stage 1: 36 pairs (143 taps), pass-band edge 0.2267573696 of its high rate.
// Equiripple: stop-band -108.90 dB, pass-band ripple +-3.59e-06 (0.000031 dB).
constexpr double kStage1Design[36] = {
    0.6360278897943501, -0.21043692409031656, 0.12439432478894333,
    -0.086885388152594986, 0.06558475777071128, -0.051683539973655268,
    0.041798908909961845, -0.034355904367761113, 0.028523173411642073,
    -0.023820829388830927, 0.019952375427255972, -0.016724328451239816,
    0.014004451733203589, -0.011698593891367902, 0.0097371657112722172,
    -0.0080669126295724956, 0.0066457433297034798, -0.0054393959876163078,
    0.0044192480032716371, -0.0035608574405131955, 0.0028429829820131088,
    -0.0022469216554482727, 0.0017560593613927861, -0.0013555639850456182,
    0.0010321732093518344, -0.00077404394211416649, 0.00057064035931530686,
    -0.00041264463714679647, 0.00029187951912250978, -0.00020123557426696273,
    0.00013459874560545269, -8.6775820884698088e-05, 5.3416948702083246e-05,
    -3.0935389060278454e-05, 1.6425411479683032e-05, -9.0102494718768046e-06
};

// Stage 2: 6 pairs (23 taps), pass-band edge 0.1133786848 of its high rate.
// Equiripple: stop-band -115.92 dB, pass-band ripple +-1.60e-06 (0.000014 dB).
constexpr double kStage2Design[6] = {
    0.61744629663474837, -0.16064772967725963, 0.057677293429787037,
    -0.018086398473861908, 0.0041129345618361448, -0.0005039959996675971
};

// Stage 3: 4 pairs (15 taps), pass-band edge 0.0566893424 of its high rate.
// Equiripple: stop-band -130.42 dB, pass-band ripple +-3.01e-07 (0.000003 dB).
constexpr double kStage3Design[4] = {
    0.60083037929497829, -0.12456586280092401, 0.026788258813539148,
    -0.0030530767746424757
};

static_assert (Oversampler::halfbandLength (1) == 4 * (int) std::size (kStage1Design) - 1
                   && Oversampler::halfbandLength (2) == 4 * (int) std::size (kStage2Design) - 1
                   && Oversampler::halfbandLength (3) == 4 * (int) std::size (kStage3Design) - 1,
               "the tables must have the lengths announced in the header");

// A half-band filter h splits into two polyphase branches: its centre tap (a pure delay) and
// the 2K taps on the even positions h[0], h[2], ... h[4K - 2], which form a symmetric FIR.
// This is that FIR, scaled by `gain` times two: gain 1 for interpolation (the branch then has
// unity gain, matching the delay branch), gain 1/2 for decimation.
template <size_t NumPairs>
constexpr std::array<float, 2 * NumPairs> makeFirBranch (const double (&design)[NumPairs], double gain) noexcept
{
    std::array<float, 2 * NumPairs> taps {};
    for (size_t k = 0; k < NumPairs; ++k)
    {
        const float tap = (float) (gain * design[k]);
        taps[NumPairs - 1 - k] = tap;
        taps[NumPairs + k] = tap;
    }
    return taps;
}

// Scaling by 1/2 is exact, so the decimation taps are exactly half the interpolation taps and
// one single-precision kernel describes both directions (see Oversampler::halfbandKernel).
alignas (16) constexpr auto kInterpolation1 = makeFirBranch (kStage1Design, 1.0);
alignas (16) constexpr auto kInterpolation2 = makeFirBranch (kStage2Design, 1.0);
alignas (16) constexpr auto kInterpolation3 = makeFirBranch (kStage3Design, 1.0);
alignas (16) constexpr auto kDecimation1 = makeFirBranch (kStage1Design, 0.5);
alignas (16) constexpr auto kDecimation2 = makeFirBranch (kStage2Design, 0.5);
alignas (16) constexpr auto kDecimation3 = makeFirBranch (kStage3Design, 0.5);

// The kernel below consumes the taps four at a time.
constexpr int kGroups1 = (int) kInterpolation1.size() / 4;
constexpr int kGroups2 = (int) kInterpolation2.size() / 4;
constexpr int kGroups3 = (int) kInterpolation3.size() / 4;
static_assert (kInterpolation1.size() % 4 == 0 && kInterpolation2.size() % 4 == 0 && kInterpolation3.size() % 4 == 0);

// Largest number of base-rate samples handled per pass. Longer blocks are split, which keeps
// the working set of all stages (about 24 kB at 8x, plus the caller's buffers) inside the
// first-level cache and bounds the memory that prepare() has to allocate.
constexpr int kMaxChunk = 256;

constexpr int roundDownToFactor (int factor) noexcept { return 1 << Oversampler::numStagesFor (factor); }

//======================================================================================
// Four floats at a time
//======================================================================================
// The few vector operations the filters need, on NEON and, with identical results, in plain
// C++ for any other target: every operation is either exact or a single correctly rounded
// IEEE operation (add, fused multiply-add) in both versions.
#if EJDER_OS_NEON

using Vec = float32x4_t;

EJDER_OS_INLINE Vec zero() noexcept                                { return vdupq_n_f32 (0.0f); }
EJDER_OS_INLINE Vec load (const float* p) noexcept                 { return vld1q_f32 (p); }
EJDER_OS_INLINE void store (float* p, Vec v) noexcept              { vst1q_f32 (p, v); }
EJDER_OS_INLINE Vec add (Vec a, Vec b) noexcept                    { return vaddq_f32 (a, b); }

/** acc + x * k, lane by lane, fused. */
EJDER_OS_INLINE Vec fmaEach (Vec acc, Vec x, Vec k) noexcept       { return vfmaq_f32 (acc, x, k); }

/** acc + x * k[Lane], fused. */
template <int Lane>
EJDER_OS_INLINE Vec fmaLane (Vec acc, Vec x, Vec k) noexcept       { return vfmaq_laneq_f32 (acc, x, k, Lane); }

/** acc + x * k, fused. */
EJDER_OS_INLINE Vec fmaScalar (Vec acc, Vec x, float k) noexcept   { return vfmaq_n_f32 (acc, x, k); }

/** (v[0] + v[1]) + (v[2] + v[3]). */
EJDER_OS_INLINE float sumOfPairs (Vec v) noexcept
{
    const float32x2_t pairs = vpadd_f32 (vget_low_f32 (v), vget_high_f32 (v));
    return vget_lane_f32 (pairs, 0) + vget_lane_f32 (pairs, 1);
}

/** p[0], p[1], ... = even[0], odd[0], even[1], odd[1] ... (eight values). */
EJDER_OS_INLINE void storeInterleaved (float* p, Vec even, Vec odd) noexcept
{
    float32x4x2_t pair;
    pair.val[0] = even;
    pair.val[1] = odd;
    vst2q_f32 (p, pair);
}

/** The inverse: reads eight values. */
EJDER_OS_INLINE void loadDeinterleaved (const float* p, Vec& even, Vec& odd) noexcept
{
    const float32x4x2_t pair = vld2q_f32 (p);
    even = pair.val[0];
    odd = pair.val[1];
}

#elif EJDER_OS_SSE2

using Vec = __m128;

EJDER_OS_INLINE Vec zero() noexcept                                { return _mm_setzero_ps(); }
EJDER_OS_INLINE Vec load (const float* p) noexcept                 { return _mm_loadu_ps (p); }
EJDER_OS_INLINE void store (float* p, Vec v) noexcept              { _mm_storeu_ps (p, v); }
EJDER_OS_INLINE Vec add (Vec a, Vec b) noexcept                    { return _mm_add_ps (a, b); }
EJDER_OS_INLINE Vec fmaEach (Vec acc, Vec x, Vec k) noexcept       { return _mm_add_ps (acc, _mm_mul_ps (x, k)); }

template <int Lane>
EJDER_OS_INLINE Vec fmaLane (Vec acc, Vec x, Vec k) noexcept       { return fmaEach (acc, x, _mm_shuffle_ps (k, k, _MM_SHUFFLE (Lane, Lane, Lane, Lane))); }

EJDER_OS_INLINE Vec fmaScalar (Vec acc, Vec x, float k) noexcept   { return fmaEach (acc, x, _mm_set1_ps (k)); }

EJDER_OS_INLINE float sumOfPairs (Vec v) noexcept
{
    const Vec pairs = _mm_add_ps (_mm_shuffle_ps (v, v, _MM_SHUFFLE (2, 2, 0, 0)), _mm_shuffle_ps (v, v, _MM_SHUFFLE (3, 3, 1, 1)));
    return _mm_cvtss_f32 (_mm_add_ss (pairs, _mm_movehl_ps (pairs, pairs)));
}

EJDER_OS_INLINE void storeInterleaved (float* p, Vec even, Vec odd) noexcept
{
    _mm_storeu_ps (p, _mm_unpacklo_ps (even, odd));
    _mm_storeu_ps (p + 4, _mm_unpackhi_ps (even, odd));
}

EJDER_OS_INLINE void loadDeinterleaved (const float* p, Vec& even, Vec& odd) noexcept
{
    const Vec a = _mm_loadu_ps (p), b = _mm_loadu_ps (p + 4);
    even = _mm_shuffle_ps (a, b, _MM_SHUFFLE (2, 0, 2, 0));
    odd = _mm_shuffle_ps (a, b, _MM_SHUFFLE (3, 1, 3, 1));
}

#else

struct Vec
{
    float lane[4];
};

EJDER_OS_INLINE Vec zero() noexcept { return { { 0.0f, 0.0f, 0.0f, 0.0f } }; }

EJDER_OS_INLINE Vec load (const float* p) noexcept
{
    Vec v;
    std::memcpy (v.lane, p, sizeof (v.lane));
    return v;
}

EJDER_OS_INLINE void store (float* p, Vec v) noexcept { std::memcpy (p, v.lane, sizeof (v.lane)); }

EJDER_OS_INLINE Vec add (Vec a, Vec b) noexcept
{
    for (int i = 0; i < 4; ++i)
        a.lane[i] += b.lane[i];
    return a;
}

EJDER_OS_INLINE Vec fmaEach (Vec acc, Vec x, Vec k) noexcept
{
    for (int i = 0; i < 4; ++i)
        acc.lane[i] = std::fma (x.lane[i], k.lane[i], acc.lane[i]);
    return acc;
}

template <int Lane>
EJDER_OS_INLINE Vec fmaLane (Vec acc, Vec x, Vec k) noexcept
{
    for (int i = 0; i < 4; ++i)
        acc.lane[i] = std::fma (x.lane[i], k.lane[Lane], acc.lane[i]);
    return acc;
}

EJDER_OS_INLINE Vec fmaScalar (Vec acc, Vec x, float k) noexcept
{
    for (int i = 0; i < 4; ++i)
        acc.lane[i] = std::fma (x.lane[i], k, acc.lane[i]);
    return acc;
}

EJDER_OS_INLINE float sumOfPairs (Vec v) noexcept { return (v.lane[0] + v.lane[1]) + (v.lane[2] + v.lane[3]); }

EJDER_OS_INLINE void storeInterleaved (float* p, Vec even, Vec odd) noexcept
{
    for (int i = 0; i < 4; ++i)
    {
        p[2 * i] = even.lane[i];
        p[2 * i + 1] = odd.lane[i];
    }
}

EJDER_OS_INLINE void loadDeinterleaved (const float* p, Vec& even, Vec& odd) noexcept
{
    for (int i = 0; i < 4; ++i)
    {
        even.lane[i] = p[2 * i];
        odd.lane[i] = p[2 * i + 1];
    }
}

#endif

//======================================================================================
// The FIR kernel
//======================================================================================
// One definition of the arithmetic, two ways of carrying it out.
//
// The filter is  y[i] = sum_j taps[j] * x[i + j],  j = 0 .. 4 * NumGroups - 1  (a correlation,
// which for these symmetric taps is the same as a convolution). Every output is computed in
// exactly the same way, wherever it lies in a block: the taps are split by j mod 4 into four
// interleaved chains of fused multiply-adds, each running through its taps in ascending order,
// and the chains are added as (s0 + s1) + (s2 + s3). That fixed order is what makes the
// oversampler's output independent of the block size, bit for bit. (vDSP_conv is about as
// fast, but its rounding depends on where an output falls inside a call, which shows up as
// differences around -128 dBFS between block sizes: see bench_oversampling_speed.)

/** 4 * NumVectors consecutive outputs, starting with the one whose window starts at x.

    The data is vectorised across outputs, four per vector. Output vector v needs the signal
    vector at x + 4 (v + t) + r for the tap 4t + r, which is the one vector v + 1 used a step
    earlier: each step therefore loads only the four newest signal vectors and hands the others
    down, so one load feeds NumVectors multiply-adds. With four output vectors there are
    sixteen independent chains, enough to keep the multiply-add units busy in spite of their
    latency; the coefficients are picked out of one register per step by lane. */
template <int NumGroups, int NumVectors>
EJDER_OS_INLINE void firVectors (const float* x, const float* taps, Vec* y) noexcept
{
    Vec acc[NumVectors][4], signal[NumVectors][4];
    for (int v = 0; v < NumVectors; ++v)
        for (int r = 0; r < 4; ++r)
        {
            acc[v][r] = zero();
            if (v + 1 < NumVectors)
                signal[v][r] = load (x + 4 * v + r);
        }

    for (int t = 0; t < NumGroups; ++t)
    {
        const Vec k = load (taps + 4 * t);
        const float* newest = x + 4 * (t + NumVectors - 1);
        for (int r = 0; r < 4; ++r)
            signal[NumVectors - 1][r] = load (newest + r);

        for (int v = 0; v < NumVectors; ++v)
        {
            acc[v][0] = fmaLane<0> (acc[v][0], signal[v][0], k);
            acc[v][1] = fmaLane<1> (acc[v][1], signal[v][1], k);
            acc[v][2] = fmaLane<2> (acc[v][2], signal[v][2], k);
            acc[v][3] = fmaLane<3> (acc[v][3], signal[v][3], k);
        }

        for (int v = 0; v + 1 < NumVectors; ++v)
            for (int r = 0; r < 4; ++r)
                signal[v][r] = signal[v + 1][r];
    }

    for (int v = 0; v < NumVectors; ++v)
        y[v] = add (add (acc[v][0], acc[v][1]), add (acc[v][2], acc[v][3]));
}

/** NumOutputs (1 .. 3) consecutive outputs, for the end of a block that does not fill a vector.
    Here the vectors run across the taps: the four lanes of an accumulator are the four chains
    of one output. The same operations in the same order as a lane of firVectors, with far
    fewer loads than a whole vector of outputs would take; this is what keeps blocks of one or
    two samples affordable. */
template <int NumGroups, int NumOutputs>
EJDER_OS_INLINE void firFew (const float* x, const float* taps, float* y) noexcept
{
    Vec chains[NumOutputs];
    for (int n = 0; n < NumOutputs; ++n)
        chains[n] = zero();

    for (int t = 0; t < NumGroups; ++t)
    {
        const Vec k = load (taps + 4 * t);
        for (int n = 0; n < NumOutputs; ++n)
            chains[n] = fmaEach (chains[n], load (x + 4 * t + n), k);
    }

    for (int n = 0; n < NumOutputs; ++n)
        y[n] = sumOfPairs (chains[n]);
}

/** A tile of NumVectors vectors of outputs, starting with output `first`, handed to the sink. */
template <int NumGroups, int NumVectors, typename Sink>
EJDER_OS_INLINE void firTile (const float* window, const float* taps, int first, const Sink& sink) noexcept
{
    Vec y[NumVectors];
    firVectors<NumGroups, NumVectors> (window + first, taps, y);
    for (int v = 0; v < NumVectors; ++v)
        sink (first + 4 * v, y[v]);
}

/** The last NumOutputs (1 .. 3) outputs of a block, starting with output `first`. */
template <int NumGroups, int NumOutputs, typename Sink>
EJDER_OS_INLINE void firTail (const float* window, const float* taps, int first, const Sink& sink) noexcept
{
    float y[NumOutputs];
    firFew<NumGroups, NumOutputs> (window + first, taps, y);
    for (int n = 0; n < NumOutputs; ++n)
        sink (first + n, y[n]);
}

/** Runs the FIR over numOutputs positions: tiles of four vectors (see firVectors for why four),
    one smaller tile for the whole vectors that are left, and the last one to three outputs on
    their own. Every result is handed to the sink, which has to accept sink (index of the
    first output, vector of four outputs) and sink (index, one output). */
template <int NumGroups, typename Sink>
EJDER_OS_INLINE void runFir (const float* window, const float* taps, int numOutputs, const Sink& sink) noexcept
{
    int i = 0;
    for (; i + 16 <= numOutputs; i += 16)
        firTile<NumGroups, 4> (window, taps, i, sink);

    switch ((numOutputs - i) / 4)
    {
        case 3:  firTile<NumGroups, 3> (window, taps, i, sink); i += 12; break;
        case 2:  firTile<NumGroups, 2> (window, taps, i, sink); i += 8; break;
        case 1:  firTile<NumGroups, 1> (window, taps, i, sink); i += 4; break;
        default: break;
    }

    switch (numOutputs - i)
    {
        case 3:  firTail<NumGroups, 3> (window, taps, i, sink); break;
        case 2:  firTail<NumGroups, 2> (window, taps, i, sink); break;
        case 1:  firTail<NumGroups, 1> (window, taps, i, sink); break;
        default: break;
    }
}

//======================================================================================
// One stage up, one stage down
//======================================================================================
/** Receives the FIR branch of an interpolator and interleaves it with the delay branch. */
struct InterpolationSink
{
    const float* delayed;
    float* out;

    void operator() (int i, Vec even) const noexcept { storeInterleaved (out + 2 * i, even, load (delayed + i)); }

    void operator() (int i, float even) const noexcept
    {
        out[2 * i] = even;
        out[2 * i + 1] = delayed[i];
    }
};

/** Doubles the rate: reads numIn samples at `in` (and the history in front of them) and writes
    2 * numIn samples. With h the half-band kernel, M = 2K - 1 its delay and x the input,

        out[2n]     = sum_j 2 h[2j] x[n - j]   (j = 0 .. 2K - 1)     the FIR branch
        out[2n + 1] = 2 h[M] x[n - (K - 1)] = x[n - (K - 1)]         the centre tap: a pure delay

    which is the zero-stuffed input convolved with 2 h. */
template <int NumGroups>
void interpolate (const float* in, int numIn, float* out, const float* taps) noexcept
{
    constexpr int numTaps = 4 * NumGroups, numPairs = 2 * NumGroups;
    runFir<NumGroups> (in - (numTaps - 1), taps, numIn, InterpolationSink { in - (numPairs - 1), out });
}

/** Stores the outputs of the last down-sampling stage: plain samples. */
struct PlainStore
{
    float* out;

    void operator() (int i, Vec y) const noexcept { store (out + i, y); }
    void operator() (int i, float y) const noexcept { out[i] = y; }
};

/** Stores the outputs of an inner down-sampling stage the way the next stage wants its input:
    even and odd samples apart. */
struct SplitStore
{
    float* even;
    float* odd;

    void operator() (int i, Vec y) const noexcept
    {
        float lanes[4];
        store (lanes, y);
        even[i / 2] = lanes[0];
        odd[i / 2] = lanes[1];
        even[i / 2 + 1] = lanes[2];
        odd[i / 2 + 1] = lanes[3];
    }

    void operator() (int i, float y) const noexcept { ((i & 1) != 0 ? odd : even)[i / 2] = y; }
};

/** Receives the FIR branch of a decimator, adds the delay branch (the centre tap, 1/2) and
    passes the finished outputs on to `output`, which has the same two call operators. */
template <typename Store>
struct DecimationSink
{
    const float* delayed;
    Store output;

    void operator() (int i, Vec fir) const noexcept { output (i, fmaScalar (fir, load (delayed + i), 0.5f)); }
    void operator() (int i, float fir) const noexcept { output (i, std::fma (delayed[i], 0.5f, fir)); }
};

/** Halves the rate. even / odd point at the numOut newest even and odd input samples
    (x[2n] and x[2n + 1]); the history lies in front of them. The outputs

        y[n] = sum_j h[2j] x[2 (n - d - j)]  +  h[M] x[2 (n - d - K) + 1]     (h[M] = 1/2)

    go to `output` (a PlainStore or a SplitStore). d = extraDelay delays the input by 2 d samples. */
template <int NumGroups, typename Store>
EJDER_OS_INLINE void decimate (const float* even, const float* odd, int extraDelay, int numOut,
                               const float* taps, const Store& output) noexcept
{
    constexpr int numTaps = 4 * NumGroups, numPairs = 2 * NumGroups;
    runFir<NumGroups> (even - extraDelay - (numTaps - 1), taps, numOut,
                       DecimationSink<Store> { odd - extraDelay - numPairs, output });
}

/** Splits numPairs interleaved pairs into their even and odd samples. */
void deinterleave (const float* in, float* even, float* odd, int numPairs) noexcept
{
    int i = 0;
    for (; i + 4 <= numPairs; i += 4)
    {
        Vec e, o;
        loadDeinterleaved (in + 2 * i, e, o);
        store (even + i, e);
        store (odd + i, o);
    }
    for (; i < numPairs; ++i)
    {
        even[i] = in[2 * i];
        odd[i] = in[2 * i + 1];
    }
}

/** A sliding window has reached the end of its buffer: moves the history back to the front. */
void rewind (std::vector<float>& buffer, int writePos, int history) noexcept
{
    std::memmove (buffer.data(), buffer.data() + (writePos - history), sizeof (float) * (size_t) history);
}

} // namespace

//======================================================================================
float* Oversampler::UpStage::beginWrite (int numSamples) noexcept
{
    if (writePos + numSamples > capacity)
    {
        rewind (input, writePos, history);
        writePos = history;
    }
    return input.data() + writePos;
}

void Oversampler::DownStage::beginWrite (int numSamples) noexcept
{
    if (writePos + numSamples > capacity)
    {
        rewind (even, writePos, history);
        rewind (odd, writePos, history);
        writePos = history;
    }
}

//======================================================================================
void Oversampler::prepare (int newMaxFactor, int maxBaseBlockSize)
{
    maxFactor = roundDownToFactor (newMaxFactor);
    chunkSize = std::clamp (maxBaseBlockSize, 1, kMaxChunk);

    const int stagesInUse = numStagesFor (maxFactor);
    for (int s = 0; s < kNumStages; ++s)
    {
        const int numTaps = 2 * kPairs[s];
        const int blockLength = chunkSize << s; // samples per pass at the stage's low rate

        // The top down-sampling stage of a cascade also provides the latency padding: half the
        // padding at the cascade's top rate, in samples of the stage's low rate.
        up[s].history = numTaps - 1;
        down[s].history = numTaps - 1 + paddingAtTopRate (s + 1) / 2;

        // Room for one block behind the history, plus as much again as the history is long:
        // the window then has to be moved back at most once per `history` new samples, so even
        // one-sample blocks cost less than one moved sample per sample.
        up[s].capacity = up[s].history + blockLength + up[s].history;
        down[s].capacity = down[s].history + blockLength + down[s].history;

        if (s < stagesInUse)
        {
            up[s].input.assign ((size_t) up[s].capacity, 0.0f);
            down[s].even.assign ((size_t) down[s].capacity, 0.0f);
            down[s].odd.assign ((size_t) down[s].capacity, 0.0f);
        }
        else
        {
            up[s].input = {};
            down[s].even = {};
            down[s].odd = {};
        }
    }

    factor = std::min (factor, maxFactor);
    numStages = numStagesFor (factor);
    reset();
}

void Oversampler::setFactor (int newFactor) noexcept
{
    const int f = std::min (roundDownToFactor (newFactor), maxFactor);
    if (f == factor)
        return;

    factor = f;
    numStages = numStagesFor (f);
    reset();
}

void Oversampler::reset() noexcept
{
    for (int s = 0; s < kNumStages; ++s)
    {
        std::fill (up[s].input.begin(), up[s].input.end(), 0.0f);
        std::fill (down[s].even.begin(), down[s].even.end(), 0.0f);
        std::fill (down[s].odd.begin(), down[s].odd.end(), 0.0f);
        up[s].writePos = up[s].history;
        down[s].writePos = down[s].history;
    }
}

//======================================================================================
void Oversampler::upsample (const float* in, float* outHigh, int numBaseSamples) noexcept
{
    if (numBaseSamples <= 0)
        return;

    if (numStages == 0)
    {
        if (outHigh != in)
            std::memmove (outHigh, in, sizeof (float) * (size_t) numBaseSamples);
        return;
    }

    for (int done = 0; done < numBaseSamples; done += chunkSize)
        upsampleChunk (in + done, outHigh + (std::ptrdiff_t) done * factor, std::min (chunkSize, numBaseSamples - done));
}

void Oversampler::downsample (const float* inHigh, float* out, int numBaseSamples) noexcept
{
    if (numBaseSamples <= 0)
        return;

    if (numStages == 0)
    {
        if (out != inHigh)
            std::memmove (out, inHigh, sizeof (float) * (size_t) numBaseSamples);
        return;
    }

    // Each chunk is read completely before its (shorter) output is written, so out == inHigh works.
    for (int done = 0; done < numBaseSamples; done += chunkSize)
        downsampleChunk (inHigh + (std::ptrdiff_t) done * factor, out + done, std::min (chunkSize, numBaseSamples - done));
}

void Oversampler::upsampleChunk (const float* in, float* outHigh, int numBaseSamples) noexcept
{
    // Every stage writes straight into the input window of the next one; the last one writes
    // to the caller's buffer.
    float* x = up[0].beginWrite (numBaseSamples);
    std::memcpy (x, in, sizeof (float) * (size_t) numBaseSamples);

    int length = numBaseSamples;
    for (int s = 0; s < numStages; ++s)
    {
        float* out = s + 1 < numStages ? up[s + 1].beginWrite (2 * length) : outHigh;

        switch (s)
        {
            case 0:  interpolate<kGroups1> (x, length, out, kInterpolation1.data()); break;
            case 1:  interpolate<kGroups2> (x, length, out, kInterpolation2.data()); break;
            default: interpolate<kGroups3> (x, length, out, kInterpolation3.data()); break;
        }

        up[s].endWrite (length);
        x = out;
        length *= 2;
    }
}

void Oversampler::downsampleChunk (const float* inHigh, float* out, int numBaseSamples) noexcept
{
    const int top = numStages - 1;
    int length = numBaseSamples << top; // number of outputs of the stage at hand

    down[top].beginWrite (length);
    deinterleave (inHigh, down[top].even.data() + down[top].writePos, down[top].odd.data() + down[top].writePos, length);

    for (int s = top; s >= 0; --s)
    {
        DownStage& stage = down[s];
        const float* even = stage.even.data() + stage.writePos;
        const float* odd = stage.odd.data() + stage.writePos;
        const int extraDelay = s == top ? paddingAtTopRate (numStages) / 2 : 0;

        if (s == 0)
        {
            decimate<kGroups1> (even, odd, extraDelay, length, kDecimation1.data(), PlainStore { out });
        }
        else
        {
            // The output is the next stage's input.
            DownStage& next = down[s - 1];
            next.beginWrite (length / 2);
            const SplitStore split { next.even.data() + next.writePos, next.odd.data() + next.writePos };

            if (s == 1)
                decimate<kGroups2> (even, odd, extraDelay, length, kDecimation2.data(), split);
            else
                decimate<kGroups3> (even, odd, extraDelay, length, kDecimation3.data(), split);
        }

        stage.endWrite (length);
        length /= 2;
    }
}

//======================================================================================
std::vector<float> Oversampler::halfbandKernel (int stage)
{
    if (stage < 1 || stage > kNumStages)
        return {};

    // The FIR branch holds the taps at the even positions, the centre tap sits between its halves.
    const float* branch = stage == 1 ? kDecimation1.data() : (stage == 2 ? kDecimation2.data() : kDecimation3.data());
    const int numBranchTaps = 2 * kPairs[stage - 1];
    std::vector<float> kernel ((size_t) halfbandLength (stage), 0.0f);
    for (int j = 0; j < numBranchTaps; ++j)
        kernel[(size_t) (2 * j)] = branch[j];
    kernel[(size_t) (numBranchTaps - 1)] = 0.5f;
    return kernel;
}

} // namespace ejder

#undef EJDER_OS_INLINE
#undef EJDER_OS_NEON
