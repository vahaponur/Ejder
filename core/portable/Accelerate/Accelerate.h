#pragma once
// A stand-in for Apple's Accelerate framework on other systems: the handful of vDSP / vForce
// functions the core uses, under their own names and with their documented meaning, in plain C++.
// This folder is on the include path only where the framework does not exist (or when
// <PROJECT>_PORTABLE_MATH is ON, which is how it is tested on a Mac). macOS builds use the framework.
//
// The loops are written so that the compiler can vectorise them. Like their models, none of the
// functions allocates or locks, except those that create a setup. Sums are formed in a fixed order,
// so a result depends on the values only, not on alignment or on where a block starts.
#include <algorithm>
#include <cmath>
#include <cstddef>

using vDSP_Length = std::size_t;
using vDSP_Stride = std::ptrdiff_t;

struct DSPComplex            { float real, imag; };
struct DSPDoubleComplex      { double real, imag; };
struct DSPSplitComplex       { float* realp; float* imagp; };
struct DSPDoubleSplitComplex { double* realp; double* imagp; };

using FFTDirection = int;
using FFTRadix = int;
constexpr FFTDirection kFFTDirection_Forward = 1, kFFTDirection_Inverse = -1;
constexpr FFTRadix kFFTRadix2 = 0;

//---- transforms (PortableMath.cpp) -----------------------------------------------------
struct OpaqueFFTSetup;
struct OpaqueFFTSetupD;
using FFTSetup = OpaqueFFTSetup*;
using FFTSetupD = OpaqueFFTSetupD*;

/** For real transforms of up to 2^log2n points. Read-only afterwards: may be shared by threads. */
FFTSetup vDSP_create_fftsetup (vDSP_Length log2n, FFTRadix);
FFTSetupD vDSP_create_fftsetupD (vDSP_Length log2n, FFTRadix);
void vDSP_destroy_fftsetup (FFTSetup);
void vDSP_destroy_fftsetupD (FFTSetupD);

/** In place, packed: DC in realp[0], Nyquist in imagp[0]. Forward gives twice the spectrum; the
    inverse of a true spectrum gives n times the signal. Strides must be 1. */
void vDSP_fft_zrip (FFTSetup, const DSPSplitComplex*, vDSP_Stride, vDSP_Length log2n, FFTDirection) noexcept;
void vDSP_fft_zripD (FFTSetupD, const DSPDoubleSplitComplex*, vDSP_Stride, vDSP_Length log2n, FFTDirection) noexcept;

struct vDSP_DFT_SetupStruct;
using vDSP_DFT_Setup = vDSP_DFT_SetupStruct*;
enum vDSP_DCT_Type { vDSP_DCT_II = 2 };

/** out[k] = sum in[j] cos (k (j + 1/2) pi / n); n a power of two. One thread at a time per setup. */
vDSP_DFT_Setup vDSP_DCT_CreateSetup (vDSP_DFT_Setup previous, vDSP_Length n, vDSP_DCT_Type);
void vDSP_DCT_Execute (const vDSP_DFT_SetupStruct*, const float* in, float* out) noexcept;
void vDSP_DFT_DestroySetup (vDSP_DFT_Setup);

//---- sums ------------------------------------------------------------------------------
namespace portable_math
{
/** Sum of term (i), i < n, in sixteen lanes. */
template <typename Term>
inline float sumOf (vDSP_Length n, Term&& term) noexcept
{
    constexpr vDSP_Length lanes = 16;
    float lane[lanes] = {};
    vDSP_Length i = 0;
    for (; i + lanes <= n; i += lanes)
        for (vDSP_Length l = 0; l < lanes; ++l)
            lane[l] += term (i + l);

    for (vDSP_Length width = lanes / 2; width > 0; width /= 2)
        for (vDSP_Length l = 0; l < width; ++l)
            lane[l] += lane[l + width];

    float rest = 0.0f;
    for (; i < n; ++i)
        rest += term (i);
    return lane[0] + rest;
}
} // namespace portable_math

inline void vDSP_dotpr (const float* a, vDSP_Stride sa, const float* b, vDSP_Stride sb, float* out, vDSP_Length n) noexcept
{
    *out = sa == 1 && sb == 1 ? portable_math::sumOf (n, [=] (vDSP_Length i) { return a[i] * b[i]; })
                              : portable_math::sumOf (n, [=] (vDSP_Length i) { return a[(vDSP_Stride) i * sa] * b[(vDSP_Stride) i * sb]; });
}
inline void vDSP_sve (const float* a, vDSP_Stride s, float* out, vDSP_Length n) noexcept
{
    *out = portable_math::sumOf (n, [=] (vDSP_Length i) { return a[(vDSP_Stride) i * s]; });
}
inline void vDSP_svemg (const float* a, vDSP_Stride s, float* out, vDSP_Length n) noexcept
{
    *out = portable_math::sumOf (n, [=] (vDSP_Length i) { return std::abs (a[(vDSP_Stride) i * s]); });
}
inline void vDSP_svesq (const float* a, vDSP_Stride s, float* out, vDSP_Length n) noexcept
{
    *out = portable_math::sumOf (n, [=] (vDSP_Length i) { const float v = a[(vDSP_Stride) i * s]; return v * v; });
}
inline void vDSP_distancesq (const float* a, vDSP_Stride sa, const float* b, vDSP_Stride sb, float* out, vDSP_Length n) noexcept
{
    *out = portable_math::sumOf (n, [=] (vDSP_Length i) { const float d = a[(vDSP_Stride) i * sa] - b[(vDSP_Stride) i * sb]; return d * d; });
}
inline void vDSP_maxmgv (const float* a, vDSP_Stride s, float* out, vDSP_Length n) noexcept
{
    float peak = 0.0f;
    for (vDSP_Length i = 0; i < n; ++i)
    {
        const float v = std::abs (a[(vDSP_Stride) i * s]);
        peak = v > peak ? v : peak;
    }
    *out = peak;
}

/** Correlation: out[i] = sum a[i + k] filter[k], k < p. */
inline void vDSP_conv (const float* a, vDSP_Stride, const float* filter, vDSP_Stride, float* out, vDSP_Stride, vDSP_Length n, vDSP_Length p) noexcept
{
    for (vDSP_Length i = 0; i < n; ++i)
        vDSP_dotpr (a + i, 1, filter, 1, out + i, p);
}
/** The same, keeping every factor-th value. */
inline void vDSP_desamp (const float* a, vDSP_Stride factor, const float* filter, float* out, vDSP_Length n, vDSP_Length p) noexcept
{
    for (vDSP_Length i = 0; i < n; ++i)
        vDSP_dotpr (a + (vDSP_Stride) i * factor, 1, filter, 1, out + i, p);
}

//---- element by element ----------------------------------------------------------------
#define PORTABLE_MATH_EACH(expression) for (vDSP_Length n_ = 0; n_ < n; ++n_) { const auto i = (vDSP_Stride) n_; expression; }

inline void vDSP_vclr (float* c, vDSP_Stride sc, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (c[i * sc] = 0.0f) }
inline void vDSP_vclrD (double* c, vDSP_Stride sc, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (c[i * sc] = 0.0) }
inline void vDSP_vfill (const float* a, float* c, vDSP_Stride sc, vDSP_Length n) noexcept { const float v = *a; PORTABLE_MATH_EACH (c[i * sc] = v) }
inline void vDSP_vsmul (const float* a, vDSP_Stride sa, const float* b, float* c, vDSP_Stride sc, vDSP_Length n) noexcept { const float k = *b; PORTABLE_MATH_EACH (c[i * sc] = a[i * sa] * k) }
inline void vDSP_vsmulD (const double* a, vDSP_Stride sa, const double* b, double* c, vDSP_Stride sc, vDSP_Length n) noexcept { const double k = *b; PORTABLE_MATH_EACH (c[i * sc] = a[i * sa] * k) }
inline void vDSP_vsadd (const float* a, vDSP_Stride sa, const float* b, float* c, vDSP_Stride sc, vDSP_Length n) noexcept { const float k = *b; PORTABLE_MATH_EACH (c[i * sc] = a[i * sa] + k) }
inline void vDSP_vsaddD (const double* a, vDSP_Stride sa, const double* b, double* c, vDSP_Stride sc, vDSP_Length n) noexcept { const double k = *b; PORTABLE_MATH_EACH (c[i * sc] = a[i * sa] + k) }
inline void vDSP_vadd (const float* a, vDSP_Stride sa, const float* b, vDSP_Stride sb, float* c, vDSP_Stride sc, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (c[i * sc] = a[i * sa] + b[i * sb]) }
/** c = a - b: the value to subtract comes first. */
inline void vDSP_vsub (const float* b, vDSP_Stride sb, const float* a, vDSP_Stride sa, float* c, vDSP_Stride sc, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (c[i * sc] = a[i * sa] - b[i * sb]) }
inline void vDSP_vmul (const float* a, vDSP_Stride sa, const float* b, vDSP_Stride sb, float* c, vDSP_Stride sc, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (c[i * sc] = a[i * sa] * b[i * sb]) }
/** d = a b + c */
inline void vDSP_vsma (const float* a, vDSP_Stride sa, const float* b, const float* c, vDSP_Stride sc, float* d, vDSP_Stride sd, vDSP_Length n) noexcept { const float k = *b; PORTABLE_MATH_EACH (d[i * sd] = a[i * sa] * k + c[i * sc]) }
inline void vDSP_vclip (const float* a, vDSP_Stride sa, const float* lo, const float* hi, float* c, vDSP_Stride sc, vDSP_Length n) noexcept
{
    const float low = *lo, high = *hi;
    PORTABLE_MATH_EACH (const float v = a[i * sa]; c[i * sc] = v < low ? low : (v > high ? high : v))
}
inline void vDSP_vspdp (const float* a, vDSP_Stride sa, double* c, vDSP_Stride sc, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (c[i * sc] = (double) a[i * sa]) }
inline void vDSP_vdpsp (const double* a, vDSP_Stride sa, float* c, vDSP_Stride sc, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (c[i * sc] = (float) a[i * sa]) }

//---- split complex ---------------------------------------------------------------------
/** Interleaved to split and back. The stride of the interleaved side counts reals: it must be 2. */
inline void vDSP_ctoz (const DSPComplex* c, vDSP_Stride, const DSPSplitComplex* z, vDSP_Stride sz, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (z->realp[i * sz] = c[i].real; z->imagp[i * sz] = c[i].imag) }
inline void vDSP_ctozD (const DSPDoubleComplex* c, vDSP_Stride, const DSPDoubleSplitComplex* z, vDSP_Stride sz, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (z->realp[i * sz] = c[i].real; z->imagp[i * sz] = c[i].imag) }
inline void vDSP_ztoc (const DSPSplitComplex* z, vDSP_Stride sz, DSPComplex* c, vDSP_Stride, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (c[i].real = z->realp[i * sz]; c[i].imag = z->imagp[i * sz]) }
inline void vDSP_ztocD (const DSPDoubleSplitComplex* z, vDSP_Stride sz, DSPDoubleComplex* c, vDSP_Stride, vDSP_Length n) noexcept { PORTABLE_MATH_EACH (c[i].real = z->realp[i * sz]; c[i].imag = z->imagp[i * sz]) }

inline void vDSP_zvmags (const DSPSplitComplex* a, vDSP_Stride sa, float* c, vDSP_Stride sc, vDSP_Length n) noexcept
{
    const float* re = a->realp; const float* im = a->imagp;
    PORTABLE_MATH_EACH (c[i * sc] = re[i * sa] * re[i * sa] + im[i * sa] * im[i * sa])
}
/** c = a b (conjugate 1) or conj (a) b (conjugate -1). Any of them may be the same. */
inline void vDSP_zvmul (const DSPSplitComplex* a, vDSP_Stride sa, const DSPSplitComplex* b, vDSP_Stride sb, const DSPSplitComplex* c, vDSP_Stride sc, vDSP_Length n, int conjugate) noexcept
{
    const float sign = conjugate < 0 ? -1.0f : 1.0f;
    const float* ar = a->realp; const float* ai = a->imagp; const float* br = b->realp; const float* bi = b->imagp;
    float* cr = c->realp; float* ci = c->imagp;
    PORTABLE_MATH_EACH (const float xr = ar[i * sa]; const float xi = sign * ai[i * sa]; const float yr = br[i * sb]; const float yi = bi[i * sb];
                        cr[i * sc] = xr * yr - xi * yi; ci[i * sc] = xr * yi + xi * yr)
}
/** d = a b + c */
inline void vDSP_zvma (const DSPSplitComplex* a, vDSP_Stride sa, const DSPSplitComplex* b, vDSP_Stride sb, const DSPSplitComplex* c, vDSP_Stride sc,
                       const DSPSplitComplex* d, vDSP_Stride sd, vDSP_Length n) noexcept
{
    const float* ar = a->realp; const float* ai = a->imagp; const float* br = b->realp; const float* bi = b->imagp;
    const float* cr = c->realp; const float* ci = c->imagp; float* dr = d->realp; float* di = d->imagp;
    PORTABLE_MATH_EACH (const float xr = ar[i * sa]; const float xi = ai[i * sa]; const float yr = br[i * sb]; const float yi = bi[i * sb];
                        const float zr = cr[i * sc]; const float zi = ci[i * sc];
                        dr[i * sd] = zr + xr * yr - xi * yi; di[i * sd] = zi + xr * yi + xi * yr)
}

//---- vForce: out and in may be the same -----------------------------------------------
#define PORTABLE_MATH_VFORCE(name, Type, function) \
    inline void name (Type* out, const Type* in, const int* count) noexcept { for (int i = 0; i < *count; ++i) out[i] = function (in[i]); }

PORTABLE_MATH_VFORCE (vvlog10, double, std::log10)
PORTABLE_MATH_VFORCE (vvlog10f, float, std::log10)
PORTABLE_MATH_VFORCE (vvsqrt, double, std::sqrt)
PORTABLE_MATH_VFORCE (vvexp, double, std::exp)
PORTABLE_MATH_VFORCE (vvexpf, float, std::exp)
PORTABLE_MATH_VFORCE (vvexpm1f, float, std::expm1)
PORTABLE_MATH_VFORCE (vvlog1pf, float, std::log1p)
PORTABLE_MATH_VFORCE (vvtanhf, float, std::tanh)
PORTABLE_MATH_VFORCE (vvsinf, float, std::sin)

#undef PORTABLE_MATH_EACH
#undef PORTABLE_MATH_VFORCE
