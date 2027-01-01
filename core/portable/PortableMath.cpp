// The transforms of the Accelerate stand-in (see Accelerate/Accelerate.h).
//
// A real transform of n points is a complex one of n/2 plus a pass that separates the spectra of
// the even and odd samples. The complex one is a decimation-in-time FFT: bit reversal, then pairs
// of radix-2 stages merged into radix-4 butterflies. It works in place without any scratch memory,
// so that a setup can be shared by threads and nothing is allocated on the audio thread. Every stage
// has its twiddles in consecutive memory, which lets the compiler vectorise the inner loops.
#include "Accelerate/Accelerate.h"

#include <cstdint>
#include <numbers>
#include <utility>
#include <vector>

namespace
{
template <typename Real>
struct Stage // butterflies of distance m: w^j, w^2j, w^3j for w = exp (-2 pi i / 4m), j < m
{
    std::vector<Real> re[3], im[3];
};

template <typename Real>
class Transform
{
public:
    explicit Transform (int maxOrder) : stages ((std::size_t) std::max (1, maxOrder - 1))
    {
        for (std::size_t s = 0; s < stages.size(); ++s)
        {
            const std::size_t m = (std::size_t) 1 << s;
            const bool onlyFirst = s + 1 == stages.size(); // used for the real / complex conversion alone
            for (int power = 0; power < (onlyFirst ? 1 : 3); ++power)
            {
                stages[s].re[power].resize (m);
                stages[s].im[power].resize (m);
                for (std::size_t j = 0; j < m; ++j)
                {
                    const double angle = -0.5 * std::numbers::pi * (double) ((std::size_t) (power + 1) * j) / (double) m;
                    stages[s].re[power][j] = (Real) std::cos (angle);
                    stages[s].im[power][j] = (Real) std::sin (angle);
                }
            }
        }
    }

    /** Packed real transform of 2^order points, in place. */
    void real (Real* re, Real* im, int order, bool inverse) const noexcept
    {
        const int half = 1 << (order - 1);
        if (! inverse)
        {
            complex (re, im, order - 1);
            const Real dc = re[0], nyquist = im[0];
            re[0] = 2 * (dc + nyquist);
            im[0] = 2 * (dc - nyquist);
            separate (re, im, half, Real (1));
        }
        else
        {
            const Real dc = re[0], nyquist = im[0];
            re[0] = dc + nyquist;
            im[0] = dc - nyquist;
            separate (re, im, half, Real (-1));
            complex (im, re, order - 1); // swapping the parts conjugates input and output: the inverse
        }
    }

private:
    /** With e = z[k] + conj z[h - k] and o = z[k] - conj z[h - k], forward:  e - i w o,  inverse:  e + i conj (w) o
        for w = exp (-2 pi i k / 2h); and the same for h - k, where both are conjugates. */
    void separate (Real* re, Real* im, int half, Real direction) const noexcept
    {
        if (half < 2)
            return;
        const int quarter = half / 2;
        const auto& stage = stages[(std::size_t) log2Of (quarter)];
        const Real* wr = stage.re[0].data();
        const Real* wi = stage.im[0].data();
        re[quarter] *= 2;
        im[quarter] *= -2;

        for (int k = 1; k < quarter; ++k)
        {
            const Real ar = re[k], ai = im[k], br = re[half - k], bi = im[half - k];
            const Real er = ar + br, ei = ai - bi, orr = ar - br, oi = ai + bi;
            // t = direction * (-i) w o, with w conjugated for the inverse
            const Real cr = wr[k], ci = direction * wi[k];
            const Real pr = cr * orr - ci * oi, pi = cr * oi + ci * orr;
            const Real tr = direction * pi, ti = -direction * pr;
            re[k] = er + tr;
            im[k] = ei + ti;
            re[half - k] = er - tr;
            im[half - k] = ti - ei;
        }
    }

    void complex (Real* re, Real* im, int order) const noexcept
    {
        const int n = 1 << order;
        for (int i = 1, j = 0; i < n; ++i)
        {
            int bit = n >> 1;
            for (; (j & bit) != 0; bit >>= 1)
                j ^= bit;
            j ^= bit;
            if (i < j)
            {
                std::swap (re[i], re[j]);
                std::swap (im[i], im[j]);
            }
        }

        int m = 1;
        if ((order & 1) != 0)
        {
            for (int i = 0; i < n; i += 2)
            {
                const Real ar = re[i], ai = im[i], br = re[i + 1], bi = im[i + 1];
                re[i] = ar + br;
                im[i] = ai + bi;
                re[i + 1] = ar - br;
                im[i + 1] = ai - bi;
            }
            m = 2;
        }
        else if (order > 0)
        {
            for (int i = 0; i < n; i += 4)
            {
                const Real sr = re[i] + re[i + 1], si = im[i] + im[i + 1], dr = re[i] - re[i + 1], di = im[i] - im[i + 1];
                const Real tr = re[i + 2] + re[i + 3], ti = im[i + 2] + im[i + 3], ur = re[i + 2] - re[i + 3], ui = im[i + 2] - im[i + 3];
                re[i] = sr + tr;     im[i] = si + ti;
                re[i + 2] = sr - tr; im[i + 2] = si - ti;
                re[i + 1] = dr + ui; im[i + 1] = di - ur;
                re[i + 3] = dr - ui; im[i + 3] = di + ur;
            }
            m = 4;
        }

        for (; m < n; m *= 4)
        {
            const auto& stage = stages[(std::size_t) log2Of (m)];
            for (int start = 0; start < n; start += 4 * m)
                butterflies (re + start, im + start, m, stage);
        }
    }

    static void butterflies (Real* __restrict re, Real* __restrict im, int m, const Stage<Real>& stage) noexcept
    {
        // Bit-reversed order: the second quarter takes w^2j, the third w^j.
        const Real* __restrict w1r = stage.re[0].data(); const Real* __restrict w1i = stage.im[0].data();
        const Real* __restrict w2r = stage.re[1].data(); const Real* __restrict w2i = stage.im[1].data();
        const Real* __restrict w3r = stage.re[2].data(); const Real* __restrict w3i = stage.im[2].data();
        Real* __restrict bRe = re + m;     Real* __restrict bIm = im + m;
        Real* __restrict cRe = re + 2 * m; Real* __restrict cIm = im + 2 * m;
        Real* __restrict dRe = re + 3 * m; Real* __restrict dIm = im + 3 * m;

        for (int j = 0; j < m; ++j)
        {
            const Real br = bRe[j] * w2r[j] - bIm[j] * w2i[j], bi = bRe[j] * w2i[j] + bIm[j] * w2r[j];
            const Real cr = cRe[j] * w1r[j] - cIm[j] * w1i[j], ci = cRe[j] * w1i[j] + cIm[j] * w1r[j];
            const Real dr = dRe[j] * w3r[j] - dIm[j] * w3i[j], di = dRe[j] * w3i[j] + dIm[j] * w3r[j];
            const Real sr = re[j] + br, si = im[j] + bi, tr = re[j] - br, ti = im[j] - bi;
            const Real ur = cr + dr, ui = ci + di, vr = cr - dr, vi = ci - di;
            re[j] = sr + ur;  im[j] = si + ui;
            cRe[j] = sr - ur; cIm[j] = si - ui;
            bRe[j] = tr + vi; bIm[j] = ti - vr;
            dRe[j] = tr - vi; dIm[j] = ti + vr;
        }
    }

    static int log2Of (int powerOfTwo) noexcept
    {
        int result = 0;
        while ((1 << result) < powerOfTwo)
            ++result;
        return result;
    }

    std::vector<Stage<Real>> stages;
};
} // namespace

struct OpaqueFFTSetup  { Transform<float> transform; };
struct OpaqueFFTSetupD { Transform<double> transform; };

FFTSetup vDSP_create_fftsetup (vDSP_Length log2n, FFTRadix)   { return new OpaqueFFTSetup { Transform<float> ((int) log2n) }; }
FFTSetupD vDSP_create_fftsetupD (vDSP_Length log2n, FFTRadix) { return new OpaqueFFTSetupD { Transform<double> ((int) log2n) }; }
void vDSP_destroy_fftsetup (FFTSetup setup)                    { delete setup; }
void vDSP_destroy_fftsetupD (FFTSetupD setup)                  { delete setup; }

void vDSP_fft_zrip (FFTSetup setup, const DSPSplitComplex* z, vDSP_Stride, vDSP_Length log2n, FFTDirection direction) noexcept
{
    setup->transform.real (z->realp, z->imagp, (int) log2n, direction == kFFTDirection_Inverse);
}

void vDSP_fft_zripD (FFTSetupD setup, const DSPDoubleSplitComplex* z, vDSP_Stride, vDSP_Length log2n, FFTDirection direction) noexcept
{
    setup->transform.real (z->realp, z->imagp, (int) log2n, direction == kFFTDirection_Inverse);
}

//======================================================================================
// Cosine transform through a real FFT of the same length (Makhoul): even samples forwards, odd ones
// backwards; then out[k] is the real part of exp (-i pi k / 2n) times the spectrum.
struct vDSP_DFT_SetupStruct
{
    explicit vDSP_DFT_SetupStruct (int log2n) : order (log2n), transform (log2n), re ((std::size_t) 1 << (log2n - 1)), im (re.size()) {}

    int order;
    Transform<double> transform;
    mutable std::vector<double> re, im;
};

vDSP_DFT_Setup vDSP_DCT_CreateSetup (vDSP_DFT_Setup, vDSP_Length n, vDSP_DCT_Type)
{
    int order = 0;
    while (((vDSP_Length) 1 << order) < n)
        ++order;
    return order >= 2 && ((vDSP_Length) 1 << order) == n ? new vDSP_DFT_SetupStruct (order) : nullptr;
}

void vDSP_DFT_DestroySetup (vDSP_DFT_Setup setup) { delete setup; }

void vDSP_DCT_Execute (const vDSP_DFT_SetupStruct* setup, const float* in, float* out) noexcept
{
    const int n = 1 << setup->order, half = n / 2;
    auto& re = setup->re;
    auto& im = setup->im;
    const auto reordered = [=] (int i) { return (double) in[i < half ? 2 * i : 2 * (n - 1 - i) + 1]; };
    for (int i = 0; i < half; ++i)
    {
        re[(std::size_t) i] = reordered (2 * i);
        im[(std::size_t) i] = reordered (2 * i + 1);
    }
    setup->transform.real (re.data(), im.data(), setup->order, false); // twice the spectrum

    out[0] = (float) (0.5 * re[0]);
    out[half] = (float) (0.5 * im[0] * std::numbers::sqrt2 * 0.5);
    for (int k = 1; k < half; ++k)
    {
        const double angle = 0.5 * std::numbers::pi * (double) k / (double) n, c = 0.5 * std::cos (angle), s = 0.5 * std::sin (angle);
        const double x = re[(std::size_t) k], y = im[(std::size_t) k];
        out[k] = (float) (c * x + s * y);
        out[n - k] = (float) (s * x - c * y);
    }
}
