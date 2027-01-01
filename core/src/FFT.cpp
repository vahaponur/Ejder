#include "ejder/FFT.h"

#include <Accelerate/Accelerate.h>
#include <cassert>
#include <vector>

namespace ejder
{

//======================================================================================
// float
//======================================================================================
template <>
struct RealFFT<float>::Impl
{
    explicit Impl (int order)
        : log2n ((vDSP_Length) order), n (1 << order), half (n / 2),
          re ((size_t) half), im ((size_t) half)
    {
        setup = vDSP_create_fftsetup (log2n, kFFTRadix2);
        assert (setup != nullptr);
    }

    ~Impl() { vDSP_destroy_fftsetup (setup); }

    vDSP_Length log2n;
    int n, half;
    FFTSetup setup = nullptr;
    std::vector<float> re, im;
};

template <>
RealFFT<float>::RealFFT (int order) : impl (std::make_unique<Impl> (order)), fftOrder (order)
{
    assert (order >= 2 && order <= 24);
}

template <>
RealFFT<float>::~RealFFT() = default;

template <>
void RealFFT<float>::forwardSplit (const float* timeIn, float* reOut, float* imOut) noexcept
{
    auto& s = *impl;
    DSPSplitComplex z { s.re.data(), s.im.data() };
    vDSP_ctoz (reinterpret_cast<const DSPComplex*> (timeIn), 2, &z, 1, (vDSP_Length) s.half);
    vDSP_fft_zrip (s.setup, &z, 1, s.log2n, kFFTDirection_Forward);

    // vDSP's real forward transform is scaled by 2; packed format keeps DC in re[0], Nyquist in im[0].
    const float scale = 0.5f;
    reOut[0] = s.re[0] * scale;
    imOut[0] = 0.0f;
    reOut[s.half] = s.im[0] * scale;
    imOut[s.half] = 0.0f;
    vDSP_vsmul (s.re.data() + 1, 1, &scale, reOut + 1, 1, (vDSP_Length) (s.half - 1));
    vDSP_vsmul (s.im.data() + 1, 1, &scale, imOut + 1, 1, (vDSP_Length) (s.half - 1));
}

template <>
void RealFFT<float>::inverseSplit (const float* reIn, const float* imIn, float* timeOut) noexcept
{
    auto& s = *impl;
    // vDSP's real inverse of a true (unscaled) spectrum returns N * x.
    const float scale = 1.0f / (float) s.n;
    s.re[0] = reIn[0] * scale;
    s.im[0] = reIn[s.half] * scale;
    vDSP_vsmul (reIn + 1, 1, &scale, s.re.data() + 1, 1, (vDSP_Length) (s.half - 1));
    vDSP_vsmul (imIn + 1, 1, &scale, s.im.data() + 1, 1, (vDSP_Length) (s.half - 1));

    DSPSplitComplex z { s.re.data(), s.im.data() };
    vDSP_fft_zrip (s.setup, &z, 1, s.log2n, kFFTDirection_Inverse);
    vDSP_ztoc (&z, 1, reinterpret_cast<DSPComplex*> (timeOut), 2, (vDSP_Length) s.half);
}

//======================================================================================
// double
//======================================================================================
template <>
struct RealFFT<double>::Impl
{
    explicit Impl (int order)
        : log2n ((vDSP_Length) order), n (1 << order), half (n / 2),
          re ((size_t) half), im ((size_t) half)
    {
        setup = vDSP_create_fftsetupD (log2n, kFFTRadix2);
        assert (setup != nullptr);
    }

    ~Impl() { vDSP_destroy_fftsetupD (setup); }

    vDSP_Length log2n;
    int n, half;
    FFTSetupD setup = nullptr;
    std::vector<double> re, im;
};

template <>
RealFFT<double>::RealFFT (int order) : impl (std::make_unique<Impl> (order)), fftOrder (order)
{
    assert (order >= 2 && order <= 24);
}

template <>
RealFFT<double>::~RealFFT() = default;

template <>
void RealFFT<double>::forwardSplit (const double* timeIn, double* reOut, double* imOut) noexcept
{
    auto& s = *impl;
    DSPDoubleSplitComplex z { s.re.data(), s.im.data() };
    vDSP_ctozD (reinterpret_cast<const DSPDoubleComplex*> (timeIn), 2, &z, 1, (vDSP_Length) s.half);
    vDSP_fft_zripD (s.setup, &z, 1, s.log2n, kFFTDirection_Forward);

    const double scale = 0.5;
    reOut[0] = s.re[0] * scale;
    imOut[0] = 0.0;
    reOut[s.half] = s.im[0] * scale;
    imOut[s.half] = 0.0;
    vDSP_vsmulD (s.re.data() + 1, 1, &scale, reOut + 1, 1, (vDSP_Length) (s.half - 1));
    vDSP_vsmulD (s.im.data() + 1, 1, &scale, imOut + 1, 1, (vDSP_Length) (s.half - 1));
}

template <>
void RealFFT<double>::inverseSplit (const double* reIn, const double* imIn, double* timeOut) noexcept
{
    auto& s = *impl;
    const double scale = 1.0 / (double) s.n;
    s.re[0] = reIn[0] * scale;
    s.im[0] = reIn[s.half] * scale;
    vDSP_vsmulD (reIn + 1, 1, &scale, s.re.data() + 1, 1, (vDSP_Length) (s.half - 1));
    vDSP_vsmulD (imIn + 1, 1, &scale, s.im.data() + 1, 1, (vDSP_Length) (s.half - 1));

    DSPDoubleSplitComplex z { s.re.data(), s.im.data() };
    vDSP_fft_zripD (s.setup, &z, 1, s.log2n, kFFTDirection_Inverse);
    vDSP_ztocD (&z, 1, reinterpret_cast<DSPDoubleComplex*> (timeOut), 2, (vDSP_Length) s.half);
}

//======================================================================================
// Interleaved std::complex convenience wrappers. Not for the audio thread: they go through a
// thread-local scratch buffer that is allocated on first use.
//======================================================================================
namespace
{
template <typename Real>
struct ScratchPair
{
    std::vector<Real> re, im;
};

template <typename Real>
ScratchPair<Real>& scratchFor (int bins)
{
    thread_local ScratchPair<Real> s;
    if ((int) s.re.size() < bins)
    {
        s.re.resize ((size_t) bins);
        s.im.resize ((size_t) bins);
    }
    return s;
}
} // namespace

template <typename Real>
void RealFFT<Real>::forward (const Real* timeIn, std::complex<Real>* freqOut) noexcept
{
    const int bins = numBins();
    auto& s = scratchFor<Real> (bins);
    forwardSplit (timeIn, s.re.data(), s.im.data());
    for (int k = 0; k < bins; ++k)
        freqOut[k] = { s.re[(size_t) k], s.im[(size_t) k] };
}

template <typename Real>
void RealFFT<Real>::inverse (const std::complex<Real>* freqIn, Real* timeOut) noexcept
{
    const int bins = numBins();
    auto& s = scratchFor<Real> (bins);
    for (int k = 0; k < bins; ++k)
    {
        s.re[(size_t) k] = freqIn[k].real();
        s.im[(size_t) k] = freqIn[k].imag();
    }
    inverseSplit (s.re.data(), s.im.data(), timeOut);
}

template class RealFFT<float>;
template class RealFFT<double>;

} // namespace ejder
