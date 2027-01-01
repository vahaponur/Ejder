#pragma once

#include <complex>
#include <memory>

namespace ejder
{

/** Real-input FFT of size N = 2^order, backed by Apple vDSP (Accelerate).

    Conventions (verified by core/tests/test_fft.cpp):
      forward:  X[k] = sum_{n=0}^{N-1} x[n] * exp(-j*2*pi*k*n/N),   k = 0 .. N/2   (N/2+1 bins, unnormalised)
      inverse:  x[n] = (1/N) * sum over the full Hermitian spectrum,  so inverse(forward(x)) == x

    The split variants read/write separate real and imaginary arrays of N/2+1 values each
    (im[0] and im[N/2] are ignored on input and written as 0 on output). They are the ones to
    use in hot paths.

    An instance owns scratch buffers: it is NOT safe to call the same instance from two threads
    at once, but all transform methods are allocation-free and lock-free, so a dedicated
    instance may be used on the audio thread. Construction allocates.

    Supported orders: 2 .. 24.
*/
template <typename Real>
class RealFFT
{
public:
    explicit RealFFT (int order);
    ~RealFFT();

    RealFFT (const RealFFT&) = delete;
    RealFFT& operator= (const RealFFT&) = delete;

    int order() const noexcept      { return fftOrder; }
    int size() const noexcept       { return 1 << fftOrder; }
    int numBins() const noexcept    { return (1 << fftOrder) / 2 + 1; }

    void forward (const Real* timeIn, std::complex<Real>* freqOut) noexcept;
    void inverse (const std::complex<Real>* freqIn, Real* timeOut) noexcept;

    void forwardSplit (const Real* timeIn, Real* reOut, Real* imOut) noexcept;
    void inverseSplit (const Real* reIn, const Real* imIn, Real* timeOut) noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
    int fftOrder;
};

using FFTf = RealFFT<float>;
using FFTd = RealFFT<double>;

} // namespace ejder
