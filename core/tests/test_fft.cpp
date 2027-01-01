#include "tfw.h"

#include "ejder/FFT.h"

#include <complex>
#include <random>
#include <vector>

using namespace ejder;

namespace
{
template <typename Real>
std::vector<std::complex<double>> naiveDFT (const std::vector<Real>& x)
{
    const int n = (int) x.size();
    std::vector<std::complex<double>> out ((size_t) n / 2 + 1);
    const double pi = 3.14159265358979323846;
    for (int k = 0; k <= n / 2; ++k)
    {
        std::complex<double> acc { 0.0, 0.0 };
        for (int i = 0; i < n; ++i)
            acc += (double) x[(size_t) i] * std::polar (1.0, -2.0 * pi * k * i / n);
        out[(size_t) k] = acc;
    }
    return out;
}

template <typename Real>
void runChecks (int order, double tol)
{
    const int n = 1 << order;
    std::mt19937 rng (1234u + (unsigned) order);
    std::uniform_real_distribution<double> dist (-1.0, 1.0);
    std::vector<Real> x ((size_t) n);
    for (auto& v : x)
        v = (Real) dist (rng);

    RealFFT<Real> fft (order);
    CHECK (fft.size() == n);
    CHECK (fft.numBins() == n / 2 + 1);

    std::vector<std::complex<Real>> spec ((size_t) n / 2 + 1);
    fft.forward (x.data(), spec.data());

    const auto ref = naiveDFT (x);
    double worst = 0.0;
    for (int k = 0; k <= n / 2; ++k)
        worst = std::max (worst, std::abs (std::complex<double> (spec[(size_t) k]) - ref[(size_t) k]));
    CHECK_MSG (worst < tol * n, "forward mismatch vs naive DFT: %g (order %d)", worst, order);

    std::vector<Real> back ((size_t) n);
    fft.inverse (spec.data(), back.data());
    double worstRt = 0.0;
    for (int i = 0; i < n; ++i)
        worstRt = std::max (worstRt, (double) std::abs (back[(size_t) i] - x[(size_t) i]));
    CHECK_MSG (worstRt < tol * 8, "round-trip error %g (order %d)", worstRt, order);

    // split variants agree with the interleaved ones
    std::vector<Real> re ((size_t) n / 2 + 1), im ((size_t) n / 2 + 1), back2 ((size_t) n);
    fft.forwardSplit (x.data(), re.data(), im.data());
    for (int k = 0; k <= n / 2; ++k)
    {
        CHECK_NEAR (re[(size_t) k], spec[(size_t) k].real(), tol * n);
        CHECK_NEAR (im[(size_t) k], spec[(size_t) k].imag(), tol * n);
    }
    fft.inverseSplit (re.data(), im.data(), back2.data());
    for (int i = 0; i < n; ++i)
        CHECK_NEAR (back2[(size_t) i], x[(size_t) i], tol * 8);
}
} // namespace

TEST_CASE ("double FFT matches naive DFT and round-trips")
{
    for (int order : { 2, 3, 4, 7, 10 })
        runChecks<double> (order, 1e-12);
}

TEST_CASE ("float FFT matches naive DFT and round-trips")
{
    for (int order : { 2, 3, 4, 7, 10 })
        runChecks<float> (order, 2e-6);
}

TEST_CASE ("impulse and DC conventions")
{
    const int order = 6, n = 1 << order;
    FFTd fft (order);
    std::vector<double> x ((size_t) n, 0.0);
    std::vector<std::complex<double>> spec ((size_t) n / 2 + 1);

    x[0] = 1.0; // unit impulse -> flat spectrum of 1
    fft.forward (x.data(), spec.data());
    for (auto& s : spec)
    {
        CHECK_NEAR (s.real(), 1.0, 1e-12);
        CHECK_NEAR (s.imag(), 0.0, 1e-12);
    }

    std::fill (x.begin(), x.end(), 1.0); // DC -> N in bin 0
    fft.forward (x.data(), spec.data());
    CHECK_NEAR (spec[0].real(), (double) n, 1e-9);
    for (size_t k = 1; k < spec.size(); ++k)
        CHECK_NEAR (std::abs (spec[k]), 0.0, 1e-9);
}

TFW_MAIN()
