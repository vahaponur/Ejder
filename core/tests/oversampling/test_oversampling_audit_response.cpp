// Audit: the oversampler's frequency-domain claims, re-measured from the outside.
//
// The measurements do not look at the filter tables. The object is treated as a black box and
// characterised through its processing calls only, in two independent ways (one further test
// then checks that the published design data, halfbandKernel() and paddingFor(), explains what
// was measured):
//
//   1. System identification. upsample() is linear and shift-invariant by `factor` high-rate
//      samples per base-rate sample, downsample() is a filter followed by keeping every
//      factor-th sample, and the round trip is an ordinary LTI system at the base rate. Each is
//      therefore completely described by an impulse response that can be measured sample by
//      sample; its discrete-time Fourier transform, evaluated by brute force in double
//      precision on a 5 Hz grid from 0 to the oversampled Nyquist frequency, gives the gain for
//      every tone, every image and every alias path at once:
//
//        up:    x[m] = exp (j 2 pi f m)  ->  components at (f + k) / factor, k = 0 .. factor - 1,
//               with amplitudes G ((f + k) / factor) / factor            (k = 0: the signal, others: images)
//        down:  a high-rate tone at v cycles per sample  ->  a base-rate tone at v * factor
//               (folded), with gain D (v)                                (v * factor > 1/2: an alias)
//
//   2. Real tones at frequencies that sit on no grid, through long windowed FFTs (131072
//      points, Kaiser window): the whole output spectrum is searched blindly for anything that
//      is not the expected component. The instrument itself is checked first against a
//      synthetic spur of known level.
//
// Targets (ARCHITECTURE.md 4.3, 44.1 kHz): pass-band flat within +-0.05 dB to 20 kHz for the
// round trip, images and alias products at least 90 dB down, round trip of a band-limited
// signal equal to the input delayed by the (integer) latency.

#include "tfw.h"

#include "ejder/FFT.h"
#include "ejder/Oversampler.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

using ejder::Oversampler;

namespace
{
constexpr double kTwoPi = 6.283185307179586476925;
constexpr double kBaseRate = 44100.0;
constexpr double kAudible = 20000.0;

double toDb (double x) { return 20.0 * std::log10 (std::max (x, 1.0e-300)); }

/** Deterministic pseudo-random numbers without <random> (xorshift64*), uniform in [0, 1). */
struct Rng
{
    std::uint64_t s;
    double next()
    {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        return (double) ((s * 0x2545F4914F6CDD1Dull) >> 11) * (1.0 / 9007199254740992.0);
    }
};

Oversampler makePrepared (int factor, int maxBlock = 96)
{
    Oversampler os;
    os.prepare (8, maxBlock);
    os.setFactor (factor);
    return os;
}

// The streams are cut into blocks of these lengths (base-rate samples), again and again.
const int kBlockPattern[] = { 1, 5, 64, 3, 17, 256, 2, 127, 31, 1, 1, 300 };

std::vector<float> upsampleStream (Oversampler& os, const std::vector<float>& in)
{
    const size_t factor = (size_t) os.getFactor();
    std::vector<float> high (in.size() * factor);
    size_t pos = 0, b = 0;
    while (pos < in.size())
    {
        const size_t len = std::min (in.size() - pos, (size_t) kBlockPattern[b++ % std::size (kBlockPattern)]);
        os.upsample (in.data() + pos, high.data() + pos * factor, (int) len);
        pos += len;
    }
    return high;
}

std::vector<float> downsampleStream (Oversampler& os, const std::vector<float>& high)
{
    const size_t factor = (size_t) os.getFactor();
    std::vector<float> out (high.size() / factor);
    size_t pos = 0, b = 3;
    while (pos < out.size())
    {
        const size_t len = std::min (out.size() - pos, (size_t) kBlockPattern[b++ % std::size (kBlockPattern)]);
        os.downsample (high.data() + pos * factor, out.data() + pos, (int) len);
        pos += len;
    }
    return out;
}

/** H (v) = sum_n h[n] exp (-j 2 pi v n), v in cycles per sample (Horner's rule on the unit circle). */
std::complex<double> dtft (const std::vector<double>& h, double v)
{
    const std::complex<double> zInverse = std::polar (1.0, -kTwoPi * v);
    std::complex<double> acc = 0.0;
    for (size_t n = h.size(); n-- > 0;)
        acc = acc * zInverse + h[n];
    return acc;
}

/** Response of upsample() to a unit impulse at base-rate sample `at`, from that sample on. */
std::vector<double> measureUpImpulseResponse (int factor, int at, int numBaseSamples = 200)
{
    Oversampler os = makePrepared (factor);
    std::vector<float> in ((size_t) numBaseSamples, 0.0f);
    in[(size_t) at] = 1.0f;
    const std::vector<float> high = upsampleStream (os, in);
    for (int i = 0; i < at * factor; ++i)
        CHECK_MSG (high[(size_t) i] == 0.0f, "%dx up: output before the impulse", factor);
    return std::vector<double> (high.begin() + at * factor, high.end());
}

/** The filter d inside downsample(): y[n] = sum_m d[m] x[n * factor - m]. An impulse at high-rate
    sample q comes out as d[n * factor - q]; `factor` impulses on consecutive samples give all of d. */
std::vector<double> measureDownFilter (int factor, int numBaseSamples = 200)
{
    const int firstImpulse = 2 * factor; // keeps a little silence in front
    std::vector<double> d ((size_t) (numBaseSamples * factor), 0.0);
    for (int p = 0; p < factor; ++p)
    {
        Oversampler os = makePrepared (factor);
        std::vector<float> high ((size_t) (numBaseSamples * factor), 0.0f);
        const int q = firstImpulse + p;
        high[(size_t) q] = 1.0f;
        const std::vector<float> out = downsampleStream (os, high);
        for (int n = 0; n < numBaseSamples; ++n)
        {
            const int m = n * factor - q;
            if (m >= 0)
                d[(size_t) m] = (double) out[(size_t) n];
            else
                CHECK_MSG (out[(size_t) n] == 0.0f, "%dx down: output before the impulse", factor);
        }
    }
    return d;
}

std::vector<double> measureRoundTripImpulseResponse (int factor, int at, int numBaseSamples, bool oneSampleBlocks)
{
    Oversampler os = makePrepared (factor);
    std::vector<float> in ((size_t) numBaseSamples, 0.0f);
    in[(size_t) at] = 1.0f;
    std::vector<float> out ((size_t) numBaseSamples);
    if (oneSampleBlocks)
    {
        float high[8];
        for (int n = 0; n < numBaseSamples; ++n)
        {
            os.upsample (&in[(size_t) n], high, 1);
            os.downsample (high, &out[(size_t) n], 1);
        }
    }
    else
    {
        const std::vector<float> high = upsampleStream (os, in);
        out = downsampleStream (os, high);
    }
    return std::vector<double> (out.begin() + at, out.end());
}

/** Frequency (in units of the base rate) that F folds to at the base rate, and the image index. */
struct Folded
{
    double f; // 0 .. 0.5
    int k;    // 0: base band, k >= 1: around k times the base rate
};

Folded foldToBase (double F)
{
    const double k = std::round (F);
    return { std::abs (F - k), (int) k };
}

//======================================================================================
// Long windowed FFT
//======================================================================================
double besselI0 (double x)
{
    double sum = 1.0, term = 1.0;
    for (int k = 1; k < 1000; ++k)
    {
        const double q = x / (2.0 * k);
        term *= q * q;
        sum += term;
        if (term < 1.0e-18 * sum)
            break;
    }
    return sum;
}

/** Kaiser window, beta = 24: side lobes below -220 dB, main lobe +-7.7 bins. */
std::vector<double> makeWindow (int size)
{
    const double beta = 24.0, norm = besselI0 (beta);
    std::vector<double> w ((size_t) size);
    for (int i = 0; i < size; ++i)
    {
        const double r = (2.0 * i - size) / size;
        w[(size_t) i] = besselI0 (beta * std::sqrt (std::max (0.0, 1.0 - r * r))) / norm;
    }
    return w;
}

constexpr int kMainLobeBins = 12; // everything further than this from a tone is not that tone

struct Spectrum
{
    std::vector<double> magnitude; // per bin, scaled so that a sine of amplitude A reads A on its bin
    int size = 0;

    /** Amplitude of the peak around `bin`: log-parabolic interpolation of the three bins there
        (a Kaiser main lobe is very nearly a Gaussian). */
    double peakNear (int bin) const
    {
        int k = std::clamp (bin, 1, size / 2 - 1);
        for (int i = std::max (1, bin - 2); i <= std::min (size / 2 - 1, bin + 2); ++i)
            if (magnitude[(size_t) i] > magnitude[(size_t) k])
                k = i;
        const double a = std::log (std::max (magnitude[(size_t) k - 1], 1.0e-300)), b = std::log (std::max (magnitude[(size_t) k], 1.0e-300)),
                     c = std::log (std::max (magnitude[(size_t) k + 1], 1.0e-300));
        const double curvature = a - 2.0 * b + c;
        if (! (curvature < 0.0))
            return magnitude[(size_t) k];
        const double delta = 0.5 * (a - c) / curvature;
        return std::exp (b - 0.25 * (a - c) * delta);
    }

    /** Largest amplitude anywhere except within the main lobe around the listed bins (and DC). */
    double largestExcept (const std::vector<int>& bins, int* where = nullptr) const
    {
        int best = -1;
        for (int k = kMainLobeBins; k <= size / 2 - 1; ++k)
        {
            bool excluded = false;
            for (int b : bins)
                excluded = excluded || std::abs (k - b) <= kMainLobeBins;
            if (! excluded && (best < 0 || magnitude[(size_t) k] > magnitude[(size_t) best]))
                best = k;
        }
        if (where != nullptr)
            *where = best;
        return best < 0 ? 0.0 : peakNear (best);
    }
};

template <typename Sample>
Spectrum analyse (const Sample* x, int size)
{
    static std::vector<double> window;
    if ((int) window.size() != size)
        window = makeWindow (size);
    double windowSum = 0.0;
    for (double w : window)
        windowSum += w;

    int order = 0;
    while ((1 << order) < size)
        ++order;
    ejder::FFTd fft (order);
    std::vector<double> time ((size_t) size);
    for (int i = 0; i < size; ++i)
        time[(size_t) i] = (double) x[i] * window[(size_t) i];
    std::vector<std::complex<double>> spec ((size_t) fft.numBins());
    fft.forward (time.data(), spec.data());

    Spectrum s;
    s.size = size;
    s.magnitude.resize (spec.size());
    for (size_t k = 0; k < spec.size(); ++k)
        s.magnitude[k] = 2.0 * std::abs (spec[k]) / windowSum;
    return s;
}
} // namespace

//======================================================================================
TEST_CASE ("audit: the measuring instrument reads a spur 110 dB below a tone to within 0.05 dB")
{
    // A double-precision tone of amplitude 0.5 at an arbitrary frequency, a second one 110 dB
    // (and one 140 dB) below it somewhere else, neither on a bin. If the window or the
    // interpolation were not up to it, the image measurements below would mean nothing.
    const int size = 1 << 17;
    for (double spurDb : { -110.0, -140.0 })
    {
        const double v0 = 997.0 / 88200.0, v1 = 43103.0 / 88200.0, amplitude = 0.5, spur = amplitude * std::pow (10.0, spurDb / 20.0);
        std::vector<double> x ((size_t) size);
        for (int n = 0; n < size; ++n)
            x[(size_t) n] = amplitude * std::sin (kTwoPi * v0 * n + 0.4) + spur * std::sin (kTwoPi * v1 * n + 1.1);
        const Spectrum s = analyse (x.data(), size);
        const int mainBin = (int) std::lround (v0 * size);
        CHECK_NEAR (toDb (s.peakNear (mainBin) / amplitude), 0.0, 0.01);
        int where = 0;
        const double found = s.largestExcept ({ mainBin }, &where);
        CHECK (std::abs (where - (int) std::lround (v1 * size)) <= 1);
        CHECK_NEAR (toDb (found / amplitude), spurDb, 0.05);
        // And with the spur excluded as well there is nothing left above -200 dB.
        CHECK (toDb (s.largestExcept ({ mainBin, where }) / amplitude) < -200.0);
    }
}

//======================================================================================
namespace
{
/** h with `factor` - 1 zeros between its taps: the kernel of H (z^factor). */
std::vector<double> expanded (const std::vector<float>& h, int factor, double gain)
{
    std::vector<double> e ((h.size() - 1) * (size_t) factor + 1, 0.0);
    for (size_t i = 0; i < h.size(); ++i)
        e[i * (size_t) factor] = gain * (double) h[i];
    return e;
}

std::vector<double> convolved (const std::vector<double>& a, const std::vector<double>& b)
{
    std::vector<double> c (a.size() + b.size() - 1, 0.0);
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < b.size(); ++j)
            c[i + j] += a[i] * b[j];
    return c;
}
} // namespace

TEST_CASE ("audit: halfbandKernel() and paddingFor() describe what is applied: the identified systems are built from them")
{
    // The only place in this file that looks at the published design data: the black-box
    // measurements below must be explained by it, tap for tap. By the noble identities a cascade
    // of interpolators is one zero-stuffing by `factor` followed by H1 (z^(factor/2)) ... Hn (z)
    // (each with gain 2), and a cascade of decimators is Hn (z) ... H1 (z^(factor/2)) followed by
    // keeping every factor-th sample; the latency padding is a plain delay in front of that.
    for (int factor : { 2, 4, 8 })
    {
        const int stages = Oversampler::numStagesFor (factor);
        std::vector<double> up { 1.0 }, down ((size_t) Oversampler::paddingFor (factor) + 1, 0.0);
        down.back() = 1.0;
        for (int stage = 1; stage <= stages; ++stage)
        {
            const std::vector<float> h = Oversampler::halfbandKernel (stage);
            CHECK ((int) h.size() == Oversampler::halfbandLength (stage));
            up = convolved (up, expanded (h, factor >> stage, 2.0));
            down = convolved (down, expanded (h, factor >> stage, 1.0));
        }

        const std::vector<double> g = measureUpImpulseResponse (factor, 3), d = measureDownFilter (factor);
        double worstUp = 0.0, worstDown = 0.0;
        for (size_t i = 0; i < g.size(); ++i)
            worstUp = std::max (worstUp, std::abs (g[i] - (i < up.size() ? up[i] : 0.0)));
        for (size_t i = 0; i < d.size(); ++i)
            worstDown = std::max (worstDown, std::abs (d[i] - (i < down.size() ? down[i] : 0.0)));
        CHECK (g.size() >= up.size() && d.size() >= down.size());
        // One stage: no arithmetic beyond the taps themselves, so the match is exact. More stages:
        // products of taps, rounded to single precision along the way.
        if (factor == 2)
            CHECK_MSG (worstUp == 0.0 && worstDown == 0.0, "2x: differs from the kernel by %.3g / %.3g", worstUp, worstDown);
        else
            CHECK_MSG (worstUp <= 2.0e-7 && worstDown <= 2.0e-7, "%dx: differs from the cascade of kernels by %.3g / %.3g", factor, worstUp, worstDown);

        // The centre of the up + down cascade sits at latencyFor * factor high-rate samples:
        // that is the latency claim, counted in taps.
        CHECK ((int) (up.size() - 1) / 2 + (int) (down.size() - 1 + (size_t) Oversampler::paddingFor (factor)) / 2
               == Oversampler::latencyFor (factor) * factor);
    }
}

//======================================================================================
TEST_CASE ("audit: upsample identified by its impulse response: level and images for every input frequency")
{
    const double fp = kAudible / kBaseRate;
    std::printf ("    factor   response length   level error 0..20 kHz (dB)   worst image, input <= 20 kHz (dB)   input (Hz)   image at (Hz)   worst image, input 20..22.05 kHz (dB)\n");
    for (int factor : { 2, 4, 8 })
    {
        const std::vector<double> g = measureUpImpulseResponse (factor, 3);

        // Shift invariance: an impulse elsewhere, scaled, gives the same response (so that g
        // really describes the system), and the response is finite.
        {
            Oversampler os = makePrepared (factor, 7);
            std::vector<float> in (200, 0.0f);
            in[41] = -0.25f; // a power of two: scaling is exact
            const std::vector<float> high = upsampleStream (os, in);
            double worst = 0.0;
            for (size_t i = 0; i + 41 * (size_t) factor < high.size(); ++i)
                worst = std::max (worst, std::abs ((double) high[i + 41 * (size_t) factor] + 0.25 * g[i]));
            CHECK_MSG (worst == 0.0, "%dx: response depends on where the impulse is (%.3g)", factor, worst);
        }
        int lastNonZero = 0;
        for (int i = 0; i < (int) g.size(); ++i)
            if (g[(size_t) i] != 0.0)
                lastNonZero = i;
        CHECK (lastNonZero < 100 * factor);

        double worstLevelDb = 0.0, worstImageDb = -400.0, worstImageInput = 0.0, worstImageAt = 0.0, worstOutOfBandImageDb = -400.0;
        const double stepHz = 5.0;
        const int numPoints = (int) std::floor (0.5 * factor * kBaseRate / stepHz);
        for (int i = 1; i <= numPoints; ++i)
        {
            const double F = i * stepHz / kBaseRate; // output frequency, in units of the base rate
            const Folded input = foldToBase (F);
            const double gain = std::abs (dtft (g, F / factor)) / factor;
            if (input.k == 0)
            {
                if (input.f <= fp)
                    worstLevelDb = std::abs (toDb (gain)) > std::abs (worstLevelDb) ? toDb (gain) : worstLevelDb;
            }
            else if (input.f <= fp)
            {
                if (toDb (gain) > worstImageDb)
                {
                    worstImageDb = toDb (gain);
                    worstImageInput = input.f * kBaseRate;
                    worstImageAt = F * kBaseRate;
                }
            }
            else
                worstOutOfBandImageDb = std::max (worstOutOfBandImageDb, toDb (gain));
        }
        std::printf ("    %dx       %4d              %+.6f                    %8.2f                            %8.1f     %9.1f       %8.2f\n",
                     factor, lastNonZero + 1, worstLevelDb, worstImageDb, worstImageInput, worstImageAt, worstOutOfBandImageDb);
        CHECK_MSG (std::abs (worstLevelDb) <= 0.025, "%dx: the up-sampled level is off by %.6f dB", factor, worstLevelDb);
        CHECK_MSG (std::abs (worstLevelDb) <= 0.0002, "%dx: level off by %.6f dB, the report says 0.00005 dB", factor, worstLevelDb);
        CHECK_MSG (worstImageDb <= -90.0, "%dx: image only %.2f dB down", factor, worstImageDb);
        CHECK_MSG (worstImageDb <= -108.5, "%dx: image %.2f dB, the report says -108.85 dB", factor, worstImageDb);
        CHECK (worstImageDb >= -110.0); // and not better than an equiripple filter of this size can be: the measurement is real
    }
}

//======================================================================================
TEST_CASE ("audit: downsample identified by its filter: pass-band and aliases for tones up to the oversampled Nyquist")
{
    const double fp = kAudible / kBaseRate;
    std::printf ("    factor   filter length   pass-band error (dB)   worst alias into 0..20 kHz (dB)   from (Hz)    lands at (Hz)   worst alias into 20..22.05 kHz (dB)\n");
    for (int factor : { 2, 4, 8 })
    {
        const std::vector<double> d = measureDownFilter (factor);
        int lastNonZero = 0;
        for (int i = 0; i < (int) d.size(); ++i)
            if (d[(size_t) i] != 0.0)
                lastNonZero = i;
        CHECK (lastNonZero < 100 * factor);

        double worstPassDb = 0.0, worstAliasDb = -400.0, worstFrom = 0.0, worstLands = 0.0, worstOutOfBandAliasDb = -400.0;
        const double stepHz = 5.0;
        const int numPoints = (int) std::floor (0.5 * factor * kBaseRate / stepHz);
        for (int i = 1; i <= numPoints; ++i)
        {
            const double F = i * stepHz / kBaseRate; // input frequency at the high rate, in units of the base rate
            const Folded output = foldToBase (F);
            const double gain = std::abs (dtft (d, F / factor));
            if (output.k == 0)
            {
                if (output.f <= fp)
                    worstPassDb = std::abs (toDb (gain)) > std::abs (worstPassDb) ? toDb (gain) : worstPassDb;
            }
            else if (output.f <= fp)
            {
                if (toDb (gain) > worstAliasDb)
                {
                    worstAliasDb = toDb (gain);
                    worstFrom = F * kBaseRate;
                    worstLands = output.f * kBaseRate;
                }
            }
            else
                worstOutOfBandAliasDb = std::max (worstOutOfBandAliasDb, toDb (gain));
        }
        std::printf ("    %dx       %4d            %+.6f               %8.2f                         %9.1f    %8.1f        %8.2f\n",
                     factor, lastNonZero + 1, worstPassDb, worstAliasDb, worstFrom, worstLands, worstOutOfBandAliasDb);
        CHECK_MSG (std::abs (worstPassDb) <= 0.025, "%dx: pass-band error %.6f dB", factor, worstPassDb);
        CHECK_MSG (std::abs (worstPassDb) <= 0.0002, "%dx: pass-band error %.6f dB, the report says 0.00005 dB", factor, worstPassDb);
        CHECK_MSG (worstAliasDb <= -90.0, "%dx: alias only %.2f dB down", factor, worstAliasDb);
        CHECK_MSG (worstAliasDb <= -108.5, "%dx: alias %.2f dB, the report says -108.85 dB", factor, worstAliasDb);
        CHECK (worstAliasDb >= -110.0);
        // The report's caveat, confirmed: what folds into 20 .. 22.05 kHz is only partly attenuated.
        CHECK (worstOutOfBandAliasDb > -12.0 && worstOutOfBandAliasDb <= 0.01);
    }
}

//======================================================================================
TEST_CASE ("audit: round trip is LTI with an exactly integer, frequency-independent delay; flat to 20 kHz; nulls against the delayed input")
{
    const double fp = kAudible / kBaseRate;
    std::printf ("    factor   latency   gain error 0..20 kHz (dB)   worst null (dB)   at (Hz)    delay error (samples)   gain at 21 / 22.05 kHz (dB)\n");
    for (int factor : { 2, 4, 8 })
    {
        const int latency = Oversampler::latencyFor (factor), numBaseSamples = 3 * latency + 64;
        const std::vector<double> r = measureRoundTripImpulseResponse (factor, 5, numBaseSamples, false);

        // Time invariance at the base rate: the same response for an impulse on any sample, for
        // any block structure, bit for bit (the round trip has no hidden period).
        for (int at : { 0, 1, 2, 3, 4, 6, 7, 8, 9, 13 })
        {
            const std::vector<double> other = measureRoundTripImpulseResponse (factor, at, numBaseSamples, at % 2 == 0);
            int differing = 0;
            for (int i = 0; i < 2 * latency + 8; ++i)
                differing += other[(size_t) i] != r[(size_t) i];
            CHECK_MSG (differing == 0, "%dx: response to an impulse at %d differs in %d samples", factor, at, differing);
        }

        // Linear phase about an integer sample: the peak sits on `latency` and the response is
        // symmetric around it; nothing comes out later than 2 * latency.
        int peak = 0;
        for (int i = 0; i < (int) r.size(); ++i)
            if (std::abs (r[(size_t) i]) > std::abs (r[(size_t) peak]))
                peak = i;
        CHECK_MSG (peak == latency, "%dx: peak at %d, latencyFor says %d", factor, peak, latency);
        double asymmetry = 0.0;
        for (int dIdx = 1; dIdx <= latency; ++dIdx)
            asymmetry = std::max (asymmetry, std::abs (r[(size_t) (latency + dIdx)] - r[(size_t) (latency - dIdx)]));
        CHECK_MSG (asymmetry <= 3.0e-7, "%dx: asymmetry %.3g", factor, asymmetry);
        for (int i = 2 * latency + 1; i < (int) r.size(); ++i)
            CHECK (r[(size_t) i] == 0.0);
        // The centre tap is the area under the response: 1 up to 20 kHz, less in the transition band.
        CHECK (r[(size_t) latency] > 0.93 && r[(size_t) latency] < 1.0);

        double worstGainDb = 0.0, worstNullDb = -400.0, worstNullHz = 0.0, worstDelayError = 0.0;
        for (double hz = 5.0; hz <= kAudible; hz += 5.0)
        {
            const double f = hz / kBaseRate;
            const std::complex<double> R = dtft (r, f);
            const std::complex<double> aligned = R * std::polar (1.0, kTwoPi * f * latency); // 1 if the output is the delayed input
            const double gainDb = toDb (std::abs (R)), nullDb = toDb (std::abs (aligned - 1.0));
            worstGainDb = std::abs (gainDb) > std::abs (worstGainDb) ? gainDb : worstGainDb;
            if (nullDb > worstNullDb)
            {
                worstNullDb = nullDb;
                worstNullHz = hz;
            }
            // Phase delay beyond `latency`, in samples.
            worstDelayError = std::max (worstDelayError, std::abs (std::arg (aligned)) / (kTwoPi * f));
        }
        const double gain21 = toDb (std::abs (dtft (r, 21000.0 / kBaseRate))), gain22 = toDb (std::abs (dtft (r, 0.5)));
        std::printf ("    %dx       %3d       %+.6f                   %8.2f          %8.1f   %.2e                %.3f / %.3f\n", factor, latency,
                     worstGainDb, worstNullDb, worstNullHz, worstDelayError, gain21, gain22);
        CHECK_MSG (std::abs (worstGainDb) <= 0.05, "%dx: gain error %.6f dB", factor, worstGainDb);
        CHECK_MSG (std::abs (worstGainDb) <= 0.0002, "%dx: gain error %.6f dB, the report says 0.0001 dB", factor, worstGainDb);
        CHECK_MSG (worstNullDb <= -80.0, "%dx: null only %.2f dB", factor, worstNullDb);
        CHECK_MSG (worstNullDb <= -98.5, "%dx: null %.2f dB, the report says -99.2 dB or better", factor, worstNullDb);
        CHECK_MSG (worstDelayError <= 1.0e-6, "%dx: the delay is not exactly %d samples (off by %.3g)", factor, latency, worstDelayError);
        // Above 20 kHz the response falls off through the transition band of stage 1. Up there the
        // round trip is not "two passes through the filter": a tone at f comes back as the sum of
        // the direct path, H(f)^2, and of its own image folded back onto f, (1 - H(f))^2. At the
        // base Nyquist frequency H = 1/2 exactly (a half-band filter), so the round trip is at
        // 1/4 + 1/4 = 1/2, -6.02 dB: not at -12.04 dB, which is the direct path alone.
        CHECK (fp < 0.5);
        CHECK_MSG (gain21 < -0.5 && gain21 > -1.0, "%dx: %.3f dB at 21 kHz", factor, gain21);
        CHECK_MSG (std::abs (gain22 - toDb (0.5)) <= 0.01, "%dx: %.3f dB at 22.05 kHz, expected -6.02 dB", factor, gain22);
    }
}

//======================================================================================
TEST_CASE ("audit: real tones off any grid, long FFT of the up-sampled signal: level kept, nothing else above -108 dB")
{
    const int size = 1 << 17; // high-rate samples analysed
    const double amplitude = 0.5;
    const double tones[] = { 30.0, 997.0, 5000.5, 10007.0, 15013.0, 18111.1, 19997.0 };
    std::printf ("    factor   tone (Hz)   level at the high rate (dB)   largest other component (dB re tone)   at (Hz)\n");
    for (int factor : { 2, 4, 8 })
    {
        double worstLevel = 0.0, worstSpur = -400.0;
        for (double hz : tones)
        {
            const int warmUp = 512, numBase = size / factor + warmUp;
            std::vector<float> in ((size_t) numBase);
            for (int n = 0; n < numBase; ++n)
                in[(size_t) n] = (float) (amplitude * std::sin (kTwoPi * hz / kBaseRate * n + 0.7));
            Oversampler os = makePrepared (factor, 256);
            const std::vector<float> high = upsampleStream (os, in);

            const Spectrum s = analyse (high.data() + (size_t) warmUp * (size_t) factor, size);
            const int toneBin = (int) std::lround (hz / (kBaseRate * factor) * size);
            const double level = toDb (s.peakNear (toneBin) / amplitude);
            int where = 0;
            const double spur = toDb (s.largestExcept ({ toneBin }, &where) / s.peakNear (toneBin));
            std::printf ("    %dx       %8.1f    %+.5f                      %8.2f                               %9.1f\n", factor, hz, level, spur,
                         where * kBaseRate * factor / size);
            worstLevel = std::max (worstLevel, std::abs (level));
            worstSpur = std::max (worstSpur, spur);
        }
        CHECK_MSG (worstLevel <= 0.01, "%dx: level changes by %.5f dB", factor, worstLevel);
        CHECK_MSG (worstSpur <= -90.0, "%dx: a component at %.2f dB", factor, worstSpur);
        CHECK_MSG (worstSpur <= -108.0, "%dx: a component at %.2f dB, design is -108.8 dB", factor, worstSpur);
    }
}

TEST_CASE ("audit: real tones up to the oversampled Nyquist, long FFT after downsample: only the expected component, aliases below -108 dB")
{
    const int size = 1 << 15; // base-rate samples analysed
    const double amplitude = 0.5;
    std::printf ("    factor   tone (Hz)    lands at (Hz)   level there (dB)   kind        largest other component (dBFS re tone amplitude)\n");
    for (int factor : { 2, 4, 8 })
    {
        const double nyquist = 0.5 * factor * kBaseRate;
        // Pass-band tones, tones just outside the stop-bands' edges, tones around every multiple
        // of the base rate up to the top, and one just below the oversampled Nyquist frequency.
        std::vector<double> tones = { 997.0, 12345.6, 19997.0, 24103.0, 30011.0, 43103.0, nyquist - 997.0 };
        for (int k = 1; k <= factor / 2; ++k)
            for (double offset : { -19990.0, -9001.3, -400.0, 2003.5, 15013.0, 19990.0 })
                if (k * kBaseRate + offset < nyquist)
                    tones.push_back (k * kBaseRate + offset);

        double worstAlias = -400.0, worstPass = 0.0, worstOther = -400.0;
        for (double hz : tones)
        {
            const int warmUp = 512, numBase = size + warmUp;
            std::vector<float> high ((size_t) numBase * (size_t) factor);
            for (size_t n = 0; n < high.size(); ++n)
                high[n] = (float) (amplitude * std::sin (kTwoPi * (hz / (kBaseRate * factor)) * (double) n + 0.3));
            Oversampler os = makePrepared (factor, 256);
            const std::vector<float> out = downsampleStream (os, high);

            const Folded landing = foldToBase (hz / kBaseRate);
            const double landsHz = landing.f * kBaseRate;
            const Spectrum s = analyse (out.data() + warmUp, size);
            const int bin = (int) std::lround (landing.f * size);
            const bool nearEdge = bin < 2 * kMainLobeBins || bin > size / 2 - 2 * kMainLobeBins;
            const double level = toDb (s.peakNear (bin) / amplitude);
            const double other = toDb (s.largestExcept ({ bin }) / amplitude);
            const bool isAlias = landing.k != 0;
            const bool audible = landsHz <= kAudible;
            const char* kind = ! isAlias ? (audible ? "pass-band" : "above 20k") : (audible ? "ALIAS" : "alias>20k");
            std::printf ("    %dx       %9.1f    %8.1f        %8.2f         %-10s  %8.2f\n", factor, hz, landsHz, level, kind, other);

            if (isAlias && audible && ! nearEdge)
                worstAlias = std::max (worstAlias, level);
            if (! isAlias && audible && ! nearEdge)
                worstPass = std::max (worstPass, std::abs (level));
            if (! nearEdge)
                worstOther = std::max (worstOther, other);
        }
        CHECK_MSG (worstPass <= 0.01, "%dx: pass-band tone changed by %.5f dB", factor, worstPass);
        CHECK_MSG (worstAlias <= -90.0, "%dx: alias at %.2f dB", factor, worstAlias);
        CHECK_MSG (worstAlias <= -108.0, "%dx: alias at %.2f dB, design is -108.8 dB", factor, worstAlias);
        // Nothing unexpected anywhere in the spectrum (block edges, periodic gain errors ...).
        CHECK_MSG (worstOther <= -120.0, "%dx: an unexpected component at %.2f dBFS re the tone", factor, worstOther);
    }
}

//======================================================================================
TEST_CASE ("audit: time-domain null of a band-limited signal against the input delayed by latencyFor, sample for sample")
{
    // 300 sines at random frequencies between 20 Hz and 20 kHz (not on any grid), random phases
    // and levels, summed in double precision: band-limited by construction.
    const int numSamples = 60000, settle = 400;
    Rng rng { 0x9E3779B97F4A7C15ull };
    std::vector<double> signal ((size_t) numSamples, 0.0);
    for (int t = 0; t < 300; ++t)
    {
        const double hz = 20.0 * std::pow (1000.0, rng.next()), phase = kTwoPi * rng.next(), level = 0.2 + 0.8 * rng.next();
        const double w = kTwoPi * hz / kBaseRate;
        for (int n = 0; n < numSamples; ++n)
            signal[(size_t) n] += level * std::sin (w * n + phase);
    }
    double peak = 0.0;
    for (double v : signal)
        peak = std::max (peak, std::abs (v));
    std::vector<float> in ((size_t) numSamples);
    for (int n = 0; n < numSamples; ++n)
        in[(size_t) n] = (float) (0.9 * signal[(size_t) n] / peak);

    std::printf ("    factor   latency   residual RMS (dB re signal)   residual peak (dBFS)   with latency - 1 / + 1 (dB re signal)\n");
    for (int factor : { 2, 4, 8 })
    {
        Oversampler os = makePrepared (factor, 33);
        const std::vector<float> high = upsampleStream (os, in);
        const std::vector<float> out = downsampleStream (os, high);
        const int latency = Oversampler::latencyFor (factor);
        CHECK (os.getLatencySamples() == latency);

        const auto residualDb = [&] (int delay, double* peakOut)
        {
            double error = 0.0, power = 0.0, worst = 0.0;
            for (int n = settle; n < numSamples; ++n)
            {
                const double reference = (double) in[(size_t) (n - delay)];
                const double e = (double) out[(size_t) n] - reference;
                error += e * e;
                power += reference * reference;
                worst = std::max (worst, std::abs (e));
            }
            if (peakOut != nullptr)
                *peakOut = worst;
            return 10.0 * std::log10 (error / power);
        };
        double residualPeak = 0.0;
        const double exact = residualDb (latency, &residualPeak), early = residualDb (latency - 1, nullptr), late = residualDb (latency + 1, nullptr);
        std::printf ("    %dx       %3d       %8.2f                      %8.2f               %.2f / %.2f\n", factor, latency, exact,
                     toDb (residualPeak), early, late);
        CHECK_MSG (exact <= -80.0, "%dx: residual %.2f dB", factor, exact);
        CHECK_MSG (exact <= -100.0, "%dx: residual %.2f dB, the report says about -105 dB", factor, exact);
        CHECK (early > -20.0 && late > -20.0); // no other delay nulls
    }
}

TFW_MAIN()
