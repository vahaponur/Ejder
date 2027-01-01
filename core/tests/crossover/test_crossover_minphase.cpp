// Minimum-phase crossover: transfer functions, flat sum, crossover points, slopes, stability.
//
// Reference values never come from the code under test. The expected band responses are the
// analog prototypes (first order, Linkwitz-Riley 2 / 4 / 8) evaluated directly at
// s = j tan (pi f / fs) / tan (pi fc / fs), i.e. through the frequency map of the bilinear
// transform, and combined according to the topology of ARCHITECTURE.md 4.2. The measured
// responses come from impulse responses pushed through Crossover::process() and a long FFT, and
// once more from steady-state sines.

#include "tfw.h"

#include "ejder/Basics.h"
#include "ejder/Crossover.h"
#include "ejder/FFT.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

using namespace ejder;

namespace
{
using Complex = std::complex<double>;
using Signal = std::vector<float>;

const CrossoverSlope kAllSlopes[] = { CrossoverSlope::dB6, CrossoverSlope::dB12, CrossoverSlope::dB24, CrossoverSlope::dB48 };

int orderOf (CrossoverSlope slope) { return 1 << (int) slope; } // 1, 2, 4, 8

Crossover::Settings makeSettings (int numBands, CrossoverSlope slope, std::array<double, kMaxCrossovers> hz)
{
    Crossover::Settings s;
    s.numBands = numBands;
    s.slope = slope;
    s.mode = CrossoverMode::MinimumPhase;
    s.crossoverHz = hz;
    return s;
}

/** Runs a mono or stereo signal through a freshly prepared crossover; result[band][channel]. */
std::vector<std::vector<Signal>> split (double sampleRate, const Crossover::Settings& settings, const std::vector<Signal>& input, int blockSize = 512)
{
    const int numChannels = (int) input.size(), numSamples = (int) input[0].size();
    Crossover xover;
    xover.prepare (sampleRate, blockSize, numChannels);
    xover.setSettings (settings);
    xover.reset();

    std::vector<std::vector<Signal>> bands ((size_t) kMaxBands, std::vector<Signal> ((size_t) numChannels, Signal ((size_t) numSamples, 0.0f)));
    for (int pos = 0; pos < numSamples; pos += blockSize)
    {
        const int n = std::min (blockSize, numSamples - pos);
        const float* in[2] = {};
        float* out[kMaxBands * 2] = {};
        for (int ch = 0; ch < numChannels; ++ch)
            in[ch] = input[(size_t) ch].data() + pos;
        for (int b = 0; b < kMaxBands; ++b)
            for (int ch = 0; ch < numChannels; ++ch)
                out[b * numChannels + ch] = bands[(size_t) b][(size_t) ch].data() + pos;
        xover.process (in, numChannels, n, out);
    }
    return bands;
}

//--------------------------------------------------------------------------------------
// Independent reference: analog prototypes through the bilinear frequency map
//--------------------------------------------------------------------------------------
struct Prototype
{
    Complex low, high, allpass; // allpass = low + high
};

Prototype prototypeAt (CrossoverSlope slope, Complex s)
{
    const Complex one (1.0, 0.0);
    switch (slope)
    {
        case CrossoverSlope::dB6:
            return { one / (one + s), s / (one + s), one };

        case CrossoverSlope::dB12: // high band polarity-inverted
            return { one / ((one + s) * (one + s)), -s * s / ((one + s) * (one + s)), (one - s) / (one + s) };

        case CrossoverSlope::dB24:
        {
            const double k = std::sqrt (2.0);
            const Complex b = s * s + k * s + one, bNeg = s * s - k * s + one;
            return { one / (b * b), s * s * s * s / (b * b), bNeg / b };
        }

        case CrossoverSlope::dB48:
            break;
    }

    const double ka = 2.0 * std::cos (kPi / 8.0), kb = 2.0 * std::cos (3.0 * kPi / 8.0);
    const Complex b = (s * s + ka * s + one) * (s * s + kb * s + one);
    const Complex bNeg = (s * s - ka * s + one) * (s * s - kb * s + one);
    const Complex s4 = s * s * s * s;
    return { one / (b * b), s4 * s4 / (b * b), bNeg / b };
}

/** Expected complex response of every band at one frequency (settings must be legal already). */
std::vector<Complex> referenceBands (const Crossover::Settings& settings, double freqHz, double sampleRate)
{
    const int numCrossovers = settings.numBands - 1;
    std::vector<Prototype> p;
    for (int j = 0; j < numCrossovers; ++j)
    {
        const double w = std::tan (kPi * freqHz / sampleRate) / std::tan (kPi * settings.crossoverHz[(size_t) j] / sampleRate);
        p.push_back (prototypeAt (settings.slope, Complex (0.0, w)));
    }

    std::vector<Complex> bands ((size_t) settings.numBands);
    Complex rest (1.0, 0.0);
    for (int j = 0; j < numCrossovers; ++j)
    {
        bands[(size_t) j] = rest * p[(size_t) j].low;
        rest *= p[(size_t) j].high;
    }
    bands[(size_t) numCrossovers] = rest;

    for (int k = 0; k < numCrossovers; ++k)
        for (int j = k + 1; j < numCrossovers; ++j)
            bands[(size_t) k] *= p[(size_t) j].allpass;
    return bands;
}

/** Random crossover frequencies that the sanitiser leaves alone. */
std::array<double, kMaxCrossovers> randomFrequencies (std::mt19937& rng, int numCrossovers, double sampleRate)
{
    const double lo = kMinCrossoverHz, hi = std::min (kMaxCrossoverHz, 0.45 * sampleRate);
    std::uniform_real_distribution<double> dist (std::log (lo), std::log (hi));
    for (;;)
    {
        std::array<double, kMaxCrossovers> f { 100.0, 200.0, 400.0, 800.0, 1600.0 };
        for (int i = 0; i < numCrossovers; ++i)
            f[(size_t) i] = std::exp (dist (rng));
        std::sort (f.begin(), f.begin() + numCrossovers);
        bool legal = true;
        for (int i = 1; i < numCrossovers; ++i)
            legal = legal && f[(size_t) i] >= f[(size_t) (i - 1)] * (kMinCrossoverRatio + 1.0e-6);
        if (legal)
            return f;
    }
}

/** Impulse responses of all bands (mono) and their spectra: spectra[band][bin]. */
struct Measurement
{
    int fftSize = 0;
    std::vector<std::vector<Complex>> spectra;
};

Measurement measure (double sampleRate, const Crossover::Settings& settings, int fftOrder)
{
    Measurement m;
    m.fftSize = 1 << fftOrder;
    std::vector<Signal> impulse (1, Signal ((size_t) m.fftSize, 0.0f));
    impulse[0][0] = 1.0f;
    const auto bands = split (sampleRate, settings, impulse);

    FFTd fft (fftOrder);
    std::vector<double> time ((size_t) m.fftSize);
    for (int b = 0; b < settings.numBands; ++b)
    {
        for (int i = 0; i < m.fftSize; ++i)
            time[(size_t) i] = (double) bands[(size_t) b][0][(size_t) i];
        m.spectra.emplace_back ((size_t) m.fftSize / 2 + 1);
        fft.forward (time.data(), m.spectra.back().data());
    }
    return m;
}

/** Long enough for a 30 Hz, 48 dB/oct crossover to ring out below 1e-12 (0.68 s). */
int fftOrderFor (double sampleRate)
{
    int order = 15;
    while ((double) (1 << order) < 0.65 * sampleRate)
        ++order;
    return order;
}

Signal whiteNoise (int numSamples, unsigned seed, float peak = 0.5f)
{
    std::mt19937 rng (seed);
    std::uniform_real_distribution<float> dist (-peak, peak);
    Signal x ((size_t) numSamples);
    for (auto& v : x)
        v = dist (rng);
    return x;
}
} // namespace

//======================================================================================
TEST_CASE ("one band: the output is the input, bit for bit, and the other bands are silent")
{
    for (int numChannels : { 1, 2 })
    {
        std::vector<Signal> in;
        for (int ch = 0; ch < numChannels; ++ch)
            in.push_back (whiteNoise (5000, 7u + (unsigned) ch));
        in[0][10] = 1.0e-30f;   // values a filter would not reproduce exactly
        in[0][11] = -3.0e12f;
        in[0][12] = 1.17549435e-38f;

        const auto bands = split (48000.0, makeSettings (1, CrossoverSlope::dB48, { 100.0, 200.0, 400.0, 800.0, 1600.0 }), in, 37);
        for (int ch = 0; ch < numChannels; ++ch)
        {
            CHECK (std::memcmp (bands[0][(size_t) ch].data(), in[(size_t) ch].data(), in[(size_t) ch].size() * sizeof (float)) == 0);
            for (int b = 1; b < kMaxBands; ++b)
                for (float v : bands[(size_t) b][(size_t) ch])
                    CHECK (v == 0.0f);
        }
    }
}

//======================================================================================
TEST_CASE ("sum of all bands is flat within 0.01 dB (impulse responses, long FFT)")
{
    std::mt19937 rng (20261128u);
    std::printf ("    worst deviation of |sum of bands| from unity, 10 Hz .. 0.45 fs, in dB (3 random frequency sets + 2 packed sets per cell)\n");
    std::printf ("    rate      slope |  2 bands   3 bands   4 bands   5 bands   6 bands\n");

    for (double sampleRate : { 44100.0, 48000.0, 96000.0, 192000.0 })
    {
        const int order = fftOrderFor (sampleRate);
        const double top = std::min (kMaxCrossoverHz, 0.45 * sampleRate);

        for (auto slope : kAllSlopes)
        {
            std::printf ("    %6.0f Hz  %2d   |", sampleRate, 6 * orderOf (slope));
            for (int numBands = 2; numBands <= kMaxBands; ++numBands)
            {
                double worstDb = 0.0;
                for (int trial = 0; trial < 5; ++trial)
                {
                    std::array<double, kMaxCrossovers> hz {};
                    if (trial < 3)
                        hz = randomFrequencies (rng, numBands - 1, sampleRate);
                    else
                        for (int j = 0; j < numBands - 1; ++j) // packed at the bottom / at the top of the legal range
                            hz[(size_t) j] = trial == 3 ? kMinCrossoverHz * std::pow (kMinCrossoverRatio + 1.0e-6, j)
                                                        : top / std::pow (kMinCrossoverRatio + 1.0e-6, numBands - 2 - j);

                    const auto m = measure (sampleRate, makeSettings (numBands, slope, hz), order);
                    const int firstBin = (int) std::ceil (10.0 * m.fftSize / sampleRate);
                    const int lastBin = (int) std::floor (0.45 * m.fftSize);
                    for (int k = firstBin; k <= lastBin; ++k)
                    {
                        Complex sum (0.0, 0.0);
                        for (auto& spectrum : m.spectra)
                            sum += spectrum[(size_t) k];
                        worstDb = std::max (worstDb, std::abs (20.0 * std::log10 (std::abs (sum))));
                    }
                }
                std::printf (" %8.1e ", worstDb);
                CHECK_MSG (worstDb < 0.01, "sum deviates by %g dB (fs %g, slope %d, %d bands)", worstDb, sampleRate, (int) slope, numBands);
            }
            std::printf ("\n");
        }
    }
}

//======================================================================================
TEST_CASE ("every band matches the prototype evaluated through the bilinear map (magnitude and phase)")
{
    std::mt19937 rng (99u);
    double worstError = 0.0, worstMagnitudeHelper = 0.0;

    for (double sampleRate : { 44100.0, 96000.0 })
        for (auto slope : kAllSlopes)
            for (int numBands : { 2, 4, 6 })
            {
                const auto settings = makeSettings (numBands, slope, randomFrequencies (rng, numBands - 1, sampleRate));
                const auto m = measure (sampleRate, settings, fftOrderFor (sampleRate));

                for (int k = 8; k <= (int) (0.45 * m.fftSize); k += 1 + k / 40)
                {
                    const double f = sampleRate * k / m.fftSize;
                    const auto expected = referenceBands (settings, f, sampleRate);
                    Complex expectedSum (0.0, 0.0), measuredSum (0.0, 0.0);
                    for (int b = 0; b < numBands; ++b)
                    {
                        worstError = std::max (worstError, std::abs (m.spectra[(size_t) b][(size_t) k] - expected[(size_t) b]));
                        expectedSum += expected[(size_t) b];
                        measuredSum += m.spectra[(size_t) b][(size_t) k];

                        // the magnitude helper for the UI must agree with the same reference
                        worstMagnitudeHelper = std::max (worstMagnitudeHelper,
                                                         std::abs (Crossover::bandMagnitude (settings, b, f, sampleRate) - std::abs (expected[(size_t) b])));
                    }
                    // the reference itself sums to an all-pass (a property of the topology, not of the code)
                    CHECK_NEAR (std::abs (expectedSum), 1.0, 1e-9);
                    CHECK_NEAR (std::abs (measuredSum), 1.0, 2e-6);
                }
            }

    std::printf ("    worst |measured - reference| over all bands and frequencies: %.3g (complex, unity = full scale)\n", worstError);
    std::printf ("    worst |bandMagnitude() - |reference||: %.3g\n", worstMagnitudeHelper);
    CHECK (worstError < 2.0e-6);
    CHECK (worstMagnitudeHelper < 1.0e-12);
}

//======================================================================================
TEST_CASE ("crossover points sit at -6.02 dB (Linkwitz-Riley) / -3.01 dB (6 dB/oct); slopes are right")
{
    const double sampleRate = 48000.0;
    const int order = 15, fftSize = 1 << order;
    std::printf ("    slope | low @ fc   high @ fc | slope of the low band, dB/oct (prototype)   of the high band (prototype)\n");

    for (auto slope : kAllSlopes)
    {
        const int n = orderOf (slope);

        // Three crossovers placed exactly on FFT bins, so no reading needs interpolation:
        // 750 Hz for the crossover point, 94 Hz to look at the low band's slope above it,
        // 6 kHz to look at the high band's slope below it.
        const auto measureAt = [&] (int fcBin) { return measure (sampleRate, makeSettings (2, slope, { sampleRate * fcBin / fftSize, 0, 0, 0, 0 }), order); };
        const auto db = [] (const Measurement& m, int band, int bin) { return 20.0 * std::log10 (std::abs (m.spectra[(size_t) band][(size_t) bin])); };

        const auto mid = measureAt (512);
        const double expectedAtFc = slope == CrossoverSlope::dB6 ? -3.0103 : -6.0206;
        CHECK_NEAR (db (mid, 0, 512), expectedAtFc, 0.005);
        CHECK_NEAR (db (mid, 1, 512), expectedAtFc, 0.005);

        // Slope between two bins at which the band is 24 .. 72 dB down: far enough from the
        // corner to be on the asymptote, and well above the noise floor that the float outputs
        // give this measurement (about -140 dB). One octave apart, half an octave for 48 dB/oct.
        // The expected value is the prototype's own slope between the same two frequencies,
        // including the frequency warping of the bilinear transform.
        const int near = n == 8 ? 2 : (n == 4 ? 4 : 16);          // distance from the corner, as a frequency ratio
        const double far = n == 8 ? near * std::sqrt (2.0) : near * 2.0;
        const auto protoDb = [&] (double f, double fc, bool high) {
            const double w = std::tan (kPi * f / sampleRate) / std::tan (kPi * fc / sampleRate);
            const double wn = std::pow (w, n);
            return 20.0 * std::log10 (n == 1 ? (high ? w : 1.0) / std::sqrt (1.0 + w * w) : (high ? wn : 1.0) / (1.0 + wn));
        };
        const double binHz = sampleRate / fftSize;
        const auto perOctave = [] (double dbA, int binA, double dbB, int binB) { return (dbB - dbA) / std::log2 ((double) binB / binA); };

        const auto lowRun = measureAt (64);
        const int lowA = 64 * near, lowB = (int) std::lround (64 * far);
        const double lowSlope = perOctave (db (lowRun, 0, lowA), lowA, db (lowRun, 0, lowB), lowB);
        const double lowExpected = perOctave (protoDb (binHz * lowA, binHz * 64, false), lowA, protoDb (binHz * lowB, binHz * 64, false), lowB);

        const auto highRun = measureAt (4096);
        const int highA = (int) std::lround (4096 / far), highB = 4096 / near;
        const double highSlope = perOctave (db (highRun, 1, highA), highA, db (highRun, 1, highB), highB);
        const double highExpected = perOctave (protoDb (binHz * highA, binHz * 4096, true), highA, protoDb (binHz * highB, binHz * 4096, true), highB);

        std::printf ("    %2d    | %8.4f   %8.4f  |          %8.3f (%8.3f)                  %8.3f (%8.3f)\n",
                     6 * n, db (mid, 0, 512), db (mid, 1, 512), lowSlope, lowExpected, highSlope, highExpected);

        CHECK_NEAR (lowSlope, lowExpected, 0.02);
        CHECK_NEAR (highSlope, highExpected, 0.02);
        // ... and the prototype's slope is the nominal one, 6.02 dB per octave and order, to within
        // 2 % (one to five octaves from the corner the asymptote is not quite reached, and on the
        // low band's side the bilinear transform bends the frequency axis a little)
        CHECK_NEAR (-lowSlope, 6.0206 * n, 0.02 * 6.0206 * n);
        CHECK_NEAR (highSlope, 6.0206 * n, 0.02 * 6.0206 * n);
    }
}

//======================================================================================
TEST_CASE ("steady-state sines: the summed output has unity gain, the channels are independent")
{
    const double sampleRate = 48000.0;
    const int numSamples = 96000, window = 48000; // analysis over the last second: every test frequency has whole cycles
    const auto settings = makeSettings (6, CrossoverSlope::dB48, { 120.0, 500.0, 2000.0, 6000.0, 12000.0 });
    double worstDb = 0.0;

    for (double f : { 10.0, 31.0, 120.0, 250.0, 500.0, 997.0, 2000.0, 4001.0, 6000.0, 12000.0, 15000.0, 21599.0 })
    {
        std::vector<Signal> in (2, Signal ((size_t) numSamples));
        for (int i = 0; i < numSamples; ++i)
        {
            in[0][(size_t) i] = (float) (0.5 * std::sin (kTwoPi * f * i / sampleRate));
            in[1][(size_t) i] = (float) (0.25 * std::cos (kTwoPi * f * i / sampleRate)); // different level and phase on the right
        }
        const auto bands = split (sampleRate, settings, in, 480);

        for (int ch = 0; ch < 2; ++ch)
        {
            Complex acc (0.0, 0.0);
            for (int i = numSamples - window; i < numSamples; ++i)
            {
                double sum = 0.0;
                for (int b = 0; b < kMaxBands; ++b)
                    sum += (double) bands[(size_t) b][(size_t) ch][(size_t) i];
                acc += sum * std::polar (1.0, -kTwoPi * f * i / sampleRate);
            }
            const double amplitude = 2.0 * std::abs (acc) / window;
            const double gainDb = 20.0 * std::log10 (amplitude / (ch == 0 ? 0.5 : 0.25));
            worstDb = std::max (worstDb, std::abs (gainDb));
            CHECK_MSG (std::abs (gainDb) < 0.01, "sum gain %g dB at %g Hz, channel %d", gainDb, f, ch);
        }
    }
    std::printf ("    worst gain error of the summed output for steady sines (6 bands, 48 dB/oct, 48 kHz): %.2e dB\n", worstDb);

    // a signal in one channel never leaks into the other
    std::vector<Signal> oneSided { whiteNoise (4000, 5u), Signal (4000, 0.0f) };
    const auto bands = split (sampleRate, settings, oneSided);
    for (int b = 0; b < kMaxBands; ++b)
        for (float v : bands[(size_t) b][1])
            CHECK (v == 0.0f);

    // and both channels of a dual-mono signal come out identical
    std::vector<Signal> dualMono { whiteNoise (4000, 6u), whiteNoise (4000, 6u) };
    const auto same = split (sampleRate, settings, dualMono);
    for (int b = 0; b < kMaxBands; ++b)
        CHECK (same[(size_t) b][0] == same[(size_t) b][1]);

    // mono processing gives the same samples as the left channel of a stereo run
    const auto mono = split (sampleRate, settings, { dualMono[0] });
    for (int b = 0; b < kMaxBands; ++b)
        CHECK (mono[(size_t) b][0] == same[(size_t) b][0]);
}

//======================================================================================
TEST_CASE ("stable and energy preserving from 30 Hz to 18 kHz at 22.05 .. 384 kHz")
{
    std::printf ("    energy of the summed output relative to the input (white noise, all-pass sum => 0 dB), worst over slopes and frequency sets\n");
    for (double sampleRate : { 22050.0, 32000.0, 44100.0, 88200.0, 176400.0, 352800.0, 384000.0 })
    {
        const double top = std::min (kMaxCrossoverHz, 0.45 * sampleRate);
        const int active = (int) (0.2 * sampleRate), numSamples = active + (int) (0.5 * sampleRate); // room for the tails
        Signal noise = whiteNoise (active, 11u);
        noise.resize ((size_t) numSamples, 0.0f);
        double inputEnergy = 0.0;
        for (float v : noise)
            inputEnergy += (double) v * v;

        double worstDb = 0.0, worstPeak = 0.0;
        for (auto slope : kAllSlopes)
            for (int set = 0; set < 3; ++set)
            {
                std::array<double, kMaxCrossovers> hz {};
                for (int j = 0; j < kMaxCrossovers; ++j)
                    hz[(size_t) j] = set == 0 ? kMinCrossoverHz * std::pow (kMinCrossoverRatio, j)        // 30 Hz upwards
                                   : set == 1 ? top / std::pow (kMinCrossoverRatio, kMaxCrossovers - 1 - j) // up to 18 kHz (or 0.45 fs)
                                              : kMinCrossoverHz * std::pow (top / kMinCrossoverHz, j / 4.0); // spread over the whole range

                const auto bands = split (sampleRate, makeSettings (6, slope, hz), { noise });
                double energy = 0.0;
                for (int i = 0; i < numSamples; ++i)
                {
                    double sum = 0.0;
                    for (int b = 0; b < kMaxBands; ++b)
                    {
                        const float v = bands[(size_t) b][0][(size_t) i];
                        CHECK (std::isfinite (v));
                        worstPeak = std::max (worstPeak, (double) std::abs (v));
                        sum += (double) v;
                    }
                    energy += sum * sum;
                }
                worstDb = std::max (worstDb, std::abs (10.0 * std::log10 (energy / inputEnergy)));
            }

        std::printf ("    %6.0f Hz: %.2e dB, largest band sample %.2f (input peak 0.5)\n", sampleRate, worstDb, worstPeak);
        CHECK (worstDb < 0.001);
        CHECK (worstPeak < 4.0);
    }
}

//======================================================================================
TEST_CASE ("settings are sanitised: clamped, sorted, spaced; garbage is survived")
{
    const double inf = std::numeric_limits<double>::infinity(), nan = std::numeric_limits<double>::quiet_NaN();

    // out of order, too close, out of range, non-finite
    Crossover::Settings wild;
    wild.numBands = 99;
    wild.crossoverHz = { 5000.0, nan, 5100.0, -inf, 1.0e9 };
    wild.slope = (CrossoverSlope) 77;
    wild.mode = (CrossoverMode) -3;
    const auto clean = Crossover::sanitised (wild, 48000.0);
    CHECK (clean.numBands == kMaxBands);
    CHECK (clean.slope == CrossoverSlope::dB48);
    CHECK (clean.mode == CrossoverMode::MinimumPhase);
    CHECK_NEAR (clean.crossoverHz[0], 30.0, 1e-9);            // NaN and -inf count as the minimum ...
    CHECK_NEAR (clean.crossoverHz[1], 30.0 * 1.26, 1e-9);     // ... and are spaced upwards
    CHECK_NEAR (clean.crossoverHz[2], 5000.0, 1e-9);
    CHECK_NEAR (clean.crossoverHz[3], 5000.0 * 1.26, 1e-9);
    CHECK_NEAR (clean.crossoverHz[4], 18000.0, 1e-9);

    Crossover::Settings low;
    low.numBands = -4;
    CHECK (Crossover::sanitised (low, 48000.0).numBands == 1);

    // everything requested at the top: the set is pushed down, still spaced
    Crossover::Settings top;
    top.numBands = 6;
    top.crossoverHz = { 20000.0, 20000.0, 20000.0, 20000.0, 20000.0 };
    const auto pushed = Crossover::sanitised (top, 48000.0);
    for (int j = 0; j < kMaxCrossovers; ++j)
        CHECK_NEAR (pushed.crossoverHz[(size_t) j], 18000.0 / std::pow (1.26, 4 - j), 1e-6);

    // below Nyquist at low sample rates
    CHECK_NEAR (Crossover::sanitised (top, 22050.0).crossoverHz[4], 0.45 * 22050.0, 1e-9);

    // unused entries are only clamped
    Crossover::Settings three;
    three.numBands = 3;
    three.crossoverHz = { 800.0, 200.0, 5.0, 123.0, 99999.0 };
    const auto c3 = Crossover::sanitised (three, 48000.0);
    CHECK_NEAR (c3.crossoverHz[0], 200.0, 1e-12);
    CHECK_NEAR (c3.crossoverHz[1], 800.0, 1e-12);
    CHECK_NEAR (c3.crossoverHz[2], 30.0, 1e-12);
    CHECK_NEAR (c3.crossoverHz[3], 123.0, 1e-12);
    CHECK_NEAR (c3.crossoverHz[4], 18000.0, 1e-12);

    // random requests: always legal, idempotent, and continuous in the request
    std::mt19937 rng (3u);
    std::uniform_real_distribution<double> dist (std::log (5.0), std::log (40000.0));
    for (int trial = 0; trial < 2000; ++trial)
    {
        Crossover::Settings s;
        s.numBands = 1 + (int) (rng() % 6u);
        for (auto& f : s.crossoverHz)
            f = std::exp (dist (rng));
        const double sampleRate = (trial % 2 == 0) ? 48000.0 : 22050.0;
        const auto c = Crossover::sanitised (s, sampleRate);
        const double hi = std::min (18000.0, 0.45 * sampleRate);
        for (int j = 0; j < c.numBands - 1; ++j)
        {
            CHECK (c.crossoverHz[(size_t) j] >= 30.0 && c.crossoverHz[(size_t) j] <= hi * (1.0 + 1e-12));
            if (j > 0)
                CHECK (c.crossoverHz[(size_t) j] >= c.crossoverHz[(size_t) (j - 1)] * 1.26 * (1.0 - 1e-12));
        }
        CHECK (Crossover::sanitised (c, sampleRate) == c);

        Crossover::Settings nudged = s;
        for (auto& f : nudged.crossoverHz)
            f *= 1.0 + 1.0e-7;
        const auto cn = Crossover::sanitised (nudged, sampleRate);
        for (int j = 0; j < c.numBands - 1; ++j)
            CHECK (std::abs (cn.crossoverHz[(size_t) j] / c.crossoverHz[(size_t) j] - 1.0) < 2.0e-7);
    }

    // the instance reports the same thing, and survives the garbage
    Crossover xover;
    xover.prepare (48000.0, 256, 2);
    xover.setSettings (wild);
    CHECK (xover.getEffectiveCrossovers() == clean.crossoverHz);
    CHECK (xover.getLatencySamples() == 0);
    const Signal noise = whiteNoise (3000, 21u);
    const float* in[2] = { noise.data(), noise.data() };
    std::vector<Signal> out (12, Signal (3000, 0.0f));
    float* outPtr[12];
    for (int i = 0; i < 12; ++i)
        outPtr[i] = out[(size_t) i].data();
    xover.process (in, 2, 3000, outPtr);
    for (auto& o : out)
        for (float v : o)
            CHECK (std::isfinite (v) && std::abs (v) < 4.0f);
}

//======================================================================================
TEST_CASE ("structural changes take effect at once and leave no state behind")
{
    const double sampleRate = 48000.0;
    const int numSamples = 6000;
    const Signal noise = whiteNoise (numSamples, 31u);
    const Signal silence ((size_t) numSamples, 0.0f);

    const auto run = [&] (Crossover& xover, const Signal& x) {
        std::vector<Signal> out ((size_t) kMaxBands, Signal ((size_t) numSamples, 0.0f));
        const float* in[1] = { x.data() };
        float* outPtr[kMaxBands];
        for (int b = 0; b < kMaxBands; ++b)
            outPtr[b] = out[(size_t) b].data();
        xover.process (in, 1, numSamples, outPtr);
        return out;
    };

    const auto six = makeSettings (6, CrossoverSlope::dB48, { 40.0, 90.0, 300.0, 2000.0, 9000.0 });
    const auto two = makeSettings (2, CrossoverSlope::dB48, { 40.0, 0, 0, 0, 0 });

    // 1. Charge all filters, park them by reducing the band count, then bring them back while the
    //    input is silent: anything but exact silence would be state left over from before.
    {
        Crossover xover;
        xover.prepare (sampleRate, 512, 1);
        xover.setSettings (six);
        run (xover, noise);
        xover.setSettings (two);
        run (xover, silence); // the 40 Hz filters are still ringing here; the parked ones are frozen
        xover.setSettings (six);
        const auto out = run (xover, silence);
        for (auto& band : out)
            for (float v : band)
                CHECK (v == 0.0f);
    }

    // 2. After a change of band count or slope the output equals that of a fresh instance with
    //    the new settings: nothing of the old structure survives, nothing glides.
    for (auto changed : { makeSettings (3, CrossoverSlope::dB48, { 700.0, 3000.0, 0, 0, 0 }),   // band count and frequencies
                          makeSettings (6, CrossoverSlope::dB12, six.crossoverHz),               // slope only
                          makeSettings (6, CrossoverSlope::dB6, { 100.0, 200.0, 400.0, 800.0, 1600.0 }) })
    {
        Crossover used, fresh;
        used.prepare (sampleRate, 512, 1);
        used.setSettings (six);
        run (used, noise);
        used.setSettings (changed);
        const auto a = run (used, noise);

        fresh.prepare (sampleRate, 512, 1);
        fresh.setSettings (changed);
        fresh.reset();
        const auto b = run (fresh, noise);
        CHECK (a == b);
    }

    // 3. reset() does the same without a structural change
    {
        Crossover xover;
        xover.prepare (sampleRate, 512, 1);
        xover.setSettings (six);
        const auto first = run (xover, noise);
        run (xover, noise);
        xover.reset();
        CHECK (run (xover, noise) == first);
    }
}

TFW_MAIN()
