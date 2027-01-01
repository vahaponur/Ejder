// Linear-phase crossover: exact latency, exact sum, zero phase, band shapes, structural changes.
//
// References are independent of the code under test: the expected band magnitudes are the
// prototype formulas written out here (first order / Linkwitz-Riley magnitude on the frequency
// axis of the bilinear transform; band = difference of neighbouring low-passes), the measured
// ones are brute-force DFTs of impulse responses that went through Crossover::process().

#include "tfw.h"

#include "ejder/Basics.h"
#include "ejder/Crossover.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstring>
#include <functional>
#include <limits>
#include <random>
#include <vector>

using namespace ejder;

namespace
{
using Complex = std::complex<double>;
using Signal = std::vector<float>;
using Bands = std::vector<Signal>; // [band], mono

const CrossoverSlope kAllSlopes[] = { CrossoverSlope::dB6, CrossoverSlope::dB12, CrossoverSlope::dB24, CrossoverSlope::dB48 };
int dbPerOctave (CrossoverSlope slope) { return 6 << (int) slope; }

Crossover::Settings makeSettings (int numBands, CrossoverSlope slope, std::array<double, kMaxCrossovers> hz, CrossoverMode mode = CrossoverMode::LinearPhase)
{
    Crossover::Settings s;
    s.numBands = numBands;
    s.slope = slope;
    s.mode = mode;
    s.crossoverHz = hz;
    return s;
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

/** Processes x[from, to) in blocks, appending to the band buffers (which have the full length). */
void processRange (Crossover& xover, const Signal& x, int from, int to, Bands& bands, int blockSize = 512)
{
    for (int pos = from; pos < to; pos += blockSize)
    {
        const int n = std::min (blockSize, to - pos);
        const float* in[1] = { x.data() + pos };
        float* out[kMaxBands];
        for (int b = 0; b < kMaxBands; ++b)
            out[b] = bands[(size_t) b].data() + pos;
        xover.process (in, 1, n, out);
    }
}

Bands makeBands (int numSamples) { return Bands ((size_t) kMaxBands, Signal ((size_t) numSamples, 0.0f)); }

Bands split (double sampleRate, const Crossover::Settings& settings, const Signal& x, int blockSize = 512)
{
    Crossover xover;
    xover.prepare (sampleRate, blockSize, 1);
    xover.setSettings (settings);
    xover.reset();
    Bands bands = makeBands ((int) x.size());
    processRange (xover, x, 0, (int) x.size(), bands, blockSize);
    return bands;
}

/** 20 log10 (rms (sum of bands - delayed input) / rms (input)). */
double sumErrorDb (const Bands& bands, const Signal& x, int latency, int from = 0)
{
    double err = 0.0, ref = 0.0;
    for (int i = from; i < (int) x.size(); ++i)
    {
        double sum = 0.0;
        for (auto& b : bands)
            sum += (double) b[(size_t) i];
        const double want = i >= latency ? (double) x[(size_t) (i - latency)] : 0.0;
        err += (sum - want) * (sum - want);
        ref += want * want;
    }
    return 10.0 * std::log10 (err / ref + 1.0e-30);
}

//--------------------------------------------------------------------------------------
// Independent reference magnitudes
//--------------------------------------------------------------------------------------
double lowpassTarget (CrossoverSlope slope, double f, double fc, double sampleRate)
{
    const double w = std::tan (kPi * f / sampleRate) / std::tan (kPi * fc / sampleRate);
    switch (slope)
    {
        case CrossoverSlope::dB6:  return 1.0 / std::sqrt (1.0 + w * w);
        case CrossoverSlope::dB12: return 1.0 / (1.0 + std::pow (w, 2.0));
        case CrossoverSlope::dB24: return 1.0 / (1.0 + std::pow (w, 4.0));
        case CrossoverSlope::dB48: break;
    }
    return 1.0 / (1.0 + std::pow (w, 8.0));
}

double bandTarget (const Crossover::Settings& s, int band, double f, double sampleRate)
{
    const double upper = band < s.numBands - 1 ? lowpassTarget (s.slope, f, s.crossoverHz[(size_t) band], sampleRate) : 1.0;
    const double lower = band > 0 ? lowpassTarget (s.slope, f, s.crossoverHz[(size_t) (band - 1)], sampleRate) : 0.0;
    return upper - lower;
}

/** Zero-phase response of an impulse response around its centre: sum h[n] e^(-j w (n - centre)). */
Complex responseAt (const Signal& h, int centre, double f, double sampleRate)
{
    Complex acc (0.0, 0.0);
    const double w = kTwoPi * f / sampleRate;
    for (int n = 0; n < (int) h.size(); ++n)
        if (h[(size_t) n] != 0.0f)
            acc += (double) h[(size_t) n] * std::polar (1.0, -w * (double) (n - centre));
    return acc;
}

/** Impulse responses of all bands. */
Bands impulseResponses (double sampleRate, const Crossover::Settings& settings)
{
    const auto layout = Crossover::linearPhaseLayout (sampleRate);
    Signal impulse ((size_t) (2 * layout.latencySamples + layout.blockSize), 0.0f);
    impulse[0] = 1.0f;
    return split (sampleRate, settings, impulse);
}

struct ShapeError
{
    double above20 = 0.0, above40 = 0.0, above60 = 0.0; // worst |dB error| where the target is above -20 / -40 / -60 dB
    double worstImaginary = 0.0;                         // largest imaginary part of the zero-phase response
};

/** Compares every band with its target on a logarithmic frequency grid from 10 Hz to 0.45 fs. */
ShapeError shapeError (double sampleRate, const Crossover::Settings& settings, int numPoints = 240)
{
    const int latency = Crossover::latencyFor (CrossoverMode::LinearPhase, sampleRate);
    const Bands ir = impulseResponses (sampleRate, settings);
    ShapeError e;
    for (int i = 0; i < numPoints; ++i)
    {
        const double f = 10.0 * std::pow (0.45 * sampleRate / 10.0, (double) i / (numPoints - 1));
        for (int b = 0; b < settings.numBands; ++b)
        {
            const Complex h = responseAt (ir[(size_t) b], latency, f, sampleRate);
            const double target = bandTarget (settings, b, f, sampleRate);
            const double errorDb = std::abs (20.0 * std::log10 (std::abs (h) / target));
            if (target > 0.1)   e.above20 = std::max (e.above20, errorDb);
            if (target > 0.01)  e.above40 = std::max (e.above40, errorDb);
            if (target > 0.001) e.above60 = std::max (e.above60, errorDb);
            e.worstImaginary = std::max (e.worstImaginary, std::abs (h.imag()));
        }
    }
    return e;
}
} // namespace

//======================================================================================
TEST_CASE ("latency is a constant per sample-rate family and is reported exactly")
{
    const struct { double sampleRate; int latency; } expected[] = {
        { 22050.0, 1024 }, { 24000.0, 1024 }, { 32000.0, 2048 }, { 44100.0, 2048 }, { 48000.0, 2048 },
        { 88200.0, 4096 }, { 96000.0, 4096 }, { 176400.0, 8192 }, { 192000.0, 8192 }, { 352800.0, 16384 }, { 384000.0, 16384 }
    };

    for (auto& e : expected)
    {
        CHECK (Crossover::latencyFor (CrossoverMode::LinearPhase, e.sampleRate) == e.latency);
        CHECK (Crossover::latencyFor (CrossoverMode::MinimumPhase, e.sampleRate) == 0);

        const auto layout = Crossover::linearPhaseLayout (e.sampleRate);
        CHECK (layout.latencySamples == e.latency);
        CHECK (layout.numPartitions * layout.blockSize == 2 * (layout.latencySamples - layout.blockSize));
        CHECK (layout.firLength == 2 * (layout.latencySamples - layout.blockSize) - 1);
    }

    // The instance follows the mode of the last setSettings(), whatever else is set, ...
    Crossover xover;
    xover.prepare (96000.0, 512, 2);
    CHECK (xover.getLatencySamples() == 0);
    for (int numBands = 1; numBands <= kMaxBands; ++numBands)
        for (auto slope : kAllSlopes)
        {
            xover.setSettings (makeSettings (numBands, slope, { 50.0, 500.0, 5000.0, 9000.0, 15000.0 }));
            CHECK (xover.getLatencySamples() == 4096);
        }
    xover.setSettings (makeSettings (3, CrossoverSlope::dB24, { 50.0, 500.0, 0, 0, 0 }, CrossoverMode::MinimumPhase));
    CHECK (xover.getLatencySamples() == 0);

    // ... and the measured delay is that number: the bands of an impulse sum to one unit sample there.
    for (double sampleRate : { 22050.0, 48000.0, 96000.0 })
    {
        const int latency = Crossover::latencyFor (CrossoverMode::LinearPhase, sampleRate);
        const Bands ir = impulseResponses (sampleRate, makeSettings (4, CrossoverSlope::dB24, { 200.0, 1000.0, 5000.0, 0, 0 }));
        for (int i = 0; i < (int) ir[0].size(); ++i)
        {
            double sum = 0.0;
            for (auto& b : ir)
                sum += (double) b[(size_t) i];
            CHECK_NEAR (sum, i == latency ? 1.0 : 0.0, 1.0e-6);
        }
    }
}

//======================================================================================
TEST_CASE ("one band: the input delayed by the latency, bit for bit")
{
    const Signal x = whiteNoise (9000, 3u);
    const Bands bands = split (48000.0, makeSettings (1, CrossoverSlope::dB48, {}), x, 100);
    for (int i = 0; i < (int) x.size(); ++i)
    {
        CHECK (bands[0][(size_t) i] == (i >= 2048 ? x[(size_t) (i - 2048)] : 0.0f));
        for (int b = 1; b < kMaxBands; ++b)
            CHECK (bands[(size_t) b][(size_t) i] == 0.0f);
    }
}

//======================================================================================
TEST_CASE ("static: the bands sum to the delayed input (error below -110 dB)")
{
    std::mt19937 rng (77u);
    std::uniform_real_distribution<double> logHz (std::log (30.0), std::log (18000.0));
    std::printf ("    rms (sum of bands - delayed input) / rms (input) in dB, white noise, worst of 3 random frequency sets\n");
    std::printf ("    rate       slope |  2 bands  3 bands  4 bands  5 bands  6 bands\n");

    for (double sampleRate : { 22050.0, 44100.0, 48000.0, 96000.0, 192000.0 })
    {
        const int latency = Crossover::latencyFor (CrossoverMode::LinearPhase, sampleRate);
        const Signal x = whiteNoise (3 * latency + 3000, 5u);
        for (auto slope : kAllSlopes)
        {
            std::printf ("    %6.0f Hz   %2d   |", sampleRate, dbPerOctave (slope));
            for (int numBands = 2; numBands <= kMaxBands; ++numBands)
            {
                double worst = -300.0;
                for (int trial = 0; trial < 3; ++trial)
                {
                    std::array<double, kMaxCrossovers> hz {};
                    for (auto& f : hz)
                        f = std::exp (logHz (rng)); // any order, any spacing: the crossover sanitises them
                    worst = std::max (worst, sumErrorDb (split (sampleRate, makeSettings (numBands, slope, hz), x), x, latency));
                }
                std::printf ("  %6.1f ", worst);
                CHECK_MSG (worst < -110.0, "sum error %g dB (fs %g, slope %d, %d bands)", worst, sampleRate, (int) slope, numBands);
            }
            std::printf ("\n");
        }
    }
}

//======================================================================================
TEST_CASE ("modulated: the bands still sum to the delayed input (error below -110 dB)")
{
    const double sampleRate = 48000.0;
    const int latency = 2048, numSamples = 96000;
    const Signal x = whiteNoise (numSamples, 9u);
    std::printf ("    all crossovers swept at once (0.6 octaves each, staggered phases), settings every 32 samples; sum error in dB\n");
    std::printf ("    slope |   5 Hz, 2..6 bands                         |  40 Hz, 2..6 bands\n");

    for (auto slope : kAllSlopes)
    {
        std::printf ("     %2d   |", dbPerOctave (slope));
        for (double lfoHz : { 5.0, 40.0 })
        {
            for (int numBands = 2; numBands <= kMaxBands; ++numBands)
            {
                Crossover xover;
                xover.prepare (sampleRate, 32, 1);
                auto settings = makeSettings (numBands, slope, { 120.0, 500.0, 2000.0, 6000.0, 12000.0 });
                xover.setSettings (settings);
                xover.reset();
                Bands bands = makeBands (numSamples);
                for (int pos = 0; pos < numSamples; pos += 32)
                {
                    const double base[] = { 120.0, 500.0, 2000.0, 6000.0, 12000.0 };
                    for (int j = 0; j < kMaxCrossovers; ++j)
                        settings.crossoverHz[(size_t) j] = base[j] * std::pow (2.0, 0.3 * std::sin (kTwoPi * lfoHz * pos / sampleRate + 1.3 * j));
                    xover.setSettings (settings);
                    processRange (xover, x, pos, pos + 32, bands, 32);
                }
                const double errorDb = sumErrorDb (bands, x, latency);
                std::printf (" %6.1f ", errorDb);
                CHECK (errorDb < -110.0);
            }
            std::printf ("  |");
        }
        std::printf ("\n");
    }
}

//======================================================================================
TEST_CASE ("band shapes match the targets and the phase is exactly linear")
{
    // The lowest crossover is at 120 Hz, from where even 48 dB/oct fits into the FIR (next test case).
    const std::array<double, kMaxCrossovers> hz { 120.0, 400.0, 1200.0, 3500.0, 10000.0 };
    std::printf ("    6 bands at 120 / 400 / 1200 / 3500 / 10000 Hz: worst deviation from the target magnitude in dB, where the target is above -20 / -40 / -60 dB\n");
    for (double sampleRate : { 44100.0, 48000.0, 96000.0 })
        for (auto slope : kAllSlopes)
        {
            const ShapeError e = shapeError (sampleRate, makeSettings (6, slope, hz));
            std::printf ("    %6.0f Hz, %2d dB/oct:  %.4f  %.4f  %.4f    largest imaginary part of the zero-phase response %.1e\n",
                         sampleRate, dbPerOctave (slope), e.above20, e.above40, e.above60, e.worstImaginary);
            CHECK (e.above20 < 0.01);
            CHECK (e.above40 < 0.02);
            CHECK (e.above60 < 0.05);
            CHECK (e.worstImaginary < 2.0e-6);

            // the magnitude helper for the UI states the same targets
            const auto settings = makeSettings (6, slope, hz);
            for (int b = 0; b < 6; ++b)
                for (double f : { 0.0, 20.0, 119.0, 120.0, 700.0, 3500.0, 9999.0, 0.3 * sampleRate, 0.5 * sampleRate })
                    CHECK_NEAR (Crossover::bandMagnitude (settings, b, f, sampleRate),
                                f < 0.5 * sampleRate ? bandTarget (settings, b, f, sampleRate) : (b == 5 ? 1.0 : 0.0), 1.0e-12);
        }

    // The corners of the range: the highest crossover the sample rate allows (0.45 fs at 22.05 kHz,
    // 18 kHz otherwise) next to a low one, at the lowest and at the highest sample-rate family.
    std::printf ("    3 bands at 150 Hz and at the highest legal crossover frequency:\n");
    for (double sampleRate : { 22050.0, 44100.0, 384000.0 })
        for (auto slope : { CrossoverSlope::dB6, CrossoverSlope::dB48 })
        {
            const auto settings = Crossover::sanitised (makeSettings (3, slope, { 150.0, 18000.0, 0, 0, 0 }), sampleRate);
            const ShapeError e = shapeError (sampleRate, settings, 120);
            std::printf ("    %6.0f Hz, %2d dB/oct, upper crossover at %5.0f Hz:  %.4f  %.4f  %.4f\n",
                         sampleRate, dbPerOctave (slope), settings.crossoverHz[1], e.above20, e.above40, e.above60);
            CHECK (e.above20 < 0.01);
            CHECK (e.above40 < 0.02);
            CHECK (e.above60 < 0.05);
        }

    // Linear phase in the time domain: every band's impulse response is symmetric about the latency.
    const Bands ir = impulseResponses (48000.0, makeSettings (6, CrossoverSlope::dB24, hz));
    double worstAsymmetry = 0.0;
    for (auto& h : ir)
        for (int m = 1; m <= 2048; ++m)
            worstAsymmetry = std::max (worstAsymmetry, (double) std::abs (h[(size_t) (2048 + m)] - h[(size_t) (2048 - m)]));
    std::printf ("    largest asymmetry of a band's impulse response about the latency: %.1e\n", worstAsymmetry);
    CHECK (worstAsymmetry < 1.0e-6);

    // Stereo: the channels do not talk to each other, and a dual-mono signal stays dual mono.
    {
        Crossover xover;
        xover.prepare (48000.0, 512, 2);
        xover.setSettings (makeSettings (6, CrossoverSlope::dB24, hz));
        xover.reset();
        const Signal left = whiteNoise (6000, 23u), silent (6000, 0.0f);
        std::vector<Signal> out (12, Signal (6000, 1.0f));
        float* outPtr[12];
        for (int i = 0; i < 12; ++i)
            outPtr[i] = out[(size_t) i].data();

        const float* oneSided[2] = { left.data(), silent.data() };
        xover.process (oneSided, 2, 6000, outPtr);
        for (int b = 0; b < 6; ++b)
            for (float v : out[(size_t) (2 * b + 1)])
                CHECK (v == 0.0f);

        xover.reset();
        const float* dualMono[2] = { left.data(), left.data() };
        xover.process (dualMono, 2, 6000, outPtr);
        for (int b = 0; b < 6; ++b)
            CHECK (out[(size_t) (2 * b)] == out[(size_t) (2 * b + 1)]);
    }

    // Nothing arrives before the first tap or after the last one: the FIR really has the stated length.
    const auto layout = Crossover::linearPhaseLayout (48000.0);
    for (auto& h : ir)
        for (int n = 0; n < (int) h.size(); ++n)
            if (std::abs (n - layout.latencySamples) > layout.firLength / 2)
                CHECK (std::abs (h[(size_t) n]) < 1.0e-7f);
}

//======================================================================================
TEST_CASE ("accuracy at the lowest crossover frequencies (the FIR length is the limit)")
{
    // Two bands, crossover moved down to 30 Hz. The low-pass and its complement are compared
    // with the targets; columns as above. 3839 taps at 48 kHz are 80 ms: responses that ring
    // longer than +-40 ms are truncated and come out shallower.
    const double sampleRate = 48000.0;
    std::printf ("    worst deviation in dB where the target is above -20 / -40 / -60 dB (48 kHz; the same in Hz at 44.1 kHz and the multiples)\n");
    std::printf ("       fc   |      6 dB/oct       |      12 dB/oct      |      24 dB/oct      |      48 dB/oct\n");

    const double frequencies[] = { 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 120.0, 150.0, 200.0 };
    for (double fc : frequencies)
    {
        std::printf ("    %5.0f Hz |", fc);
        for (auto slope : kAllSlopes)
        {
            const ShapeError e = shapeError (sampleRate, makeSettings (2, slope, { fc, 0, 0, 0, 0 }), 500);
            std::printf (" %5.2f %5.2f %6.2f |", e.above20, e.above40, e.above60);

            // The guarantees (ARCHITECTURE asks for 24 dB/oct at 100 Hz to be realised accurately):
            if (slope == CrossoverSlope::dB6 || slope == CrossoverSlope::dB12)
                CHECK (e.above60 < 0.5);                       // everywhere from 30 Hz
            if (slope == CrossoverSlope::dB24 && fc >= 50.0)
                CHECK (e.above40 < 0.5);
            if (slope == CrossoverSlope::dB24 && fc >= 70.0)
                CHECK (e.above60 < 0.5);
            if (slope == CrossoverSlope::dB24 && fc >= 100.0)
                CHECK (e.above60 < 0.01);
            if (slope == CrossoverSlope::dB48 && fc >= 80.0)
                CHECK (e.above40 < 0.5);
            if (slope == CrossoverSlope::dB48 && fc >= 120.0)
                CHECK (e.above60 < 0.5);
            if (slope == CrossoverSlope::dB48 && fc >= 200.0)
                CHECK (e.above60 < 0.01);
        }
        std::printf ("\n");
    }
}

//======================================================================================
TEST_CASE ("structural changes take effect at the next sample and leave nothing behind")
{
    // The FIR engine keeps no state apart from the input history. So after a structural change at
    // an arbitrary sample, the output must be identical to that of an instance which had the new
    // settings from the very beginning and saw the same input.
    const double sampleRate = 48000.0;
    const int numSamples = 12000, switchAt = 7019; // not a block or hop boundary
    const Signal x = whiteNoise (numSamples, 13u);
    const auto before = makeSettings (5, CrossoverSlope::dB24, { 90.0, 400.0, 1700.0, 8000.0, 0 });

    const Crossover::Settings afterwards[] = {
        makeSettings (6, CrossoverSlope::dB24, { 90.0, 400.0, 1700.0, 8000.0, 13000.0 }), // one more band
        makeSettings (2, CrossoverSlope::dB24, { 400.0, 0, 0, 0, 0 }),                     // fewer bands, other frequencies
        makeSettings (5, CrossoverSlope::dB48, { 90.0, 400.0, 1700.0, 8000.0, 0 }),        // slope
        makeSettings (5, CrossoverSlope::dB6, { 60.0, 250.0, 1000.0, 4000.0, 0 }),         // slope and frequencies
        makeSettings (1, CrossoverSlope::dB24, {}),
    };

    // Both runs use the same instance (reset in between): two instances could differ in the last
    // bit, because the vDSP FFT rounds differently depending on where its buffers are allocated.
    Crossover xover;
    xover.prepare (sampleRate, 512, 1);

    for (auto& after : afterwards)
    {
        xover.setSettings (before);
        xover.reset();
        Bands a = makeBands (numSamples);
        processRange (xover, x, 0, switchAt, a);
        xover.setSettings (after);
        processRange (xover, x, switchAt, numSamples, a);

        xover.reset(); // 'after' is in force from the first sample now
        Bands b = makeBands (numSamples);
        processRange (xover, x, 0, numSamples, b);

        bool identical = true;
        for (int band = 0; band < kMaxBands; ++band)
            identical = identical && std::equal (a[(size_t) band].begin() + switchAt, a[(size_t) band].end(), b[(size_t) band].begin() + switchAt);
        CHECK (identical);
        CHECK (sumErrorDb (a, x, 2048) < -110.0); // the sum is exact across the switch as well
    }
}

//======================================================================================
TEST_CASE ("a filter comes out the same whether it is designed in reset() or inside process()")
{
    const double sampleRate = 48000.0;
    const int numSamples = 9000;
    const Signal x = whiteNoise (numSamples, 29u);
    const auto wanted = makeSettings (4, CrossoverSlope::dB48, { 35.0, 600.0, 17000.0, 0, 0 }); // long and short responses
    const auto other = makeSettings (4, CrossoverSlope::dB12, { 100.0, 1000.0, 5000.0, 0, 0 });

    Crossover xover;
    xover.prepare (sampleRate, 512, 1);

    // designed on the audio path: the slope change arrives after the reset
    xover.setSettings (other);
    xover.reset();
    xover.setSettings (wanted);
    Bands a = makeBands (numSamples);
    processRange (xover, x, 0, numSamples, a);

    // designed in reset(): go away first, so that the filters really are designed again
    xover.setSettings (other);
    xover.reset();
    xover.setSettings (wanted);
    xover.reset();
    Bands b = makeBands (numSamples);
    processRange (xover, x, 0, numSamples, b);

    CHECK (a == b);
}

//======================================================================================
TEST_CASE ("switching between the modes: a full delay line on the way in, clean filters on the way out")
{
    const double sampleRate = 48000.0;
    const int numSamples = 16000, switchAt = 9001;
    const Signal x = whiteNoise (numSamples, 17u);
    const std::array<double, kMaxCrossovers> hz { 150.0, 900.0, 4000.0, 11000.0, 0.0 };
    const auto linear = makeSettings (5, CrossoverSlope::dB24, hz, CrossoverMode::LinearPhase);
    const auto minimum = makeSettings (5, CrossoverSlope::dB24, hz, CrossoverMode::MinimumPhase);

    Crossover xover;
    xover.prepare (sampleRate, 512, 1);

    // minimum -> linear: the input history was recorded all along, so from the first sample after
    // the switch the output is what a linear-phase crossover would have produced anyway.
    {
        xover.setSettings (minimum);
        xover.reset();
        Bands a = makeBands (numSamples);
        processRange (xover, x, 0, switchAt, a);
        xover.setSettings (linear);
        CHECK (xover.getLatencySamples() == 2048);
        processRange (xover, x, switchAt, numSamples, a);

        xover.reset(); // linear phase from the first sample
        Bands b = makeBands (numSamples);
        processRange (xover, x, 0, numSamples, b);
        for (int band = 0; band < kMaxBands; ++band)
            CHECK (std::equal (a[(size_t) band].begin() + switchAt, a[(size_t) band].end(), b[(size_t) band].begin() + switchAt));
    }

    // linear -> minimum: the recursive filters start from rest, exactly as after a reset when the
    // input begins at the switch.
    {
        xover.setSettings (linear);
        xover.reset();
        Bands a = makeBands (numSamples);
        processRange (xover, x, 0, switchAt, a);
        xover.setSettings (minimum);
        CHECK (xover.getLatencySamples() == 0);
        processRange (xover, x, switchAt, numSamples, a);

        xover.reset();
        Bands b = makeBands (numSamples);
        processRange (xover, x, switchAt, numSamples, b);
        for (int band = 0; band < kMaxBands; ++band)
            CHECK (std::equal (a[(size_t) band].begin() + switchAt, a[(size_t) band].end(), b[(size_t) band].begin() + switchAt));
    }
}

//======================================================================================
TEST_CASE ("reset() forgets the signal, keeps the settings")
{
    const double sampleRate = 44100.0;
    const Signal x = whiteNoise (7000, 19u);
    Crossover xover;
    xover.prepare (sampleRate, 256, 1);
    xover.setSettings (makeSettings (4, CrossoverSlope::dB12, { 200.0, 2000.0, 9000.0, 0, 0 }));
    xover.reset();

    Bands first = makeBands (7000), second = makeBands (7000);
    processRange (xover, x, 0, 7000, first, 256);
    xover.reset();
    processRange (xover, x, 0, 7000, second, 256);
    CHECK (first == second);
    CHECK (xover.getLatencySamples() == 2048);
}

TFW_MAIN()
