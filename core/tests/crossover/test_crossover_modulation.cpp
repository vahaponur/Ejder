// Moving crossover frequencies: no clicks, no zipper noise, exact arrival at the target.
//
// Method. A sum of six sines (97 Hz .. 2.2 kHz) is split while one crossover is swept over two
// octaves (400 Hz .. 1.6 kHz) by a 5 Hz or a 40 Hz sine, the settings being handed over every 32
// samples as the engine does. A smooth sweep only produces side-bands close to the partials. A
// click (step) or zipper noise (steps or corners at the control rate) would put energy far above
// them. So every output is passed through a steep high-pass, built here as a 255-tap Kaiser-
// windowed FIR with more than 170 dB of rejection below 4.4 kHz and unity gain above 6.6 kHz,
// and the residual (RMS and peak) is compared with
//   * the same measurement on a static crossover, and
//   * in minimum-phase mode, an independent brute-force reference: textbook trapezoidal filters
//     whose coefficients are recomputed with tan() for every single sample from the unsmoothed
//     sweep. Whatever that reference has above 6 kHz is inherent to modulating such a filter
//     this fast.

#include "tfw.h"

#include "ejder/Basics.h"
#include "ejder/Crossover.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <vector>

using namespace ejder;

namespace
{
using Signal = std::vector<float>;
using Trace = std::vector<double>;

constexpr double kSampleRate = 48000.0;
constexpr int kWarmUp = 24000;    // discarded: start-up transients
constexpr int kLength = 96000;    // analysed: 10 / 80 cycles of the 5 / 40 Hz sweep
constexpr int kControlPeriod = 32;

const double kPartials[] = { 97.0, 211.0, 449.0, 947.0, 1499.0, 2203.0 };

Signal testSignal (int numSamples)
{
    Signal x ((size_t) numSamples);
    for (int i = 0; i < numSamples; ++i)
    {
        double v = 0.0;
        for (double f : kPartials)
            v += 0.1 * std::sin (kTwoPi * f * i / kSampleRate + f); // arbitrary start phases
        x[(size_t) i] = (float) v;
    }
    return x;
}

/** Centre * 2^(sin): +-1 octave around the centre. */
double sweptFrequency (double centreHz, double lfoHz, double sampleIndex)
{
    return centreHz * std::pow (2.0, std::sin (kTwoPi * lfoHz * sampleIndex / kSampleRate));
}

double besselI0 (double x)
{
    double sum = 1.0, term = 1.0;
    for (int k = 1; k < 500; ++k)
    {
        term *= (x / (2.0 * k)) * (x / (2.0 * k));
        sum += term;
        if (term < 1.0e-20 * sum)
            break;
    }
    return sum;
}

/** The measuring high-pass: delta minus a Kaiser-windowed (beta 18) sinc low-pass at 5.5 kHz. */
const std::vector<double>& measuringHighpass()
{
    static const std::vector<double> taps = [] {
        const int half = 127;
        const double cutoff = 5500.0 / kSampleRate, beta = 18.0;
        std::vector<double> h ((size_t) (2 * half + 1));
        double sum = 0.0;
        for (int n = -half; n <= half; ++n)
        {
            const double sinc = n == 0 ? 2.0 * cutoff : std::sin (kTwoPi * cutoff * n) / (kPi * n);
            const double r = (double) n / half;
            h[(size_t) (n + half)] = sinc * besselI0 (beta * std::sqrt (1.0 - r * r)) / besselI0 (beta);
            sum += h[(size_t) (n + half)];
        }
        for (auto& v : h)
            v = -v / sum;
        h[(size_t) half] += 1.0;
        return h;
    }();
    return taps;
}

struct Residual
{
    double rmsDb, peakDb; // content above about 6 kHz, relative to the RMS / the peak of the test signal
};

/** High-pass residual of x over the analysed stretch [kWarmUp, kWarmUp + kLength). */
Residual residualOf (const Trace& x)
{
    static const double refRms = std::sqrt (6.0 * 0.5 * 0.1 * 0.1), refPeak = 0.6;
    const auto& h = measuringHighpass();
    const int taps = (int) h.size();
    double energy = 0.0, peak = 0.0;
    for (int i = kWarmUp; i < kWarmUp + kLength; ++i)
    {
        double y = 0.0;
        for (int k = 0; k < taps; ++k)
            y += h[(size_t) k] * x[(size_t) (i - k)];
        energy += y * y;
        peak = std::max (peak, std::abs (y));
    }
    return { 10.0 * std::log10 (energy / kLength / (refRms * refRms) + 1.0e-30), 20.0 * std::log10 (peak / refPeak + 1.0e-15) };
}

struct SplitResult
{
    std::vector<Trace> bands; // [band][sample]
    Trace sum;
};

/** Runs the test signal through the crossover; hzAt (crossover index, sample) is evaluated every
    kControlPeriod samples (sample = start of the control period). */
SplitResult runCrossover (Crossover& xover, CrossoverMode mode, CrossoverSlope slope, int numBands, const std::function<double (int, double)>& hzAt)
{
    const int total = kWarmUp + kLength;
    const Signal x = testSignal (total);

    Crossover::Settings s;
    s.numBands = numBands;
    s.slope = slope;
    s.mode = mode;
    for (int j = 0; j < numBands - 1; ++j)
        s.crossoverHz[(size_t) j] = hzAt (j, 0.0);
    xover.setSettings (s);
    xover.reset();

    std::vector<Signal> out ((size_t) kMaxBands, Signal ((size_t) total, 0.0f));
    for (int pos = 0; pos < total; pos += kControlPeriod)
    {
        for (int j = 0; j < numBands - 1; ++j)
            s.crossoverHz[(size_t) j] = hzAt (j, (double) pos);
        xover.setSettings (s);
        const float* in[1] = { x.data() + pos };
        float* outPtr[kMaxBands];
        for (int b = 0; b < kMaxBands; ++b)
            outPtr[b] = out[(size_t) b].data() + pos;
        xover.process (in, 1, kControlPeriod, outPtr);
    }

    SplitResult r;
    r.sum.assign ((size_t) total, 0.0);
    for (int b = 0; b < numBands; ++b)
    {
        r.bands.emplace_back (out[(size_t) b].begin(), out[(size_t) b].end());
        for (int i = 0; i < total; ++i)
            r.sum[(size_t) i] += (double) out[(size_t) b][(size_t) i];
    }
    return r;
}

SplitResult runCrossover (CrossoverMode mode, CrossoverSlope slope, int numBands, const std::function<double (int, double)>& hzAt)
{
    Crossover xover;
    xover.prepare (kSampleRate, kControlPeriod, 1);
    return runCrossover (xover, mode, slope, numBands, hzAt);
}

//--------------------------------------------------------------------------------------
// Brute-force reference: two-band split, coefficients recomputed for every sample
//--------------------------------------------------------------------------------------
struct RefSvf
{
    double s1 = 0.0, s2 = 0.0, low = 0.0, band = 0.0, high = 0.0;

    /** Zero-delay-feedback state-variable filter in its textbook form (Zavalishin):
        solve for the high-pass output, then two trapezoidal integrators. k = 1/Q. */
    void step (double x, double g, double k)
    {
        high = (x - (k + g) * s1 - s2) / (1.0 + k * g + g * g);
        const double v1 = g * high;
        band = v1 + s1;
        s1 = band + v1;
        const double v2 = g * band;
        low = v2 + s2;
        s2 = low + v2;
    }
};

SplitResult runReference (CrossoverSlope slope, double centreHz, double lfoHz)
{
    const int total = kWarmUp + kLength;
    const Signal x = testSignal (total);
    SplitResult r;
    r.bands.assign (2, Trace ((size_t) total, 0.0));
    r.sum.assign ((size_t) total, 0.0);

    const double kA = 2.0 * std::cos (kPi / 8.0), kB = 2.0 * std::cos (3.0 * kPi / 8.0);
    RefSvf f[8];
    double onePole = 0.0;

    for (int i = 0; i < total; ++i)
    {
        const double g = std::tan (kPi * sweptFrequency (centreHz, lfoHz, (double) i) / kSampleRate);
        const double in = (double) x[(size_t) i];
        double low = 0.0, high = 0.0;

        switch (slope)
        {
            case CrossoverSlope::dB6:
            {
                const double v = (in - onePole) * g / (1.0 + g);
                low = v + onePole;
                onePole = low + v;
                high = in - low;
                break;
            }
            case CrossoverSlope::dB12: // two real poles; high band inverted
                f[0].step (in, g, 2.0);
                low = f[0].low;
                high = -f[0].high;
                break;
            case CrossoverSlope::dB24: // Butterworth 2, twice, for each side
                f[0].step (in, g, std::sqrt (2.0));
                f[1].step (f[0].low, g, std::sqrt (2.0));
                f[2].step (in, g, std::sqrt (2.0));
                f[3].step (f[2].high, g, std::sqrt (2.0));
                low = f[1].low;
                high = f[3].high;
                break;
            case CrossoverSlope::dB48: // Butterworth 4, twice, for each side
            {
                const double damping[4] = { kA, kB, kA, kB };
                low = high = in;
                for (int n = 0; n < 4; ++n)
                {
                    f[n].step (low, g, damping[n]);
                    low = f[n].low;
                    f[4 + n].step (high, g, damping[n]);
                    high = f[4 + n].high;
                }
                break;
            }
        }

        r.bands[0][(size_t) i] = low;
        r.bands[1][(size_t) i] = high;
        r.sum[(size_t) i] = low + high;
    }
    return r;
}

const CrossoverSlope kAllSlopes[] = { CrossoverSlope::dB6, CrossoverSlope::dB12, CrossoverSlope::dB24, CrossoverSlope::dB48 };
int dbPerOctave (CrossoverSlope slope) { return 6 << (int) slope; }
} // namespace

//======================================================================================
TEST_CASE ("the measuring high-pass does what the test relies on")
{
    const auto& h = measuringHighpass();
    const auto gainDb = [&] (double f) {
        double re = 0.0, im = 0.0;
        for (size_t k = 0; k < h.size(); ++k)
        {
            re += h[k] * std::cos (kTwoPi * f * (double) k / kSampleRate);
            im -= h[k] * std::sin (kTwoPi * f * (double) k / kSampleRate);
        }
        return 20.0 * std::log10 (std::sqrt (re * re + im * im) + 1.0e-300);
    };
    for (double f : { 0.0, 97.0, 947.0, 2203.0, 3000.0, 4000.0, 4400.0 })
        CHECK_MSG (gainDb (f) < -165.0, "stop-band leak at %g Hz: %g dB", f, gainDb (f));
    for (double f : { 6600.0, 8000.0, 12000.0, 20000.0, 24000.0 })
        CHECK_NEAR (gainDb (f), 0.0, 0.001);

    // the bare test signal has nothing up there
    const Signal x = testSignal (kWarmUp + kLength);
    const auto r = residualOf (Trace (x.begin(), x.end()));
    std::printf ("    residual of the bare test signal above 6 kHz: %.1f dB RMS (float quantisation)\n", r.rmsDb);
    CHECK (r.rmsDb < -140.0);
}

//======================================================================================
TEST_CASE ("minimum phase: a swept crossover leaves the sum free of discontinuities and the bands free of zipper noise")
{
    std::printf ("    residual above 6 kHz in dB (RMS re signal RMS / peak re signal peak); 2 bands, crossover 400 Hz .. 1.6 kHz\n");
    std::printf ("    slope  sweep |        static        |              this crossover              |   per-sample brute-force reference\n");
    std::printf ("                 |   sum       bands    |     sum        low band     high band    |     sum        low band     high band\n");

    for (auto slope : kAllSlopes)
    {
        const auto fixed = runCrossover (CrossoverMode::MinimumPhase, slope, 2, [] (int, double) { return 800.0; });
        const Residual staticSum = residualOf (fixed.sum);
        const double staticBands = std::max (residualOf (fixed.bands[0]).rmsDb, residualOf (fixed.bands[1]).rmsDb);

        for (double lfoHz : { 5.0, 40.0 })
        {
            const auto swept = runCrossover (CrossoverMode::MinimumPhase, slope, 2, [lfoHz] (int, double t) { return sweptFrequency (800.0, lfoHz, t); });
            const auto ideal = runReference (slope, 800.0, lfoHz);
            const Residual sum = residualOf (swept.sum), low = residualOf (swept.bands[0]), high = residualOf (swept.bands[1]);
            const Residual refSum = residualOf (ideal.sum), refLow = residualOf (ideal.bands[0]), refHigh = residualOf (ideal.bands[1]);

            std::printf ("     %2d   %2.0f Hz | %6.1f     %6.1f     | %6.1f/%6.1f %6.1f/%6.1f %6.1f/%6.1f | %6.1f/%6.1f %6.1f/%6.1f %6.1f/%6.1f\n",
                         dbPerOctave (slope), lfoHz, staticSum.rmsDb, staticBands,
                         sum.rmsDb, sum.peakDb, low.rmsDb, low.peakDb, high.rmsDb, high.peakDb,
                         refSum.rmsDb, refSum.peakDb, refLow.rmsDb, refLow.peakDb, refHigh.rmsDb, refHigh.peakDb);

            // The reference shows that a smooth sweep, even this fast, puts nothing up there: its
            // sum and high band sit on the quantisation noise of the float input (-153 dB), its
            // low band far below. So the bound is the noise floor of float outputs, measured on
            // the static crossover, plus a margin of 6 dB: no clicks in the sum ...
            CHECK (sum.rmsDb < staticSum.rmsDb + 6.0 && sum.rmsDb < -140.0);
            CHECK (sum.peakDb < -135.0);
            // ... and no zipper noise in either band.
            CHECK (low.rmsDb < staticBands + 6.0 && low.rmsDb < -140.0);
            CHECK (high.rmsDb < staticBands + 6.0 && high.rmsDb < -140.0);
            CHECK (low.peakDb < -135.0 && high.peakDb < -135.0);
            CHECK (refSum.rmsDb < -150.0 && refLow.rmsDb < -150.0 && refHigh.rmsDb < -150.0);
        }
    }
}

//======================================================================================
TEST_CASE ("minimum phase: sweeping a crossover in the middle of six bands")
{
    // Crossover 3 of 5 moves; the bands below it run through its (moving) all-pass, the bands
    // above through its (moving) high-pass. The sum must stay as clean as with two bands.
    std::printf ("    6 bands, crossover 3 swept 400 Hz .. 1.6 kHz at 40 Hz: residual above 6 kHz, dB RMS, sum / worst band (static: sum / worst band)\n");
    for (auto slope : kAllSlopes)
    {
        const auto hz = [] (int j, double t, bool moving) {
            const double fixedHz[] = { 60.0, 180.0, 800.0, 4500.0, 11000.0 };
            return j == 2 && moving ? sweptFrequency (800.0, 40.0, t) : fixedHz[j];
        };
        const auto fixed = runCrossover (CrossoverMode::MinimumPhase, slope, 6, [&] (int j, double t) { return hz (j, t, false); });
        const auto swept = runCrossover (CrossoverMode::MinimumPhase, slope, 6, [&] (int j, double t) { return hz (j, t, true); });

        double worstBand = -300.0, worstStaticBand = -300.0;
        for (int b = 0; b < 6; ++b)
        {
            worstBand = std::max (worstBand, residualOf (swept.bands[(size_t) b]).rmsDb);
            worstStaticBand = std::max (worstStaticBand, residualOf (fixed.bands[(size_t) b]).rmsDb);
        }
        const Residual sum = residualOf (swept.sum);
        std::printf ("     %2d dB/oct: %6.1f / %6.1f   (%6.1f / %6.1f)\n", dbPerOctave (slope), sum.rmsDb, worstBand, residualOf (fixed.sum).rmsDb, worstStaticBand);
        // The static bands 5 and 6 legitimately carry what little the partials have up there
        // (through the fixed 4.5 kHz and 11 kHz high-passes), hence the comparison with static.
        CHECK (sum.rmsDb < residualOf (fixed.sum).rmsDb + 6.0 && sum.rmsDb < -140.0);
        CHECK (worstBand < worstStaticBand + 6.0 && worstBand < -140.0);
    }
}

//======================================================================================
TEST_CASE ("minimum phase: a step in frequency glides (no click) and arrives exactly")
{
    // Jump the crossover by two octaves in one go, three times; then compare with an instance
    // that has been at the final frequency all along. The filters are stable and get the same
    // input, so once the glide is over the two must converge to the same output.
    for (auto slope : kAllSlopes)
    {
        const auto stepped = runCrossover (CrossoverMode::MinimumPhase, slope, 2, [] (int, double t) {
            return t < 30000.0 ? 400.0 : (t < 50000.0 ? 1600.0 : (t < 70000.0 ? 400.0 : 1600.0));
        });
        const auto fixed = runCrossover (CrossoverMode::MinimumPhase, slope, 2, [] (int, double) { return 1600.0; });

        const Residual sum = residualOf (stepped.sum), low = residualOf (stepped.bands[0]), high = residualOf (stepped.bands[1]);
        double worstDifference = 0.0;
        for (int b = 0; b < 2; ++b)
            for (int i = kWarmUp + kLength - 4800; i < kWarmUp + kLength; ++i)
                worstDifference = std::max (worstDifference, std::abs (stepped.bands[(size_t) b][(size_t) i] - fixed.bands[(size_t) b][(size_t) i]));

        std::printf ("    %2d dB/oct: three 2-octave jumps: peak residual above 6 kHz: sum %6.1f, low %6.1f, high %6.1f dB re signal peak; "
                     "difference to a static crossover 0.9 s after the last jump: %.1e\n",
                     dbPerOctave (slope), sum.peakDb, low.peakDb, high.peakDb, worstDifference);
        // A step of the size of the signal would leave a peak around -10 dB; a glide through two
        // octaves within a few milliseconds legitimately reaches about -110 dB.
        CHECK (sum.peakDb < -100.0);
        CHECK (low.peakDb < -100.0);
        CHECK (high.peakDb < -100.0);
        CHECK (worstDifference < 1.0e-6);
    }
}

//======================================================================================
TEST_CASE ("linear phase: a swept crossover never clicks")
{
    std::printf ("    residual above 6 kHz in dB (RMS re signal RMS / peak re signal peak); 2 bands, crossover 400 Hz .. 1.6 kHz\n");
    std::printf ("    slope  sweep |  static bands |    low band       high band\n");
    for (auto slope : kAllSlopes)
    {
        const auto fixed = runCrossover (CrossoverMode::LinearPhase, slope, 2, [] (int, double) { return 800.0; });
        const double staticBands = std::max (residualOf (fixed.bands[0]).rmsDb, residualOf (fixed.bands[1]).rmsDb);

        for (double lfoHz : { 5.0, 40.0 })
        {
            const auto swept = runCrossover (CrossoverMode::LinearPhase, slope, 2, [lfoHz] (int, double t) { return sweptFrequency (800.0, lfoHz, t); });
            const Residual low = residualOf (swept.bands[0]), high = residualOf (swept.bands[1]);
            std::printf ("     %2d   %2.0f Hz |    %6.1f     |  %6.1f/%6.1f    %6.1f/%6.1f\n", dbPerOctave (slope), lfoHz, staticBands, low.rmsDb, low.peakDb, high.rmsDb, high.peakDb);

            // Successive filter designs are blended with a spline: no steps, no corners. A step
            // of the size of the signal would leave a peak residual around -10 dB; a linear
            // cross-fade from design to design measures about -85 dB RMS at 40 Hz.
            const double limit = lfoHz < 10.0 ? -135.0 : -110.0;
            CHECK (low.rmsDb < limit && high.rmsDb < limit);
            CHECK (low.peakDb < limit + 10.0 && high.peakDb < limit + 10.0);
        }
    }
}

//======================================================================================
TEST_CASE ("linear phase: after a move the filter is exactly the one designed for the target")
{
    // The convolution has no memory beyond its input history, so once the last cross-fade is
    // over the output must equal that of a crossover which was at the target all along. (Both
    // runs on one instance: two instances may differ in the last bit, because the vDSP FFT
    // rounds differently depending on where its buffers are allocated.)
    Crossover xover;
    xover.prepare (kSampleRate, kControlPeriod, 1);

    for (auto slope : { CrossoverSlope::dB12, CrossoverSlope::dB48 })
    {
        const auto moved = runCrossover (xover, CrossoverMode::LinearPhase, slope, 3, [] (int j, double t) {
            if (j == 1)
                return 5000.0;
            return t < 40000.0 ? sweptFrequency (800.0, 40.0, t) : 1234.5;
        });
        const auto fixed = runCrossover (xover, CrossoverMode::LinearPhase, slope, 3, [] (int j, double) { return j == 1 ? 5000.0 : 1234.5; });

        // The 2 ms smoother needs at most 50 control ticks of 32 samples to come within its snap
        // distance of the target; the last design then starts at the next hop boundary, takes one
        // hop, and is alone in the blend three hops later.
        const int settled = 40000 + 50 * 32 + 5 * 128;
        double worst = 0.0;
        for (int b = 0; b < 3; ++b)
            for (int i = settled; i < kWarmUp + kLength; ++i)
                worst = std::max (worst, std::abs (moved.bands[(size_t) b][(size_t) i] - fixed.bands[(size_t) b][(size_t) i]));
        std::printf ("    %2d dB/oct: worst difference to a static crossover from %.1f ms after the move: %.1e\n", dbPerOctave (slope), (settled - 40000) / 48.0, worst);
        CHECK (worst == 0.0);
    }
}

TFW_MAIN()
