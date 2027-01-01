// Measurement tool for the two numbers of the crossover that are not pass / fail:
//
//   Table A  How low can a linear-phase crossover go? The FIR has a fixed length (80 .. 87 ms), so
//            steep slopes at very low frequencies are truncated. For every slope and sample rate
//            the table gives the lowest crossover frequency from which on the low-pass and its
//            complement stay within 0.5 dB of their targets, wherever the target is above
//            -40 dB and above -60 dB, and the errors at a few fixed frequencies.
//
//   Table B  How far does the filter lag behind the control signal? A crossover frequency is
//            stepped by two octaves while a sine half-way sits in the low band's transition; the
//            table gives the time after which the low band's level has covered 10 / 50 / 90 % of
//            the way to its new value.
//
// The targets are computed here from the prototype formulas, independently of the crossover.

#include "ejder/Basics.h"
#include "ejder/Crossover.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdio>
#include <vector>

using namespace ejder;

namespace
{
using Signal = std::vector<float>;

const CrossoverSlope kSlopes[] = { CrossoverSlope::dB6, CrossoverSlope::dB12, CrossoverSlope::dB24, CrossoverSlope::dB48 };

double lowpassTarget (CrossoverSlope slope, double f, double fc, double sampleRate)
{
    const double w = std::tan (kPi * f / sampleRate) / std::tan (kPi * fc / sampleRate);
    return slope == CrossoverSlope::dB6 ? 1.0 / std::sqrt (1.0 + w * w) : 1.0 / (1.0 + std::pow (w, (double) (1 << (int) slope)));
}

struct ShapeError
{
    double above40 = 0.0, above60 = 0.0; // worst |dB| error where the target is above -40 / -60 dB
};

/** Low-pass of a two-band linear-phase split against its target, and the complement against its own. */
ShapeError measureShape (Crossover& xover, double sampleRate, CrossoverSlope slope, double fc)
{
    const auto layout = Crossover::linearPhaseLayout (sampleRate);
    const int numSamples = 2 * layout.latencySamples + layout.blockSize;

    Crossover::Settings s;
    s.numBands = 2;
    s.slope = slope;
    s.mode = CrossoverMode::LinearPhase;
    s.crossoverHz[0] = fc;
    xover.setSettings (s);
    xover.reset();

    Signal impulse ((size_t) numSamples, 0.0f);
    impulse[0] = 1.0f;
    std::vector<Signal> out ((size_t) kMaxBands, Signal ((size_t) numSamples, 0.0f));
    const float* in[1] = { impulse.data() };
    float* outPtr[kMaxBands];
    for (int b = 0; b < kMaxBands; ++b)
        outPtr[b] = out[(size_t) b].data();
    xover.process (in, 1, numSamples, outPtr);

    // the low band's impulse response is symmetric about the latency: h[latency +- m]
    const int centre = layout.latencySamples, half = layout.firLength / 2;
    ShapeError e;
    const int numPoints = 600; // dense: the error curves have narrow peaks next to the nulls of the truncated response
    for (int i = 0; i < numPoints; ++i)
    {
        const double f = 4.0 * std::pow (0.45 * sampleRate / 4.0, (double) i / (numPoints - 1));
        const double w = kTwoPi * f / sampleRate;
        double low = (double) out[0][(size_t) centre];
        for (int m = 1; m <= half; ++m)
            low += ((double) out[0][(size_t) (centre + m)] + (double) out[0][(size_t) (centre - m)]) * std::cos (w * m);

        const double target = lowpassTarget (slope, f, fc, sampleRate);
        const double errLow = std::abs (20.0 * std::log10 (std::abs (low) / target));
        const double errHigh = std::abs (20.0 * std::log10 (std::abs (1.0 - low) / (1.0 - target)));
        if (target > 0.01)        e.above40 = std::max (e.above40, errLow);
        if (target > 0.001)       e.above60 = std::max (e.above60, errLow);
        if (1.0 - target > 0.01)  e.above40 = std::max (e.above40, errHigh);
        if (1.0 - target > 0.001) e.above60 = std::max (e.above60, errHigh);
    }
    return e;
}

/** Level of the low band (RMS per cycle of an 800 Hz probe) while the crossover steps from
    400 Hz to 1600 Hz at stepAt; returns the times in ms after which 10 / 50 / 90 % of the change
    in level have happened. */
std::array<double, 3> stepResponseMs (CrossoverMode mode, CrossoverSlope slope)
{
    const double sampleRate = 48000.0;
    const int cycle = 60, numSamples = 96000, stepAt = 48000; // 800 Hz probe: 60 samples per cycle

    Crossover xover;
    xover.prepare (sampleRate, 32, 1);
    Crossover::Settings s;
    s.numBands = 2;
    s.slope = slope;
    s.mode = mode;
    s.crossoverHz[0] = 400.0;
    xover.setSettings (s);
    xover.reset();

    Signal probe ((size_t) numSamples), low ((size_t) numSamples), rest ((size_t) numSamples);
    for (int i = 0; i < numSamples; ++i)
        probe[(size_t) i] = (float) (0.5 * std::sin (kTwoPi * 800.0 * i / sampleRate));

    for (int pos = 0; pos < numSamples; pos += 32)
    {
        if (pos == stepAt)
        {
            s.crossoverHz[0] = 1600.0;
            xover.setSettings (s);
        }
        const float* in[1] = { probe.data() + pos };
        float* outPtr[kMaxBands] = { low.data() + pos, rest.data() + pos, rest.data() + pos, rest.data() + pos, rest.data() + pos, rest.data() + pos };
        xover.process (in, 1, 32, outPtr);
    }

    // sliding RMS over exactly one cycle of the probe, centred on each sample
    const auto levelAt = [&] (int centre) {
        double sum = 0.0;
        for (int i = centre - cycle / 2; i < centre + cycle / 2; ++i)
            sum += (double) low[(size_t) i] * low[(size_t) i];
        return std::sqrt (sum / cycle);
    };
    const double before = levelAt (stepAt - 4800), after = levelAt (numSamples - 4800);

    std::array<double, 3> result { -1.0, -1.0, -1.0 };
    const double fractions[] = { 0.1, 0.5, 0.9 };
    for (int k = 0; k < 3; ++k)
        for (int i = stepAt - 2400; i < numSamples - 4800; ++i)
            if ((levelAt (i) - before) / (after - before) >= fractions[k])
            {
                result[(size_t) k] = (i - stepAt) * 1000.0 / sampleRate;
                break;
            }
    return result;
}
} // namespace

int main()
{
    std::printf ("Table A: linear phase, two bands. Worst deviation of the low-pass and of its complement from their targets (dB)\n");
    std::printf ("         wherever the target is above -40 dB / above -60 dB.\n\n");

    for (double sampleRate : { 22050.0, 44100.0, 48000.0, 96000.0 })
    {
        const auto layout = Crossover::linearPhaseLayout (sampleRate);
        std::printf ("  %.0f Hz: %d taps (%.1f ms), latency %d samples (%.1f ms)\n", sampleRate, layout.firLength,
                     layout.firLength * 1000.0 / sampleRate, layout.latencySamples, layout.latencySamples * 1000.0 / sampleRate);
        std::printf ("    slope    | lowest fc with < 0.5 dB down to -40 dB / -60 dB |  30 Hz          50 Hz          80 Hz          100 Hz         150 Hz\n");

        Crossover xover;
        xover.prepare (sampleRate, 512, 1);
        for (auto slope : kSlopes)
        {
            // sweep downwards from 300 Hz in steps of 1/12 octave until the error exceeds 0.5 dB
            double limit40 = 0.0, limit60 = 0.0;
            bool ok40 = true, ok60 = true;
            for (double fc = 300.0; fc >= kMinCrossoverHz * 0.999; fc /= std::pow (2.0, 1.0 / 12.0))
            {
                const ShapeError e = measureShape (xover, sampleRate, slope, fc);
                ok40 = ok40 && e.above40 < 0.5;
                ok60 = ok60 && e.above60 < 0.5;
                if (ok40) limit40 = fc;
                if (ok60) limit60 = fc;
            }
            std::printf ("    %2d dB/oct |            %6.1f Hz      /      %6.1f Hz         |", 6 << (int) slope, limit40, limit60);
            for (double fc : { 30.0, 50.0, 80.0, 100.0, 150.0 })
            {
                const ShapeError e = measureShape (xover, sampleRate, slope, fc);
                std::printf (" %5.2f / %-5.2f |", e.above40, e.above60);
            }
            std::printf ("\n");
        }
        std::printf ("\n");
    }

    std::printf ("Table B: response to a two-octave step of the crossover frequency (400 Hz -> 1.6 kHz), 48 kHz.\n");
    std::printf ("         Time in ms until the level of an 800 Hz sine in the low band has covered 10 / 50 / 90 %% of its change.\n");
    std::printf ("    slope     |  minimum phase        |  linear phase\n");
    for (auto slope : kSlopes)
    {
        const auto a = stepResponseMs (CrossoverMode::MinimumPhase, slope);
        const auto b = stepResponseMs (CrossoverMode::LinearPhase, slope);
        std::printf ("    %2d dB/oct  |  %4.1f / %4.1f / %4.1f   |  %4.1f / %4.1f / %4.1f\n", 6 << (int) slope, a[0], a[1], a[2], b[0], b[1], b[2]);
    }
    return 0;
}
