// What the oversampler does to signals, measured at 44.1 kHz with sines that sit exactly on
// FFT bins (so the steady state is exactly periodic and every component can be read off its
// own bin without leakage):
//
//   - images left by upsample(), for inputs across the audible band,
//   - alias products of downsample(), for sines at every bin of the oversampled spectrum,
//   - gain and null of the up + down round trip against the input delayed by latencyFor().
//
// Targets (ARCHITECTURE.md 4.3): pass-band flat within +-0.05 dB up to 20 kHz, images and alias
// products at least 90 dB down, round trip of a band-limited signal equal to the delayed input
// (residual below -80 dB). The "design" bounds are what this filter set actually achieves and
// guard against regressions.

#include "tfw.h"

#include "ejder/FFT.h"
#include "ejder/Oversampler.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <random>
#include <vector>

using ejder::Oversampler;

namespace
{
constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kSampleRate = 44100.0;
constexpr double kAudibleLimit = 20000.0;

constexpr double kSpecStopDb = -90.0;
constexpr double kDesignStopDb = -108.0; // stage 1 is the weakest link: -108.9 dB

double toDb (double gain) { return 20.0 * std::log10 (std::max (gain, 1.0e-300)); }

int orderOf (int size)
{
    int order = 0;
    while ((1 << order) < size)
        ++order;
    return order;
}

/** One period of a sine with `period` samples: sineTable[(bin * n) % period] is a sine on `bin`. */
std::vector<double> makeSineTable (int period)
{
    std::vector<double> table ((size_t) period);
    for (int i = 0; i < period; ++i)
        table[(size_t) i] = std::sin (kTwoPi * (double) i / (double) period + 0.3);
    return table;
}

/** Complex spectrum of a block whose length is a power of two (unnormalised, bins 0 .. N/2). */
std::vector<std::complex<double>> spectrumOf (ejder::FFTd& fft, const float* block)
{
    std::vector<double> time ((size_t) fft.size());
    for (int i = 0; i < fft.size(); ++i)
        time[(size_t) i] = (double) block[i];
    std::vector<std::complex<double>> spec ((size_t) fft.numBins());
    fft.forward (time.data(), spec.data());
    return spec;
}

/** Feeds a signal through upsample() in uneven blocks. */
void upsampleAll (Oversampler& os, const std::vector<float>& in, std::vector<float>& high)
{
    const int factor = os.getFactor();
    const int blocks[] = { 64, 1, 200, 31, 512, 7 };
    int pos = 0, b = 0;
    while (pos < (int) in.size())
    {
        const int len = std::min ((int) in.size() - pos, blocks[b++ % 6]);
        os.upsample (in.data() + pos, high.data() + (size_t) pos * (size_t) factor, len);
        pos += len;
    }
}

void downsampleAll (Oversampler& os, const std::vector<float>& high, std::vector<float>& out)
{
    const int factor = os.getFactor();
    const int blocks[] = { 64, 1, 200, 31, 512, 7 };
    int pos = 0, b = 0;
    while (pos < (int) out.size())
    {
        const int len = std::min ((int) out.size() - pos, blocks[b++ % 6]);
        os.downsample (high.data() + (size_t) pos * (size_t) factor, out.data() + pos, len);
        pos += len;
    }
}
} // namespace

//======================================================================================
TEST_CASE ("upsample: level preserved, images at least 90 dB down for inputs up to 20 kHz")
{
    // A sine on every bin of the audible band (21.5 Hz apart); for each one the whole
    // oversampled spectrum is searched for anything that is not the sine itself.
    const int period = 2048, warmUp = 512; // base-rate samples
    const int lastAudibleBin = (int) std::floor (kAudibleLimit / kSampleRate * period);
    const std::vector<double> sine = makeSineTable (period);

    std::printf ("    factor   level error (dB)   worst image (dB)   at input (Hz)   image at (Hz)\n");
    for (int factor : { 2, 4, 8 })
    {
        Oversampler os;
        os.prepare (factor, 512);
        os.setFactor (factor);
        ejder::FFTd fft (orderOf (period * factor));
        std::vector<float> in ((size_t) (warmUp + period)), high ((size_t) (warmUp + period) * (size_t) factor);

        double worstLevelDb = 0.0, worstImageDb = -400.0, worstAtHz = 0.0, worstImageHz = 0.0;
        for (int bin = 1; bin <= lastAudibleBin; ++bin)
        {
            for (int n = 0; n < warmUp + period; ++n)
                in[(size_t) n] = (float) sine[(size_t) ((long long) bin * n % period)];
            os.reset();
            upsampleAll (os, in, high);

            const auto spec = spectrumOf (fft, high.data() + (size_t) warmUp * (size_t) factor);
            const double fullScale = 0.5 * (double) fft.size();
            const double levelDb = toDb (std::abs (spec[(size_t) bin]) / fullScale);
            worstLevelDb = std::abs (levelDb) > std::abs (worstLevelDb) ? levelDb : worstLevelDb;

            // Everything else in the spectrum is an image (at m * 44.1 kHz +- f) or rounding noise.
            int largestOther = bin == 1 ? 2 : 1;
            for (int k = 1; k < fft.size() / 2; ++k)
                if (k != bin && std::norm (spec[(size_t) k]) > std::norm (spec[(size_t) largestOther]))
                    largestOther = k;
            const double imageDb = toDb (std::abs (spec[(size_t) largestOther]) / std::abs (spec[(size_t) bin]));
            if (imageDb > worstImageDb)
            {
                worstImageDb = imageDb;
                worstAtHz = bin * kSampleRate / period;
                worstImageHz = largestOther * kSampleRate / period;
            }
        }
        std::printf ("    %dx       %+.6f          %8.2f           %8.1f        %9.1f\n", factor, worstLevelDb,
                     worstImageDb, worstAtHz, worstImageHz);
        CHECK_MSG (std::abs (worstLevelDb) <= 0.001, "%dx: level changes by %.6f dB", factor, worstLevelDb);
        CHECK_MSG (worstImageDb <= kSpecStopDb, "%dx: image at %.2f dB", factor, worstImageDb);
        CHECK_MSG (worstImageDb <= kDesignStopDb, "%dx: image at %.2f dB, design is -108.9 dB", factor, worstImageDb);
    }
}

//======================================================================================
TEST_CASE ("downsample: sines at every bin of the oversampled spectrum; aliases into 0 .. 20 kHz at least 90 dB down")
{
    const int period = 2048, warmUp = 512; // base-rate samples
    const int lastAudibleBin = (int) std::floor (kAudibleLimit / kSampleRate * period);
    ejder::FFTd fft (orderOf (period));

    std::printf ("    factor   pass-band error (dB)   worst alias into 0..20 kHz (dB)   from (Hz)    lands at (Hz)   worst alias above 20 kHz (dB)\n");
    for (int factor : { 2, 4, 8 })
    {
        Oversampler os;
        os.prepare (factor, 512);
        os.setFactor (factor);
        const int highPeriod = period * factor;
        const std::vector<double> sine = makeSineTable (highPeriod);
        std::vector<float> high ((size_t) (warmUp + period) * (size_t) factor), out ((size_t) (warmUp + period));

        double worstPassDb = 0.0, worstAliasDb = -400.0, worstFromHz = 0.0, worstLandsHz = 0.0, worstInaudibleAliasDb = -400.0;
        int numAliasBins = 0;
        for (int bin = 1; bin < highPeriod / 2; ++bin)
        {
            // Where a sine on this bin of the high-rate spectrum ends up at the base rate.
            int folded = bin % period;
            if (folded > period / 2)
                folded = period - folded;
            if (folded == 0 || folded == period / 2)
                continue; // lands on DC or Nyquist, where the amplitude read-out depends on the phase

            for (int n = 0; n < (int) high.size(); ++n)
                high[(size_t) n] = (float) sine[(size_t) ((long long) bin * n % highPeriod)];
            os.reset();
            downsampleAll (os, high, out);

            const auto spec = spectrumOf (fft, out.data() + warmUp);
            const double db = toDb (std::abs (spec[(size_t) folded]) / (0.5 * (double) period));

            if (bin <= lastAudibleBin)
                worstPassDb = std::abs (db) > std::abs (worstPassDb) ? db : worstPassDb;
            else if (bin > period / 2 && folded <= lastAudibleBin)
            {
                ++numAliasBins;
                if (db > worstAliasDb)
                {
                    worstAliasDb = db;
                    worstFromHz = bin * kSampleRate / period;
                    worstLandsHz = folded * kSampleRate / period;
                }
            }
            else if (bin > period / 2)
                worstInaudibleAliasDb = std::max (worstInaudibleAliasDb, db);
        }
        std::printf ("    %dx       %+.6f              %8.2f  (%5d sines)         %9.1f    %8.1f        %8.2f\n", factor, worstPassDb,
                     worstAliasDb, numAliasBins, worstFromHz, worstLandsHz, worstInaudibleAliasDb);
        CHECK_MSG (std::abs (worstPassDb) <= 0.025, "%dx: pass-band error %.6f dB", factor, worstPassDb);
        CHECK_MSG (std::abs (worstPassDb) <= 0.0005, "%dx: pass-band error %.6f dB, design is 0.00004 dB", factor, worstPassDb);
        CHECK_MSG (worstAliasDb <= kSpecStopDb, "%dx: alias at %.2f dB", factor, worstAliasDb);
        CHECK_MSG (worstAliasDb <= kDesignStopDb, "%dx: alias at %.2f dB, design is -108.9 dB", factor, worstAliasDb);
        // Every sine above the base Nyquist frequency that folds into the audible band was tried.
        CHECK (numAliasBins == (factor - 1) * lastAudibleBin);
        // What folds into 20 .. 22.05 kHz passes through the transition band of stage 1: reduced,
        // but by construction not by 90 dB (a half-band filter is at -6 dB at a quarter of its rate).
        CHECK (worstInaudibleAliasDb <= 0.0 && worstInaudibleAliasDb >= -12.0);
    }
}

//======================================================================================
TEST_CASE ("round trip: flat within 0.05 dB and equal to the delayed input within -80 dB, every bin up to 20 kHz")
{
    const int period = 4096, warmUp = 1024;
    const int lastAudibleBin = (int) std::floor (kAudibleLimit / kSampleRate * period);
    const std::vector<double> sine = makeSineTable (period);
    ejder::FFTd fft (orderOf (period));

    std::printf ("    factor   latency   largest gain error (dB)   worst null (dB)   at (Hz)     gain at 21 kHz / 22 kHz (dB)\n");
    for (int factor : { 2, 4, 8 })
    {
        Oversampler os;
        os.prepare (factor, 512);
        os.setFactor (factor);
        const int latency = Oversampler::latencyFor (factor);
        std::vector<float> in ((size_t) (warmUp + period)), high (in.size() * (size_t) factor), out (in.size());

        double worstGainDb = 0.0, worstNullDb = -400.0, worstNullHz = 0.0, gain21 = 0.0, gain22 = 0.0;
        const int bin21 = (int) std::lround (21000.0 / kSampleRate * period), bin22 = (int) std::lround (22000.0 / kSampleRate * period);
        for (int bin = 1; bin <= bin22; ++bin)
        {
            if (bin > lastAudibleBin && bin != bin21 && bin != bin22)
                continue;
            for (int n = 0; n < warmUp + period; ++n)
                in[(size_t) n] = (float) sine[(size_t) ((long long) bin * n % period)];
            os.reset();
            upsampleAll (os, in, high);
            downsampleAll (os, high, out);

            // The output block against the input block that should arrive there: `latency` earlier.
            const std::complex<double> y = spectrumOf (fft, out.data() + warmUp)[(size_t) bin];
            const std::complex<double> x = spectrumOf (fft, in.data() + warmUp - latency)[(size_t) bin];
            const std::complex<double> ratio = y / x;
            const double gainDb = toDb (std::abs (ratio)), nullDb = toDb (std::abs (ratio - 1.0));

            if (bin == bin21)
                gain21 = gainDb;
            else if (bin == bin22)
                gain22 = gainDb;
            if (bin > lastAudibleBin)
                continue;
            worstGainDb = std::abs (gainDb) > std::abs (worstGainDb) ? gainDb : worstGainDb;
            if (nullDb > worstNullDb)
            {
                worstNullDb = nullDb;
                worstNullHz = bin * kSampleRate / period;
            }
        }
        std::printf ("    %dx       %3d       %+.6f                 %8.2f          %8.1f    %.3f / %.3f\n", factor, latency,
                     worstGainDb, worstNullDb, worstNullHz, gain21, gain22);
        CHECK_MSG (std::abs (worstGainDb) <= 0.05, "%dx: gain error %.6f dB", factor, worstGainDb);
        CHECK_MSG (std::abs (worstGainDb) <= 0.0005, "%dx: gain error %.6f dB, design is 0.0001 dB", factor, worstGainDb);
        CHECK_MSG (worstNullDb <= -80.0, "%dx: null only %.2f dB", factor, worstNullDb);
        CHECK_MSG (worstNullDb <= -96.0, "%dx: null %.2f dB, design is about -100 dB", factor, worstNullDb);
    }
}

//======================================================================================
TEST_CASE ("null test: band-limited noise, up then down, minus the input delayed by latencyFor")
{
    // Noise with a brick-wall at 20 kHz: random spectrum below, exact zeros above, periodic in 8192
    // samples so that it really is band-limited.
    const int period = 8192;
    const int lastAudibleBin = (int) std::floor (kAudibleLimit / kSampleRate * period);
    ejder::FFTd fft (orderOf (period));
    std::mt19937 rng (20241);
    std::uniform_real_distribution<double> phase (0.0, kTwoPi);
    std::vector<std::complex<double>> spec ((size_t) fft.numBins());
    for (int k = 1; k <= lastAudibleBin; ++k)
        spec[(size_t) k] = std::polar (1.0, phase (rng));
    std::vector<double> noise ((size_t) period);
    fft.inverse (spec.data(), noise.data());
    double peak = 0.0;
    for (double v : noise)
        peak = std::max (peak, std::abs (v));

    const int numPeriods = 3;
    std::vector<float> in ((size_t) (numPeriods * period));
    for (size_t n = 0; n < in.size(); ++n)
        in[n] = (float) (0.9 * noise[n % (size_t) period] / peak);

    std::printf ("    factor   latency   residual RMS (dB re signal RMS)   residual peak (dBFS)\n");
    for (int factor : { 2, 4, 8 })
    {
        Oversampler os;
        os.prepare (8, 256);
        os.setFactor (factor);
        std::vector<float> high (in.size() * (size_t) factor), out (in.size());
        upsampleAll (os, in, high);
        downsampleAll (os, high, out);

        const int latency = Oversampler::latencyFor (factor);
        double errorPower = 0.0, signalPower = 0.0, errorPeak = 0.0;
        for (int n = period; n < numPeriods * period; ++n)
        {
            const double reference = (double) in[(size_t) (n - latency)];
            const double error = (double) out[(size_t) n] - reference;
            errorPower += error * error;
            signalPower += reference * reference;
            errorPeak = std::max (errorPeak, std::abs (error));
        }
        const double residualDb = 10.0 * std::log10 (errorPower / signalPower);
        std::printf ("    %dx       %3d       %8.2f                          %8.2f\n", factor, latency, residualDb, toDb (errorPeak));
        CHECK_MSG (residualDb <= -80.0, "%dx: residual %.2f dB", factor, residualDb);
        CHECK_MSG (residualDb <= -100.0, "%dx: residual %.2f dB, design is about -105 dB", factor, residualDb);

        // One sample more or less of delay would not null at all: the latency figure is exact.
        for (int wrong : { latency - 1, latency + 1 })
        {
            double e = 0.0;
            for (int n = period; n < numPeriods * period; ++n)
            {
                const double d = (double) out[(size_t) n] - (double) in[(size_t) (n - wrong)];
                e += d * d;
            }
            CHECK (10.0 * std::log10 (e / signalPower) > -10.0);
        }
    }
}

//======================================================================================
TEST_CASE ("DC and impulses: unity gain in both directions, original samples pass through the up-sampler untouched")
{
    for (int factor : { 2, 4, 8 })
    {
        Oversampler os;
        os.prepare (factor, 128);
        os.setFactor (factor);

        // A constant comes out as the same constant at the high rate (the leftover ripple is the
        // image of DC at the new Nyquist frequency, 109 dB down) and after the round trip.
        const int n = 1024;
        std::vector<float> in ((size_t) n, 1.0f), high ((size_t) n * (size_t) factor), out ((size_t) n);
        upsampleAll (os, in, high);
        downsampleAll (os, high, out);
        float lo = 2.0f, hi = 0.0f;
        for (size_t i = high.size() / 2; i < high.size(); ++i)
        {
            lo = std::min (lo, high[i]);
            hi = std::max (hi, high[i]);
        }
        CHECK_MSG (lo >= 1.0f - 2.0e-5f && hi <= 1.0f + 2.0e-5f, "%dx: constant 1 becomes %.8f .. %.8f", factor, (double) lo, (double) hi);
        CHECK_NEAR (out[(size_t) n - 1], 1.0, 2.0e-5);

        // The centre taps of the half-bands are pure delays: every factor-th high-rate sample is
        // an input sample, bit for bit, delayed by the up-sampler's own delay (sum of the stage
        // delays, each (length - 1) / 2 at its high rate, in high-rate samples).
        int upDelay = 0;
        for (int stage = 1; stage <= Oversampler::numStagesFor (factor); ++stage)
            upDelay += (Oversampler::halfbandLength (stage) - 1) / 2 * (factor >> stage);

        std::mt19937 rng (7);
        std::uniform_real_distribution<float> dist (-1.0f, 1.0f);
        for (auto& v : in)
            v = dist (rng);
        os.reset();
        upsampleAll (os, in, high);
        int mismatches = 0;
        for (int i = 0; i * factor + upDelay < n * factor; ++i)
            mismatches += high[(size_t) (i * factor + upDelay)] != in[(size_t) i];
        CHECK_MSG (mismatches == 0, "%dx: %d input samples not found %d high-rate samples later", factor, mismatches, upDelay);
    }
}

//======================================================================================
TEST_CASE ("in use: a cubic waveshaper between upsample and downsample; its third harmonic is filtered out instead of aliasing")
{
    // y = x - x^3 / 3 turns A sin (wt) into (A - A^3 / 4) sin (wt) + (A^3 / 12) sin (3wt), exactly.
    // With a 9 kHz sine at 44.1 kHz the third harmonic sits at 27 kHz. Without oversampling it
    // cannot exist and folds to 44.1 - 27 = 17.1 kHz, right in the audible band. At 2x and above
    // it is a real 27 kHz component of the high-rate signal, in the stop-band of stage 1, and is
    // removed on the way down. The level of the fundamental depends on the amplitude the
    // waveshaper sees, so it also checks that upsample() preserves the level.
    //
    // What may remain at 17.1 kHz, relative to the third harmonic, with d = 3.63e-6 (-108.8 dB)
    // the stop-band ripple of stage 1: the harmonic itself leaking through the down-sampler (d),
    // and the up-sampler's image of the sine at 44.1 - 9 = 35.1 kHz (d times the sine), which
    // the cubic mixes with the sine to 2 * 9 - 35.1 = -17.1 kHz at A^2 (d A) / 4, three times d
    // relative to A^3 / 12. Together at most 4 d, or -96.8 dB: with a nonlinearity in between,
    // images count as much as aliases.
    const int period = 4096, warmUp = 1024;
    const int bin = 836, aliasBin = period - 3 * bin; // 9001 Hz, 17097 Hz
    const double amplitude = 0.9;
    const double expectedFundamental = amplitude - amplitude * amplitude * amplitude / 4.0;
    const double thirdHarmonic = amplitude * amplitude * amplitude / 12.0;
    const std::vector<double> sine = makeSineTable (period);
    ejder::FFTd fft (orderOf (period));

    std::vector<float> in ((size_t) (warmUp + period));
    for (size_t n = 0; n < in.size(); ++n)
        in[n] = (float) (amplitude * sine[(size_t) ((long long) bin * (long long) n % period)]);

    std::printf ("    factor   fundamental error (dB)   component at 17.1 kHz (dB re the third harmonic)\n");
    for (int factor : { 1, 2, 4, 8 })
    {
        Oversampler os;
        os.prepare (8, 256);
        os.setFactor (factor);
        std::vector<float> high (in.size() * (size_t) factor), out (in.size());
        upsampleAll (os, in, high);
        for (float& x : high)
            x = x - x * x * x / 3.0f;
        downsampleAll (os, high, out);

        const auto spec = spectrumOf (fft, out.data() + warmUp);
        const double fullScale = 0.5 * (double) period;
        const double fundamentalDb = toDb (std::abs (spec[(size_t) bin]) / fullScale / expectedFundamental);
        const double aliasDb = toDb (std::abs (spec[(size_t) aliasBin]) / fullScale / thirdHarmonic);
        std::printf ("    %dx       %+.6f                %8.2f\n", factor, fundamentalDb, aliasDb);

        CHECK_MSG (std::abs (fundamentalDb) <= 0.001, "%dx: fundamental off by %.6f dB", factor, fundamentalDb);
        if (factor == 1)
            CHECK_MSG (std::abs (aliasDb) <= 0.01, "1x: the alias should be the whole third harmonic, it is %.2f dB", aliasDb);
        else
            CHECK_MSG (aliasDb <= -96.5, "%dx: %.2f dB left at 17.1 kHz, the filters guarantee -96.8 dB", factor, aliasDb);
    }
}

TFW_MAIN()
