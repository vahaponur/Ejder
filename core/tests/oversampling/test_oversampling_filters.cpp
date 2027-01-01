// The oversampler's design data, checked by direct evaluation: the structure of the half-band
// kernels, their frequency responses (a plain sum over the taps in double precision), what the
// cascades built from them must therefore do, and the latency arithmetic.

#include "tfw.h"

#include "ejder/Oversampler.h"

#include <algorithm>
#include <cmath>
#include <vector>

using ejder::Oversampler;

namespace
{
constexpr double kPi = 3.14159265358979323846;

double toDb (double gain) { return 20.0 * std::log10 (std::max (gain, 1.0e-300)); }

/** Zero-phase response of a symmetric kernel at w radians per sample: sum h[n] cos ((n - centre) w). */
double zeroPhaseResponse (const std::vector<float>& h, double w)
{
    const int centre = ((int) h.size() - 1) / 2;
    double sum = 0.0;
    for (int n = 0; n < (int) h.size(); ++n)
        sum += (double) h[(size_t) n] * std::cos ((double) (n - centre) * w);
    return sum;
}

/** Pass-band edge of a stage (1 .. 3) in radians per sample at the stage's own high rate. */
double passbandEdge (int stage) { return 2.0 * kPi * Oversampler::kPassbandEdge / (double) (1 << stage); }

/** Response of the complete up + down round trip of a factor at f (a fraction of the base rate).

    An input component at f leaves the up-sampler at f and at its images f + k (k = 1 .. factor - 1,
    in units of the base rate), each weighted by the stages it has passed; the down-sampler weights
    each of them once more and folds them all back onto f. With zero-phase stage responses H_s,
    evaluated at the frequency as seen from the stage's own high rate, that is

        R (f) = sum_k  prod_s  H_s (2 pi (f + k) / 2^s)^2 .

    Below the pass-band edge only the k = 0 term (two passes through every filter) is visible; the
    others are stop-band squared. In the transition band they are not: at the base Nyquist
    frequency a half-band stage 1 is at exactly 1/2 for the component and for its image alike,
    and the round trip is 1/4 + 1/4 = 1/2, not 1/4. */
double roundTripResponse (int factor, double f)
{
    double sum = 0.0;
    for (int k = 0; k < factor; ++k)
    {
        double path = 1.0;
        for (int stage = 1; stage <= Oversampler::numStagesFor (factor); ++stage)
        {
            const double single = zeroPhaseResponse (Oversampler::halfbandKernel (stage), 2.0 * kPi * (f + k) / (double) (1 << stage));
            path *= single * single;
        }
        sum += path;
    }
    return sum;
}
} // namespace

TEST_CASE ("kernels are true half-band filters: symmetric, centre tap 1/2, every second tap zero")
{
    const int expectedLength[] = { 143, 23, 15 };
    for (int stage = 1; stage <= Oversampler::kNumStages; ++stage)
    {
        const std::vector<float> h = Oversampler::halfbandKernel (stage);
        CHECK ((int) h.size() == expectedLength[stage - 1]);
        CHECK ((int) h.size() == Oversampler::halfbandLength (stage));
        CHECK (h.size() % 4 == 3); // 4K - 1: the centre sits on an odd index

        const int centre = ((int) h.size() - 1) / 2;
        CHECK (h[(size_t) centre] == 0.5f);
        int asymmetric = 0, nonZeroOnEvenOffsets = 0;
        for (int d = 1; d <= centre; ++d)
        {
            asymmetric += h[(size_t) (centre + d)] != h[(size_t) (centre - d)];
            if (d % 2 == 0)
                nonZeroOnEvenOffsets += h[(size_t) (centre + d)] != 0.0f;
            else
                CHECK (h[(size_t) (centre + d)] != 0.0f);
        }
        CHECK (asymmetric == 0);
        CHECK (nonZeroOnEvenOffsets == 0);

        // Consequences of that structure: H(w) + H(pi - w) = 1 at every frequency, and exactly
        // 1/2 (-6.02 dB) at a quarter of the sampling rate, which is the Nyquist frequency of
        // the stage's low rate.
        for (double w : { 0.0, 0.3, 1.0, 1.5, 2.2, 3.0 })
            CHECK_NEAR (zeroPhaseResponse (h, w) + zeroPhaseResponse (h, kPi - w), 1.0, 1.0e-12);
        CHECK_NEAR (zeroPhaseResponse (h, 0.5 * kPi), 0.5, 1.0e-12);

        // Unity gain at DC up to the pass-band ripple.
        CHECK_NEAR (zeroPhaseResponse (h, 0.0), 1.0, 5.0e-6);
    }
    CHECK (Oversampler::halfbandKernel (0).empty());
    CHECK (Oversampler::halfbandKernel (4).empty());
}

TEST_CASE ("every stage: stop-band at least 90 dB down, pass-band ripple far below 0.05 dB")
{
    // Design values: 108.90, 115.92, 130.42 dB, the best any half-band filter of these lengths
    // can do with this pass-band edge (equiripple; see bench_oversampling_design). The taps are
    // rounded to single precision, which costs less than 0.1 dB of that; the bounds below are
    // the design minus 0.15 dB, so they also show that the tables are those optimal designs.
    const double designDb[] = { 108.90, 115.92, 130.42 };

    std::printf ("    stage  taps   pass-band edge   stop-band from   stop-band peak   pass-band ripple\n");
    for (int stage = 1; stage <= Oversampler::kNumStages; ++stage)
    {
        const std::vector<float> h = Oversampler::halfbandKernel (stage);
        const double wp = passbandEdge (stage);
        double stopPeak = 0.0, passRipple = 0.0;
        const int numPoints = 20000;
        for (int i = 0; i <= numPoints; ++i)
        {
            const double w = wp * i / numPoints;
            passRipple = std::max (passRipple, std::abs (zeroPhaseResponse (h, w) - 1.0));
            stopPeak = std::max (stopPeak, std::abs (zeroPhaseResponse (h, kPi - w)));
        }
        const double highRate = 44100.0 * (double) (1 << stage);
        std::printf ("    %d      %3d    %8.1f Hz      %8.1f Hz      %8.2f dB      +-%.6f dB   (rates for a 44.1 kHz host)\n",
                     stage, (int) h.size(), wp / (2.0 * kPi) * highRate, (kPi - wp) / (2.0 * kPi) * highRate,
                     toDb (stopPeak), toDb (1.0 + passRipple));

        CHECK_MSG (toDb (stopPeak) <= -90.0, "stage %d: stop-band only %.2f dB down", stage, -toDb (stopPeak));
        CHECK_MSG (toDb (stopPeak) <= -(designDb[stage - 1] - 0.15), "stage %d: stop-band %.2f dB, design is %.2f dB",
                   stage, -toDb (stopPeak), designDb[stage - 1]);
        CHECK_MSG (toDb (1.0 + passRipple) <= 0.0001, "stage %d: pass-band ripple %.6f dB", stage, toDb (1.0 + passRipple));

        // The stop-band starts exactly where frequencies begin to fold below the pass-band edge:
        // for stage 1 in a 44.1 kHz host that is 44.1 - 20 = 24.1 kHz at the 88.2 kHz rate.
        CHECK_NEAR ((kPi - wp) / (2.0 * kPi) * highRate, highRate * 0.5 - 20000.0, 1.0e-6);
    }
}

TEST_CASE ("predicted round trip at 44.1 kHz: flat within 0.05 dB up to 20 kHz for 2x, 4x and 8x")
{
    std::printf ("    factor   largest deviation 0 .. 20 kHz    at 21 kHz    at 22.05 kHz\n");
    for (int factor : { 2, 4, 8 })
    {
        double worstDb = 0.0;
        for (int i = 0; i <= 4000; ++i)
        {
            const double f = 20000.0 * i / 4000.0;
            worstDb = std::max (worstDb, std::abs (toDb (std::abs (roundTripResponse (factor, f / 44100.0)))));
        }
        std::printf ("    %dx       %.6f dB                      %7.3f dB   %7.3f dB\n", factor, worstDb,
                     toDb (std::abs (roundTripResponse (factor, 21000.0 / 44100.0))),
                     toDb (std::abs (roundTripResponse (factor, 0.5))));
        CHECK_MSG (worstDb <= 0.05, "%dx: %.6f dB", factor, worstDb);
        CHECK_MSG (worstDb <= 0.0002, "%dx: %.6f dB, expected about 0.0001 dB", factor, worstDb);

        // At the base Nyquist frequency stage 1 is at 1/2 for the component and for its image, which
        // folds back onto it: 1/4 + 1/4, -6.02 dB (the measured value: test_oversampling_audit_response).
        // The later stages are still within a thousandth of a dB of unity there.
        CHECK_NEAR (toDb (std::abs (roundTripResponse (factor, 0.5))), toDb (0.5), 0.005);
    }
}

TEST_CASE ("latency: 0 / 71 / 77 / 79 base-rate samples, an exact integer for every factor")
{
    static_assert (Oversampler::latencyFor (1) == 0 && Oversampler::latencyFor (2) == 71
                       && Oversampler::latencyFor (4) == 77 && Oversampler::latencyFor (8) == 79,
                   "latencyFor is usable in constant expressions");
    CHECK (Oversampler::latencyFor (1) == 0);
    CHECK (Oversampler::latencyFor (2) == 71);
    CHECK (Oversampler::latencyFor (4) == 77);
    CHECK (Oversampler::latencyFor (8) == 79);

    // Independent count from the kernel lengths: an up-sampling and a down-sampling pass through
    // every stage, each delaying by (length - 1) / 2 samples at that stage's high rate, plus the
    // padding, all expressed in samples at the top rate.
    for (int factor : { 2, 4, 8 })
    {
        const int stages = Oversampler::numStagesFor (factor);
        int delayAtTopRate = 0;
        for (int stage = 1; stage <= stages; ++stage)
        {
            const int stageDelay = ((int) Oversampler::halfbandKernel (stage).size() - 1) / 2;
            delayAtTopRate += 2 * stageDelay * (factor >> stage);
        }
        const int padding = Oversampler::paddingFor (factor);
        CHECK (padding >= 0 && padding < factor);
        CHECK (padding % 2 == 0);
        CHECK ((delayAtTopRate + padding) % factor == 0);
        CHECK ((delayAtTopRate + padding) / factor == Oversampler::latencyFor (factor));
        // Without the padding only 2x would come out as a whole number of base-rate samples.
        CHECK ((delayAtTopRate % factor == 0) == (factor == 2));
    }
    CHECK (Oversampler::paddingFor (1) == 0);
    CHECK (Oversampler::paddingFor (2) == 0);
    CHECK (Oversampler::paddingFor (4) == 2);
    CHECK (Oversampler::paddingFor (8) == 6);

    // Anything that is not 1, 2, 4 or 8 is rounded down to the nearest of them.
    CHECK (Oversampler::latencyFor (0) == 0);
    CHECK (Oversampler::latencyFor (-4) == 0);
    CHECK (Oversampler::latencyFor (3) == 71);
    CHECK (Oversampler::latencyFor (5) == 77);
    CHECK (Oversampler::latencyFor (7) == 77);
    CHECK (Oversampler::latencyFor (9) == 79);
    CHECK (Oversampler::latencyFor (1000) == 79);
    CHECK (Oversampler::numStagesFor (1) == 0 && Oversampler::numStagesFor (2) == 1
           && Oversampler::numStagesFor (4) == 2 && Oversampler::numStagesFor (8) == 3);

    // The instance reports the same numbers, and nothing in the API depends on the host rate:
    // a 44.1 kHz and a 192 kHz host get the same latency in samples.
    Oversampler os;
    os.prepare (8, 64);
    for (int factor : { 1, 2, 4, 8 })
    {
        os.setFactor (factor);
        CHECK (os.getFactor() == factor);
        CHECK (os.getLatencySamples() == Oversampler::latencyFor (factor));
    }
}

TFW_MAIN()
