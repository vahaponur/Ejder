// Block-size independence: however the stream is chopped into process() calls, every style must
// produce the same output as for one big block, to within -100 dB - with a fixed drive, with a
// drive that ramps, and with a feedback input.

#include "tfw.h"

#include "ejder/Styles.h"

#include <cstdint>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kRate = 96000.0, kBaseRate = 48000.0;
constexpr int kLength = 40000;

struct Random
{
    uint32_t state;

    explicit Random (uint32_t seed) : state (seed * 2654435761u + 12345u) {}

    uint32_t nextInt() noexcept
    {
        state = state * 1664525u + 1013904223u;
        return state >> 8;
    }

    float next() noexcept { return (float) (int32_t) (nextInt() << 8) / 2147483648.0f; }
};

struct Stereo
{
    std::vector<float> left, right;
};

/** A busy test signal: two tones and noise, different in the two channels, peaks near 0.7. */
Stereo makeSignal (uint32_t seed, float level)
{
    Stereo s { std::vector<float> ((size_t) kLength), std::vector<float> ((size_t) kLength) };
    Random rng (seed);
    for (int i = 0; i < kLength; ++i)
    {
        const double t = (double) i / kRate;
        // The level swells and falls so that envelope followers, gates and bias shifts keep moving.
        const double swell = 0.35 + 0.65 * std::abs (std::sin (kTwoPi * 3.1 * t));
        s.left[(size_t) i] = level * (float) (swell * (0.45 * std::sin (kTwoPi * 220.0 * t) + 0.15 * std::sin (kTwoPi * 3170.0 * t)) + 0.12 * rng.next());
        s.right[(size_t) i] = level * (float) (swell * (0.40 * std::sin (kTwoPi * 97.0 * t + 1.0) + 0.20 * std::sin (kTwoPi * 5230.0 * t)) + 0.12 * rng.next());
    }
    return s;
}

/** Block sizes that add up to kLength. */
std::vector<int> chop (const char* scheme, uint32_t seed)
{
    std::vector<int> sizes;
    Random rng (seed);
    int remaining = kLength;
    const std::string name (scheme);
    while (remaining > 0)
    {
        int n = 1;
        if (name == "single samples")            n = 1;
        else if (name == "random 1..64")         n = 1 + (int) (rng.nextInt() % 64);
        else if (name == "random 1..8192")       n = 1 + (int) (rng.nextInt() % 8192);
        else if (name == "mostly tiny, some huge") n = (rng.nextInt() % 8 == 0) ? 1 + (int) (rng.nextInt() % 8192) : 1 + (int) (rng.nextInt() % 5);
        else                                     n = std::atoi (scheme);
        n = std::min (n, remaining);
        sizes.push_back (n);
        remaining -= n;
    }
    return sizes;
}

int totalFaults = 0; // chunks dropped by the processor's safety net, over all runs: must stay 0

/** Processes the signal in the given blocks. The drive moves linearly from driveStart to driveEnd
    over the whole stream; every call gets the two values at its own boundaries - rounded to float
    for process(), in double precision for processPrecise(). */
Stereo run (Style style, const Stereo& input, const Stereo* feedback, float driveStart, float driveEnd, const std::vector<int>& blockSizes,
            bool precise = false)
{
    StyleProcessor p;
    p.prepare (kRate, kBaseRate, 512, 2);
    p.setStyle (style);

    Stereo out = input;
    auto driveAt = [&] (int position)
    {
        return (double) driveStart + ((double) driveEnd - (double) driveStart) * (double) position / (double) kLength;
    };

    int position = 0;
    for (int n : blockSizes)
    {
        float* io[2] = { out.left.data() + position, out.right.data() + position };
        const float* fb[2] = { nullptr, nullptr };
        if (feedback != nullptr)
        {
            fb[0] = feedback->left.data() + position;
            fb[1] = feedback->right.data() + position;
        }
        if (precise)
            p.processPrecise (io, 2, n, driveAt (position), driveAt (position + n), feedback != nullptr ? fb : nullptr);
        else
            p.process (io, 2, n, (float) driveAt (position), (float) driveAt (position + n), feedback != nullptr ? fb : nullptr);
        position += n;
    }
    totalFaults += p.getFaultCount();
    return out;
}

/** Largest difference between two outputs relative to the reference's peak, in dB. */
double differenceDb (const Stereo& reference, const Stereo& other)
{
    double peak = 0.0, difference = 0.0;
    for (size_t i = 0; i < reference.left.size(); ++i)
    {
        peak = std::max ({ peak, (double) std::abs (reference.left[i]), (double) std::abs (reference.right[i]) });
        difference = std::max ({ difference, (double) std::abs (reference.left[i] - other.left[i]), (double) std::abs (reference.right[i] - other.right[i]) });
    }
    return gainToDb (difference / std::max (peak, 1.0e-12), -300.0);
}

const char* const kSchemes[] = { "single samples", "random 1..64", "random 1..8192", "mostly tiny, some huge", "255", "256", "257", "480", "4096" };

struct Case
{
    const char* name;
    float driveStart, driveEnd;
    bool withFeedback;
};

const Case kCases[] = {
    { "fixed drive", 0.65f, 0.65f, false },
    { "fixed drive, feedback", 0.4f, 0.4f, true },
    { "drive rising", 0.05f, 0.95f, false },
    { "drive falling, feedback", 1.0f, 0.0f, true },
};

/** Worst difference to one big block over all ways of chopping, in dB relative to the output peak. */
double worstDifference (Style style, const Case& c, const Stereo& input, const Stereo& feedback, bool precise, const char** worstScheme = nullptr)
{
    const Stereo* fb = c.withFeedback ? &feedback : nullptr;
    const auto reference = run (style, input, fb, c.driveStart, c.driveEnd, { kLength }, precise);

    double worst = -300.0;
    uint32_t seed = 100;
    for (const char* scheme : kSchemes)
    {
        const double d = differenceDb (reference, run (style, input, fb, c.driveStart, c.driveEnd, chop (scheme, ++seed), precise));
        if (d > worst)
        {
            worst = d;
            if (worstScheme != nullptr)
                *worstScheme = scheme;
        }
    }
    return worst;
}
} // namespace

TEST_CASE ("output does not depend on the block size")
{
    const auto input = makeSignal (1, 1.0f);
    const auto feedback = makeSignal (2, 0.6f);

    std::printf ("    worst difference to one big block over %d ways of chopping, in dB relative to the output peak\n", (int) std::size (kSchemes));
    std::printf ("    %-13s", "");
    for (const auto& c : kCases)
        std::printf (" %24s", c.name);
    std::printf ("\n");

    for (int s = 0; s < kNumStyles; ++s)
    {
        std::printf ("    %-13s", kStyleInfo[s].name);
        for (const auto& c : kCases)
        {
            const char* worstScheme = "";
            const double worst = worstDifference ((Style) s, c, input, feedback, false, &worstScheme);
            std::printf (" %24.1f", worst);

            // The one exception: Decimate integrates its hold clock from the drive, so the rounding
            // of a moving drive to float at every block boundary shifts its clock, by an amount that
            // grows with the block length (see processPrecise() in Styles.h, and the next test).
            const bool floatLimited = (Style) s == Style::Decimate && c.driveStart != c.driveEnd;
            CHECK_MSG (worst <= (floatLimited ? -40.0 : -100.0), "%s, %s: %.1f dB with blocks \"%s\"", kStyleInfo[s].name, c.name, worst, worstScheme);
        }
        std::printf ("\n");
    }
    CHECK_MSG (totalFaults == 0, "a style produced non-finite values (%d chunks dropped)", totalFaults);
}

TEST_CASE ("with the drive ramp in double precision every style is independent of the block size")
{
    const auto input = makeSignal (1, 1.0f);
    const auto feedback = makeSignal (2, 0.6f);

    std::printf ("    processPrecise(): worst difference to one big block, dB relative to the output peak\n");
    for (int s = 0; s < kNumStyles; ++s)
    {
        std::printf ("    %-13s", kStyleInfo[s].name);
        for (const auto& c : kCases)
        {
            if (c.driveStart == c.driveEnd)
                continue; // a fixed drive is covered above: the two entry points are the same code
            const char* worstScheme = "";
            const double worst = worstDifference ((Style) s, c, input, feedback, true, &worstScheme);
            std::printf (" %24.1f", worst);
            CHECK_MSG (worst <= -100.0, "%s, %s: %.1f dB with blocks \"%s\"", kStyleInfo[s].name, c.name, worst, worstScheme);
        }
        std::printf ("\n");
    }
    CHECK_MSG (totalFaults == 0, "a style produced non-finite values (%d chunks dropped)", totalFaults);
}

TEST_CASE ("mono processing equals the left channel of stereo processing")
{
    const auto input = makeSignal (3, 1.0f);
    for (int s = 0; s < kNumStyles; ++s)
    {
        const auto stereo = run ((Style) s, input, nullptr, 0.2f, 0.8f, { kLength });

        StyleProcessor p;
        p.prepare (kRate, kBaseRate, 512, 1);
        p.setStyle ((Style) s);
        auto mono = input.left;
        float* io = mono.data();
        p.process (&io, 1, kLength, 0.2f, 0.8f);

        // Worn Tape shares its level wobble between the channels, so its left channel is the same
        // either way too.
        double worst = 0.0;
        for (size_t i = 0; i < mono.size(); ++i)
            worst = std::max (worst, (double) std::abs (mono[i] - stereo.left[i]));
        CHECK_MSG (worst == 0.0, "%s: mono differs from the left channel of stereo by %.3g", kStyleInfo[s].name, worst);
    }
}

TFW_MAIN()
