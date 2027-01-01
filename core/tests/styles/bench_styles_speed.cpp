// Cost of every style in nanoseconds per sample per channel.
//
// Stereo, 512-sample blocks, processing rate 96 kHz (base 48 kHz), pink-ish noise at -18 dBFS RMS.
// Three cases per style: a fixed drive of 0.7, a drive that ramps inside every block (which makes
// the per-sample control vectors work), and a fixed drive with a feedback input. Each figure is the
// best of several runs. Budgets (Release build): 12 ns for Clip / Fold / Digital,
// 25 ns for Tube / Tape / Iron / Enhance / Broken, 45 ns for Amp.

#include "ejder/Styles.h"

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace ejder;

namespace
{
constexpr int kBlock = 512;
constexpr int kNumBlocks = 512; // 2.7 seconds of audio per run
constexpr int kRuns = 7;

double budgetFor (const char* category)
{
    if (std::strcmp (category, "Amp") == 0)
        return 45.0;
    if (std::strcmp (category, "Clip") == 0 || std::strcmp (category, "Fold") == 0 || std::strcmp (category, "Digital") == 0)
        return 12.0;
    return 25.0;
}

/** White noise through a one-pole low-pass: a spectrum that falls like music, at -18 dBFS RMS. */
std::vector<float> makeNoise (uint32_t seed)
{
    std::vector<float> x ((size_t) kBlock * kNumBlocks);
    double lp = 0.0, sumSquares = 0.0;
    for (auto& v : x)
    {
        seed = seed * 1664525u + 1013904223u;
        const double white = (double) (int32_t) seed / 2147483648.0;
        lp += 0.05 * (white - lp);
        v = (float) (lp + 0.1 * white);
        sumSquares += (double) v * v;
    }
    const float scale = (float) (dbToGain (-18.0) / std::sqrt (sumSquares / (double) x.size()));
    for (auto& v : x)
        v *= scale;
    return x;
}

enum class Case
{
    FixedDrive,
    RampedDrive,
    Feedback
};

double measure (Style style, Case which, const std::vector<float>& left, const std::vector<float>& right)
{
    StyleProcessor p;
    p.prepare (96000.0, 48000.0, kBlock, 2);
    p.setStyle (style);

    std::vector<float> l (left.size()), r (right.size()), fbL (left.size()), fbR (right.size());
    for (size_t i = 0; i < left.size(); ++i)
    {
        fbL[i] = 0.3f * right[i];
        fbR[i] = 0.3f * left[i];
    }

    double best = 1.0e30;
    for (int run = 0; run < kRuns; ++run)
    {
        l = left;
        r = right;
        const auto start = std::chrono::steady_clock::now();
        for (int b = 0; b < kNumBlocks; ++b)
        {
            float* io[2] = { l.data() + (size_t) b * kBlock, r.data() + (size_t) b * kBlock };
            const float* fb[2] = { fbL.data() + (size_t) b * kBlock, fbR.data() + (size_t) b * kBlock };
            if (which == Case::RampedDrive)
                p.process (io, 2, kBlock, (b & 1) ? 0.9f : 0.3f, (b & 1) ? 0.3f : 0.9f);
            else
                p.process (io, 2, kBlock, 0.7f, 0.7f, which == Case::Feedback ? fb : nullptr);
        }
        const std::chrono::duration<double, std::nano> elapsed = std::chrono::steady_clock::now() - start;
        best = std::min (best, elapsed.count() / ((double) kBlock * kNumBlocks * 2.0));
    }
    return best;
}
} // namespace

int main()
{
    const auto left = makeNoise (1), right = makeNoise (2);
    std::printf ("ns per sample per channel (stereo, %d-sample blocks, 96 kHz, best of %d runs)\n", kBlock, kRuns);
    std::printf ("%-13s %-8s %8s %8s %8s %8s\n", "style", "category", "fixed", "ramped", "feedback", "budget");

    bool allWithinBudget = true;
    for (int s = 0; s < kNumStyles; ++s)
    {
        const double budget = budgetFor (kStyleInfo[s].category);
        const double fixed = measure ((Style) s, Case::FixedDrive, left, right);
        const double ramped = measure ((Style) s, Case::RampedDrive, left, right);
        const double feedback = measure ((Style) s, Case::Feedback, left, right);
        const bool ok = std::max (fixed, std::max (ramped, feedback)) <= budget;
        allWithinBudget = allWithinBudget && ok;
        std::printf ("%-13s %-8s %8.2f %8.2f %8.2f %8.0f %s\n", kStyleInfo[s].name, kStyleInfo[s].category, fixed, ramped, feedback, budget, ok ? "" : "  OVER BUDGET");
    }
    std::printf ("%s\n", allWithinBudget ? "all styles within budget" : "SOME STYLES ARE OVER BUDGET");
    return 0;
}
