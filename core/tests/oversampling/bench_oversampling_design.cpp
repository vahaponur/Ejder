// Design tool for the oversampler's half-band filters.
//
// Re-derives the three equiripple half-band low-passes from their specification (number of tap
// pairs and pass-band edge), prints their coefficient tables in the form they are embedded in
// core/src/oversampling/Oversampler.cpp, and reports how far the tables built into the library
// are from the fresh design (exit code 0 if they match).
//
//     bench_oversampling_design              the current design
//     bench_oversampling_design -v           ... and how the attenuation depends on the length
//     bench_oversampling_design 40 6 4       tables for other numbers of tap pairs per stage
//
// To change a filter: run the tool with the new numbers of pairs, paste the tables it prints
// into Oversampler.cpp and update kPairs in Oversampler.h (the latencies follow from it). The
// number of pairs must be even, because the processing kernel takes the taps four at a time.
//
// Method (Vaidyanathan & Nguyen's half-band trick). A half-band low-pass with K pairs of
// non-zero taps around a centre tap of 1/2 has the zero-phase response
//
//     H(w) = 1/2 + sum_{k=1..K} g_k cos ((2k - 1) w)  =  (1 + G(2w)) / 2,
//     G(t) = sum_{k=1..K} 2 g_k cos ((k - 1/2) t)
//
// with g_k = 2 h[centre +/- (2k - 1)]. G is an ordinary even-length linear-phase filter, which
// vanishes at t = pi by itself. Making G as close to 1 as possible on [0, 2 wp] and leaving
// the rest alone therefore gives the half-band filter with the smallest equal ripple in
// pass-band [0, wp] and stop-band [pi - wp, pi]: a one-band Chebyshev approximation, solved
// here with the Remez exchange algorithm (K + 1 alternating extrema).

#include "ejder/Oversampler.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace
{
constexpr double kPi = 3.14159265358979323846;

// Gaussian elimination with partial pivoting; a is n x n, row-major. Returns false if singular.
bool solveLinear (std::vector<double>& a, std::vector<double>& b, int n)
{
    auto at = [&a, n] (int r, int c) -> double& { return a[(size_t) (r * n + c)]; };

    for (int col = 0; col < n; ++col)
    {
        int pivot = col;
        for (int r = col + 1; r < n; ++r)
            if (std::abs (at (r, col)) > std::abs (at (pivot, col)))
                pivot = r;
        if (std::abs (at (pivot, col)) < 1.0e-300)
            return false;
        if (pivot != col)
        {
            for (int c = 0; c < n; ++c)
                std::swap (at (col, c), at (pivot, c));
            std::swap (b[(size_t) col], b[(size_t) pivot]);
        }
        for (int r = col + 1; r < n; ++r)
        {
            const double f = at (r, col) / at (col, col);
            for (int c = col; c < n; ++c)
                at (r, c) -= f * at (col, c);
            b[(size_t) r] -= f * b[(size_t) col];
        }
    }
    for (int r = n - 1; r >= 0; --r)
    {
        double s = b[(size_t) r];
        for (int c = r + 1; c < n; ++c)
            s -= at (r, c) * b[(size_t) c];
        b[(size_t) r] = s / at (r, r);
    }
    return true;
}

struct Design
{
    std::vector<double> g; // g[k - 1], k = 1 .. K, from the centre outwards
    double ripple = 0.0;   // of the half-band filter: |H - 1| in the pass-band = |H| in the stop-band
    int iterations = 0;
    bool converged = false;
};

double evalG (const std::vector<double>& g, double t)
{
    double s = 0.0;
    for (size_t k = 0; k < g.size(); ++k)
        s += 2.0 * g[k] * std::cos (((double) k + 0.5) * t);
    return s;
}

// Coefficients and levelled error for which 1 - G alternates as +d, -d, +d ... on the points t[].
bool solveOnPoints (const std::vector<double>& t, std::vector<double>& g, double& levelledError)
{
    const int n = (int) t.size(), numPairs = n - 1;
    std::vector<double> a ((size_t) (n * n)), b ((size_t) n, 1.0);
    for (int i = 0; i < n; ++i)
    {
        for (int k = 0; k < numPairs; ++k)
            a[(size_t) (i * n + k)] = 2.0 * std::cos ((k + 0.5) * t[(size_t) i]);
        a[(size_t) (i * n + numPairs)] = (i & 1) ? -1.0 : 1.0;
    }
    if (! solveLinear (a, b, n))
        return false;
    g.assign (b.begin(), b.begin() + numPairs);
    levelledError = b[(size_t) numPairs];
    return true;
}

/** Equiripple half-band low-pass with numPairs pairs of non-zero taps and the pass-band edge at
    passbandEdge cycles per sample (below 0.25). */
Design designHalfband (int numPairs, double passbandEdge)
{
    Design d;
    const double bandEnd = 4.0 * kPi * passbandEdge; // G has to be 1 on [0, bandEnd]
    const int numGrid = std::max (4001, 256 * numPairs + 1);
    const double step = bandEnd / (numGrid - 1);
    const int n = numPairs + 1;

    std::vector<int> ext ((size_t) n);
    for (int i = 0; i < n; ++i)
        ext[(size_t) i] = (int) std::lround ((double) (numGrid - 1) * i / numPairs);

    std::vector<double> err ((size_t) numGrid), t ((size_t) n);
    double levelled = 0.0;
    bool stable = false;
    for (int iter = 0; iter < 100 && ! stable; ++iter)
    {
        for (int i = 0; i < n; ++i)
            t[(size_t) i] = step * ext[(size_t) i];
        if (! solveOnPoints (t, d.g, levelled))
            return d;
        d.iterations = iter + 1;
        for (int i = 0; i < numGrid; ++i)
            err[(size_t) i] = 1.0 - evalG (d.g, step * i);

        // Every extremal point climbs to the nearest local maximum of the error with its sign.
        // The error is +-levelled on the old points, so the new set still alternates.
        const double sign0 = levelled >= 0.0 ? 1.0 : -1.0;
        std::vector<int> next (ext);
        for (int j = 0; j < n; ++j)
        {
            const double s = (j & 1) ? -sign0 : sign0;
            const int lo = j == 0 ? 0 : next[(size_t) j - 1] + 1;
            const int hi = j == n - 1 ? numGrid - 1 : ext[(size_t) j + 1] - 1;
            int p = std::clamp (ext[(size_t) j], lo, hi);
            while (p < hi && s * err[(size_t) p + 1] > s * err[(size_t) p])
                ++p;
            while (p > lo && s * err[(size_t) p - 1] > s * err[(size_t) p])
                --p;
            next[(size_t) j] = p;
        }

        // A larger extremum of the opposite sign outside the set replaces the point at the far end.
        const double signLast = (numPairs & 1) ? -sign0 : sign0;
        int bestLeft = -1, bestRight = -1;
        for (int i = 0; i < next.front(); ++i)
            if (-sign0 * err[(size_t) i] > std::abs (levelled)
                && (bestLeft < 0 || -sign0 * err[(size_t) i] > -sign0 * err[(size_t) bestLeft]))
                bestLeft = i;
        for (int i = next.back() + 1; i < numGrid; ++i)
            if (-signLast * err[(size_t) i] > std::abs (levelled)
                && (bestRight < 0 || -signLast * err[(size_t) i] > -signLast * err[(size_t) bestRight]))
                bestRight = i;
        const double left = bestLeft >= 0 ? std::abs (err[(size_t) bestLeft]) : 0.0;
        const double right = bestRight >= 0 ? std::abs (err[(size_t) bestRight]) : 0.0;
        if (left > 0.0 && left >= right)
        {
            next.pop_back();
            next.insert (next.begin(), bestLeft);
        }
        else if (right > 0.0)
        {
            next.erase (next.begin());
            next.push_back (bestRight);
        }

        stable = next == ext;
        ext = next;
    }
    if (! stable)
        return d;

    // The grid has done its job; polish the interior extremal points off the grid by moving
    // each to the vertex of the parabola through the error at t - h, t, t + h.
    for (int i = 0; i < n; ++i)
        t[(size_t) i] = step * ext[(size_t) i];
    const double h = step * 0.25;
    for (int pass = 0; pass < 8; ++pass)
    {
        if (! solveOnPoints (t, d.g, levelled))
            return d;
        for (int i = 0; i < n; ++i)
        {
            const double ti = t[(size_t) i];
            if (ti - h < 0.0 || ti + h > bandEnd)
                continue;
            const double y0 = evalG (d.g, ti - h), y1 = evalG (d.g, ti), y2 = evalG (d.g, ti + h);
            const double curvature = y0 - 2.0 * y1 + y2;
            if (curvature != 0.0)
                t[(size_t) i] = ti + std::clamp (0.5 * (y0 - y2) / curvature, -1.0, 1.0) * h;
        }
    }
    d.converged = solveOnPoints (t, d.g, levelled);
    d.ripple = 0.5 * std::abs (levelled);
    return d;
}

struct Measured
{
    double passbandRipple = 0.0, stopbandPeak = 0.0;
};

// Direct evaluation of H(w) = (1 + G(2w)) / 2 on a dense grid: independent of the Remez bookkeeping.
Measured measure (const std::vector<double>& g, double passbandEdge)
{
    Measured m;
    const double wp = 2.0 * kPi * passbandEdge;
    const int numPoints = 100000;
    for (int i = 0; i <= numPoints; ++i)
    {
        const double w = wp * i / numPoints;
        m.passbandRipple = std::max (m.passbandRipple, std::abs (0.5 * (1.0 + evalG (g, 2.0 * w)) - 1.0));
        m.stopbandPeak = std::max (m.stopbandPeak, std::abs (0.5 * (1.0 + evalG (g, 2.0 * (kPi - w)))));
    }
    return m;
}

double toDb (double x) { return 20.0 * std::log10 (std::max (x, 1.0e-300)); }
} // namespace

int main (int argc, char** argv)
{
    using ejder::Oversampler;

    // Numbers of tap pairs: those of the library unless given on the command line.
    int numPairs[Oversampler::kNumStages];
    for (int stage = 1; stage <= Oversampler::kNumStages; ++stage)
        numPairs[stage - 1] = (Oversampler::halfbandLength (stage) + 1) / 4;

    bool verbose = false;
    int numGiven = 0;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp (argv[i], "-v") == 0)
            verbose = true;
        else if (numGiven < Oversampler::kNumStages && std::atoi (argv[i]) >= 2 && std::atoi (argv[i]) <= 200)
            numPairs[numGiven++] = std::atoi (argv[i]);
        else
        {
            std::printf ("usage: %s [-v] [pairs of stage 1 [pairs of stage 2 [pairs of stage 3]]]\n", argv[0]);
            return 2;
        }
    }

    bool allGood = true;
    for (int stage = 1; stage <= Oversampler::kNumStages; ++stage)
    {
        // The pass-band edge is a fixed fraction of the base rate; a stage's own (high) rate is
        // 2^stage times the base rate.
        const double edge = Oversampler::kPassbandEdge / (double) (1 << stage);
        const int pairs = numPairs[stage - 1];

        if (verbose)
        {
            std::printf ("stage %d, attenuation against length (pass-band edge %.6f of the stage's high rate):\n", stage, edge);
            for (int k = std::max (2, pairs - 4); k <= pairs + 4; ++k)
            {
                const Design d = designHalfband (k, edge);
                std::printf ("    %2d pairs, %3d taps, delay %2d: stop-band %8.2f dB%s\n", k, 4 * k - 1, 2 * k - 1,
                             toDb (measure (d.g, edge).stopbandPeak), k == pairs ? "   <- chosen" : "");
            }
        }

        const Design d = designHalfband (pairs, edge);
        const Measured m = measure (d.g, edge);
        std::printf ("// Stage %d: %d pairs (%d taps), pass-band edge %.10f of its high rate.\n", stage, pairs, 4 * pairs - 1, edge);
        std::printf ("// Equiripple: stop-band %.2f dB, pass-band ripple +-%.2e (%.6f dB). Remez: %d exchanges%s.\n",
                     toDb (m.stopbandPeak), m.passbandRipple, toDb (1.0 + m.passbandRipple), d.iterations,
                     d.converged ? "" : ", NOT CONVERGED");
        if (pairs % 2 != 0)
            std::printf ("// NOT USABLE AS IT IS: the processing kernel needs an even number of pairs.\n");
        std::printf ("constexpr double kStage%dDesign[%d] = {", stage, pairs);
        for (int k = 0; k < pairs; ++k)
            std::printf ("%s%.17g%s", k % 3 == 0 ? "\n    " : " ", d.g[(size_t) k], k + 1 < pairs ? "," : "");
        std::printf ("\n};\n");

        // Compare with what the library applies (single-precision taps of the full kernel).
        const std::vector<float> kernel = Oversampler::halfbandKernel (stage);
        if ((int) kernel.size() != 4 * pairs - 1)
        {
            allGood = false;
            std::printf ("// built-in kernel: %d taps, a different filter\n\n", (int) kernel.size());
            continue;
        }
        const int centre = ((int) kernel.size() - 1) / 2;
        double worst = 0.0;
        for (int k = 1; k <= pairs; ++k)
        {
            const double designed = 0.5 * d.g[(size_t) k - 1];
            worst = std::max (worst, std::abs ((double) kernel[(size_t) (centre + 2 * k - 1)] - designed));
            worst = std::max (worst, std::abs ((double) kernel[(size_t) (centre - 2 * k + 1)] - designed));
        }
        // A tap is at most 0.32, so rounding it to single precision moves it by at most 1.5e-8.
        const bool matches = d.converged && worst <= 1.5e-8;
        allGood = allGood && matches;
        std::printf ("// built-in kernel: largest difference to this design %.2e  ->  %s\n\n", worst,
                     matches ? "up to date" : "OUT OF DATE, paste the table above");
    }
    return allGood ? 0 : 1;
}
