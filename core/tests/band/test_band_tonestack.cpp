#include "tfw.h"

#include "ejder/ToneStack.h"

#include <random>

using namespace ejder;

namespace
{
using Cx = std::complex<double>;

//======================================================================================
// Independent references: the analog prototypes, written straight from the cookbook with a
// SIGNED gain (so that the library's "design the boost, invert for a cut" is checked too).
//======================================================================================
Cx analogBell (double f, double f0, double q, double db)
{
    const double a = std::pow (10.0, db / 40.0);
    const Cx s { 0.0, f / f0 };
    return (s * s + s * (a / q) + 1.0) / (s * s + s / (a * q) + 1.0);
}

Cx analogLowShelf (double f, double f0, double q, double db)
{
    const double a = std::pow (10.0, db / 40.0), k = std::sqrt (a) / q;
    const Cx s { 0.0, f / f0 };
    return a * (s * s + k * s + a) / (a * s * s + k * s + 1.0);
}

Cx analogHighShelf (double f, double f0, double q, double db)
{
    const double a = std::pow (10.0, db / 40.0), k = std::sqrt (a) / q;
    const Cx s { 0.0, f / f0 };
    return a * (a * s * s + k * s + 1.0) / (s * s + k * s + a);
}

Cx analogSection (int which, double f, double f0, double db)
{
    switch (which)
    {
        case ToneStack::Bass:     return analogLowShelf (f, f0, 0.70710678118654752, db);
        case ToneStack::Presence: return analogHighShelf (f, f0, 0.70710678118654752, db);
        default:                  return analogBell (f, f0, 0.7, db);
    }
}

/** The documented frequency mapping, re-derived here by hand. */
std::array<double, 4> expectedFrequencies (double sampleRate, double lo, double hi)
{
    const double top = std::min (20000.0, 0.45 * sampleRate);
    double spanHigh = std::min (3.0 * hi, 0.5 * top);
    const double spanLow = std::max (20.0, std::min (lo, spanHigh / 8.0));
    spanHigh = std::max (spanHigh, std::min (0.5 * top, 8.0 * spanLow));
    const double ratio = spanHigh / spanLow;
    return { spanLow * std::pow (ratio, 0.25), spanLow * std::pow (ratio, 0.5), spanLow * std::pow (ratio, 0.75), spanHigh };
}

double dB (double magnitude) { return 20.0 * std::log10 (std::max (magnitude, 1.0e-30)); }

/** Brute-force DTFT of a real sequence at one frequency. */
Cx dtft (const std::vector<float>& x, double freqHz, double sampleRate)
{
    const double w = kTwoPi * freqHz / sampleRate;
    Cx acc { 0.0, 0.0 };
    for (size_t n = 0; n < x.size(); ++n)
        acc += (double) x[n] * std::polar (1.0, -w * (double) n);
    return acc;
}

struct Band
{
    double lo, hi;
};
const Band kLayouts[] = { { 20.0, 20000.0 }, { 20.0, 120.0 },    { 120.0, 500.0 },    { 500.0, 2000.0 },
                          { 2000.0, 6000.0 }, { 6000.0, 12000.0 }, { 12000.0, 20000.0 }, { 20.0, 30.0 },
                          { 18000.0, 20000.0 }, { 30.0, 18000.0 } };
const double kRates[] = { 22050.0, 44100.0, 48000.0, 88200.0, 96000.0, 192000.0, 384000.0 };

std::vector<float> render (ToneStack& ts, const std::vector<float>& in, int blockSize = 512)
{
    std::vector<float> out = in;
    for (size_t pos = 0; pos < out.size(); pos += (size_t) blockSize)
    {
        float* io[1] = { out.data() + pos };
        ts.process (io, 1, (int) std::min ((size_t) blockSize, out.size() - pos));
    }
    return out;
}
} // namespace

//======================================================================================
TEST_CASE ("frequency mapping: documented examples, ordering, spacing, range")
{
    // The table in ToneStack.h (48 kHz), computed by hand from the documented rule.
    struct Row
    {
        double lo, hi, f[4];
    };
    const Row rows[] = { { 20.0, 20000.0, { 94.57, 447.2, 2114.7, 10000.0 } },
                         { 20.0, 120.0, { 41.20, 84.85, 174.8, 360.0 } },
                         { 120.0, 500.0, { 225.6, 424.3, 797.7, 1500.0 } },
                         { 500.0, 2000.0, { 930.6, 1732.1, 3223.7, 6000.0 } },
                         { 2000.0, 6000.0, { 2102.2, 3535.5, 5946.0, 10000.0 } },
                         { 12000.0, 20000.0, { 2102.2, 3535.5, 5946.0, 10000.0 } } };
    for (const Row& r : rows)
    {
        const auto f = ToneStack::frequenciesFor (48000.0, r.lo, r.hi);
        for (int i = 0; i < 4; ++i)
            CHECK_NEAR (f[(size_t) i] / r.f[i], 1.0, 2.0e-3);
    }

    // Any band at any rate: ascending, inside the audible range, never closer than 3/4 octave.
    std::mt19937 rng (7);
    std::uniform_real_distribution<double> u (0.0, 1.0);
    double closest = 1.0e9;
    for (double sr : { 22050.0, 44100.0, 48000.0, 96000.0, 384000.0 })
        for (int trial = 0; trial < 2000; ++trial)
        {
            const double lo = 20.0 * std::pow (1000.0, u (rng)), hi = lo * std::pow (20000.0 / lo, u (rng));
            const auto f = ToneStack::frequenciesFor (sr, lo, hi);
            const auto e = expectedFrequencies (sr, lo, hi);
            const double top = std::min (20000.0, 0.45 * sr);
            for (int i = 0; i < 4; ++i)
            {
                CHECK_NEAR (f[(size_t) i] / e[(size_t) i], 1.0, 1.0e-9);
                CHECK (f[(size_t) i] >= 20.0 && f[(size_t) i] <= top);
            }
            for (int i = 0; i < 3; ++i)
                closest = std::min (closest, std::log2 (f[(size_t) i + 1] / f[(size_t) i]));
        }
    std::printf ("    closest neighbouring filters over 10000 random bands: %.3f octaves\n", closest);
    CHECK (closest >= 0.749);

    // Garbage in: still four valid, ascending frequencies.
    for (double lo : { -1.0, 0.0, 1.0e9, std::nan ("") })
        for (double hi : { -5.0, 10.0, 1.0e12, std::nan ("") })
        {
            const auto f = ToneStack::frequenciesFor (48000.0, lo, hi);
            for (int i = 0; i < 4; ++i)
                CHECK (std::isfinite (f[(size_t) i]) && f[(size_t) i] >= 20.0 && f[(size_t) i] <= 10000.0);
            CHECK (f[0] < f[1] && f[1] < f[2] && f[2] < f[3]);
        }
}

TEST_CASE ("designed sections match the analog prototypes at any sample rate")
{
    // Exact by construction at 0 Hz, at the centre / corner and at 18 kHz; in between the
    // deviation from the analog magnitude is measured on a dense grid up to 20 kHz.
    double worstAnchor = 0.0;
    std::printf ("    worst |digital - analog| in dB, 20 Hz .. min (20 kHz, Nyquist), all layouts, gains +/-1..12 dB\n");
    for (double sr : kRates)
    {
        double worst[4] = { 0.0, 0.0, 0.0, 0.0 }, worstBilinear = 0.0;
        for (const Band& band : kLayouts)
        {
            const auto freqs = expectedFrequencies (sr, band.lo, band.hi);
            for (int which = 0; which < 4; ++which)
                for (double gain : { -12.0, -6.0, -1.0, 1.0, 3.0, 6.0, 9.0, 12.0 })
                {
                    const double f0 = freqs[(size_t) which];
                    const BiquadCoeffs c = ToneStack::designFilter ((ToneStack::Filter) which, sr, f0, gain);

                    // Stable and minimum phase (so that the inverse used for cuts is stable too).
                    CHECK (std::abs (c.a2) < 1.0 && std::abs (c.a1) < 1.0 + c.a2);
                    CHECK (std::abs (c.b2) < std::abs (c.b0) && std::abs (c.b1) < std::abs (c.b0 + c.b2));

                    for (double f : { 0.0, f0, std::min (18000.0, 0.41 * sr) })
                        worstAnchor = std::max (worstAnchor, std::abs (dB (std::abs (c.response (kTwoPi * f / sr)))
                                                                         - dB (std::abs (analogSection (which, f, f0, gain)))));

                    const double fMax = std::min (20000.0, 0.5 * sr);
                    for (double f = 20.0; f <= fMax; f *= 1.01)
                    {
                        const double err = std::abs (dB (std::abs (c.response (kTwoPi * f / sr)))
                                                     - dB (std::abs (analogSection (which, f, f0, gain))));
                        worst[which] = std::max (worst[which], err);
                    }

                    // For comparison only: what the bilinear cookbook design would have done.
                    const BiquadCoeffs bl = which == ToneStack::Bass ? BiquadCoeffs::lowShelf (sr, f0, ToneStack::kShelfQ, gain)
                                          : which == ToneStack::Presence ? BiquadCoeffs::highShelf (sr, f0, ToneStack::kShelfQ, gain)
                                                                         : BiquadCoeffs::peak (sr, f0, ToneStack::kBellQ, gain);
                    for (double f = 20.0; f <= fMax; f *= 1.01)
                        worstBilinear = std::max (worstBilinear, std::abs (dB (std::abs (bl.response (kTwoPi * f / sr)))
                                                                           - dB (std::abs (analogSection (which, f, f0, gain)))));
                }
        }
        std::printf ("    %6.0f Hz: bass %.4f  mid %.4f  treble %.4f  presence %.4f   (bilinear cookbook: %.2f)\n",
                     sr, worst[0], worst[1], worst[2], worst[3], worstBilinear);
        // 22.05 kHz: the upper anchor is at 9 kHz, and the last 2 kHz below Nyquist are not as close
        const double limit = sr < 30000.0 ? 0.6 : (sr < 50000.0 ? 0.25 : 0.02);
        for (double w : worst)
            CHECK_MSG (w < limit, "deviation %.4f dB from the analog prototype at %.0f Hz", w, sr);
    }
    std::printf ("    at 0 Hz, the centre / corner and 18 kHz (0.41 x the rate at 22.05 kHz): %.2e dB\n", worstAnchor);
    CHECK (worstAnchor < 1.0e-6);
}

TEST_CASE ("design targets: knob value at bell centre and on shelf plateau, half at the corner, cut = 1 / boost")
{
    for (double sr : kRates)
        for (const Band& band : kLayouts)
        {
            const auto f = ToneStack::frequenciesFor (sr, band.lo, band.hi);
            for (double g : { -12.0, -4.5, 2.0, 12.0 })
            {
                const auto bass = ToneStack::designFilter (ToneStack::Bass, sr, f[0], g);
                const auto mid = ToneStack::designFilter (ToneStack::Mid, sr, f[1], g);
                const auto treble = ToneStack::designFilter (ToneStack::Treble, sr, f[2], g);
                const auto presence = ToneStack::designFilter (ToneStack::Presence, sr, f[3], g);

                CHECK_NEAR (dB (std::abs (bass.response (0.0))), g, 1.0e-7);
                CHECK_NEAR (dB (std::abs (bass.response (kTwoPi * f[0] / sr))), 0.5 * g, 1.0e-7);
                CHECK_NEAR (dB (std::abs (mid.response (kTwoPi * f[1] / sr))), g, 1.0e-7);
                CHECK_NEAR (dB (std::abs (mid.response (0.0))), 0.0, 1.0e-7);
                CHECK_NEAR (dB (std::abs (treble.response (kTwoPi * f[2] / sr))), g, 1.0e-7);
                CHECK_NEAR (dB (std::abs (treble.response (0.0))), 0.0, 1.0e-7);
                CHECK_NEAR (dB (std::abs (presence.response (0.0))), 0.0, 1.0e-7);
                CHECK_NEAR (dB (std::abs (presence.response (kTwoPi * f[3] / sr))), 0.5 * g, 1.0e-7);

                // A cut undoes the same boost at every frequency (complex product = 1; the 1e-7
                // is the conditioning of evaluating a response a few Hz above 0 at 384 kHz).
                for (int which = 0; which < 4; ++which)
                {
                    const auto up = ToneStack::designFilter ((ToneStack::Filter) which, sr, f[(size_t) which], std::abs (g));
                    const auto down = ToneStack::designFilter ((ToneStack::Filter) which, sr, f[(size_t) which], -std::abs (g));
                    for (double w = 1.0e-4; w < kPi; w *= 1.3)
                        CHECK_NEAR (std::abs (up.response (w) * down.response (w) - 1.0), 0.0, 1.0e-7);
                }
            }
        }

    // 0 dB is the identity, and out-of-range gains are clamped to +/-12 dB.
    const BiquadCoeffs unity = ToneStack::designFilter (ToneStack::Mid, 48000.0, 1000.0, 0.0);
    CHECK (unity.b0 == 1.0 && unity.b1 == 0.0 && unity.b2 == 0.0 && unity.a1 == 0.0 && unity.a2 == 0.0);
    CHECK_NEAR (dB (std::abs (ToneStack::designFilter (ToneStack::Mid, 48000.0, 1000.0, 40.0).response (kTwoPi * 1000.0 / 48000.0))), 12.0, 1.0e-7);
}

TEST_CASE ("each control is useful and distinct in every band")
{
    const double sr = 48000.0;
    const double xovers[] = { 20.0, 120.0, 500.0, 2000.0, 6000.0, 12000.0, 20000.0 };
    std::printf ("    band            bass   mid    treble presence   (frequency in Hz where +12 dB on one knob acts most)\n");
    for (int b = 0; b < 6; ++b)
    {
        const double lo = xovers[b], hi = xovers[b + 1];
        std::vector<std::vector<double>> curves (4);
        double peakHz[4] = {};
        for (int which = 0; which < 4; ++which)
        {
            double gains[4] = { 0.0, 0.0, 0.0, 0.0 };
            gains[which] = 12.0;
            // "acts most": the centre of a bell, the corner of a shelf (where it is half way)
            const bool bell = which == ToneStack::Mid || which == ToneStack::Treble;
            double best = 1.0e9;
            for (double f = 20.0; f <= 20000.0; f *= 1.02)
            {
                const double v = dB (std::abs (ToneStack::responseFor (sr, lo, hi, gains[0], gains[1], gains[2], gains[3], f)));
                curves[(size_t) which].push_back (v);
                const double distance = bell ? 12.0 - v : std::abs (v - 6.0);
                if (distance < best)
                {
                    best = distance;
                    peakHz[which] = f;
                }
            }
            // useful: the full 12 dB is available inside the audible range
            double maxDb = 0.0;
            for (double v : curves[(size_t) which])
                maxDb = std::max (maxDb, v);
            CHECK_MSG (maxDb > 11.0, "band %d control %d only reaches %.2f dB below 20 kHz", b, which, maxDb);
        }
        // distinct: at full boost any two controls differ by at least 5 dB somewhere
        for (int i = 0; i < 4; ++i)
            for (int j = i + 1; j < 4; ++j)
            {
                double diff = 0.0;
                for (size_t k = 0; k < curves[0].size(); ++k)
                    diff = std::max (diff, std::abs (curves[(size_t) i][k] - curves[(size_t) j][k]));
                CHECK_MSG (diff >= 5.0, "band %d: controls %d and %d differ by only %.2f dB", b, i, j, diff);
            }
        std::printf ("    %5.0f..%-5.0f  %6.0f %6.0f %6.0f %6.0f\n", lo, hi, peakHz[0], peakHz[1], peakHz[2], peakHz[3]);
        CHECK (peakHz[0] < peakHz[1] && peakHz[1] < peakHz[2] && peakHz[2] < peakHz[3]);
    }
}

TEST_CASE ("processed audio realises response(): impulse response vs brute-force DTFT")
{
    double worstDb = 0.0, worstPhase = 0.0, worstVsAnalog = 0.0;
    for (double sr : { 44100.0, 96000.0 })
        for (const Band& band : { Band { 20.0, 20000.0 }, Band { 120.0, 500.0 }, Band { 6000.0, 12000.0 } })
        {
            ToneStack ts;
            ts.setBandRange (band.lo, band.hi);
            ts.setGains (7.0, -5.0, 9.0, -12.0);
            ts.prepare (sr, 1); // prepare() keeps the settings and starts settled
            CHECK (! ts.isFlat());

            std::vector<float> impulse ((size_t) (sr * 0.6), 0.0f);
            impulse[0] = 1.0f;
            const auto h = render (ts, impulse, 333);

            const auto f0 = ts.getFrequencies();
            for (double f = 25.0; f < std::min (20000.0, 0.499 * sr); f *= 1.37)
            {
                const Cx measured = dtft (h, f, sr), expected = ts.response (f);
                worstDb = std::max (worstDb, std::abs (dB (std::abs (measured)) - dB (std::abs (expected))));
                worstPhase = std::max (worstPhase, std::abs (std::arg (measured / expected)));

                const Cx analog = analogSection (0, f, f0[0], 7.0) * analogSection (1, f, f0[1], -5.0)
                                  * analogSection (2, f, f0[2], 9.0) * analogSection (3, f, f0[3], -12.0);
                worstVsAnalog = std::max (worstVsAnalog, std::abs (dB (std::abs (measured)) - dB (std::abs (analog))));

                // the instance and the static function agree
                const Cx st = ToneStack::responseFor (sr, band.lo, band.hi, 7.0, -5.0, 9.0, -12.0, f);
                CHECK_NEAR (std::abs (st - expected), 0.0, 1.0e-12);
            }
        }
    std::printf ("    measured vs response(): %.2e dB, %.2e rad;  measured vs analog prototypes: %.3f dB\n",
                 worstDb, worstPhase, worstVsAnalog);
    CHECK (worstDb < 1.0e-3);
    CHECK (worstPhase < 1.0e-4);
    CHECK (worstVsAnalog < 0.8);
}

TEST_CASE ("flat is a bit-exact pass-through, before and after use")
{
    std::mt19937 rng (3);
    std::uniform_real_distribution<float> u (-1.0f, 1.0f);
    std::vector<float> noise (48000 * 2);
    for (auto& v : noise)
        v = u (rng);

    ToneStack ts;
    ts.prepare (48000.0, 2);
    CHECK (ts.isFlat());
    {
        std::vector<float> l = noise, r = noise;
        float* io[2] = { l.data(), r.data() };
        ts.process (io, 2, (int) l.size());
        CHECK (std::memcmp (l.data(), noise.data(), l.size() * sizeof (float)) == 0);
        CHECK (std::memcmp (r.data(), noise.data(), r.size() * sizeof (float)) == 0);
    }

    // Use it, return to 0 dB, and measure how long it takes to leave the path again.
    ts.setBandRange (20.0, 120.0); // the slowest filters: 44 Hz shelf
    ts.setGains (12.0, -12.0, 12.0, -12.0);
    CHECK (! ts.isFlat());
    std::vector<float> l = noise, r = noise;
    float* io[2] = { l.data(), r.data() };
    ts.process (io, 2, 24000);
    ts.setGains (0.0, 0.0, 0.0, 0.0);
    CHECK (! ts.isFlat());

    int samplesToFlat = -1;
    for (int pos = 24000; pos < 96000; pos += 16)
    {
        float* p[2] = { l.data() + pos, r.data() + pos };
        ts.process (p, 2, 16);
        if (samplesToFlat < 0 && ts.isFlat())
            samplesToFlat = pos + 16 - 24000;
    }
    std::printf ("    back to exactly flat %.1f ms after the gains were set to 0 (20 ms of it is the ramp)\n",
                 samplesToFlat / 48.0);
    CHECK (samplesToFlat > 0 && samplesToFlat < 48000 / 2);

    // from that point on the samples are untouched
    const size_t from = (size_t) (24000 + samplesToFlat);
    CHECK (std::memcmp (l.data() + from, noise.data() + from, (l.size() - from) * sizeof (float)) == 0);

    // and nothing audible happened at the hand-over: the last processed sample (identity
    // coefficients plus whatever was left in the states) was within -108 dBFS of its input
    const double lastDeviation = std::abs (l[from - 1] - noise[from - 1]);
    std::printf ("    deviation from the input one sample before the hand-over: %.2e\n", lastDeviation);
    CHECK (lastDeviation < 4.0e-6);
}

TEST_CASE ("gain and frequency changes are click-free and free of zipper noise")
{
    // A pure low tone goes through a full-range jump of every gain and then a band change. Any
    // click or zipper noise would show up far above the tone; measured with a brute-force DTFT
    // at the control rate (3 kHz), around it, and at a set of unrelated high frequencies.
    const double sr = 48000.0, toneHz = 120.0;
    ToneStack ts;
    ts.prepare (sr, 1);
    ts.setBandRange (20.0, 2000.0);

    std::vector<float> x ((size_t) sr);
    for (size_t n = 0; n < x.size(); ++n)
        x[n] = 0.5f * (float) std::sin (kTwoPi * toneHz * (double) n / sr);

    std::vector<float> y = x;
    const int block = 64;
    for (int pos = 0; pos < (int) y.size(); pos += block)
    {
        if (pos == 4800)
            ts.setGains (12.0, 12.0, 12.0, 12.0);
        if (pos == 14400)
            ts.setGains (-12.0, 6.0, -12.0, 3.0);
        if (pos == 24000)
            ts.setBandRange (500.0, 20000.0);
        if (pos == 33600)
            ts.setGains (0.0, 0.0, 0.0, 0.0);
        float* io[1] = { y.data() + pos };
        ts.process (io, 1, block);
    }

    // largest sample-to-sample step: a click would be a step far beyond what the tone itself does
    double maxStep = 0.0;
    for (size_t n = 1; n < y.size(); ++n)
        maxStep = std::max (maxStep, (double) std::abs (y[n] - y[n - 1]));
    const double toneStep = 0.5 * 4.0 * kTwoPi * toneHz / sr; // +12 dB of a 120 Hz tone
    std::printf ("    largest step %.5f (a steady +12 dB tone alone: %.5f)\n", maxStep, toneStep);
    CHECK (maxStep < 1.5 * toneStep);

    // Hann-windowed spectrum of the whole second. A gain that moves by 24 dB in 20 ms spreads
    // the tone a little (that skirt falls with 1 / f^2 and is printed for 1 kHz); zipper noise
    // would sit at the control rate, 3 kHz, its multiples and sub-multiples, and a click would
    // be everywhere. From 1.5 kHz up everything must be more than 100 dB below the tone.
    std::vector<float> windowed (y.size());
    for (size_t n = 0; n < y.size(); ++n)
        windowed[n] = y[n] * (float) (0.5 - 0.5 * std::cos (kTwoPi * (double) n / (double) y.size()));
    const double ref = std::abs (dtft (windowed, toneHz, sr));
    double worst = -300.0;
    std::printf ("    residue in dBc during four parameter jumps: (1000 Hz %.0f)", dB (std::abs (dtft (windowed, 1000.0, sr)) / ref));
    for (double f : { 1500.0, 2250.0, 3000.0, 4500.0, 6000.0, 7777.0, 9000.0, 12000.0, 15000.0, 21000.0 })
    {
        const double level = dB (std::abs (dtft (windowed, f, sr)) / ref);
        std::printf (" %.0f Hz %.0f,", f, level);
        worst = std::max (worst, level);
    }
    std::printf (" worst %.1f\n", worst);
    CHECK (worst < -100.0);
}

TEST_CASE ("after a change the filters arrive exactly at the new settings")
{
    // Start flat, change band and gains while audio runs, let the ramps finish, and measure the
    // impulse response: it must be that of a stack that was designed for the new settings.
    for (double sr : { 44100.0, 192000.0 })
    {
        ToneStack ts;
        ts.prepare (sr, 1);
        std::vector<float> x ((size_t) sr, 0.0f);
        float* io[1] = { x.data() };
        ts.process (io, 1, 0); // a block of nothing is fine
        ts.process (io, 1, 1000);
        ts.setGains (-7.5, 11.0, 2.5, -12.0);
        ts.process (io, 1, 777);
        ts.setBandRange (300.0, 1500.0);   // while the gains are still moving
        ts.process (io, 1, (int) (0.1 * sr));
        ts.setBandRange (120.0, 6000.0);
        ts.process (io, 1, (int) (0.1 * sr));

        const auto f = ts.getFrequencies();
        const auto expected = ToneStack::frequenciesFor (sr, 120.0, 6000.0);
        for (int i = 0; i < 4; ++i)
            CHECK_NEAR (f[(size_t) i], expected[(size_t) i], 1.0e-9 * expected[(size_t) i]);

        std::vector<float> impulse ((size_t) (0.5 * sr), 0.0f);
        impulse[0] = 1.0f;
        const auto h = render (ts, impulse, 256);
        double worst = 0.0;
        for (double hz = 30.0; hz < 18000.0; hz *= 1.5)
            worst = std::max (worst, std::abs (dB (std::abs (dtft (h, hz, sr)))
                                               - dB (std::abs (ToneStack::responseFor (sr, 120.0, 6000.0, -7.5, 11.0, 2.5, -12.0, hz)))));
        CHECK_MSG (worst < 1.0e-3, "%.2e dB away from the target response at %.0f Hz", worst, sr);
    }
}

TEST_CASE ("output does not depend on the block size; channels are independent")
{
    std::mt19937 rng (11);
    std::uniform_real_distribution<float> u (-1.0f, 1.0f);
    const int total = 60000;
    std::vector<float> l (total), r (total);
    for (int n = 0; n < total; ++n)
    {
        l[(size_t) n] = u (rng);
        r[(size_t) n] = u (rng);
    }

    // Parameter changes happen at fixed sample positions, whatever the block structure.
    auto applyEvents = [] (ToneStack& ts, int pos)
    {
        if (pos == 1000) ts.setGains (6.0, -3.0, 12.0, -9.0);
        if (pos == 9000) ts.setBandRange (120.0, 2000.0);
        if (pos == 20000) ts.setGains (0.0, 0.0, 0.0, 0.0);
        if (pos == 40000) ts.setGains (-12.0, 0.0, 0.0, 4.0);
        if (pos == 41000) ts.setBandRange (2000.0, 20000.0);
    };
    const int events[] = { 0, 1000, 9000, 20000, 40000, 41000, total };

    auto run = [&] (bool randomBlocks, int numCh, std::vector<float>& outL, std::vector<float>& outR)
    {
        ToneStack ts;
        ts.prepare (48000.0, numCh);
        ts.setBandRange (20.0, 500.0);
        outL = l;
        outR = r;
        std::mt19937 blockRng (5);
        for (int e = 0; e + 1 < (int) std::size (events); ++e)
        {
            applyEvents (ts, events[e]);
            int pos = events[e];
            while (pos < events[e + 1])
            {
                int n = events[e + 1] - pos;
                if (randomBlocks)
                    n = std::min (n, 1 + (int) (blockRng() % (blockRng() % 5 == 0 ? 3000u : 70u)));
                float* io[2] = { outL.data() + pos, outR.data() + pos };
                ts.process (io, numCh, n);
                pos += n;
            }
        }
    };

    std::vector<float> aL, aR, bL, bR, mL, mR;
    run (false, 2, aL, aR);
    run (true, 2, bL, bR);
    run (true, 1, mL, mR);

    double worst = 0.0, peak = 0.0, monoDiff = 0.0;
    for (int n = 0; n < total; ++n)
    {
        worst = std::max ({ worst, (double) std::abs (aL[(size_t) n] - bL[(size_t) n]), (double) std::abs (aR[(size_t) n] - bR[(size_t) n]) });
        peak = std::max (peak, (double) std::abs (aL[(size_t) n]));
        monoDiff = std::max (monoDiff, (double) std::abs (aL[(size_t) n] - mL[(size_t) n]));
    }
    std::printf ("    one block per segment vs random blocks of 1..3000: %.1f dB;  mono vs left of stereo: %.1f dB\n",
                 dB (worst / peak), dB (monoDiff / peak));
    CHECK (worst <= 1.0e-5 * peak);    // -100 dB
    CHECK (monoDiff <= 1.0e-5 * peak);
    CHECK (std::memcmp (mR.data(), r.data(), r.size() * sizeof (float)) == 0); // mono leaves channel 2 alone
    CHECK (std::memcmp (aL.data(), l.data(), l.size() * sizeof (float)) != 0);
}

TEST_CASE ("non-finite input does not poison the filters; extreme input stays finite")
{
    ToneStack ts;
    ts.prepare (48000.0, 2);
    ts.setGains (12.0, 12.0, 12.0, 12.0);

    std::vector<float> l (4096, 0.25f), r (4096, -0.25f);
    l[100] = std::numeric_limits<float>::quiet_NaN();
    r[200] = std::numeric_limits<float>::infinity();
    float* io[2] = { l.data(), r.data() };
    ts.process (io, 2, 4096);

    std::vector<float> l2 (4096, 0.25f), r2 (4096, -0.25f);
    float* io2[2] = { l2.data(), r2.data() };
    ts.process (io2, 2, 4096);
    for (int n = 0; n < 4096; ++n)
        CHECK (std::isfinite (l2[(size_t) n]) && std::isfinite (r2[(size_t) n]));
    CHECK (std::abs (l2[4095]) < 8.0f);

    // +24 dBFS square wave through +12 dB everywhere: large but finite
    ToneStack loud;
    loud.prepare (44100.0, 1);
    loud.setGains (12.0, 12.0, 12.0, 12.0);
    std::vector<float> sq (44100);
    for (size_t n = 0; n < sq.size(); ++n)
        sq[n] = (n / 37) % 2 == 0 ? 16.0f : -16.0f;
    const auto out = render (loud, sq, 4096);
    double peak = 0.0;
    for (float v : out)
    {
        CHECK (std::isfinite (v));
        peak = std::max (peak, (double) std::abs (v));
    }
    CHECK (peak < 16.0 * 40.0);
}

TFW_MAIN()
