// Audit regression tests of the feedback loop as the engine closes it (ARCHITECTURE.md 4.1, 4.5):
// the level compensation must not be part of the loop gain, so that the amount means the same
// at every drive setting: a long ring at 100 %, no howl that sustains itself in a style whose
// core has no gain, and a resonance that does not vanish when the drive is turned up.

#include "audit_util.h"

using namespace audit;

namespace
{
std::vector<float> runMono (const EngineParams& p, double rate, std::vector<float> x)
{
    Engine engine;
    engine.prepare (rate, 512, 1);
    engine.setParams (p);
    Buffer b (1, std::move (x));
    render (engine, b, 480);
    return b[0];
}

EngineParams withFeedback (Style style, double drive, Quality quality, double amount, double freqHz)
{
    EngineParams p = oneBand (style, drive, quality);
    p.bands[0].feedback = amount;
    p.bands[0].feedbackFreqHz = freqHz;
    return p;
}

double levelDb (const std::vector<float>& x, double rate, double fromSeconds, double toSeconds)
{
    return gainToDb (rms (x, (int) (fromSeconds * rate), (int) (toSeconds * rate)), -300.0);
}
} // namespace

// Before the fix these styles (drive gain below 0 dB at the bottom of the knob, hence a large
// positive compensation inside the loop) locked into a howl at +4 .. +10 dBFS for ever.
TEST_CASE ("feedback at 100 %: the ring decays and stays near full scale, at low drive too")
{
    const double rate = 48000.0;
    std::vector<float> in ((size_t) (2.0 * rate), 0.0f);
    Random random (11);
    for (int i = 0; i < (int) (0.5 * rate); ++i)
        in[(size_t) i] = (float) (0.435 * random.range (-1.0, 1.0)); // -12 dBFS RMS

    // Styles whose core has no small-signal gain of its own (the loop gain is the amount), and those
    // whose voicing has: the amplifiers and Hot Tape, whose fed-back signal is divided by the largest
    // gain of the core (LoopTuning.h). Crunch Amp used to hold +2.6 dBFS RMS here for ever.
    const Style unityCore[] = { Style::SoftTriode, Style::WarmPentode, Style::HotStack, Style::SmoothTape, Style::Console,
                                Style::Transformer, Style::OpAmp, Style::CleanAmp, Style::SoftClip, Style::HardClip,
                                Style::Diode, Style::Fuzz, Style::Foldback, Style::SineFold,
                                Style::HotTape, Style::WornTape, Style::CrunchAmp, Style::LeadAmp };
    for (Style style : unityCore)
        for (double drive : { 0.0, 0.15, 0.4 })
            for (Quality quality : { Quality::x1, Quality::x4 })
            {
                const auto out = runMono (withFeedback (style, drive, quality, 1.0, 250.0), rate, in);
                const double tail = levelDb (out, rate, 1.75, 2.0);
                CHECK_MSG (tail < -40.0, "%s drive %.2f %dx: %.1f dBFS left 1.25 s after the input stopped", styleInfo (style).name, drive,
                           oversamplingFactor (quality), tail);
            }

    for (int s = 0; s < kNumStyles; ++s)
        for (double drive : { 0.0, 0.3, 1.0 })
        {
            const auto out = runMono (withFeedback ((Style) s, drive, Quality::x2, 1.0, 250.0), rate, in);
            Buffer b (1, out);
            CHECK (allFinite (b));
            CHECK_MSG (peak (b) < dbToGain (8.0), "%s drive %.1f: peak %.1f dBFS", kStyleInfo[s].name, drive, gainToDb (peak (b)));
        }
}

// Before the fix the loop gain at high drive was the compensation (-10 .. -16 dB): no ring at all.
TEST_CASE ("feedback rings as long at high drive as at low drive (small signals)")
{
    const double rate = 48000.0, freq = 250.0;
    std::vector<float> impulse ((size_t) rate, 0.0f);
    impulse[100] = 1.0e-3f; // far inside every style's linear range, also behind 30 dB of drive

    for (Style style : { Style::SoftClip, Style::HardClip, Style::Console, Style::WarmPentode })
        for (double drive : { 0.05, 0.5, 1.0 })
        {
            const auto out = runMono (withFeedback (style, drive, Quality::x2, 1.0, freq), rate, impulse);
            // Loop gain 0.98 and 1.075 periods per trip (FeedbackPath.h): -0.163 dB per period,
            // so the ring falls by 16.3 dB from the window 0.05 .. 0.15 s to 0.45 .. 0.55 s.
            const double drop = levelDb (out, rate, 0.05, 0.15) - levelDb (out, rate, 0.45, 0.55);
            CHECK_MSG (drop > 13.0 && drop < 20.0, "%s drive %.2f: the ring falls by %.1f dB in 0.4 s (expected 16.3)", styleInfo (style).name, drive, drop);
        }
}

/** Deviation in cents of the strongest line near the dial from the dial (DTFT on a fine grid, +/-60 cents). */
double resonanceErrorCents (Style style, double drive, Quality quality, double freq, double rate)
{
    std::vector<float> impulse (32768, 0.0f);
    impulse[10] = 1.0e-3f;
    const auto out = runMono (withFeedback (style, drive, quality, 0.8, freq), rate, impulse);
    double best = 0.0, found = freq;
    for (double f = freq * 0.966; f <= freq * 1.035; f *= 1.0005)
    {
        const double m = magnitudeAt (out, f, rate);
        if (m > best)
        {
            best = m;
            found = f;
        }
    }
    return 1200.0 * std::log2 (found / freq);
}

TEST_CASE ("feedback: the resonance of a filterless style sits on the dial at every quality")
{
    for (double freq : { 60.0, 250.0, 1000.0, 4000.0 })
        for (int q = 0; q < kNumQualities; ++q)
            for (double drive : { 0.0, 0.6 })
            {
                const double cents = resonanceErrorCents (Style::SoftClip, drive, (Quality) q, freq, 48000.0);
                CHECK_MSG (std::abs (cents) < 6.0, "%.0f Hz, %dx, drive %.1f: %+.1f cents", freq, 1 << q, drive, cents);
            }
}

// The filters inside these styles used to pull the resonance 25 .. 60 cents flat at 1 kHz,
// 90 .. 200 cents flat at 4 kHz and 40 .. 110 cents sharp at 60 Hz (LoopTuning.h).
TEST_CASE ("feedback: styles with filters of their own resonate on the dial too")
{
    double worst = 0.0;
    for (Style style : { Style::WarmPentode, Style::HotStack, Style::HotTape, Style::Diode, Style::OpAmp })
        for (double freq : { 60.0, 250.0, 1000.0, 4000.0 })
            for (Quality quality : { Quality::x1, Quality::x4 })
                for (double rate : { 44100.0, 48000.0 })
                {
                    const double cents = resonanceErrorCents (style, 0.4, quality, freq, rate);
                    worst = std::max (worst, std::abs (cents));
                    CHECK_MSG (std::abs (cents) < 30.0, "%s, %.0f Hz, %dx, %.0f Hz: %+.1f cents", styleInfo (style).name, freq,
                               oversamplingFactor (quality), rate, cents);
                }
    std::printf ("  worst deviation: %.1f cents\n", worst);
}

TFW_MAIN()
