// Acceptance criteria d (every style bounded) and e (mute, solo, enabled, pan, width, level),
// plus the band meters and the switching of the nonlinear section.

#include "engine/test_engine_util.h"

#include "ejder/Oversampler.h"
#include "ejder/Styles.h"

using namespace et;

namespace
{
Buffer process (const EngineParams& p, const Buffer& in, double sr = 48000.0)
{
    Engine e;
    e.prepare (sr, 512, (int) in.size());
    e.setParams (p);
    Buffer out = in;
    render (e, out);
    return out;
}

Buffer sum (const Buffer& a, const Buffer& b)
{
    Buffer s = a;
    for (size_t ch = 0; ch < s.size(); ++ch)
        for (size_t i = 0; i < s[ch].size(); ++i)
            s[ch][i] += b[ch][i];
    return s;
}
} // namespace

TEST_CASE ("d: all 25 styles at drive 0 / 0.5 / 1, feedback 0 / 1, with +24 dBFS input: finite and bounded")
{
    // A band whose nonlinear section is in the path is bounded by the style's safety limiter
    // (StyleProcessor::kOutputCeiling, +11.1 dBFS) at the oversampled rate. Band-limiting a
    // clipped wave overshoots, so at the base rate the guaranteed bound is that ceiling times the
    // sum of the magnitudes of the down-sampling filter's taps (2x here: one half-band stage).
    const float loud = (float) dbToGain (24.0);
    Buffer in = sine (2, 12000, 110.0, 48000.0, loud);
    const Buffer hiss = noise (2, 6000, 4, loud);
    for (size_t ch = 0; ch < 2; ++ch)
        std::copy (hiss[ch].begin(), hiss[ch].end(), in[ch].begin() + 6000);

    double tapSum = 0.0;
    for (float tap : Oversampler::halfbandKernel (1))
        tapSum += std::abs (tap);
    const double bound = StyleProcessor::kOutputCeiling * tapSum;
    double worst = 0.0;
    int worstStyle = 0;
    for (int s = 0; s < kNumStyles; ++s)
        for (double drive : { 0.0, 0.5, 1.0 })
            for (double feedback : { 0.0, 1.0 })
            {
                EngineParams p = paramsWithBands (1);
                p.bands[0].style = (Style) s;
                p.bands[0].drive = drive;
                p.bands[0].feedback = feedback;
                const Buffer out = process (p, in);
                CHECK_MSG (allFinite (out), "%s drive %g feedback %g: not finite", kStyleInfo[s].name, drive, feedback);

                if (drive == 0.0 && feedback == 0.0)
                {
                    CHECK (residualDb (out, in, 71, 71) == -400.0); // clean: exactly the input
                    continue;
                }
                const double pk = peak (out);
                CHECK_MSG (pk <= bound, "%s drive %g feedback %g: peak %.2f dBFS", kStyleInfo[s].name, drive, feedback, gainToDb (pk));
                if (pk > worst)
                {
                    worst = pk;
                    worstStyle = s;
                }
            }
    std::printf ("    highest output peak %.2f dBFS (%s); style ceiling %.2f dBFS, guaranteed bound after down-sampling %.2f dBFS\n",
                 gainToDb (worst), kStyleInfo[worstStyle].name, gainToDb (StyleProcessor::kOutputCeiling), gainToDb (bound));
}

TEST_CASE ("e: mute, solo and enabled")
{
    // Linear phase: the neutral bands sum to the delayed input, which makes the arithmetic exact.
    const Buffer in = noise (2, 16000, 5);
    EngineParams p = paramsWithBands (3, CrossoverMode::LinearPhase, Quality::x1);
    const int latency = Engine::latencyFor (CrossoverMode::LinearPhase, Quality::x1, 48000.0);

    EngineParams muted = p, soloed = p, allMuted = p, disabled = p;
    muted.bands[1].mute = true;
    soloed.bands[1].solo = true;
    for (auto& b : allMuted.bands)
        b.mute = true;

    const Buffer withoutMid = process (muted, in), onlyMid = process (soloed, in);
    const double parts = residualDb (sum (withoutMid, onlyMid), in, latency, latency);
    const double midLevel = gainToDb (peak (onlyMid, latency) / peak (in)), restLevel = residualDb (withoutMid, in, latency, latency);
    std::printf ("    (band 2 muted) + (band 2 soloed) vs the input: %.1f dB; soloed band %.1f dB, muting it changes the output by %.1f dB\n",
                 parts, midLevel, restLevel);
    CHECK (parts <= -110.0);
    CHECK (midLevel > -20.0);
    CHECK (restLevel > -20.0);
    CHECK (peak (process (allMuted, in)) == 0.0);

    // A solo overrides the mute of nobody else: soloing a muted band leaves silence.
    EngineParams both = soloed;
    both.bands[1].mute = true;
    CHECK (peak (process (both, in)) == 0.0);

    // A disabled band is its dry tap, whatever its settings.
    auto& b = disabled.bands[1];
    b.enabled = false;
    b.drive = 1.0;
    b.feedback = 0.5;
    b.mix = 0.5;
    b.levelDb = -12.0;
    b.pan = 0.5;
    b.width = 0.0;
    b.dynamics = 1.0;
    b.toneBassDb = 12.0;
    const double bypassedBand = residualDb (process (disabled, in), in, latency, latency);
    b.enabled = true;
    const double enabledBand = residualDb (process (disabled, in), in, latency, latency);
    std::printf ("    heavily processed band 2: output differs from the input by %.1f dB, with the band disabled by %.1f dB\n", enabledBand, bypassedBand);
    CHECK (bypassedBand <= -110.0);
    CHECK (enabledBand > -20.0);
}

TEST_CASE ("e: level, pan and width, and their absence in mono")
{
    const Buffer in = noise (2, 8000, 6);
    auto expectMatrix = [&] (const char* what, double levelDb, double pan, double width, double ll, double lr, double rl, double rr)
    {
        EngineParams p = paramsWithBands (1, CrossoverMode::MinimumPhase, Quality::x1);
        p.bands[0].levelDb = levelDb;
        p.bands[0].pan = pan;
        p.bands[0].width = width;
        const Buffer out = process (p, in);
        Buffer expected = in;
        for (size_t i = 0; i < in[0].size(); ++i)
        {
            expected[0][i] = (float) (ll * in[0][i] + lr * in[1][i]);
            expected[1][i] = (float) (rl * in[0][i] + rr * in[1][i]);
        }
        const double db = residualDb (out, expected, 0, 0);
        std::printf ("    %-22s L = %.4f L %+.4f R,  R = %+.4f L %+.4f R: residual %.1f dB\n", what, ll, lr, rl, rr, db);
        CHECK (db <= -120.0);
    };

    const double g = dbToGain (-24.0), r2 = std::sqrt (2.0);
    expectMatrix ("level -24 dB", -24.0, 0.0, 1.0, g, 0.0, 0.0, g);
    expectMatrix ("level +24 dB", 24.0, 0.0, 1.0, 1.0 / g, 0.0, 0.0, 1.0 / g);
    expectMatrix ("pan hard right", 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, r2); // +3 dB on the remaining side
    expectMatrix ("pan hard left", 0.0, -1.0, 1.0, r2, 0.0, 0.0, 0.0);
    expectMatrix ("pan +0.5", 0.0, 0.5, 1.0, r2 * std::cos (0.375 * kPi), 0.0, 0.0, r2 * std::sin (0.375 * kPi)); // L^2 + R^2 = 2
    expectMatrix ("width 0 (mono)", 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 0.5);
    expectMatrix ("width 2", 0.0, 0.0, 2.0, 1.5, -0.5, -0.5, 1.5);

    // Mono: pan and width have nothing to act on; the level still applies.
    const Buffer monoIn = noise (1, 8000, 7);
    EngineParams p = paramsWithBands (1, CrossoverMode::MinimumPhase, Quality::x1);
    p.bands[0].pan = 1.0;
    p.bands[0].width = 0.0;
    CHECK (residualDb (process (p, monoIn), monoIn, 0, 0) == -400.0);
    p.bands[0].levelDb = -6.0;
    Buffer expected = monoIn;
    for (auto& v : expected[0])
        v *= (float) dbToGain (-6.0);
    CHECK (residualDb (process (p, monoIn), expected, 0, 0) <= -120.0);
}

TEST_CASE ("meters: input, output, dynamics gain and heat")
{
    const double sr = 48000.0;
    Engine e;
    e.prepare (sr, 512, 2);
    EngineParams p = paramsWithBands (2);
    p.bands[0].levelDb = -6.0;
    e.setParams (p);

    Buffer tone = sine (2, 24000, 30.0, sr, 0.5f); // two octaves below the crossover: all of it is in band 1
    render (e, tone);
    auto m = e.getBandMeters (0);
    std::printf ("    30 Hz at -6 dBFS, band level -6 dB: input %.2f dB, output %.2f dB, dynamics %.2f dB, heat %.3f; band 2 input %.1f dB\n",
                 m.inputDb, m.outputDb, m.dynamicsGainDb, m.heat, e.getBandMeters (1).inputDb);
    CHECK_NEAR (m.inputDb, -6.02, 0.3);
    CHECK_NEAR (m.outputDb, -12.04, 0.3);
    CHECK (m.dynamicsGainDb == 0.0f && m.heat == 0.0f);
    CHECK (e.getBandMeters (1).inputDb < -30.0f);
    CHECK (e.getBandMeters (2).inputDb == -100.0f); // unused band
    CHECK (e.getBandMeters (-1).inputDb == -100.0f && e.getBandMeters (kMaxBands).inputDb == -100.0f);

    p.global.inputGainDb = 6.0; // the input meter sits behind the input gain
    p.bands[0].dynamics = 1.0;
    p.bands[0].drive = 1.0;
    e.setParams (p);
    tone = sine (2, 24000, 30.0, sr, 0.5f);
    render (e, tone);
    m = e.getBandMeters (0);
    std::printf ("    +6 dB input gain, dynamics 1, drive 1: input %.2f dB, dynamics %.2f dB, heat %.3f\n", m.inputDb, m.dynamicsGainDb, m.heat);
    CHECK_NEAR (m.inputDb, 0.0, 0.3);
    CHECK (m.dynamicsGainDb < -1.0f);
    CHECK (m.heat > 0.2f && m.heat <= 1.0f);

    Buffer quiet = silence (2, 4 * 48000); // 300 ms release: 29 dB per second
    render (e, quiet);
    m = e.getBandMeters (0);
    CHECK (m.inputDb == -100.0f && m.outputDb == -100.0f);
}

TEST_CASE ("the nonlinear section leaves the path when drive and feedback are 0, and comes back")
{
    Engine e;
    e.prepare (48000.0, 512, 2);
    EngineParams p = paramsWithBands (1, CrossoverMode::MinimumPhase, Quality::x4);
    p.bands[0].drive = 0.6;
    p.bands[0].feedback = 0.3;
    e.setParams (p);

    const Buffer in = noise (2, 48000, 8);
    Buffer out = in;
    render (e, out, 0, 12000);
    const double driven = residualDb (out, in, 77, 6000, 12000);
    CHECK (e.getBandMeters (0).heat > 0.0f);

    p.bands[0].drive = 0.0;
    p.bands[0].feedback = 0.0;
    e.setParams (p);
    render (e, out, 12000, 30000);
    const double clean = residualDb (out, in, 77, 24000, 30000);
    CHECK (e.getBandMeters (0).heat == 0.0f);

    p.bands[0].drive = 0.6;
    e.setParams (p);
    render (e, out, 30000, 48000);
    const double again = residualDb (out, in, 77, 42000, 48000);

    std::printf ("    difference to the delayed input: driven %.1f dB, drive and feedback at 0 %.1f dB, driven again %.1f dB\n", driven, clean, again);
    CHECK (driven > -40.0 && again > -40.0);
    CHECK (clean == -400.0);
}

TFW_MAIN()
