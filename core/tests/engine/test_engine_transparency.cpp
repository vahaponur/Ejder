// Acceptance criteria a (transparency), b (latency), c (coherent mixing) and i (bypass).

#include "engine/test_engine_util.h"

using namespace et;

namespace
{
const CrossoverMode kModes[] = { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase };
const Quality kQualities[] = { Quality::x1, Quality::x2, Quality::x4, Quality::x8 };
const CrossoverSlope kSlopes[] = { CrossoverSlope::dB6, CrossoverSlope::dB12, CrossoverSlope::dB24, CrossoverSlope::dB48 };
} // namespace

TEST_CASE ("a: one neutral band is the input delayed by the latency (every mode and quality)")
{
    double worst = -400.0;
    for (auto mode : kModes)
        for (auto quality : kQualities)
        {
            Engine e;
            e.prepare (48000.0, 512, 2);
            e.setParams (paramsWithBands (1, mode, quality));

            const Buffer in = noise (2, 16384, 1);
            Buffer out = in;
            render (e, out, 480);
            const int latency = Engine::latencyFor (mode, quality, 48000.0);
            const double db = residualDb (out, in, latency, latency);
            worst = std::max (worst, db);
            CHECK_MSG (db <= -120.0, "%s phase, %dx: residual %.1f dB", modeName (mode), oversamplingFactor (quality), db);
            CHECK (peak (out, 0, latency) == 0.0);
        }
    std::printf ("    one neutral band: worst residual %.1f dB (target -120)\n", worst);
}

TEST_CASE ("a: two to six neutral bands, linear phase, sum to the delayed input")
{
    double worst = -400.0;
    for (int bands = 2; bands <= kMaxBands; ++bands)
        for (auto slope : kSlopes)
        {
            Engine e;
            e.prepare (48000.0, 512, 2);
            EngineParams p = paramsWithBands (bands, CrossoverMode::LinearPhase, Quality::x2);
            p.global.crossoverSlope = slope;
            e.setParams (p);

            const Buffer in = noise (2, 12000, 2);
            Buffer out = in;
            render (e, out);
            const int latency = e.getLatencySamples();
            worst = std::max (worst, residualDb (out, in, latency, latency));
        }
    std::printf ("    linear phase, 2..6 bands, 4 slopes: worst residual %.1f dB (target -110)\n", worst);
    CHECK (worst <= -110.0);
}

TEST_CASE ("a: two to six neutral bands, minimum phase, sum to an all-pass")
{
    const double sr = 48000.0;
    double worst = 0.0;
    for (int bands = 2; bands <= kMaxBands; ++bands)
        for (auto slope : kSlopes)
        {
            Engine e;
            e.prepare (sr, 512, 1);
            EngineParams p = paramsWithBands (bands, CrossoverMode::MinimumPhase, Quality::x2);
            p.global.crossoverSlope = slope;
            e.setParams (p);

            Buffer response = silence (1, 1 << 16);
            response[0][0] = 0.5f;
            render (e, response);
            for (double f = 40.0; f < 20000.0; f *= 1.37)
                worst = std::max (worst, std::abs (gainToDb (magnitudeAt (response[0], f, sr) / 0.5)));
        }
    std::printf ("    minimum phase, 2..6 bands, 4 slopes: magnitude within +/-%.5f dB (target 0.01)\n", worst);
    CHECK (worst <= 0.01);
}

TEST_CASE ("b: an impulse lands exactly at latencyFor(), and getLatencySamples() follows setParams()")
{
    for (double sr : { 44100.0, 48000.0, 96000.0 })
    {
        Engine e;
        e.prepare (sr, 256, 1);
        for (auto mode : kModes)
            for (auto quality : kQualities)
            {
                // One band in minimum phase (several would smear the impulse through their all-passes),
                // three in linear phase.
                e.setParams (paramsWithBands (mode == CrossoverMode::LinearPhase ? 3 : 1, mode, quality));
                const int latency = Engine::latencyFor (mode, quality, sr);
                CHECK (e.getLatencySamples() == latency);
                CHECK (latency == (mode == CrossoverMode::LinearPhase ? (sr > 60000.0 ? 4096 : 2048) : 0)
                                      + (quality == Quality::x1 ? 0 : quality == Quality::x2 ? 71 : quality == Quality::x4 ? 77 : 79));
                e.reset();

                Buffer b = silence (1, latency + 4096);
                b[0][100] = 0.5f;
                render (e, b, 256);
                int at = 0;
                for (int i = 0; i < (int) b[0].size(); ++i)
                    if (std::abs (b[0][(size_t) i]) > std::abs (b[0][(size_t) at]))
                        at = i;
                CHECK_MSG (at == 100 + latency, "%g Hz %s %dx: impulse at %d, expected %d", sr, modeName (mode),
                           oversamplingFactor (quality), at - 100, latency);
                CHECK_NEAR (b[0][(size_t) at], 0.5, 1.0e-5);
            }
    }
    CHECK (Engine::latencyFor (CrossoverMode::MinimumPhase, Quality::x1, 48000.0) == 0);
}

TEST_CASE ("c: band mix and global mix at 50 % do not comb-filter")
{
    const double sr = 48000.0;
    for (auto mode : kModes)
        for (auto quality : { Quality::x2, Quality::x8 })
        {
            EngineParams p = paramsWithBands (3, mode, quality);
            p.global.mix = 0.5;
            for (int b = 0; b < 3; ++b)
            {
                p.bands[(size_t) b].style = Style::SoftClip; // a memoryless curve: no filters of its own
                p.bands[(size_t) b].drive = 0.02;
                p.bands[(size_t) b].mix = 0.5;
            }

            double low = 1.0e9, high = -1.0e9;
            for (double f : { 50.0, 120.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 9000.0, 15000.0, 18000.0 })
            {
                Engine e;
                e.prepare (sr, 512, 1);
                e.setParams (p);
                Buffer b = sine (1, 24000, f, sr, 0.01f);
                const double reference = rms (b[0], 12000, 24000);
                render (e, b);
                const double db = gainToDb (rms (b[0], 12000, 24000) / reference);
                low = std::min (low, db);
                high = std::max (high, db);
            }
            std::printf ("    %-7s phase, %dx: response %+.5f .. %+.5f dB (target +/-0.5)\n", modeName (mode), oversamplingFactor (quality), low, high);
            CHECK (low >= -0.5 && high <= 0.5);
        }
}

TEST_CASE ("i: bypass is the input delayed by the reported latency")
{
    for (auto mode : kModes)
    {
        EngineParams p = paramsWithBands (3, mode, Quality::x4);
        for (int b = 0; b < 3; ++b)
            p.bands[(size_t) b].drive = 0.7;
        p.global.outputGainDb = -6.0;

        // bypassed from the start
        Engine e;
        e.prepare (48000.0, 512, 2);
        p.global.bypass = true;
        e.setParams (p);
        const Buffer in = noise (2, 24000, 3);
        Buffer out = in;
        render (e, out, 0, 12000);
        const int latency = e.getLatencySamples();
        const double fromStart = residualDb (out, in, latency, latency, 12000);

        // released and engaged again while running: once the fade is over, the same null
        p.global.bypass = false;
        e.setParams (p);
        render (e, out, 12000, 16000);
        const double processed = residualDb (out, in, latency, 15000, 16000);
        p.global.bypass = true;
        e.setParams (p);
        render (e, out, 16000, 24000);
        const double engaged = residualDb (out, in, latency, 16000 + 960, 24000);

        std::printf ("    %-7s phase: bypass residual %.1f dB from the start, %.1f dB after engaging (processed: %.1f dB)\n",
                     modeName (mode), fromStart, engaged, processed);
        CHECK (fromStart <= -120.0);
        CHECK (engaged <= -120.0);
        CHECK (processed > -40.0); // it really was processing in between
    }
}

TFW_MAIN()
