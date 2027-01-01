// Audit regression tests of how the engine treats modulated parameters:
//   - fast modulation arrives at (nearly) its full depth, and jumps of a square LFO still do not click;
//   - a band whose drive is swung down to 0 by an LFO keeps its nonlinear section in the path;
//   - the safety stage behind the down-sampler holds +12 dBFS and is not there in normal use.

#include "audit_util.h"

using namespace audit;

namespace
{
constexpr double kRate = 48000.0;

std::vector<float> runMono (const EngineParams& p, std::vector<float> x, int blockSize = 512)
{
    Engine engine;
    engine.prepare (kRate, 512, 1);
    engine.setParams (p);
    Buffer b (1, std::move (x));
    render (engine, b, blockSize);
    return b[0];
}

struct Range
{
    double lo = 1.0e9, hi = -1.0e9, maxStep = 0.0;
};

Range rangeOf (const std::vector<float>& x, double fromSeconds)
{
    Range r;
    for (size_t i = (size_t) (fromSeconds * kRate); i < x.size(); ++i)
    {
        r.lo = std::min (r.lo, (double) x[i]);
        r.hi = std::max (r.hi, (double) x[i]);
        r.maxStep = std::max (r.maxStep, (double) std::abs (x[i] - x[i - 1]));
    }
    return r;
}

EngineParams withLfo (LfoShape shape, double rateHz, int target, double depth)
{
    EngineParams p;
    p.mod.lfos[0].shape = shape;
    p.mod.lfos[0].rateHz = rateHz;
    p.mod.slots[0] = { ModSource::Lfo1, target, depth };
    return p;
}
} // namespace

// A constant input makes the gain trajectory itself the output. Before the audit a 5 ms one-pole
// took 4 dB off the depth of a 40 Hz LFO (and 3.5 dB more for the level, pan and width matrix).
TEST_CASE ("a 40 Hz LFO reaches its depth on gain, level and mix")
{
    const std::vector<float> dc ((size_t) kRate, 0.5f);

    for (int target : { target::outputGain, target::band (0, BandTarget::Level) })
    {
        const Range r = rangeOf (runMono (withLfo (LfoShape::Sine, 40.0, target, 0.25), dc), 0.2); // +/-12 dB
        CHECK_MSG (gainToDb (r.hi / 0.5) > 11.0 && gainToDb (r.hi / 0.5) < 12.05, "target %d: top %.2f dB", target, gainToDb (r.hi / 0.5));
        CHECK_MSG (gainToDb (r.lo / 0.5) < -11.0 && gainToDb (r.lo / 0.5) > -12.05, "target %d: bottom %.2f dB", target, gainToDb (r.lo / 0.5));
    }

    // Global mix between the dry sum (0.5) and a band at -24 dB (0.0315): the whole way at 40 Hz.
    EngineParams p = withLfo (LfoShape::Sine, 40.0, target::globalMix, 0.5);
    p.global.mix = 0.5;
    p.bands[0].levelDb = -24.0;
    const Range r = rangeOf (runMono (p, dc), 0.2);
    const double span = 0.5 - 0.5 * dbToGain (-24.0);
    CHECK_MSG ((r.hi - r.lo) / span > 0.93, "global mix covers %.1f %% of its range", 100.0 * (r.hi - r.lo) / span);

    // Without modulation nothing has changed: a step of the knob still takes its 5 ms.
    Engine engine;
    engine.prepare (kRate, 512, 1);
    EngineParams q;
    engine.setParams (q);
    Buffer b (1, std::vector<float> (4800, 0.5f));
    render (engine, b, 0, 2400, 32);
    q.global.outputGainDb = -24.0;
    engine.setParams (q);
    render (engine, b, 2400, 4800, 32);
    const double after5ms = (b[0][2400 + 240 + 32] - 0.5 * dbToGain (-24.0)) / (0.5 - 0.5 * dbToGain (-24.0));
    CHECK_NEAR (after5ms, std::exp (-1.0), 0.06);
}

TEST_CASE ("jumps of a square LFO become ramps, not clicks; a smooth LFO leaves no zipper noise")
{
    const std::vector<float> dc ((size_t) kRate, 0.5f);
    // A swing of 24 dB: the steepest sample-to-sample step must stay that of a ramp of about 3 ms.
    for (int target : { target::outputGain, target::band (0, BandTarget::Level) })
    {
        const Range r = rangeOf (runMono (withLfo (LfoShape::Square, 5.0, target, 0.25), dc), 0.2);
        CHECK_MSG (gainToDb (r.hi / 0.5) > 11.9 && gainToDb (r.lo / 0.5) < -11.9, "target %d: square swing %.2f .. %.2f dB", target,
                   gainToDb (r.lo / 0.5), gainToDb (r.hi / 0.5));
        CHECK_MSG (r.maxStep < (r.hi - r.lo) / 40.0, "target %d: step %.4f of a swing of %.4f", target, r.maxStep, r.hi - r.lo);
    }

    // 1 kHz under a 40 Hz, +/-6 dB tremolo: its side bands die out within a few hundred Hz, so
    // whatever lies further than 1.2 kHz from the tone is the control rate showing through.
    const int bin = oddBin (1000.0, kRate);
    const auto out = runMono (withLfo (LfoShape::Sine, 40.0, target::outputGain, 0.125), coherentSine (bin, 0.25));
    const Spectrum s (std::vector<float> (out.end() - kFftSize, out.end()), bin);
    double worst = 0.0;
    for (int k = 1; k < (int) s.magnitude.size(); ++k)
        if (std::abs (k - bin) > (int) (1200.0 * kFftSize / kRate))
            worst = std::max (worst, s.magnitude[(size_t) k]);
    std::printf ("  zipper lines under a 40 Hz tremolo: %.1f dB below the tone\n", -gainToDb (worst / s.magnitude[(size_t) bin]));
    CHECK (gainToDb (worst / s.magnitude[(size_t) bin]) < -70.0);
}

// Reference: the same band with a feedback amount of one millionth, which is inaudible (loop gain
// 4e-6) but keeps the nonlinear section in the path by the old rule as well.
TEST_CASE ("an LFO that takes the drive down to 0 does not switch the nonlinear section out")
{
    for (Style style : { Style::SoftTriode, Style::LeadAmp, Style::Fuzz })
    {
        EngineParams p = withLfo (LfoShape::SawUp, 8.0, target::band (0, BandTarget::Drive), 0.6); // 0 for half of every cycle
        p.bands[0].style = style;
        const auto in = sine (1, 48000, 220.0, kRate, 0.25f)[0];
        const auto out = runMono (p, in);
        p.bands[0].feedback = 1.0e-6;
        const auto reference = runMono (p, in);

        double difference = 0.0, level = 0.0;
        for (size_t i = 9600; i < out.size(); ++i)
        {
            difference = std::max (difference, (double) std::abs (out[i] - reference[i]));
            level = std::max (level, (double) std::abs (reference[i]));
        }
        CHECK_MSG (gainToDb (difference / level) < -80.0, "%s: differs from the section staying in by %.1f dB", styleInfo (style).name,
                   gainToDb (difference / level));
    }

    // Without modulation, drive 0 and feedback 0 still mean the dry tap, bit for bit.
    EngineParams clean;
    clean.bands[0].style = Style::Fuzz;
    Buffer in = noise (1, 20000, 4);
    const auto out = runMono (clean, in[0]);
    const int latency = Engine::latencyFor (CrossoverMode::MinimumPhase, Quality::x2, kRate);
    CHECK (residualDb (Buffer (1, out), in, latency, 0) <= -399.0);
}

TEST_CASE ("safety stage: +12 dBFS holds behind the down-sampler, and it is absent in normal use")
{
    // The hottest cases the audit found: +24 dBFS into Rectify, Decimate, Transformer, Exciter.
    Random random (5);
    std::vector<float> hot (24000), square (24000);
    for (size_t i = 0; i < hot.size(); ++i)
    {
        hot[i] = (float) (dbToGain (24.0) * random.range (-1.0, 1.0));
        square[i] = (float) (dbToGain (24.0) * ((i / 24) % 2 == 0 ? 1.0 : -1.0));
    }
    for (int s = 0; s < kNumStyles; ++s)
        for (int q = 0; q < kNumQualities; ++q)
            for (const auto* in : { &hot, &square })
            {
                const Buffer b (1, runMono (oneBand ((Style) s, 1.0, (Quality) q), *in));
                CHECK_MSG (peak (b) < dbToGain (12.0), "%s %dx: %.2f dBFS", kStyleInfo[s].name, 1 << q, gainToDb (peak (b)));
            }

    // Full-scale noise at full drive stays more than 2 dB under the stage's threshold of +9.5 dBFS.
    for (auto& v : hot)
        v *= (float) dbToGain (-24.0);
    double top = 0.0;
    for (int s = 0; s < kNumStyles; ++s)
        for (double drive : { 0.3, 0.7, 1.0 })
            top = std::max (top, peak (Buffer (1, runMono (oneBand ((Style) s, drive, Quality::x2), hot))));
    CHECK_MSG (top < dbToGain (7.5), "full-scale noise peaks at %.2f dBFS", gainToDb (top));
}

TFW_MAIN()
