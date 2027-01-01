// CPU cost of the whole engine against the targets of ARCHITECTURE.md 4.8 (acceptance criterion l).
//
// 48 kHz, stereo, 512-sample blocks, white noise at -17 dBFS RMS. Each scenario renders 10 s of
// audio three times and, after a first second to settle, times every callback (setParams(),
// setTransport() and process(), as in the plugin):
//   load    = time spent / duration of the audio, best of the three runs, in percent of one core
//   worst   = the longest single callback; the smallest of the three runs' maxima (what the code
//             needs) and the largest (what happened, interruptions by the system included)

#include "engine/test_engine_util.h"

#include <chrono>

using namespace et;

namespace
{
constexpr double kSampleRate = 48000.0;
constexpr int kBlock = 512, kBlocks = 938, kRuns = 3;

struct Result
{
    double loadPercent, worstMicros, worstMicrosAnyRun;
};

Result measure (const EngineParams& p)
{
    using Clock = std::chrono::steady_clock;
    const Buffer source = noise (2, kBlock * kBlocks, 11);
    Result r { 1.0e9, 1.0e9, 0.0 };

    for (int run = 0; run < kRuns; ++run)
    {
        Engine e;
        e.prepare (kSampleRate, kBlock, 2);
        e.setParams (p);
        Buffer audio = source;
        Transport transport;
        transport.playing = true;

        // one second to settle (fades, compressors), not timed
        render (e, audio, 0, kBlock * 94, kBlock);

        double total = 0.0, worst = 0.0;
        for (int b = 94; b < kBlocks; ++b)
        {
            float* io[2] = { audio[0].data() + b * kBlock, audio[1].data() + b * kBlock };
            transport.ppqPosition = (double) b * kBlock / kSampleRate * 2.0;
            const auto start = Clock::now();
            e.setParams (p);
            e.setTransport (transport);
            e.process (io, 2, kBlock);
            const double seconds = std::chrono::duration<double> (Clock::now() - start).count();
            total += seconds;
            worst = std::max (worst, seconds);
        }
        CHECK (allFinite (audio));

        const double audioSeconds = (double) (kBlocks - 94) * kBlock / kSampleRate;
        r.loadPercent = std::min (r.loadPercent, 100.0 * total / audioSeconds);
        r.worstMicros = std::min (r.worstMicros, worst * 1.0e6);
        r.worstMicrosAnyRun = std::max (r.worstMicrosAnyRun, worst * 1.0e6);
    }
    return r;
}

void report (const char* name, const EngineParams& p, double targetPercent)
{
    const Result r = measure (p);
    std::printf ("  %-58s %7.3f %%   %s %5.1f %%   worst callback %6.1f us (%.1f us)\n", name, r.loadPercent,
                 r.loadPercent < targetPercent ? "within" : "ABOVE ", targetPercent, r.worstMicros, r.worstMicrosAnyRun);
    CHECK (r.loadPercent < targetPercent);
}

EngineParams driven (int numBands, Quality quality, std::initializer_list<Style> styles, double feedback)
{
    EngineParams p = paramsWithBands (numBands, CrossoverMode::MinimumPhase, quality);
    int b = 0;
    for (Style s : styles)
    {
        auto& band = p.bands[(size_t) b++];
        band.style = s;
        band.drive = 0.55;
        band.feedback = feedback;
        band.dynamics = 0.3;    // a typical patch uses the band tools as well
        band.toneTrebleDb = 3.0;
        band.mix = 0.8;
    }
    return p;
}
} // namespace

TEST_CASE ("engine CPU load, 48 kHz stereo, 512-sample blocks (one 10.7 ms callback = 100 %)")
{
    const auto sixStyles = { Style::HotTape, Style::WarmPentode, Style::CrunchAmp, Style::HotStack, Style::Transformer, Style::Diode };

    report ("3 bands, 2x, analog styles (tape, pentode, triode)",
            driven (3, Quality::x2, { Style::SmoothTape, Style::WarmPentode, Style::SoftTriode }, 0.0), 3.0);
    report ("6 bands, 4x", driven (6, Quality::x4, sixStyles, 0.0), 12.0);
    report ("6 bands, 8x, feedback on every band", driven (6, Quality::x8, sixStyles, 0.5), 30.0);
    report ("idle: 6 clean bands, 2x", paramsWithBands (6), 0.5);
    report ("idle: 1 clean band, 2x", paramsWithBands (1), 0.5);

    // Beyond 4.8, for orientation: the same patches with everything moving, and in linear phase.
    EngineParams moving = driven (6, Quality::x8, sixStyles, 0.5);
    for (int b = 0; b < 6; ++b)
    {
        moving.mod.slots[(size_t) b] = { ModSource::Lfo1, target::band (b, BandTarget::Drive), 0.3 };
        moving.mod.slots[(size_t) (6 + b)] = { ModSource::Lfo2, target::band (b, BandTarget::ToneMid), 0.3 };
    }
    moving.mod.slots[12] = { ModSource::Lfo3, target::crossover (2), 0.1 };
    moving.mod.lfos[1].rateHz = 3.0;
    report ("6 bands, 8x, feedback, 13 modulation routings", moving, 30.0);

    EngineParams linear = driven (6, Quality::x4, sixStyles, 0.0);
    linear.global.crossoverMode = CrossoverMode::LinearPhase;
    report ("6 bands, 4x, linear-phase crossover", linear, 12.0);
}

TFW_MAIN()
