// Acceptance criterion h: no clicks.
//
// The input is a steady 220 Hz sine, so the output is smooth before and after every change, and a
// click shows up as a jump from one sample to the next. The measure is the largest
// sample-to-sample step. THE BOUND for the time around a change:
//
//     step <= 1.2 * max (largest step before, largest step after) + 2 * peak / (5 ms of samples)
//
// The first term is what the steady signal does anyway on either side (with 20 % of margin for
// the blend of the two). The second is what a smooth fade may add: a linear fade of a signal
// with the given peak over the engine's shortest fade time, 5 ms, changes it by peak / (5 ms) per
// sample; twice that is allowed. At 48 kHz this adds up to about 4.5 % of the peak, of which
// 2.9 % is the sine itself: a discontinuity of 2 % of the peak (-34 dB) already fails.

#include "engine/test_engine_util.h"

#include <functional>

using namespace et;

namespace
{
constexpr double kSampleRate = 48000.0;
constexpr int kEventAt = 24000;  // 0.5 s of steady state first
constexpr int kSettle = 9600;    // 200 ms: every fade of the engine is over well before
constexpr int kWindow = 4800;    // length of the steady-state windows before and after

using Edit = std::function<void (EngineParams&)>;

EngineParams basePatch()
{
    EngineParams p = paramsWithBands (3);
    for (int b = 0; b < 3; ++b)
    {
        p.bands[(size_t) b].style = Style::WarmPentode;
        p.bands[(size_t) b].drive = 0.175; // +2.4 dB into the pair: the operating point these bounds were set for (0.4 before the re-voicing)
    }
    return p;
}

/** Largest step around the change divided by the bound: a result up to 1 passes. */
double stepOverBound (const Buffer& out, int changeEnd)
{
    const double before = maxStep (out, kEventAt - kWindow, kEventAt);
    const double after = maxStep (out, changeEnd + kSettle, changeEnd + kSettle + kWindow);
    const double during = maxStep (out, kEventAt, changeEnd + kSettle);
    const double bound = 1.2 * std::max (before, after) + 2.0 * peak (out) / (0.005 * kSampleRate);
    return during / bound;
}

double worstRatio = 0.0;

void check (const char* name, double ratio)
{
    worstRatio = std::max (worstRatio, ratio);
    std::printf ("    %-44s %5.1f %% of the bound\n", name, 100.0 * ratio);
    CHECK_MSG (ratio <= 1.0, "%s: step is %.2f times the bound", name, ratio);
}

/** A change made at once, in the middle of a block sequence. */
void instant (const char* name, const Edit& before, const Edit& after)
{
    EngineParams p = basePatch();
    if (before)
        before (p);
    Engine e;
    e.prepare (kSampleRate, 256, 2);
    e.setParams (p);
    Buffer out = sine (2, kEventAt + kSettle + kWindow, 220.0, kSampleRate, 0.5f, 0.4);
    render (e, out, 0, kEventAt, 256);
    after (p);
    e.setParams (p);
    render (e, out, kEventAt, (int) out[0].size(), 256);
    CHECK (allFinite (out));
    check (name, stepOverBound (out, kEventAt));
}

/** A parameter moved through its range in 0.4 s, with a new value every 64 samples. */
void sweep (const char* name, const std::function<void (EngineParams&, double)>& set)
{
    constexpr int kLength = 19200;
    EngineParams p = basePatch();
    set (p, 0.0);
    Engine e;
    e.prepare (kSampleRate, 64, 2);
    e.setParams (p);
    Buffer out = sine (2, kEventAt + kLength + kSettle + kWindow, 220.0, kSampleRate, 0.5f, 0.4);
    for (int pos = 0; pos < (int) out[0].size(); pos += 64)
    {
        set (p, clampTo ((double) (pos - kEventAt) / kLength, 0.0, 1.0));
        e.setParams (p);
        render (e, out, pos, pos + 64, 64);
    }
    CHECK (allFinite (out));
    check (name, stepOverBound (out, kEventAt + kLength));
}
} // namespace

TEST_CASE ("h: sweeping drive, mix, level and a crossover frequency")
{
    sweep ("drive 0 -> 1 (band 2)", [] (EngineParams& p, double t) { p.bands[1].drive = t; });
    sweep ("drive 1 -> 0 (all bands)", [] (EngineParams& p, double t) { for (auto& b : p.bands) b.drive = 1.0 - t; });
    sweep ("band mix 1 -> 0", [] (EngineParams& p, double t) { p.bands[1].mix = 1.0 - t; });
    sweep ("global mix 0 -> 1", [] (EngineParams& p, double t) { p.global.mix = t; });
    sweep ("level +12 -> -24 dB", [] (EngineParams& p, double t) { p.bands[1].levelDb = 12.0 - 36.0 * t; });
    sweep ("pan and width", [] (EngineParams& p, double t) { p.bands[1].pan = 2.0 * t - 1.0; p.bands[1].width = 2.0 * t; });
    sweep ("crossover 1: 60 -> 2000 Hz, through the tone", [] (EngineParams& p, double t) { p.global.crossoverHz[0] = 60.0 * std::pow (2000.0 / 60.0, t); });
    sweep ("crossover 1, linear phase", [] (EngineParams& p, double t) {
        p.global.crossoverMode = CrossoverMode::LinearPhase;
        p.global.crossoverHz[0] = 60.0 * std::pow (2000.0 / 60.0, t);
    });
    // The resonance is tuned to the tone, so the loop rings at full strength at the top.
    sweep ("feedback 0 -> 1 at 220 Hz", [] (EngineParams& p, double t) { p.bands[1].feedbackFreqHz = 220.0; p.bands[1].feedback = t; });
    sweep ("feedback 1 -> 0 and 220 -> 3000 Hz", [] (EngineParams& p, double t) {
        p.bands[1].feedbackFreqHz = 220.0 * std::pow (3000.0 / 220.0, t);
        p.bands[1].feedback = 1.0 - t;
    });
    sweep ("dynamics and tone", [] (EngineParams& p, double t) { p.bands[1].dynamics = 2.0 * t - 1.0; p.bands[1].toneMidDb = 12.0 * t; });
}

TEST_CASE ("h: switching style, quality, crossover mode, slope and the number of bands")
{
    instant ("style: Warm Pentode -> Hard Clip", nullptr, [] (EngineParams& p) { p.bands[1].style = Style::HardClip; });
    instant ("style: Warm Pentode -> Lead Amp", nullptr, [] (EngineParams& p) { p.bands[1].style = Style::LeadAmp; });
    instant ("style: Sine Fold -> Smooth Tape", [] (EngineParams& p) { p.bands[1].style = Style::SineFold; }, [] (EngineParams& p) { p.bands[1].style = Style::SmoothTape; });
    instant ("quality 2x -> 8x", nullptr, [] (EngineParams& p) { p.global.quality = Quality::x8; });
    instant ("quality 8x -> 1x", [] (EngineParams& p) { p.global.quality = Quality::x8; }, [] (EngineParams& p) { p.global.quality = Quality::x1; });
    instant ("crossover minimum -> linear phase", nullptr, [] (EngineParams& p) { p.global.crossoverMode = CrossoverMode::LinearPhase; });
    instant ("crossover linear -> minimum phase", [] (EngineParams& p) { p.global.crossoverMode = CrossoverMode::LinearPhase; },
             [] (EngineParams& p) { p.global.crossoverMode = CrossoverMode::MinimumPhase; });
    instant ("slope 24 -> 48 dB/oct", nullptr, [] (EngineParams& p) { p.global.crossoverSlope = CrossoverSlope::dB48; });
    instant ("bands 3 -> 5", nullptr, [] (EngineParams& p) { p.global.numBands = 5; });
    instant ("bands 3 -> 1", nullptr, [] (EngineParams& p) { p.global.numBands = 1; });
    instant ("split: band 2 becomes bands 2 and 3", nullptr, [] (EngineParams& p) {
        p.global.numBands = 4;
        p.bands[3] = p.bands[2];
        p.bands[2] = p.bands[1];
        p.global.crossoverHz = { 120.0, 250.0, 500.0, 6000.0, 12000.0 };
    });
}

TEST_CASE ("h: toggling mute, solo, enabled and bypass, and jumps of smoothed parameters")
{
    const Edit muteOn = [] (EngineParams& p) { p.bands[1].mute = true; }, muteOff = [] (EngineParams& p) { p.bands[1].mute = false; };
    const Edit soloOn = [] (EngineParams& p) { p.bands[0].solo = true; }, soloOff = [] (EngineParams& p) { p.bands[0].solo = false; };
    const Edit bandOff = [] (EngineParams& p) { p.bands[1].enabled = false; }, bandOn = [] (EngineParams& p) { p.bands[1].enabled = true; };
    const Edit bypassOn = [] (EngineParams& p) { p.global.bypass = true; }, bypassOff = [] (EngineParams& p) { p.global.bypass = false; };

    instant ("mute on", nullptr, muteOn);
    instant ("mute off", muteOn, muteOff);
    instant ("solo on", nullptr, soloOn);
    instant ("solo off", soloOn, soloOff);
    instant ("band disabled", nullptr, bandOff);
    instant ("band enabled", bandOff, bandOn);
    instant ("bypass on", nullptr, bypassOn);
    instant ("bypass off", bypassOn, bypassOff);
    instant ("bypass on, linear phase 8x", [] (EngineParams& p) { p.global.crossoverMode = CrossoverMode::LinearPhase; p.global.quality = Quality::x8; }, bypassOn);
    instant ("quality change while bypassed", bypassOn, [] (EngineParams& p) { p.global.quality = Quality::x4; });

    instant ("drive 0.4 -> 0 (section leaves the path)", nullptr, [] (EngineParams& p) { for (auto& b : p.bands) b.drive = 0.0; });
    instant ("drive 0 -> 0.9 (section enters the path)", [] (EngineParams& p) { for (auto& b : p.bands) b.drive = 0.0; },
             [] (EngineParams& p) { for (auto& b : p.bands) b.drive = 0.9; });
    instant ("level 0 -> -24 dB", nullptr, [] (EngineParams& p) { p.bands[1].levelDb = -24.0; });
    instant ("global mix 1 -> 0", nullptr, [] (EngineParams& p) { p.global.mix = 0.0; });
    instant ("input +12 dB, output -12 dB", nullptr, [] (EngineParams& p) { p.global.inputGainDb = 12.0; p.global.outputGainDb = -12.0; });
    instant ("pan -1 -> +1", [] (EngineParams& p) { p.bands[1].pan = -1.0; }, [] (EngineParams& p) { p.bands[1].pan = 1.0; });

    std::printf ("    worst of all changes: %.1f %% of the bound\n", 100.0 * worstRatio);
}

TFW_MAIN()
