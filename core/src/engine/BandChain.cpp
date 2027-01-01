#include "BandChain.h"

namespace ejder::engine
{

namespace
{
// Length of the 0 <-> 1 fades (enable, mute, nonlinear section in / out) and of a style change.
constexpr double kFadeSeconds = 0.010;
constexpr double kStyleFadeSeconds = 0.020;

constexpr double kMeterReleaseSeconds = 0.3;
constexpr float kMeterFloorDb = -100.0f;

// The nonlinear section runs unheard for the oversampler's latency plus this many samples
// before it is faded in, so that the fade never meets the resamplers' start-up.
constexpr int kWarmUpMargin = 16;

// Safety stage behind the down-sampler. StyleProcessor holds its output below +11.1 dBFS at the
// oversampled rate, but band-limiting a clipped wave makes it overshoot: up to +15.9 dBFS was
// measured at the base rate for inputs of +24 dBFS, where ARCHITECTURE.md 4.4 promises +12.
// Samples up to the threshold pass bit for bit; with inputs up to 0 dBFS no style gets beyond
// +7 dBFS (bench_engine_audit_loop peaks), so in normal use this stage does not exist. Above
// the threshold a tanh-shaped knee leads to the ceiling. It is memoryless and not oversampled:
// when it does work, on input far above full scale, a little aliasing is the smaller evil.
constexpr float kSafetyThreshold = 3.0f; // +9.5 dBFS
constexpr float kSafetyCeiling = 3.95f;  // +11.9 dBFS

float safetyLimit (float v) noexcept
{
    const float magnitude = std::abs (v);
    if (! (magnitude > kSafetyThreshold))
        return v;
    constexpr float span = kSafetyCeiling - kSafetyThreshold;
    return std::copysign (kSafetyThreshold + span * std::tanh ((magnitude - kSafetyThreshold) / span), v);
}

float levelToDb (float level) noexcept
{
    return level > 1.0e-5f ? 20.0f * std::log10 (level) : kMeterFloorDb;
}
} // namespace

//======================================================================================
void BandChain::prepare (double newSampleRate, int numChannels)
{
    sampleRate = newSampleRate;
    channels = clampTo (numChannels, 1, kMaxChannels);

    smoothCoeff = smoothingCoeff (sampleRate, kSmoothingSeconds);
    followRate = FollowRate::at (sampleRate);
    loopTuning = &LoopTuning::get();
    fadeStepPerTick = fadeStep (sampleRate, kFadeSeconds);
    styleFadeStepPerTick = fadeStep (sampleRate, kStyleFadeSeconds);
    meterDecayPerTick = std::exp (-(double) kControlBlock / (sampleRate * kMeterReleaseSeconds));

    dynamics.prepare (sampleRate, channels);
    tone.prepare (sampleRate, channels);

    for (auto& os : oversampler)
        os.prepare (kMaxFactor, kControlBlock);

    for (int q = 0; q < kNumQualities; ++q)
    {
        const double rate = sampleRate * (double) oversamplingFactor ((Quality) q);
        for (auto& style : sets[(size_t) q].style)
            style.prepare (rate, sampleRate, kMaxHighBlock, channels);
        sets[(size_t) q].feedback.prepare (rate, kMaxHighBlock, channels);
    }

    for (int ch = 0; ch < kMaxChannels; ++ch)
    {
        dryDelay[ch].prepare (Oversampler::latencyFor (kMaxFactor));
        cleanDelay[ch].prepare (Oversampler::latencyFor (kMaxFactor));
    }

    appliedLowHz = appliedHighHz = 0.0; // the modules have forgotten nothing, but a new rate moves their filters
    appliedLevelDb = 1.0e9;
    setQuality ((Quality) quality);
    retire();
}

void BandChain::setQuality (Quality q) noexcept
{
    quality = clampTo ((int) q, 0, kNumQualities - 1);
    factor = oversamplingFactor ((Quality) quality);
    latency = Oversampler::latencyFor (factor);
    for (auto& os : oversampler)
        os.setFactor (factor);
}

void BandChain::setTargets (const BandTargets& t) noexcept
{
    targets = t;

    dynamics.setAmount (t.dynamics);
    tone.setGains (t.toneDb[ToneStack::Bass], t.toneDb[ToneStack::Mid], t.toneDb[ToneStack::Treble], t.toneDb[ToneStack::Presence]);

    if (t.lowHz != appliedLowHz || t.highHz != appliedHighHz)
    {
        appliedLowHz = t.lowHz;
        appliedHighHz = t.highHz;
        dynamics.setBandRange (t.lowHz, t.highHz);
        tone.setBandRange (t.lowHz, t.highHz);
        if (nonlinearRunning)
            for (auto& style : sets[(size_t) quality].style)
                style.setBandRange (t.lowHz, t.highHz);
    }

    drive.target = t.drive;
    mix.target = t.mix;
    updateMatrixTargets();

    if (nonlinearRunning)
        sets[(size_t) quality].feedback.setParams (t.feedback, feedbackPathHz());
}

// Level, width and pan as one 2 x 2 matrix:
//     width   M = (L + R) / 2,  S = (L - R) / 2,  L' = M + w S,  R' = M - w S
//             i.e. L' = L (1 + w) / 2 + R (1 - w) / 2 and the mirror image for R'
//     pan     constant-power balance: gains sqrt (2) cos / sin of (pan + 1) pi / 4, which is 1 on
//             both sides in the centre and +3 dB / silence at the extremes (L^2 + R^2 = 2 always)
// In mono there is nothing to balance or to widen: the band only has its level.
void BandChain::updateMatrixTargets() noexcept
{
    const auto& t = targets;
    if (t.levelDb == appliedLevelDb && t.pan == appliedPan && t.width == appliedWidth)
        return;
    appliedLevelDb = t.levelDb;
    appliedPan = t.pan;
    appliedWidth = t.width;

    double m[4];
    matrixFor (t.levelDb, t.pan, t.width, m);
    for (int j = 0; j < 4; ++j)
        matrix[j].target = m[j];
}

void BandChain::matrixFor (double levelDb, double pan, double width, double* m) const noexcept
{
    const double level = dbToGain (levelDb);
    if (channels == 1)
    {
        m[0] = level;
        m[1] = m[2] = m[3] = 0.0;
        return;
    }

    const double angle = (pan + 1.0) * (kPi / 4.0);
    const double left = pan == 0.0 ? 1.0 : std::sqrt (2.0) * std::cos (angle);
    const double right = pan == 0.0 ? 1.0 : std::sqrt (2.0) * std::sin (angle);
    const double direct = 0.5 * (1.0 + width), cross = 0.5 * (1.0 - width);
    m[0] = level * left * direct;
    m[1] = level * left * cross;
    m[2] = level * right * cross;
    m[3] = level * right * direct;
}

void BandChain::restart() noexcept
{
    for (int ch = 0; ch < kMaxChannels; ++ch)
    {
        dryDelay[ch].clear();
        cleanDelay[ch].clear();
    }

    enable.snap (targets.enabled ? 1.0 : 0.0);
    mute.snap (targets.audible ? 1.0 : 0.0);
    restartWetPath();
    if (wetPathActive() && nonlinearNeeded())
        startNonlinear (false);

    inputPeak = outputPeak = 0.0f;
}

void BandChain::retire() noexcept
{
    inputPeak = outputPeak = inputLevel = outputLevel = 0.0f;
    meterInputDb.store (kMeterFloorDb, std::memory_order_relaxed);
    meterOutputDb.store (kMeterFloorDb, std::memory_order_relaxed);
    meterDynamicsDb.store (0.0f, std::memory_order_relaxed);
    meterHeat.store (0.0f, std::memory_order_relaxed);
}

void BandChain::restartWetPath() noexcept
{
    dynamics.reset();
    tone.reset();
    drive.snapToTarget();
    mix.snapToTarget();
    for (auto& m : matrix)
        m.snapToTarget();
    driveFollower.snap (drive.end);
    mixFollower.snap (mix.end);
    levelFollower.snap (targets.levelDb);
    panFollower.snap (targets.pan);
    widthFollower.snap (targets.width);

    nonlinearRunning = false;
    nonlinearMix.snap (0.0);
    styleFade.snap (0.0);
    warmUpTicks = 0;
}

void BandChain::startNonlinear (bool withWarmUp) noexcept
{
    NonlinearSet& set = sets[(size_t) quality];
    for (auto& os : oversampler)
        os.reset();

    StyleProcessor& style = set.style[currentStyle];
    style.setStyle (targets.style);
    style.setBandRange (targets.lowHz, targets.highHz);
    style.reset();

    set.feedback.setParams (targets.feedback, feedbackPathHz());
    set.feedback.reset();

    styleFade.snap (0.0);
    feedbackScale.snap (feedbackScaleFor (drive.start, 0.0));
    nonlinearRunning = true;
    warmUpTicks = withWarmUp ? (latency + kWarmUpMargin + kControlBlock - 1) / kControlBlock + 1 : 0;
    nonlinearMix.snap (withWarmUp ? 0.0 : 1.0);
}

//======================================================================================
void BandChain::tick() noexcept
{
    enable.target = targets.enabled ? 1.0 : 0.0;
    if (targets.enabled && enable.isAt (0.0))
        restartWetPath(); // coming back: from a clean slate, under the fade
    enable.tickLinear (fadeStepPerTick);

    mute.target = targets.audible ? 1.0 : 0.0;
    mute.tickLinear (fadeStepPerTick);

    if (! wetPathActive())
    {
        nonlinearRunning = false;
        return;
    }

    tickParameter (drive, driveFollower, targets.driveModulated, smoothCoeff, followRate, 1.0);
    tickParameter (mix, mixFollower, targets.mixModulated, smoothCoeff, followRate, 1.0);

    if (targets.matrixModulated)
    {
        // Level, pan and width are followed one by one, in their own units, and the matrix is
        // made from the result: following its four products would bend a pan sweep.
        double m[4];
        matrixFor (levelFollower.next (targets.levelDb, 48.0 * followRate.step, followRate.coeff),
                   panFollower.next (targets.pan, 2.0 * followRate.step, followRate.coeff),
                   widthFollower.next (targets.width, 2.0 * followRate.step, followRate.coeff), m);
        for (int j = 0; j < 4; ++j)
        {
            matrix[j].start = matrix[j].end;
            matrix[j].end = m[j];
        }
    }
    else
    {
        for (auto& m : matrix)
            m.tickSmooth (smoothCoeff);
        levelFollower.snap (targets.levelDb);
        panFollower.snap (targets.pan);
        widthFollower.snap (targets.width);
    }

    tickNonlinear();
}

void BandChain::tickNonlinear() noexcept
{
    const bool needed = nonlinearNeeded();
    if (needed && ! nonlinearRunning)
        startNonlinear (true);
    if (! nonlinearRunning)
        return;

    NonlinearSet& set = sets[(size_t) quality];

    // Style changes cross-fade two processors at the oversampled rate. A change that arrives
    // while one is under way waits for it to finish.
    if (styleFade.isAt (1.0))
    {
        currentStyle ^= 1;
        styleFade.snap (0.0);
    }
    if (styleFade.isAt (0.0) && set.style[currentStyle].getStyle() != targets.style)
    {
        if (nonlinearMix.isAt (0.0))
        {
            set.style[currentStyle].setStyle (targets.style); // unheard: nothing to fade
        }
        else
        {
            StyleProcessor& incoming = set.style[currentStyle ^ 1];
            incoming.setStyle (targets.style);
            incoming.setBandRange (targets.lowHz, targets.highHz);
            incoming.reset();
            styleFade.target = 1.0;
        }
    }
    styleFade.tickLinear (styleFadeStepPerTick);

    feedbackScale.start = feedbackScaleFor (drive.start, styleFade.start);
    feedbackScale.end = feedbackScaleFor (drive.end, styleFade.end);

    if (warmUpTicks > 0)
        --warmUpTicks;
    nonlinearMix.target = needed && warmUpTicks == 0 ? 1.0 : 0.0;
    nonlinearMix.tickLinear (fadeStepPerTick);

    if (! needed && nonlinearMix.isAt (0.0))
        nonlinearRunning = false; // faded out completely: stop computing it
}

void BandChain::publishMeters (float inputPeakOfBlock, double inputGain) noexcept
{
    const float decay = (float) meterDecayPerTick;
    inputLevel = std::max (inputPeakOfBlock * (float) std::abs (inputGain), inputLevel * decay);
    outputLevel = std::max (outputPeak, outputLevel * decay);
    outputPeak = 0.0f;

    const bool wet = wetPathActive();
    meterInputDb.store (levelToDb (inputLevel), std::memory_order_relaxed);
    meterOutputDb.store (levelToDb (outputLevel), std::memory_order_relaxed);
    meterDynamicsDb.store (wet ? dynamics.getGainDb() : 0.0f, std::memory_order_relaxed);
    meterHeat.store (wet && nonlinearRunning ? sets[(size_t) quality].style[currentStyle].getHeat() * (float) nonlinearMix.end : 0.0f,
                     std::memory_order_relaxed);
}

//======================================================================================
void BandChain::process (const float* const* in, int k0, int n, const ControlRamp& inputGain, const MixBus& bus, Scratch& s) noexcept
{
    const size_t bytes = (size_t) n * sizeof (float);

    for (int ch = 0; ch < channels; ++ch)
    {
        inputPeak = std::max (inputPeak, peakOf (in[ch], n));

        dryDelay[ch].process (in[ch], s.dry[ch], n, latency);
        if (bus.wantDry)
            for (int i = 0; i < n; ++i)
                bus.dry[ch][i] += s.dry[ch][i];

        std::memcpy (s.wet[ch], in[ch], bytes);
        applyGain (s.wet[ch], n, inputGain, k0);
    }

    const bool wet = wetPathActive();
    if (wet)
    {
        float* io[kMaxChannels] = { s.wet[0], s.wet[1] };
        dynamics.process (io, channels, n);
    }

    // The clean path is fed whether it is heard or not: whenever the band or its nonlinear
    // section is switched, the signal to fade against must already be there.
    for (int ch = 0; ch < channels; ++ch)
        cleanDelay[ch].process (s.wet[ch], s.clean[ch], n, latency);

    float* out[kMaxChannels] = { s.dry[0], s.dry[1] };
    if (wet)
    {
        float* section[kMaxChannels] = { s.clean[0], s.clean[1] };

        if (nonlinearRunning)
        {
            runNonlinear (s, k0, n);
            if (! nonlinearMix.isAt (0.0))
                for (int ch = 0; ch < channels; ++ch)
                    fadeTowards (section[ch], s.wet[ch], n, nonlinearMix, k0);
        }

        tone.process (section, channels, n);

        if (! mix.isAt (1.0))
        {
            for (int ch = 0; ch < channels; ++ch)
            {
                float* gainedDry = s.wet[ch]; // free again: the section has left it
                std::memcpy (gainedDry, s.dry[ch], bytes);
                applyGain (gainedDry, n, inputGain, k0);
                fadeFrom (section[ch], gainedDry, n, mix, k0);
            }
        }

        applyMatrix (section, n, k0);

        if (! enable.isAt (1.0))
            for (int ch = 0; ch < channels; ++ch)
                fadeFrom (section[ch], s.dry[ch], n, enable, k0);

        out[0] = section[0];
        out[1] = section[1];
    }

    float peak = 0.0f;
    for (int ch = 0; ch < channels; ++ch)
    {
        peak = std::max (peak, peakOf (out[ch], n));
        accumulate (bus.wet[ch], out[ch], n, mute, k0);
    }
    outputPeak = std::max (outputPeak, peak * (float) std::max (mute.start, mute.end));
}

// THE LOOP GAIN OF THE FEEDBACK PATH
//   ARCHITECTURE.md 4.1 closes the feedback loop around the style alone, with the level
//   compensation behind it. StyleProcessor applies its compensation internally, so what the
//   FeedbackPath receives is the compensated output, and the style adds what it gets back behind
//   its drive gain. Fed back as it is, the loop gain would be (feedback amount) x (compensation):
//   +16 dB at low drive for a style whose drive gain starts at -16 dB - a howl at the safety
//   limiter's ceiling that never dies away, from a few percent of feedback on - and -15 dB at
//   full drive, where 100 % of feedback would no longer ring at all.
//   The fed-back signal is therefore multiplied by 1 / compensation on its way into the style.
//   The loop gain is then the amount times the small-signal gain of the style's core (1 for most
//   styles; where the core's voicing has more than that at some frequency, the signal is divided
//   by that as well, see LoopTuning.h) at every drive setting, as FeedbackPath assumes, while its limiter still works on
//   the compensated signal: what comes back never exceeds what a full-scale input would put in
//   front of the nonlinearity, so a ringing band stays near full scale at any drive setting.
//   During a style change the two styles' factors are blended like their outputs.
double BandChain::feedbackScaleFor (double driveValue, double fade) const noexcept
{
    const NonlinearSet& set = sets[(size_t) quality];
    const double rate = sampleRate * (double) factor;
    auto inverse = [this, driveValue, rate] (const StyleProcessor& style) noexcept
    {
        return dbToGain (-(double) StyleProcessor::compensationDb (style.getStyle(), (float) driveValue))
               * loopTuning->loopGainScaleFor (style.getStyle(), driveValue, rate);
    };
    const double current = inverse (set.style[currentStyle]);
    return fade > 0.0 ? current + fade * (inverse (set.style[currentStyle ^ 1]) - current) : current;
}

// s.wet (the signal after the dynamics) -> up-sample -> style with feedback -> down-sample -> s.wet
void BandChain::runNonlinear (Scratch& s, int k0, int n) noexcept
{
    NonlinearSet& set = sets[(size_t) quality];
    StyleProcessor& current = set.style[currentStyle];
    StyleProcessor& incoming = set.style[currentStyle ^ 1];
    const bool changingStyle = ! styleFade.isAt (0.0);
    const int total = n * factor;

    for (int ch = 0; ch < channels; ++ch)
        oversampler[ch].upsample (s.wet[ch], s.high[ch], n);

    // Drive and style fade move on straight lines through the control block. They are evaluated
    // in double precision from the position inside the block, so that a host block boundary in
    // the middle changes nothing (see StyleProcessor::processPrecise).
    const double driveStart = drive.at (k0), driveSpan = drive.at (k0 + n) - driveStart;
    const double fadeStart = styleFade.at (k0), fadeSpan = styleFade.at (k0 + n) - fadeStart;
    const double perSample = 1.0 / (double) total;
    const double scaleSpan = feedbackScale.end - feedbackScale.start, perControlBlock = 1.0 / (double) (kControlBlock * factor);

    for (int done = 0; done < total;)
    {
        // The feedback loop is closed chunk by chunk: at most one trip around the loop at a time.
        int count = total - done;
        const bool feedbackOn = set.feedback.isActive();
        float* feedback[kMaxChannels] = { s.feedback[0], s.feedback[1] };
        if (feedbackOn)
        {
            count = std::min (count, set.feedback.maxChunk());
            set.feedback.read (feedback, channels, count);

            // The scale of a sample is computed from its position in the control block alone (a
            // whole number), so it is the same to the last bit however the block is cut up.
            const int position = k0 * factor + done;
            const float constantScale = (float) feedbackScale.end;
            for (int ch = 0; ch < channels; ++ch)
            {
                if (scaleSpan == 0.0)
                    for (int i = 0; i < count; ++i)
                        feedback[ch][i] *= constantScale;
                else
                    for (int i = 0; i < count; ++i)
                        feedback[ch][i] *= (float) (feedbackScale.start + scaleSpan * ((double) (position + i) * perControlBlock));
            }
        }
        const float* const* feedbackIn = feedbackOn ? feedback : nullptr;

        float* io[kMaxChannels] = { s.high[0] + done, s.high[1] + done };
        const double d0 = driveStart + driveSpan * ((double) done * perSample);
        const double d1 = driveStart + driveSpan * ((double) (done + count) * perSample);

        if (changingStyle)
        {
            float* other[kMaxChannels] = { s.incoming[0], s.incoming[1] };
            for (int ch = 0; ch < channels; ++ch)
                std::memcpy (other[ch], io[ch], (size_t) count * sizeof (float));

            current.processPrecise (io, channels, count, d0, d1, feedbackIn);
            incoming.processPrecise (other, channels, count, d0, d1, feedbackIn);

            const double f0 = fadeStart + fadeSpan * ((double) done * perSample), slope = fadeSpan * perSample;
            for (int ch = 0; ch < channels; ++ch)
                for (int i = 0; i < count; ++i)
                    io[ch][i] += (float) (f0 + slope * (double) i) * (other[ch][i] - io[ch][i]);
        }
        else
        {
            current.processPrecise (io, channels, count, d0, d1, feedbackIn);
        }

        if (feedbackOn)
            set.feedback.write (io, channels, count);
        done += count;
    }

    for (int ch = 0; ch < channels; ++ch)
    {
        oversampler[ch].downsample (s.high[ch], s.wet[ch], n);
        if (peakOf (s.wet[ch], n) > kSafetyThreshold)
            for (int i = 0; i < n; ++i)
                s.wet[ch][i] = safetyLimit (s.wet[ch][i]);
    }
}

void BandChain::applyMatrix (float* const* io, int n, int k0) const noexcept
{
    if (channels == 1)
    {
        applyGain (io[0], n, matrix[0], k0);
        return;
    }

    const bool constant = matrix[0].isConstant() && matrix[1].isConstant() && matrix[2].isConstant() && matrix[3].isConstant();
    if (constant && matrix[1].end == 0.0 && matrix[2].end == 0.0)
    {
        // No cross-talk between the channels: two plain gains (and nothing at all at unity).
        applyGain (io[0], n, matrix[0], k0);
        applyGain (io[1], n, matrix[3], k0);
        return;
    }

    double slope[4];
    for (int j = 0; j < 4; ++j)
        slope[j] = (matrix[j].end - matrix[j].start) * (1.0 / kControlBlock);

    float* left = io[0];
    float* right = io[1];
    for (int i = 0; i < n; ++i)
    {
        const double k = (double) (k0 + i);
        const float l = left[i], r = right[i];
        left[i] = (float) (matrix[0].start + slope[0] * k) * l + (float) (matrix[1].start + slope[1] * k) * r;
        right[i] = (float) (matrix[2].start + slope[2] * k) * l + (float) (matrix[3].start + slope[3] * k) * r;
    }
}

} // namespace ejder::engine
