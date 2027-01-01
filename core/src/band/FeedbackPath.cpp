#include "ejder/FeedbackPath.h"

#include <complex>

namespace ejder
{

namespace
{
constexpr double kAmountRampSeconds = 0.02;
constexpr double kFreqRampSeconds = 0.005;
constexpr double kTicksPerSecond = 3000.0;

// Corners of the two filters relative to the resonance. With the pair placed symmetrically
// around it their combined gain peaks at the resonance itself, so normalising the loop gain
// there cannot push another frequency over the edge.
constexpr double kHighpassRatio = 0.25;
constexpr double kLowpassRatio = 4.0;
constexpr double kMaxLowpassFraction = 0.45; // of the processing rate

// The loop gain is divided by what filters and interpolator lose at the resonance, so that the
// amount means the same ring time at every tuning. Close to Nyquist the interpolator loses a
// lot; the correction is limited, and resonances up there simply ring a little shorter.
constexpr double kMaxNormalisation = 1.6;

// The interpolator reads the samples 1 .. 4 behind a delay of 2.x, and the newest sample it may
// touch is the one written last: 2 samples is the shortest loop.
constexpr double kMinDelay = 2.0;

constexpr float kStoreLimit = 32.0f; // +30 dBFS: far beyond where the limiter is flat anyway

// A ringing loop decays geometrically and would spend a long time in the denormal range before
// it reaches zero. Whatever is below this (-600 dBFS) is silence.
constexpr double kSilence = 1.0e-30;

/** Clamp that also maps NaN to the lower bound. */
double clampFinite (double v, double lo, double hi) noexcept
{
    return v >= lo ? (v <= hi ? v : hi) : lo;
}

/** Weights of the 4-point Lagrange interpolator for a point t in [0, 1) between the samples at
    delays d and d + 1; the four samples used are at delays d - 1, d, d + 1 and d + 2. */
struct LagrangeWeights
{
    double newer, at0, at1, older;

    explicit LagrangeWeights (double t) noexcept
        : newer (-t * (t - 1.0) * (t - 2.0) / 6.0),
          at0 ((t + 1.0) * (t - 1.0) * (t - 2.0) * 0.5),
          at1 (-(t + 1.0) * t * (t - 2.0) * 0.5),
          older ((t + 1.0) * t * (t - 1.0) / 6.0)
    {
    }

    /** Frequency response relative to the sample at delay d; zInv = exp (-j w). */
    std::complex<double> response (std::complex<double> zInv) const noexcept
    {
        return newer * std::conj (zInv) + at0 + zInv * (at1 + older * zInv);
    }
};
} // namespace

//======================================================================================
double FeedbackPath::loopGainFor (double amountValue) noexcept
{
    return -std::expm1 (clampFinite (amountValue, 0.0, 1.0) * std::log (1.0 - kMaxLoopGain));
}

float FeedbackPath::limit (float v) noexcept
{
    // Linear up to t = 0.5, then the parabola that leaves it with slope 1 and arrives at exactly
    // 1.0 with slope 0 at |v| = 2 - t, flat from there on.
    constexpr float t = (float) kLimiterLinearRange;
    const float a = std::min (std::abs (v), 2.0f - t);
    const float excess = std::max (a - t, 0.0f);
    return std::copysign (a - excess * excess * (0.25f / (1.0f - t)), v);
}

/** Everything that depends on the tuning: filter coefficients, the delay that puts the first
    resonance exactly on freqHz, and the gain the path loses there. */
FeedbackPath::Loop FeedbackPath::designLoop (double freqHz) const noexcept
{
    const double f = std::min (freqHz, 0.49 * sampleRate);
    const double w = kTwoPi * f / sampleRate;

    Loop l;
    l.highpassCoeff = -std::expm1 (-kTwoPi * kHighpassRatio * f / sampleRate);
    l.lowpassCoeff = -std::expm1 (-kTwoPi * std::min (kLowpassRatio * f, kMaxLowpassFraction * sampleRate) / sampleRate);

    // The filters as they are computed in read():  low = a / (1 - (1 - a) z^-1),  high = 1 - low.
    const std::complex<double> zInv = std::polar (1.0, -w);
    const std::complex<double> highpass = 1.0 - l.highpassCoeff / (1.0 - (1.0 - l.highpassCoeff) * zInv);
    const std::complex<double> lowpass = l.lowpassCoeff / (1.0 - (1.0 - l.lowpassCoeff) * zInv);
    const std::complex<double> filters = highpass * lowpass;

    // Resonance: total phase around the loop = -2 pi. The filters contribute arg (filters),
    // the delay line has to supply the rest.
    const double wanted = (kTwoPi + std::arg (filters)) / w;
    double delay = std::max (wanted, kMinDelay);

    // The interpolator's own phase delay is not exactly its nominal one at high frequencies:
    // two correction steps make the actual delay at the resonance equal to the wanted one (the
    // third pass only reads the interpolator's gain at the final delay).
    double interpolatorGain = 1.0;
    for (int pass = 0; pass < 3; ++pass)
    {
        const double whole = std::floor (delay);
        const std::complex<double> h = LagrangeWeights (delay - whole).response (zInv);
        interpolatorGain = std::abs (h);
        if (pass == 2)
            break;
        const double actual = whole - std::arg (h) / w;
        delay = std::max (delay + (wanted - actual), kMinDelay);
    }

    // "x - lowpass (x)" has a pass-band gain of 2 p / (1 + p) rather than 1 (p = 1 - coefficient).
    // That is a plain broadband factor, not a loss at the resonance, so it is made up in full;
    // only the frequency-dependent losses fall under the limit.
    const double highpassPassband = 2.0 * (1.0 - l.highpassCoeff) / (2.0 - l.highpassCoeff);
    const double lossAtResonance = std::abs (filters) / highpassPassband * interpolatorGain;

    l.delay = delay;
    l.normalisation = std::min (kMaxNormalisation, 1.0 / lossAtResonance) / highpassPassband;
    return l;
}

//======================================================================================
void FeedbackPath::prepare (double processingRate, int maxBlockSize, int numChannels)
{
    sampleRate = processingRate > 1000.0 ? processingRate : 96000.0;
    maxBlock = std::max (1, maxBlockSize);
    channels = clampTo (numChannels, 1, 2);

    tickInterval = std::max (8, (int) std::lround (sampleRate / kTicksPerSecond));
    amountRampTicks = std::max (1, (int) std::lround (kAmountRampSeconds * sampleRate / tickInterval));
    freqRampTicks = std::max (1, (int) std::lround (kFreqRampSeconds * sampleRate / tickInterval));

    // Longest delay: one period of 20 Hz plus what the high-pass adds; 10 % and a few samples
    // of margin, rounded up to a power of two so that indices wrap with a mask.
    int size = 16;
    while (size < (int) (1.1 * sampleRate / kMinFreqHz) + 8)
        size <<= 1;
    ringMask = size - 1;
    for (auto& r : ring)
        r.assign ((size_t) size + 3, 0.0f);

    reset();
}

void FeedbackPath::clearSignal() noexcept
{
    for (auto& r : ring)
        std::fill (r.begin(), r.end(), 0.0f);
    highpassState[0] = highpassState[1] = lowpassState[0] = lowpassState[1] = 0.0;
    writePos = readAhead = 0;
}

void FeedbackPath::reset() noexcept
{
    clearSignal();
    amount = amountTarget;
    logFreq = logFreqTarget;
    amountTicksLeft = freqTicksLeft = 0;

    loop = designLoop (std::exp (logFreq));
    delayNow = delayEnd = loop.delay;
    gainNow = gainEnd = loopGainFor (amount) * loop.normalisation;
    delayStep = gainStep = 0.0;
    gliding = false;
    samplesToTick = tickInterval;
    active = amount > 0.0;
}

void FeedbackPath::activate() noexcept
{
    // The path is empty (deactivate() and reset() leave it that way): start at the target
    // tuning, with the gain at 0, and let the amount ramp bring it in.
    active = true;
    amount = 0.0;
    logFreq = logFreqTarget;
    freqTicksLeft = 0;
    loop = designLoop (std::exp (logFreq));
    delayNow = delayEnd = loop.delay;
    gainNow = gainEnd = 0.0;
    delayStep = gainStep = 0.0;
    gliding = false;
    samplesToTick = 0;
}

void FeedbackPath::deactivate() noexcept
{
    active = false;
    gliding = false;
    clearSignal();
}

void FeedbackPath::setParams (double newAmount, double freqHz) noexcept
{
    const double a = clampFinite (newAmount, 0.0, 1.0);
    const double logF = std::log (clampFinite (freqHz, kMinFreqHz, kMaxFreqHz));

    if (logF != logFreqTarget)
    {
        logFreqTarget = logF;
        if (active)
        {
            freqTicksLeft = freqRampTicks;
            logFreqStep = (logFreqTarget - logFreq) / freqRampTicks;
        }
        else
        {
            logFreq = logFreqTarget;
        }
    }

    if (a != amountTarget)
    {
        amountTarget = a;
        if (! active)
            activate();
        amountTicksLeft = amountRampTicks;
        amountStep = (amountTarget - amount) / amountRampTicks;
    }
}

int FeedbackPath::maxChunk() const noexcept
{
    if (! active)
        return maxBlock;

    // Sample j of a chunk reads up to the sample at delay floor (delay) - 1 behind itself, and
    // the newest one available was written just before the chunk: j <= floor (delay) - 2.
    if (! gliding && freqTicksLeft == 0)
        return clampTo ((int) delayNow - 1, 1, maxBlock);

    // While the tuning glides, the shortest delay on the way counts: now, at the next tick, or
    // at the end of the glide (bounded from below without designing that loop; one extra sample
    // of margin for the small corrections that are not monotonic).
    const double atTarget = 0.9 * sampleRate / std::exp (logFreqTarget) - 1.0;
    return clampTo ((int) std::min ({ delayNow, delayEnd, std::max (atTarget, kMinDelay) }) - 2, 1, maxBlock);
}

void FeedbackPath::controlTick() noexcept
{
    delayNow = delayEnd;
    gainNow = gainEnd;

    for (int ch = 0; ch < 2; ++ch)
    {
        if (std::abs (highpassState[ch]) < kSilence)
            highpassState[ch] = 0.0;
        if (std::abs (lowpassState[ch]) < kSilence)
            lowpassState[ch] = 0.0;
    }

    const bool moving = freqTicksLeft > 0 || amountTicksLeft > 0;
    if (freqTicksLeft > 0)
    {
        logFreq = --freqTicksLeft == 0 ? logFreqTarget : logFreq + logFreqStep;
        loop = designLoop (std::exp (logFreq));
    }
    if (amountTicksLeft > 0)
        amount = --amountTicksLeft == 0 ? amountTarget : amount + amountStep;

    gliding = moving;
    if (moving)
    {
        // The filters switch now (a one-pole changes its coefficient without a click); delay
        // and gain travel to their new values over the coming interval.
        delayEnd = loop.delay;
        gainEnd = loopGainFor (amount) * loop.normalisation;
        delayStep = (delayEnd - delayNow) / tickInterval;
        gainStep = (gainEnd - gainNow) / tickInterval;
    }
    else if (amountTarget == 0.0 && gainNow == 0.0)
    {
        deactivate();
    }
}

//======================================================================================
void FeedbackPath::read (float* const* fbOut, int numChannels, int numSamples) noexcept
{
    if (numSamples <= 0)
        return;

    const int numCh = std::min (numChannels, channels);
    for (int ch = numCh; ch < numChannels; ++ch)
        std::fill (fbOut[ch], fbOut[ch] + numSamples, 0.0f);

    const int size = ringMask + 1;
    int done = 0;
    while (done < numSamples && active)
    {
        if (samplesToTick == 0)
        {
            controlTick();
            if (! active)
                break;
            samplesToTick = tickInterval;
        }

        const int n = std::min (numSamples - done, samplesToTick);
        const int position = writePos + readAhead; // of the first sample of this segment

        // 1. Fractional delay. Ramps are evaluated from the number of samples left to the next
        //    tick, never accumulated, so every sample gets the same value however the engine
        //    cuts the stream into chunks.
        if (gliding && delayStep != 0.0)
        {
            const float* const rings[2] = { ring[0].data(), ring[(size_t) numCh - 1].data() };
            for (int i = 0; i < n; ++i)
            {
                const double delay = delayEnd - delayStep * (samplesToTick - 1 - i);
                const int whole = (int) delay;
                const LagrangeWeights w (delay - whole);
                const float c0 = (float) w.older, c1 = (float) w.at1, c2 = (float) w.at0, c3 = (float) w.newer;
                const int index = (position + i - whole - 2) & ringMask;
                for (int ch = 0; ch < numCh; ++ch)
                {
                    const float* const p = rings[ch] + index;
                    fbOut[ch][done + i] = c0 * p[0] + c1 * p[1] + c2 * p[2] + c3 * p[3];
                }
            }
        }
        else
        {
            const int whole = (int) delayNow;
            const LagrangeWeights w (delayNow - whole);
            const float c0 = (float) w.older, c1 = (float) w.at1, c2 = (float) w.at0, c3 = (float) w.newer;
            for (int ch = 0; ch < numCh; ++ch)
            {
                const float* const r = ring[(size_t) ch].data();
                float* out = fbOut[ch] + done;
                int index = (position - whole - 2) & ringMask;
                int left = n;
                while (left > 0)
                {
                    // contiguous stretch up to the end of the ring (the 3 guard samples make
                    // the last windows contiguous too)
                    const int stretch = std::min (left, size - index);
                    const float* const p = r + index;
                    for (int i = 0; i < stretch; ++i)
                        out[i] = c0 * p[i] + c1 * p[i + 1] + c2 * p[i + 2] + c3 * p[i + 3];
                    out += stretch;
                    left -= stretch;
                    index = 0;
                }
            }
        }

        // 2. High-pass, low-pass, loop gain. The channels advance together: their recursions
        //    are independent, so the processor overlaps them.
        {
            const double hc = loop.highpassCoeff, lc = loop.lowpassCoeff;
            double hp[2] = { highpassState[0], highpassState[1] }, lp[2] = { lowpassState[0], lowpassState[1] };
            for (int i = 0; i < n; ++i)
            {
                const double gain = gliding ? gainEnd - gainStep * (samplesToTick - 1 - i) : gainNow;
                for (int ch = 0; ch < numCh; ++ch)
                {
                    const double x = fbOut[ch][done + i];
                    hp[ch] += hc * (x - hp[ch]);
                    lp[ch] += lc * ((x - hp[ch]) - lp[ch]);
                    fbOut[ch][done + i] = (float) (lp[ch] * gain);
                }
            }
            for (int ch = 0; ch < numCh; ++ch)
            {
                highpassState[ch] = hp[ch];
                lowpassState[ch] = lp[ch];
            }
        }

        // 3. Soft limiter: the fed-back signal never exceeds 1.0.
        for (int ch = 0; ch < numCh; ++ch)
        {
            float* const out = fbOut[ch] + done;
            for (int i = 0; i < n; ++i)
                out[i] = limit (out[i]);
        }

        samplesToTick -= n;
        if (gliding)
        {
            delayNow = delayEnd - delayStep * samplesToTick;
            gainNow = gainEnd - gainStep * samplesToTick;
        }
        readAhead += n;
        done += n;
    }

    // Inactive (from the start, or since a tick inside this call): exactly nothing.
    for (int ch = 0; ch < numCh; ++ch)
        std::fill (fbOut[ch] + done, fbOut[ch] + numSamples, 0.0f);
}

void FeedbackPath::write (const float* const* styleOut, int numChannels, int numSamples) noexcept
{
    if (! active || numSamples <= 0)
        return;

    const int numCh = std::min (numChannels, channels);
    const int size = ringMask + 1;
    for (int ch = 0; ch < numCh; ++ch)
    {
        float* const r = ring[(size_t) ch].data();
        const float* in = styleOut[ch];
        int index = writePos;
        int left = numSamples;
        while (left > 0)
        {
            const int stretch = std::min (left, size - index);
            for (int i = 0; i < stretch; ++i)
            {
                // NaN fails every comparison and is stored as silence, like anything too small
                // to matter; infinity is limited.
                const float v = in[i];
                const float limited = v >= -kStoreLimit ? (v <= kStoreLimit ? v : kStoreLimit) : (v < -kStoreLimit ? -kStoreLimit : 0.0f);
                r[index + i] = std::abs (limited) >= (float) kSilence ? limited : 0.0f;
            }
            in += stretch;
            left -= stretch;
            index = 0;
        }
        // keep the guard samples behind the end equal to the first three
        r[size] = r[0];
        r[size + 1] = r[1];
        r[size + 2] = r[2];
    }

    writePos = (writePos + numSamples) & ringMask;
    readAhead = std::max (0, readAhead - numSamples);
}

} // namespace ejder
