#include "ejder/BandDynamics.h"

#include <Accelerate/Accelerate.h>
#include <cstdint>
#include <limits>

namespace ejder
{

namespace
{
constexpr double kAmountRampSeconds = 0.02;

// The sliding maximum of the detector is assembled from the maxima of sub-blocks of this
// length, which bounds both its memory (about a hundred entries) and its worst-case work per
// sample. The hold therefore lasts between H and H + 0.5 ms, which is of no consequence.
constexpr double kSubBlockSeconds = 0.0005;

// Once the amount has settled at exactly 0 the static curve is 0 dB for every input, and what
// is left of the gain glides home with this time constant, whatever the band's release is.
constexpr double kNeutralGlideSeconds = 0.005;
constexpr double kNeutralSnapDb = 1.0e-6; // a step of 1e-7 in gain: below float resolution

constexpr float kDetectorCeiling = 1.0e3f;  // +60 dBFS: anything above is treated as that
constexpr float kDetectorFloor = 1.0e-10f;  // -200 dBFS: keeps the logarithm finite
constexpr float kSilenceDb = -200.0f;

// More than this much reduction counts fully towards the "sustained compression" measure.
constexpr double kSustainFullDb = 6.0;

constexpr double kSlowReleaseFactor = 4.0;

constexpr double kSettled = 1.0e-30; // dB, or units of the sustain measure: nothing

// The "sustained compression" measure charges with 2 x release and discharges with 8 x release:
// it has to outlast the recovery it is slowing down.
constexpr double kSustainChargeFactor = 2.0;
constexpr double kSustainDischargeFactor = 8.0;

/** Clamp that also maps NaN to the lower bound. */
double clampFinite (double v, double lo, double hi) noexcept
{
    return v >= lo ? (v <= hi ? v : hi) : lo;
}

double onePoleCoeff (double seconds, double sampleRate) noexcept
{
    return 1.0 - std::exp (-1.0 / (seconds * sampleRate));
}

/** The static curve for one amount (see BandDynamics.h). Generic so that the audio path (float)
    and the documented reference function (double) share one definition. */
template <typename T>
struct Curve
{
    T slope, threshold, makeup; // compressor
    T expThreshold, expRange;   // expander
};

template <typename T>
T knee (T x) noexcept
{
    const T half = T (0.5 * BandDynamics::kKneeDb);
    const T u = std::min (std::max (x + half, T (0)), T (BandDynamics::kKneeDb));
    return u * u * T (0.5 / BandDynamics::kKneeDb) + std::max (x - half, T (0));
}

template <typename T>
Curve<T> curveFor (T amount) noexcept
{
    // Both halves are evaluated for every amount, each with its own "how much" set to zero on
    // the other side, so that the curve is one branch-free expression that passes through
    // neutral continuously when the amount is swept across 0.
    const T comp = std::max (amount, T (0)), expand = std::max (-amount, T (0));
    Curve<T> c;
    c.slope = comp * (T (107) - T (44) * comp) * T (1.0 / 72.0);
    c.threshold = T (BandDynamics::kPivotDb) - T (18) * comp;
    c.makeup = c.slope * knee (T (BandDynamics::kPivotDb) - c.threshold);
    c.expThreshold = T (-60) + T (36) * expand;
    c.expRange = T (BandDynamics::kMaxExpansionDb) * expand;
    return c;
}

/** Gain in dB for a detected level; also returns the compressor's part of the reduction. The
    expander is given its own level, which is the detected one after the hysteresis. */
template <typename T>
T curveGain (const Curve<T>& c, T levelDb, T gateLevelDb, T& reductionDb) noexcept
{
    reductionDb = c.slope * knee (levelDb - c.threshold);
    const T u = std::min (std::max ((c.expThreshold - gateLevelDb) * T (1.0 / BandDynamics::kExpanderZoneDb), T (0)), T (1));
    return c.makeup - reductionDb - c.expRange * u * u * (T (3) - T (2) * u);
}
} // namespace

//======================================================================================
double BandDynamics::staticGainDb (double amountValue, double levelDb) noexcept
{
    double reduction = 0.0;
    return curveGain (curveFor (clampFinite (amountValue, -1.0, 1.0)), levelDb, levelDb, reduction);
}

BandDynamics::Timing BandDynamics::timingFor (double lowHz, double highHz) noexcept
{
    const double lo = clampFinite (lowHz, 20.0, 20000.0);
    const double hi = clampFinite (highHz, lo, 20000.0);
    const double centre = std::sqrt (lo * hi);

    Timing t;
    t.attack = clampTo (0.020 * std::pow (49.0 / centre, 0.65), 0.0003, 0.025);
    t.release = clampTo (0.200 * std::pow (49.0 / centre, 0.3), 0.030, 0.250);
    t.slowRelease = kSlowReleaseFactor * t.release;
    t.hold = 1.05 * std::max (1.0 / lo, 0.0125);
    t.open = 0.25 * t.attack;
    t.close = t.release;
    return t;
}

//======================================================================================
void BandDynamics::prepare (double newSampleRate, int numChannels)
{
    sampleRate = newSampleRate > 1000.0 ? newSampleRate : 48000.0;
    channels = clampTo (numChannels, 1, 2);

    amountRampSamples = std::max (1, (int) std::lround (kAmountRampSeconds * sampleRate));
    subBlockLength = std::max (1, (int) std::lround (kSubBlockSeconds * sampleRate));

    // Room for the longest hold (a band starting at 20 Hz) plus the entry that is being added.
    const int longestHold = (int) std::ceil (timingFor (20.0, 20.0).hold * sampleRate / subBlockLength);
    int capacity = 4;
    while (capacity < longestHold + 2)
        capacity <<= 1;
    queueValue.assign ((size_t) capacity, 0.0f);
    queueSerial.assign ((size_t) capacity, 0);
    queueMask = capacity - 1;

    interpolationScratch.assign ((size_t) kChunk + 3, 0.0f);
    neutralCoeff = onePoleCoeff (kNeutralGlideSeconds, sampleRate);

    updateTiming();
    reset();
}

void BandDynamics::reset() noexcept
{
    amount = amountTarget;
    amountSamplesLeft = 0;
    clearDetector();

    // Start where an endless silence would have left the gain: make-up fully up, gate closed.
    gainDb = staticGainDb (amount, -200.0);
    sustain = 0.0;
    neutral = amount == 0.0;
    meterGainDb.store ((float) gainDb, std::memory_order_relaxed);
}

void BandDynamics::clearDetector() noexcept
{
    for (auto& h : history)
        h[0] = h[1] = h[2] = 0.0f;
    queueHead = queueCount = 0;
    subBlockLeft = subBlockLength;
    subBlockSerial = 0;
    runningPeak = heldPeak = 0.0f;
    gateLevelDb = kSilenceDb;
}

void BandDynamics::setAmount (double dynamics) noexcept
{
    const double v = std::isfinite (dynamics) ? clampTo (dynamics, -1.0, 1.0) : 0.0;
    if (v == amountTarget)
        return;

    amountTarget = v;
    amountSamplesLeft = amountRampSamples;
    amountStep = (amountTarget - amount) / amountRampSamples;

    if (neutral)
    {
        neutral = false;
        clearDetector();
        gainDb = sustain = 0.0;
    }
}

void BandDynamics::setBandRange (double lowHz, double highHz) noexcept
{
    if (lowHz == bandLowHz && highHz == bandHighHz)
        return;
    bandLowHz = lowHz;
    bandHighHz = highHz;
    updateTiming();
}

void BandDynamics::updateTiming() noexcept
{
    const Timing t = timingFor (bandLowHz, bandHighHz);
    attackCoeff = onePoleCoeff (t.attack, sampleRate);
    releaseCoeff = onePoleCoeff (t.release, sampleRate);
    slowReleaseCoeff = onePoleCoeff (t.slowRelease, sampleRate);
    sustainChargeCoeff = onePoleCoeff (kSustainChargeFactor * t.release, sampleRate);
    sustainDischargeCoeff = onePoleCoeff (kSustainDischargeFactor * t.release, sampleRate);
    openCoeff = onePoleCoeff (t.open, sampleRate);
    closeCoeff = onePoleCoeff (t.close, sampleRate);
    holdSubBlocks = clampTo ((int) std::ceil (t.hold * sampleRate / subBlockLength), 1, std::max (1, queueMask));
}

//======================================================================================
/** One sub-block is complete: its maximum joins the queue of candidates for the held peak.
    The queue is kept decreasing from head to tail (a candidate that is both older and smaller
    than a newer one can never be the maximum again), so the head is the maximum of the hold
    window. Each entry is added once and removed once: the loops are bounded by the queue size
    and the cost per sub-block is constant on average. */
void BandDynamics::closeSubBlock() noexcept
{
    while (queueCount > 0 && queueValue[(size_t) ((queueHead + queueCount - 1) & queueMask)] <= runningPeak)
        --queueCount;

    const int tail = (queueHead + queueCount) & queueMask;
    queueValue[(size_t) tail] = runningPeak;
    queueSerial[(size_t) tail] = subBlockSerial;
    queueCount = std::min (queueCount + 1, queueMask + 1);

    // Drop what has left the hold window. Serial numbers are compared modulo 2^32, so the
    // counter may wrap; the entry just added is always inside the window and stops the loop.
    while ((std::uint32_t) (subBlockSerial - queueSerial[(size_t) queueHead]) >= (std::uint32_t) holdSubBlocks)
    {
        queueHead = (queueHead + 1) & queueMask;
        --queueCount;
    }

    heldPeak = queueValue[(size_t) queueHead];
    subBlockSerial = (int) ((std::uint32_t) subBlockSerial + 1u);
    runningPeak = 0.0f;
    subBlockLeft = subBlockLength;
}

/** Linked peak detector with hold: envelope[i] is the largest (inter-sample) peak of any channel
    over the hold window that ends at sample i. */
void BandDynamics::detect (const float* const* in, int numCh, int numSamples, float* envelope) noexcept
{
    // 1. Per channel: max (|x[i]|, |value half way between x[i-2] and x[i-1]|), linked by max.
    //    The mid-point comes from the 4-point Lagrange interpolator (-1, 9, 9, -1) / 16, whose
    //    gain is below 1 at every frequency: the peak of a tone is never over-estimated.
    float* const s = interpolationScratch.data();
    for (int ch = 0; ch < numCh; ++ch)
    {
        float* const h = history[ch];
        s[0] = h[0];
        s[1] = h[1];
        s[2] = h[2];
        std::copy (in[ch], in[ch] + numSamples, s + 3);

        if (ch == 0)
            for (int i = 0; i < numSamples; ++i)
            {
                const float mid = 0.5625f * (s[i + 1] + s[i + 2]) - 0.0625f * (s[i] + s[i + 3]);
                envelope[i] = std::max (std::abs (s[i + 3]), std::abs (mid));
            }
        else
            for (int i = 0; i < numSamples; ++i)
            {
                const float mid = 0.5625f * (s[i + 1] + s[i + 2]) - 0.0625f * (s[i] + s[i + 3]);
                envelope[i] = std::max (envelope[i], std::max (std::abs (s[i + 3]), std::abs (mid)));
            }

        h[0] = s[numSamples];
        h[1] = s[numSamples + 1];
        h[2] = s[numSamples + 2];
    }

    // 2. Peak hold: maximum of the current sub-block so far and of the completed ones in the
    //    window. A non-finite value is not a level: it is ignored (NaN and infinity both fail
    //    the first comparison), so one broken sample cannot shut the band for a second.
    int i = 0;
    while (i < numSamples)
    {
        const int n = std::min (numSamples - i, subBlockLeft);
        float running = runningPeak;
        const float held = heldPeak;
        for (int k = i; k < i + n; ++k)
        {
            float v = envelope[k];
            v = v <= std::numeric_limits<float>::max() ? v : 0.0f;
            v = v < kDetectorCeiling ? v : kDetectorCeiling;
            running = v > running ? v : running;
            envelope[k] = running > held ? running : held;
        }
        runningPeak = running;
        subBlockLeft -= n;
        i += n;
        if (subBlockLeft == 0)
            closeSubBlock();
    }
}

void BandDynamics::process (float* const* io, int numChannels, int numSamples) noexcept
{
    const int numCh = std::min (numChannels, channels);
    if (neutral || numCh < 1)
        return;

    constexpr float kLog10ToDb = 20.0f;
    constexpr double kDbToNaturalLog = 0.11512925464970228; // ln (10) / 20

    float level[kChunk], gateLevel[kChunk], gain[kChunk], reduction[kChunk], amountNow[kChunk];

    int done = 0;
    while (done < numSamples)
    {
        // A ramp of the amount always ends on a chunk boundary, so that everything that depends
        // on "has the amount settled?" switches at that exact sample, however the host cuts
        // the stream into blocks.
        const bool ramping = amountSamplesLeft > 0;
        const int n = std::min (numSamples - done, ramping ? std::min (kChunk, amountSamplesLeft) : kChunk);

        if (! ramping && amount == 0.0)
        {
            // Returning to neutral: the curve is 0 dB for any input, only the gain is left to
            // glide home. The moment it arrives is decided per sample, so it does not depend on
            // the block structure.
            clearDetector();
            sustain = 0.0;
            int arrived = n;
            for (int i = 0; i < n; ++i)
            {
                gainDb -= neutralCoeff * gainDb;
                if (std::abs (gainDb) < kNeutralSnapDb)
                {
                    arrived = i;
                    break;
                }
                gain[i] = (float) (gainDb * kDbToNaturalLog);
            }
            if (arrived > 0)
            {
                vvexpf (gain, gain, &arrived);
                for (int ch = 0; ch < numCh; ++ch)
                    vDSP_vmul (io[ch] + done, 1, gain, 1, io[ch] + done, 1, (vDSP_Length) arrived);
            }
            if (arrived < n)
            {
                gainDb = 0.0;
                neutral = true;
                break;
            }
            done += n;
            continue;
        }

        // Detected level in dB.
        const float* in[2] = { io[0] + done, io[numCh - 1] + done };
        detect (in, numCh, n, level);
        for (int i = 0; i < n; ++i)
            level[i] = std::max (level[i], kDetectorFloor);
        vvlog10f (level, level, &n);
        for (int i = 0; i < n; ++i)
            level[i] *= kLog10ToDb;

        // Hysteresis for the gate: its level follows the detected one upwards at once, but
        // downwards only after a fall of kGateHysteresisDb (a "play" of that width). A level
        // that merely wobbles around the threshold therefore leaves the gain where it is.
        // The compressor does not use it; while the amount is positive and at rest the state is
        // simply parked at silence, from where the first sample that needs it picks up the
        // detected level.
        if (ramping || amount < 0.0)
        {
            float g = gateLevelDb;
            for (int i = 0; i < n; ++i)
            {
                g = std::max (level[i], std::min (g, level[i] + (float) BandDynamics::kGateHysteresisDb));
                gateLevel[i] = g;
            }
            gateLevelDb = g;
        }
        else
        {
            gateLevelDb = kSilenceDb;
        }

        // Static curve: target gain in dB.
        if (ramping)
        {
            for (int i = 0; i < n; ++i)
            {
                // Computed from the number of samples left, not accumulated: the value at a
                // given sample is then bit-identical however the stream is cut into blocks (it
                // decides, among other things, on which sample a sweep crosses zero).
                amountNow[i] = (float) (amountTarget - amountStep * (amountSamplesLeft - (i + 1)));
                gain[i] = curveGain (curveFor (amountNow[i]), level[i], gateLevel[i], reduction[i]);
            }
            amountSamplesLeft -= n;
            amount = amountTarget - amountStep * amountSamplesLeft;
        }
        else if (amount < 0.0)
        {
            const Curve<float> curve = curveFor ((float) amount);
            for (int i = 0; i < n; ++i)
                gain[i] = curveGain (curve, level[i], gateLevel[i], reduction[i]);
        }
        else
        {
            const Curve<float> curve = curveFor ((float) amount);
            for (int i = 0; i < n; ++i)
                gain[i] = curveGain (curve, level[i], level[i], reduction[i]);
        }

        // Attack / release, in dB. A rising level means falling gain when compressing and rising
        // gain when expanding; in both cases that is the fast direction.
        //
        // The recursions are written without a choice of coefficient: both candidates for the
        // next value are computed and the right one is the smaller (compressor: the fast attack
        // wins when the gain has to fall, the slow release when it may rise) or the larger one
        // (expander, sustain measure). That is the same result as picking the coefficient by the
        // sign of the difference, because the fast coefficient is always the larger of the two
        // (see the limits in timingFor()), but it keeps the loop free of unpredictable branches
        // and its dependency chain short; this loop is what the stage costs.
        double y = gainDb, q = sustain;
        const double sustainScale = 1.0 / kSustainFullDb;
        const double releaseSpan = slowReleaseCoeff - releaseCoeff;
        for (int i = 0; i < n; ++i)
        {
            const double d = (double) gain[i] - y;
            const double release = releaseCoeff + q * releaseSpan;
            const double compressed = std::min (y + attackCoeff * d, y + release * d);
            const double expanded = std::max (y + openCoeff * d, y + closeCoeff * d);
            y = (ramping ? amountNow[i] : (float) amount) >= 0.0f ? compressed : expanded;

            const double dq = std::min ((double) reduction[i] * sustainScale, 1.0) - q;
            q = std::max (q + sustainChargeCoeff * dq, q + sustainDischargeCoeff * dq);
            gain[i] = (float) (y * kDbToNaturalLog);
        }

        // settled values are exact zeros, not numbers that crawl through the denormal range
        gainDb = std::abs (y) >= kSettled ? y : 0.0;
        sustain = q >= kSettled ? q : 0.0;

        vvexpf (gain, gain, &n);
        for (int ch = 0; ch < numCh; ++ch)
            vDSP_vmul (io[ch] + done, 1, gain, 1, io[ch] + done, 1, (vDSP_Length) n);

        done += n;
    }

    meterGainDb.store ((float) gainDb, std::memory_order_relaxed);
}

} // namespace ejder
