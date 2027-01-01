#include "ejder/Modulation.h"

#include "ejder/Basics.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace ejder
{
namespace
{
//======================================================================================
// Sanitising
//======================================================================================
double clampFinite (double v, double lo, double hi, double fallback) noexcept
{
    return std::isfinite (v) ? clampTo (v, lo, hi) : fallback;
}

LfoParams sanitised (const LfoParams& p) noexcept
{
    LfoParams s;
    const int shape = (int) p.shape;
    s.shape = shape >= 0 && shape < kNumLfoShapes ? p.shape : LfoShape::Sine;
    s.tempoSync = p.tempoSync;
    s.rateHz = clampFinite (p.rateHz, 0.01, 40.0, s.rateHz);
    s.syncDivision = clampTo (p.syncDivision, 0, kNumSyncDivisions - 1);
    // The offset is a phase and is added to the position in cycles. Inside its range, 0 .. 1,
    // it is taken as it is: a full turn (1) is the pattern one whole cycle ahead, which for the
    // periodic shapes is the same as 0 and for S&H and Drift carries on from where 0.999 leaves
    // off, so the top of the knob's travel has no step. Anything outside the range can only be
    // a caller's mistake and is wrapped into [0, 1).
    if (std::isfinite (p.phase))
        s.phase = p.phase >= 0.0 && p.phase <= 1.0 ? p.phase : p.phase - std::floor (p.phase);
    return s;
}

EnvParams sanitised (const EnvParams& p) noexcept
{
    EnvParams s;
    s.source = (EnvSource) clampTo ((int) p.source, 0, kNumEnvSources - 1);
    s.attackMs = clampFinite (p.attackMs, 0.1, 500.0, s.attackMs);
    s.releaseMs = clampFinite (p.releaseMs, 5.0, 5000.0, s.releaseMs);
    s.sensitivityDb = clampFinite (p.sensitivityDb, -24.0, 24.0, s.sensitivityDb);
    return s;
}

/** Slots that cannot do anything come out as the default (inactive) slot. */
ModSlot sanitised (const ModSlot& p) noexcept
{
    const int source = (int) p.source;
    ModSlot s;
    if (source > 0 && source < kNumModSources && p.target > target::none && p.target < target::count)
    {
        s.source = p.source;
        s.target = p.target;
        s.depth = clampFinite (p.depth, -1.0, 1.0, 0.0);
    }
    return s.isActive() ? s : ModSlot {};
}

ModParams sanitised (const ModParams& p) noexcept
{
    ModParams s;
    for (size_t i = 0; i < s.lfos.size(); ++i)
        s.lfos[i] = sanitised (p.lfos[i]);
    for (size_t i = 0; i < s.envs.size(); ++i)
        s.envs[i] = sanitised (p.envs[i]);
    for (size_t i = 0; i < s.slots.size(); ++i)
        s.slots[i] = sanitised (p.slots[i]);
    return s;
}

Transport sanitised (const Transport& t) noexcept
{
    Transport s;
    s.bpm = std::isfinite (t.bpm) && t.bpm > 0.0 ? clampTo (t.bpm, 1.0, 2000.0) : s.bpm;
    s.ppqPosition = clampFinite (t.ppqPosition, -1.0e12, 1.0e12, 0.0);
    s.playing = t.playing;
    return s;
}

//======================================================================================
// The clock
//======================================================================================
// The sample arithmetic is 64-bit and must never overflow, whatever the caller does.
//
// The clock itself stops counting at 2^62 samples (36000 years at the highest sample rate
// prepare() accepts).
//
// A transport may be announced for a sample at most 2^40 samples behind or ahead of the clock
// (66 days at 192 kHz: out of the way of any real use). A position further away can only come
// from a caller whose own counter is not in step with this object's clock, and is pulled in to
// that distance. Besides ruling out overflow, this keeps the precision of an LFO position that
// is carried across such an event: a stopped LFO "runs on from where it is at that sample", an
// extrapolation over the distance in question. Over 2^63 samples that loses up to a fifth of a
// cycle (measured, before this limit existed); over 2^40 it loses less than a millionth of a
// cycle at any ordinary tempo.
constexpr std::int64_t kMaxSamplePosition = std::int64_t (1) << 62;
constexpr std::int64_t kMaxTransportDistance = std::int64_t (1) << 40;

//======================================================================================
// Targets
//======================================================================================
constexpr std::array<target::Range, target::count> kRanges = []
{
    std::array<target::Range, target::count> ranges {};
    for (int t = 0; t < target::count; ++t)
        ranges[(size_t) t] = target::rangeOf (t);
    return ranges;
}();

constexpr bool isTarget (int t) noexcept { return t > target::none && t < target::count; }

/** Clamps to [lo, hi]; a NaN comes out as lo. */
double clampToRange (double v, double lo, double hi) noexcept { return v > lo ? std::min (v, hi) : lo; }

//======================================================================================
// Waveforms
//======================================================================================
/** Tangent of the monotone cubic at a node between the secant slopes a (before) and b (after):
    zero at a turning point, otherwise their harmonic mean (Fritsch-Butland). It never exceeds
    twice the smaller slope, which keeps every segment monotone: no overshoot. */
double monotoneTangent (double a, double b) noexcept { return a * b > 0.0 ? 2.0 * a * b / (a + b) : 0.0; }

/** The drift curve inside cycle `cycle`: cubic Hermite from this cycle's random value to the
    next one's, with tangents that also look at one neighbour on either side. */
double driftValue (int lfoIndex, std::int64_t cycle, double phase) noexcept
{
    const double before = ModulationEngine::randomValue (lfoIndex, cycle - 1);
    const double from = ModulationEngine::randomValue (lfoIndex, cycle);
    const double to = ModulationEngine::randomValue (lfoIndex, cycle + 1);
    const double after = ModulationEngine::randomValue (lfoIndex, cycle + 2);
    const double tangentFrom = monotoneTangent (from - before, to - from);
    const double tangentTo = monotoneTangent (to - from, after - to);

    const double t = phase, t2 = t * t, t3 = t2 * t;
    return (2.0 * t3 - 3.0 * t2 + 1.0) * from + (t3 - 2.0 * t2 + t) * tangentFrom
           + (3.0 * t2 - 2.0 * t3) * to + (t3 - t2) * tangentTo;
}
} // namespace

//======================================================================================
double ModulationEngine::randomValue (int lfoIndex, std::int64_t cycle) noexcept
{
    // SplitMix64, addressed by output number instead of stepped: the state of the generator
    // after `cycle` steps is seed + cycle * increment (the arithmetic is modulo 2^64, so
    // negative cycle numbers are fine).
    std::uint64_t z = kLfoSeeds[clampTo (lfoIndex, 0, kNumLfos - 1)] + (std::uint64_t) cycle * 0x9E3779B97F4A7C15ull;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    z ^= z >> 31;
    return (double) (z >> 11) * 0x1.0p-52 - 1.0; // 53 bits -> [0, 2) -> [-1, 1)
}

double ModulationEngine::lfoWaveform (LfoShape shape, int lfoIndex, double cyclePosition) noexcept
{
    if (! std::isfinite (cyclePosition))
        return 0.0;

    // 0 <= phase <= 1: a position a hair below a whole number can round to phase 1, the very
    // end of the cycle before, where every shape has the value it is about to leave.
    const double cycle = std::floor (cyclePosition);
    const double phase = cyclePosition - cycle;
    const auto cycleNumber = [cycle] { return (std::int64_t) clampTo (cycle, -9.0e18, 9.0e18); };

    switch (shape)
    {
        case LfoShape::Sine:          return std::sin (kTwoPi * phase);
        case LfoShape::Triangle:      return phase < 0.25 ? 4.0 * phase : (phase < 0.75 ? 2.0 - 4.0 * phase : 4.0 * phase - 4.0);
        case LfoShape::SawUp:         return 2.0 * phase - 1.0;
        case LfoShape::SawDown:       return 1.0 - 2.0 * phase;
        case LfoShape::Square:        return phase < 0.5 ? 1.0 : -1.0;
        case LfoShape::SampleAndHold: return randomValue (lfoIndex, cycleNumber());
        case LfoShape::SmoothRandom:  return driftValue (lfoIndex, cycleNumber(), phase);
    }
    return 0.0;
}

double ModulationEngine::toNormalised (int t, double naturalValue) noexcept
{
    const target::Range r = target::rangeOf (t);
    const double v = clampToRange (naturalValue, r.min, r.max);
    return r.logarithmic ? std::log (v / r.min) / std::log (r.max / r.min) : (v - r.min) / (r.max - r.min);
}

double ModulationEngine::fromNormalised (int t, double normalisedValue) noexcept
{
    const target::Range r = target::rangeOf (t);
    const double n = clampToRange (normalisedValue, 0.0, 1.0);
    return clampToRange (r.logarithmic ? r.min * std::pow (r.max / r.min, n) : r.min + n * (r.max - r.min), r.min, r.max);
}

//======================================================================================
ModulationEngine::ModulationEngine() noexcept
{
    reset();
}

void ModulationEngine::prepare (double newSampleRate)
{
    sampleRate = std::isfinite (newSampleRate) && newSampleRate > 0.0 ? clampTo (newSampleRate, 1000.0, 4.0e6) : 48000.0;
    reset();
}

void ModulationEngine::reset() noexcept
{
    position = 0;
    transport = {};
    transportAnchor = 0;
    hasPendingTransport = false;

    for (int i = 0; i < kNumLfos; ++i)
    {
        const LfoParams& p = params.lfos[(size_t) i];
        lfos[i].anchorCycles = 0.0;
        lfos[i].anchorSample = 0;
        lfos[i].cyclesPerSample = p.tempoSync ? syncedCyclesPerSample (transport, p.syncDivision) : p.rateHz / sampleRate;
    }
    for (Envelope& e : envelopes)
        e = {};
    for (double& s : sources)
        s = 0.0;

    rebuildRoutes();
    evaluateLfos();
    updateOffsets();
}

//======================================================================================
double ModulationEngine::lfoCyclesAt (int index, std::int64_t sample) const noexcept
{
    const Lfo& l = lfos[index];
    return l.anchorCycles + (double) (sample - l.anchorSample) * l.cyclesPerSample;
}

double ModulationEngine::syncedCyclesPerSample (const Transport& t, int division) const noexcept
{
    return t.bpm / (60.0 * sampleRate * kSyncDivisions[division].quarterNotes);
}

void ModulationEngine::retimeLfo (int index, const LfoParams& newParams) noexcept
{
    Lfo& l = lfos[index];
    const double cyclesNow = lfoCyclesAt (index, position);
    l.anchorSample = position;

    if (! newParams.tempoSync)
    {
        l.anchorCycles = cyclesNow;
        l.cyclesPerSample = newParams.rateHz / sampleRate;
        return;
    }

    l.cyclesPerSample = syncedCyclesPerSample (transport, newParams.syncDivision);
    if (transport.playing)
    {
        const double beatsSinceAnchor = (double) (position - transportAnchor) * transport.bpm / (60.0 * sampleRate);
        l.anchorCycles = (transport.ppqPosition + beatsSinceAnchor) / kSyncDivisions[newParams.syncDivision].quarterNotes;
    }
    else
        l.anchorCycles = cyclesNow;
}

void ModulationEngine::applyTransport (const Transport& t, std::int64_t atSample) noexcept
{
    for (int i = 0; i < kNumLfos; ++i)
    {
        const LfoParams& p = params.lfos[(size_t) i];
        if (! p.tempoSync)
            continue; // free-running LFOs do not care about the transport

        // Playing: the song position is the phase. Stopped: carry on from wherever the LFO is
        // (or was) at that sample, at the new tempo.
        Lfo& l = lfos[i];
        l.anchorCycles = t.playing ? t.ppqPosition / kSyncDivisions[p.syncDivision].quarterNotes : lfoCyclesAt (i, atSample);
        l.anchorSample = atSample;
        l.cyclesPerSample = syncedCyclesPerSample (t, p.syncDivision);
    }
    transport = t;
    transportAnchor = atSample;
}

//======================================================================================
void ModulationEngine::setParams (const ModParams& newParams) noexcept
{
    const ModParams clean = sanitised (newParams);
    if (clean == params)
        return;

    for (int i = 0; i < kNumLfos; ++i)
    {
        const LfoParams& before = params.lfos[(size_t) i];
        const LfoParams& after = clean.lfos[(size_t) i];
        if (after.tempoSync != before.tempoSync || after.rateHz != before.rateHz || after.syncDivision != before.syncDivision)
            retimeLfo (i, after);
    }
    for (int i = 0; i < kNumEnvelopes; ++i)
        if (clean.envs[(size_t) i].attackMs != params.envs[(size_t) i].attackMs
            || clean.envs[(size_t) i].releaseMs != params.envs[(size_t) i].releaseMs)
            envelopes[i].coeffSamples = 0;

    const bool routingChanged = clean.slots != params.slots;
    params = clean;
    if (routingChanged)
        rebuildRoutes();
    evaluateLfos();
    updateOffsets();
}

void ModulationEngine::setTransport (const Transport& newTransport, std::int64_t samplePositionOfBlockStart) noexcept
{
    // Only one change waits at a time. If the previous one is still waiting, it takes effect now
    // (anchored at its own sample), which is exact from that sample on.
    if (hasPendingTransport)
    {
        applyTransport (pendingTransport, pendingAnchor);
        hasPendingTransport = false;
    }

    const Transport clean = sanitised (newTransport);
    const std::int64_t blockStart = clampTo (samplePositionOfBlockStart, position - kMaxTransportDistance, position + kMaxTransportDistance);
    if (blockStart > position)
    {
        pendingTransport = clean;
        pendingAnchor = blockStart;
        hasPendingTransport = true;
        return;
    }

    applyTransport (clean, blockStart);
    evaluateLfos();
    updateOffsets();
}

void ModulationEngine::advance (const Levels& levels, int numSamples) noexcept
{
    if (numSamples <= 0)
        return;

    position += std::min<std::int64_t> (numSamples, kMaxSamplePosition - position);
    if (hasPendingTransport && pendingAnchor <= position)
    {
        applyTransport (pendingTransport, pendingAnchor);
        hasPendingTransport = false;
    }

    evaluateLfos();
    advanceEnvelopes (levels, numSamples);
    updateOffsets();
}

//======================================================================================
void ModulationEngine::evaluateLfos() noexcept
{
    for (int i = 0; i < kNumLfos; ++i)
    {
        const LfoParams& p = params.lfos[(size_t) i];
        sources[(int) ModSource::Lfo1 + i] = lfoWaveform (p.shape, i, lfoCyclesAt (i, position) + p.phase);
    }
}

void ModulationEngine::advanceEnvelopes (const Levels& levels, int numSamples) noexcept
{
    for (int i = 0; i < kNumEnvelopes; ++i)
    {
        const EnvParams& p = params.envs[(size_t) i];
        Envelope& e = envelopes[i];

        if (e.coeffSamples != numSamples)
        {
            const double samplesPerMs = sampleRate * 0.001;
            e.attackCoeff = std::exp (-(double) numSamples / (p.attackMs * samplesPerMs));
            e.releaseCoeff = std::exp (-(double) numSamples / (p.releaseMs * samplesPerMs));
            e.coeffSamples = numSamples;
        }

        // The level in the dB window. Silence, negative garbage and NaN all end up at 0.
        const double level = std::abs ((double) levels.value[(int) p.source]);
        double target = 0.0;
        if (level > 0.0)
        {
            const double db = 20.0 * std::log10 (level) + p.sensitivityDb;
            target = clampToRange ((db - kEnvelopeFloorDb) / (kEnvelopeCeilingDb - kEnvelopeFloorDb), 0.0, 1.0);
        }

        // One exponential segment towards the target: exact for a level that is constant over
        // the block, whatever the block length. The last stretch is cut short so that the state
        // settles (in silence at exactly 0) instead of shrinking forever.
        const double distance = e.value - target;
        e.value = target + distance * (distance < 0.0 ? e.attackCoeff : e.releaseCoeff);
        if (std::abs (e.value - target) < 1.0e-9)
            e.value = target;

        sources[(int) ModSource::Env1 + i] = e.value;
    }
}

//======================================================================================
void ModulationEngine::rebuildRoutes() noexcept
{
    for (int i = 0; i < numModulatedTargets; ++i)
    {
        const int t = modulatedTargets[i].target;
        modulated[t] = false;
        offsets[t] = 0.0;
        applied[t] = 0.0;
    }
    numRoutes = 0;
    numModulatedTargets = 0;

    for (const ModSlot& slot : params.slots)
    {
        if (! slot.isActive())
            continue;

        routes[numRoutes++] = { (int) slot.source, slot.target, slot.depth };
        if (! modulated[slot.target])
        {
            modulated[slot.target] = true;
            const target::Range& r = kRanges[(size_t) slot.target];
            modulatedTargets[numModulatedTargets++] = { slot.target, r.logarithmic ? std::log (r.max / r.min) : r.max - r.min,
                                                        r.logarithmic };
        }
    }
}

void ModulationEngine::updateOffsets() noexcept
{
    for (int i = 0; i < numModulatedTargets; ++i)
        offsets[modulatedTargets[i].target] = 0.0;

    for (int i = 0; i < numRoutes; ++i)
        offsets[routes[i].target] += routes[i].depth * sources[routes[i].source];

    // Adding to the normalised value and mapping back is the same as adding offset * (max - min)
    // to a linear value, or multiplying a logarithmic one by (max / min) ^ offset. In that form
    // apply() needs no logarithm and reproduces the base value exactly when the offset is 0.
    for (int i = 0; i < numModulatedTargets; ++i)
    {
        const ModulatedTarget& m = modulatedTargets[i];
        applied[m.target] = m.logarithmic ? std::exp (offsets[m.target] * m.span) : offsets[m.target] * m.span;
    }
}

//======================================================================================
float ModulationEngine::sourceValue (ModSource source) const noexcept
{
    const int index = (int) source;
    return index > 0 && index < kNumModSources ? (float) sources[index] : 0.0f;
}

bool ModulationEngine::isTargetModulated (int t) const noexcept
{
    return isTarget (t) && modulated[t];
}

double ModulationEngine::getModulationOffset (int t) const noexcept
{
    return isTarget (t) ? offsets[t] : 0.0;
}

double ModulationEngine::apply (int t, double baseValue) const noexcept
{
    if (! isTarget (t) || ! modulated[t])
        return baseValue;

    const target::Range& r = kRanges[(size_t) t];
    return clampToRange (r.logarithmic ? baseValue * applied[t] : baseValue + applied[t], r.min, r.max);
}

} // namespace ejder
