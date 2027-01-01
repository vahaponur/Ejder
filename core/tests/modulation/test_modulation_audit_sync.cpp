// Audit: tempo-synced LFOs against a host timeline that is deliberately awkward.
//
// The specification (ARCHITECTURE.md 4.6): while the host plays, a synced LFO is locked to the
// song position, the same phase at the same bar on every pass; when the host stops it runs on
// freely at the tempo. The reference here is a few lines that say exactly that:
//
//     playing:  cycles = ppq / quarterNotes                (re-read at every block start)
//     stopped:  cycles continue from where they are, at bpm / (60 * quarterNotes) per second
//
// and the host hands over (tempo, song position at the first sample of the block, playing) once
// per block, as Engine::setTransport does. Around that: random block sizes from 1 sample up,
// tempo ramps, loops whose length is not a whole number of samples, jumps of the play head
// (also to before bar 1), stops and starts in the middle of everything, and three different
// ways an engine may keep the modulation clock relative to the audio it is processing.
//
// The LFO is a rising saw wherever the phase itself is the point (value -> phase is exact);
// the other shapes, the random ones included, are compared with closed forms written here.

#include "tfw.h"

#include "ejder/Modulation.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kTwoPi = 6.283185307179586476925;
constexpr int kTick = 32;
const ModulationEngine::Levels kSilence {};

double frac (double x) { return x - std::floor (x); }

double phaseDistance (double a, double b)
{
    const double d = frac (a - b);
    return std::min (d, 1.0 - d);
}

struct Rng
{
    std::uint64_t s;
    std::uint64_t bits()
    {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        return s * 0x2545F4914F6CDD1Dull;
    }
    double unit() { return (double) (bits() >> 11) * (1.0 / 9007199254740992.0); }
    int range (int lo, int hi) { return lo + (int) (bits() % (std::uint64_t) (hi - lo + 1)); }
};

//--------------------------------------------------------------------------------------
// The shapes, from their descriptions (the random ones: SplitMix64 addressed by cycle number,
// seeds as shipped; drift: monotone cubic through those values).
double randomOf (int lfo, std::int64_t cycle)
{
    constexpr std::uint64_t seeds[4] = { 0x243F6A8885A308D3ull, 0x13198A2E03707344ull, 0xA4093822299F31D0ull, 0x082EFA98EC4E6C89ull };
    std::uint64_t z = seeds[lfo] + (std::uint64_t) cycle * 0x9E3779B97F4A7C15ull;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    z ^= z >> 31;
    return (double) (z >> 11) / 4503599627370496.0 - 1.0;
}

double shapeAt (LfoShape shape, int lfo, double x)
{
    const double f = frac (x);
    const auto cycle = (std::int64_t) std::floor (x);
    switch (shape)
    {
        case LfoShape::Sine:          return std::sin (kTwoPi * f);
        case LfoShape::Triangle:      return 1.0 - 4.0 * std::abs (frac (x + 0.25) - 0.5);
        case LfoShape::SawUp:         return 2.0 * f - 1.0;
        case LfoShape::SawDown:       return 1.0 - 2.0 * f;
        case LfoShape::Square:        return f < 0.5 ? 1.0 : -1.0;
        case LfoShape::SampleAndHold: return randomOf (lfo, cycle);
        case LfoShape::SmoothRandom:
        {
            const double before = randomOf (lfo, cycle - 1), from = randomOf (lfo, cycle), to = randomOf (lfo, cycle + 1), after = randomOf (lfo, cycle + 2);
            const auto tangent = [] (double l, double r) { return l * r > 0.0 ? 2.0 * l * r / (l + r) : 0.0; };
            const double m0 = tangent (from - before, to - from), m1 = tangent (to - from, after - to);
            return (1.0 + 2.0 * f) * (1.0 - f) * (1.0 - f) * from + f * (1.0 - f) * (1.0 - f) * m0 + f * f * (3.0 - 2.0 * f) * to + f * f * (f - 1.0) * m1;
        }
    }
    return 0.0;
}

bool jumpsNear (LfoShape shape, double x)
{
    const double f = frac (x), edge = std::min (f, 1.0 - f);
    if (shape == LfoShape::SawUp || shape == LfoShape::SawDown || shape == LfoShape::SampleAndHold)
        return edge < 1.0e-7;
    if (shape == LfoShape::Square)
        return edge < 1.0e-7 || std::abs (f - 0.5) < 1.0e-7;
    return false;
}

//--------------------------------------------------------------------------------------
/** How the engine keeps the modulation clock while it processes a host block [start, end):
    lagging   advances to a control tick when the audio has reached it (clock <= audio),
    leading   advances a whole control block as soon as the audio enters it (clock >= audio),
    exact     brings the clock to the very first sample of the block before handing over the
              transport, and then on to the last one (partial control blocks at both ends). */
enum class Clocking
{
    lagging,
    leading,
    exact
};

/** The reference: the position of one synced LFO in cycles, by the two rules in the header. */
struct ReferenceLfo
{
    double sampleRate, quarterNotes;
    double anchorCycles = 0.0, cyclesPerSample = 0.0;
    std::int64_t anchorSample = 0;

    ReferenceLfo (double sr, double qn) : sampleRate (sr), quarterNotes (qn), cyclesPerSample (120.0 / (60.0 * sr * qn)) {}

    double cyclesAt (std::int64_t sample) const { return anchorCycles + (double) (sample - anchorSample) * cyclesPerSample; }

    void announce (std::int64_t blockStart, double bpm, double ppq, bool playing)
    {
        anchorCycles = playing ? ppq / quarterNotes : cyclesAt (blockStart);
        anchorSample = blockStart;
        cyclesPerSample = bpm / (60.0 * sampleRate * quarterNotes);
    }
};

struct Host
{
    double sampleRate;
    double bpm = 120.0, ppq = 0.0;
    bool playing = false;
    std::int64_t position = 0; // of the next block's first sample

    /** One host block. onTick (clock position) runs after every advance of the modulation. */
    template <typename OnTick>
    void process (ModulationEngine& mod, ReferenceLfo* refs, int numRefs, int numSamples, Clocking clocking, OnTick&& onTick)
    {
        const std::int64_t end = position + numSamples;
        const auto advanceTo = [&] (std::int64_t target)
        {
            mod.advance (kSilence, (int) (target - mod.getSamplePosition()));
            onTick (mod.getSamplePosition());
        };

        if (clocking == Clocking::exact && mod.getSamplePosition() < position)
            advanceTo (position);

        mod.setTransport (Transport { bpm, ppq, playing }, position);
        for (int r = 0; r < numRefs; ++r)
            refs[r].announce (position, bpm, ppq, playing);

        if (clocking == Clocking::lagging)
            while (mod.getSamplePosition() + kTick <= end)
                advanceTo (mod.getSamplePosition() + kTick);
        else if (clocking == Clocking::leading)
            while (mod.getSamplePosition() < end)
                advanceTo (mod.getSamplePosition() + kTick);
        else
            while (mod.getSamplePosition() < end - 1) // up to the last sample of the block, in ticks on the 32 grid
                advanceTo (std::min (end - 1, (mod.getSamplePosition() / kTick + 1) * kTick));

        if (playing)
            ppq += (double) numSamples * bpm / (60.0 * sampleRate);
        position = end;
    }
};

ModParams syncedSaws (const int divisions[kNumLfos], double phase)
{
    ModParams p;
    for (int l = 0; l < kNumLfos; ++l)
        p.lfos[(size_t) l] = { LfoShape::SawUp, true, 5.0 + l, divisions[l], phase };
    return p;
}

double sawPhase (const ModulationEngine& mod, int lfo)
{
    return 0.5 * ((double) mod.sourceValue ((ModSource) ((int) ModSource::Lfo1 + lfo)) + 1.0);
}

const char* nameOf (Clocking c) { return c == Clocking::lagging ? "lagging" : (c == Clocking::leading ? "leading" : "exact"); }
} // namespace

//======================================================================================
TEST_CASE ("audit: playing, every division, random block sizes from 1 sample, a tempo ramp: locked to the song position")
{
    const double sampleRate = 44100.0, offset = 0.3;
    std::printf ("    clock     blocks     ticks compared   worst phase error (cycles)\n");
    for (Clocking clocking : { Clocking::lagging, Clocking::leading, Clocking::exact })
        for (int sizes = 0; sizes < 3; ++sizes) // 0: tiny blocks, 1: ordinary, 2: anything
        {
            double worst = 0.0;
            long compared = 0;
            for (int firstDivision = 0; firstDivision < kNumSyncDivisions; firstDivision += kNumLfos)
            {
                int divisions[kNumLfos];
                for (int l = 0; l < kNumLfos; ++l)
                    divisions[l] = std::min (firstDivision + l, kNumSyncDivisions - 1);

                ModulationEngine mod;
                mod.prepare (sampleRate);
                mod.setParams (syncedSaws (divisions, offset));
                std::vector<ReferenceLfo> refs;
                for (int d : divisions)
                    refs.emplace_back (sampleRate, kSyncDivisions[d].quarterNotes);

                Host host { sampleRate };
                host.playing = true;
                host.ppq = 37.4375;
                Rng rng { 1000u + (std::uint64_t) firstDivision + (std::uint64_t) sizes * 17u };
                const std::int64_t total = (std::int64_t) (12.0 * sampleRate);
                while (host.position < total)
                {
                    // The tempo ramps from 60 to 200 bpm over the run, one value per block.
                    host.bpm = 60.0 + 140.0 * (double) host.position / (double) total;
                    const int n = sizes == 0 ? rng.range (1, 9) : (sizes == 1 ? 64 << rng.range (0, 4) : rng.range (1, 700));
                    host.process (mod, refs.data(), kNumLfos, n, clocking, [&] (std::int64_t clock)
                    {
                        for (int l = 0; l < kNumLfos; ++l)
                        {
                            const double expected = refs[(size_t) l].cyclesAt (clock) + offset;
                            if (std::min (frac (expected), 1.0 - frac (expected)) < 1.0e-6)
                                continue; // on the saw's jump either side is right
                            worst = std::max (worst, phaseDistance (sawPhase (mod, l), expected));
                            ++compared;
                        }
                    });
                }
            }
            std::printf ("    %-8s  %-9s  %8ld         %.2e\n", nameOf (clocking), sizes == 0 ? "1..9" : (sizes == 1 ? "64..1024" : "1..700"), compared, worst);
            CHECK_MSG (worst <= 1.0e-6, "%s clock: off the song position by %.3g cycles", nameOf (clocking), worst);
            CHECK (compared > 50000);
        }
}

TEST_CASE ("audit: the reference itself: a quarter-note LFO at 120 bpm starts a cycle on every beat")
{
    // The check above compares against a model; this one pins the model to plain numbers.
    const double sampleRate = 48000.0; // one beat = 24000 samples at 120 bpm
    const int divisions[kNumLfos] = { 8, 3, 11, 13 }; // 1/4, 1 bar, 1/8, 1/8T
    ModulationEngine mod;
    mod.prepare (sampleRate);
    mod.setParams (syncedSaws (divisions, 0.0));
    Host host { sampleRate };
    host.playing = true;
    ReferenceLfo unused (sampleRate, 1.0);
    for (int block = 0; block < 1000; ++block)
        host.process (mod, &unused, 0, 480, Clocking::exact, [&] (std::int64_t clock)
        {
            const double beats = (double) clock / 24000.0;
            const double expected[kNumLfos] = { beats, beats / 4.0, beats * 2.0, beats * 3.0 };
            for (int l = 0; l < kNumLfos; ++l)
                if (std::min (frac (expected[l]), 1.0 - frac (expected[l])) > 1.0e-6)
                    CHECK_NEAR (sawPhase (mod, l), frac (expected[l]), 1.0e-6);
        });
    CHECK (host.position == 480000);
}

//======================================================================================
TEST_CASE ("audit: a loop that is a whole number of samples: every pass is bit-identical, all seven shapes")
{
    // 120 bpm at 48 kHz, loop over beats 4 .. 12 = 192000 samples; the host cuts its blocks at
    // the loop end, as hosts do, so each pass sees the same blocks.
    const double sampleRate = 48000.0;
    const LfoShape shapeSets[2][kNumLfos] = { { LfoShape::Sine, LfoShape::Triangle, LfoShape::SawUp, LfoShape::Square },
                                              { LfoShape::SampleAndHold, LfoShape::SmoothRandom, LfoShape::SawDown, LfoShape::SmoothRandom } };
    const int divisions[kNumLfos] = { 5, 12, 9, 14 };
    for (Clocking clocking : { Clocking::lagging, Clocking::leading, Clocking::exact })
        for (const auto& shapes : shapeSets)
        {
            ModParams params;
            for (int l = 0; l < kNumLfos; ++l)
                params.lfos[(size_t) l] = { shapes[l], true, 1.0, divisions[l], 0.05 * (l + 1) };
            ModulationEngine mod;
            mod.prepare (sampleRate);
            mod.setParams (params);

            Host host { sampleRate };
            host.playing = true;
            host.ppq = 0.0;
            ReferenceLfo unused (sampleRate, 1.0);
            std::vector<std::vector<float>> passes;
            std::vector<float> current;
            const auto record = [&] (std::int64_t)
            {
                for (int l = 0; l < kNumLfos; ++l)
                    current.push_back (mod.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l)));
            };

            // Lead-in from beat 0 to the loop start (96000 samples), then five passes.
            Rng rng { 3 };
            std::vector<int> blockSizes; // one pass worth of random blocks, reused for every pass
            for (int left = 192000; left > 0;)
            {
                const int n = std::min (left, rng.range (1, 1500));
                blockSizes.push_back (n);
                left -= n;
            }
            for (int left = 96000; left > 0; left -= 480)
                host.process (mod, &unused, 0, 480, clocking, [] (std::int64_t) {});
            CHECK_NEAR (host.ppq, 4.0, 1.0e-9);
            for (int pass = 0; pass < 5; ++pass)
            {
                host.ppq = 4.0; // the play head jumps back
                current.clear();
                for (int n : blockSizes)
                    host.process (mod, &unused, 0, n, clocking, record);
                passes.push_back (current);
            }
            // The first pass can differ in its first tick (it follows the lead-in instead of a
            // jump); passes 2 .. 5 follow identical histories.
            CHECK (passes[1].size() > 20000);
            for (int pass = 2; pass < 5; ++pass)
                CHECK_MSG (passes[(size_t) pass] == passes[1], "%s clock: pass %d differs from pass 2", nameOf (clocking), pass + 1);
        }
}

TEST_CASE ("audit: a loop that is not a whole number of samples, jumps and a count-in: every shape is a function of the song position")
{
    // 137 bpm at 44.1 kHz: the 4-beat loop is 77255.47 samples long. The host cuts the block at
    // the first sample at or past the loop end and wraps the overshoot into the next pass, so no
    // two passes line up; what must hold is value == shape (ppq / quarterNotes + offset).
    const double sampleRate = 44100.0, loopStart = 16.0, loopEnd = 20.0;
    const LfoShape allShapes[] = { LfoShape::Sine, LfoShape::Triangle, LfoShape::SawUp, LfoShape::SawDown, LfoShape::Square,
                                   LfoShape::SampleAndHold, LfoShape::SmoothRandom };
    std::printf ("    clock     worst deviation from shape (song position), all shapes   compared\n");
    for (Clocking clocking : { Clocking::lagging, Clocking::leading, Clocking::exact })
    {
        double worst = 0.0;
        long compared = 0;
        for (int set = 0; set < 7; ++set)
        {
            ModParams params;
            LfoShape shapes[kNumLfos];
            int divisions[kNumLfos];
            for (int l = 0; l < kNumLfos; ++l)
            {
                shapes[l] = allShapes[(set + l) % 7];
                divisions[l] = (set * 5 + l * 3) % kNumSyncDivisions;
                params.lfos[(size_t) l] = { shapes[l], true, 1.0, divisions[l], 0.21 };
            }
            ModulationEngine mod;
            mod.prepare (sampleRate);
            mod.setParams (params);
            std::vector<ReferenceLfo> refs;
            for (int d : divisions)
                refs.emplace_back (sampleRate, kSyncDivisions[d].quarterNotes);

            Host host { sampleRate };
            host.playing = true;
            host.bpm = 137.0;
            host.ppq = -2.5; // a count-in before bar 1
            Rng rng { 50u + (std::uint64_t) set };
            int wraps = 0;
            const auto check = [&] (std::int64_t clock)
            {
                for (int l = 0; l < kNumLfos; ++l)
                {
                    const double x = refs[(size_t) l].cyclesAt (clock) + 0.21;
                    if (jumpsNear (shapes[l], x))
                        continue;
                    worst = std::max (worst, std::abs ((double) mod.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l)) - shapeAt (shapes[l], l, x)));
                    ++compared;
                }
            };

            // Count-in and run-up to the loop, then 6 passes, then a few jumps of the play head.
            while (wraps < 6)
            {
                const double beatsPerSample = host.bpm / (60.0 * sampleRate);
                int n = rng.range (1, 1024);
                if (host.ppq < loopEnd && host.ppq + n * beatsPerSample >= loopEnd)
                    n = std::max (1, (int) std::ceil ((loopEnd - host.ppq) / beatsPerSample));
                host.process (mod, refs.data(), kNumLfos, n, clocking, check);
                if (host.ppq >= loopEnd)
                {
                    host.ppq = loopStart + (host.ppq - loopEnd);
                    ++wraps;
                }
            }
            for (double target : { 3.0, 1000.125, -7.75, 0.0, 250000.5, 12.0 })
            {
                host.ppq = target;
                for (int b = 0; b < 30; ++b)
                    host.process (mod, refs.data(), kNumLfos, rng.range (1, 600), clocking, check);
            }
        }
        std::printf ("    %-8s  %.2e                                                 %ld\n", nameOf (clocking), worst, compared);
        // A float carries the value to 6e-8; the steepest shape (a saw at 250000 beats and a
        // 1/32 division) turns the rounding of the position into 2e-9.
        CHECK_MSG (worst <= 2.0e-6, "%s clock: a shape is %.3g away from its value at the song position", nameOf (clocking), worst);
        CHECK (compared > 100000);
    }
}

//======================================================================================
TEST_CASE ("audit: stop, tempo changes while stopped, start: free-running at the tempo from where it was, then back on the song")
{
    const double sampleRate = 48000.0, offset = 0.0;
    const int divisions[kNumLfos] = { 8, 6, 12, 2 };
    std::printf ("    clock     worst phase error (cycles)   largest phase step at a stop (cycles)   largest regular step\n");
    for (Clocking clocking : { Clocking::lagging, Clocking::leading, Clocking::exact })
    {
        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (syncedSaws (divisions, offset));
        std::vector<ReferenceLfo> refs;
        for (int d : divisions)
            refs.emplace_back (sampleRate, kSyncDivisions[d].quarterNotes);

        Host host { sampleRate };
        Rng rng { 808 };
        double worst = 0.0, worstStepAtStop = 0.0, largestRegularStep = 0.0;
        double previousPhase[kNumLfos] {};
        std::int64_t previousClock = 0;
        bool justStopped = false;
        long compared = 0;

        const auto check = [&] (std::int64_t clock)
        {
            for (int l = 0; l < kNumLfos; ++l)
            {
                const double expected = refs[(size_t) l].cyclesAt (clock) + offset;
                const double phase = sawPhase (mod, l);
                if (std::min (frac (expected), 1.0 - frac (expected)) > 1.0e-6)
                {
                    worst = std::max (worst, phaseDistance (phase, expected));
                    ++compared;
                }
                // Movement since the previous tick, as a phase step (the fastest LFO here does
                // 0.011 cycles per tick at 200 bpm, far from the wrap-around of the distance).
                const double step = phaseDistance (phase, previousPhase[l]) / std::max<double> (1.0, (double) (clock - previousClock) / kTick);
                if (justStopped)
                    worstStepAtStop = std::max (worstStepAtStop, step);
                else if (! host.playing)
                    largestRegularStep = std::max (largestRegularStep, step);
                previousPhase[l] = phase;
            }
            previousClock = clock;
            justStopped = false;
        };

        for (int phaseOfSession = 0; phaseOfSession < 60; ++phaseOfSession)
        {
            const bool play = phaseOfSession % 2 == 0;
            if (! play && host.playing)
                justStopped = true;
            host.playing = play;
            if (play)
                host.ppq = std::floor (rng.unit() * 400.0) * 0.25 - 4.0; // start somewhere else every time
            for (int b = 0; b < 40; ++b)
            {
                if (b % 10 == 0)
                    host.bpm = 50.0 + 150.0 * rng.unit(); // the tempo changes while playing and while stopped
                if (! play && b == 20)
                    host.ppq = 0.0; // "return to zero" while stopped must not move a stopped LFO
                host.process (mod, refs.data(), kNumLfos, rng.range (1, 512), clocking, check);
            }
        }
        std::printf ("    %-8s  %.2e                     %.5f                                  %.5f\n", nameOf (clocking), worst, worstStepAtStop,
                     largestRegularStep);
        CHECK_MSG (worst <= 1.0e-6, "%s clock: phase off by %.3g cycles", nameOf (clocking), worst);
        CHECK (compared > 20000);
        // Stopping is not an event for the LFO: the step across a stop is an ordinary step, at
        // most that of the fastest LFO at the fastest tempo (200 bpm, 1/16.: 0.0059 cycles per
        // tick). With the clock ahead of the audio a new tempo is learnt up to 31 samples late
        // and applied as of the block start, so one step may also contain that correction:
        // just under two ticks' worth.
        const double fastestTick = 200.0 / (60.0 * 0.375) * kTick / sampleRate;
        const double stepBound = (clocking == Clocking::leading ? 63.0 / 32.0 : 1.0) * fastestTick * 1.001;
        CHECK_MSG (worstStepAtStop <= stepBound, "%s clock: the phase jumps by %.4f cycles when the transport stops (bound %.4f)",
                   nameOf (clocking), worstStepAtStop, stepBound);
        CHECK_MSG (largestRegularStep > 0.001 && largestRegularStep <= stepBound, "%s clock: step of %.4f cycles while stopped (bound %.4f)",
                   nameOf (clocking), largestRegularStep, stepBound);
    }
}

//======================================================================================
TEST_CASE ("audit: switching sync and division at random moments, playing and stopped")
{
    // Model: a free LFO integrates rateHz; a synced one follows the two rules. Switching keeps
    // the position, except that a synced LFO is on the song position whenever the host plays.
    // Parameter changes take effect at the modulation clock, wherever that is.
    const double sampleRate = 48000.0;
    for (Clocking clocking : { Clocking::lagging, Clocking::exact })
    {
        Rng rng { 4711 };
        ModParams params;
        params.lfos[0] = { LfoShape::SawUp, false, 2.0, 8, 0.0 };
        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (params);

        Host host { sampleRate };
        // Reference state.
        double cycles = 0.0, cyclesPerSample = 2.0 / sampleRate;
        std::int64_t anchor = 0;
        // The transport as last announced, for "where is the song at the clock position".
        double trBpm = 120.0, trPpq = 0.0;
        bool trPlaying = false;
        std::int64_t trStart = 0;

        const auto cyclesAt = [&] (std::int64_t s) { return cycles + (double) (s - anchor) * cyclesPerSample; };
        const auto reanchor = [&] (std::int64_t at, bool afterTransport)
        {
            const LfoParams& l = params.lfos[0];
            const double qn = kSyncDivisions[l.syncDivision].quarterNotes;
            if (! l.tempoSync)
            {
                if (afterTransport)
                    return; // a free LFO does not notice the transport
                cycles = cyclesAt (at);
                cyclesPerSample = l.rateHz / sampleRate;
            }
            else
            {
                cycles = trPlaying ? (trPpq + (double) (at - trStart) * trBpm / (60.0 * sampleRate)) / qn : cyclesAt (at);
                cyclesPerSample = trBpm / (60.0 * sampleRate * qn);
            }
            anchor = at;
        };

        double worst = 0.0;
        long compared = 0;
        for (int block = 0; block < 6000; ++block)
        {
            if (block % 37 == 0)
            {
                params.lfos[0].tempoSync = rng.range (0, 2) != 0;
                params.lfos[0].syncDivision = rng.range (0, kNumSyncDivisions - 1);
                params.lfos[0].rateHz = 0.5 + 10.0 * rng.unit();
                mod.setParams (params);
                reanchor (mod.getSamplePosition(), false);
            }
            if (block % 211 == 0)
            {
                host.playing = ! host.playing;
                host.bpm = 70.0 + 100.0 * rng.unit();
                if (host.playing)
                    host.ppq = 8.0 * rng.range (0, 20);
            }

            // Host::process, spelled out here because the reference needs the announcement too.
            // A block that brings a new tempo or transport state is long enough to contain a
            // control tick, so that its transport is in force before the next parameter change
            // (two announcements and a parameter change inside one control block is the corner
            // the header documents as extrapolated; it is not what this test is about).
            const int n = block % 211 == 0 ? 300 : rng.range (1, 300);
            const std::int64_t start = host.position, end = start + n;
            const auto tick = [&] (std::int64_t target)
            {
                mod.advance (kSilence, (int) (target - mod.getSamplePosition()));
                const double expected = cyclesAt (mod.getSamplePosition());
                if (std::min (frac (expected), 1.0 - frac (expected)) > 1.0e-6)
                {
                    worst = std::max (worst, phaseDistance (sawPhase (mod, 0), expected));
                    ++compared;
                }
            };
            if (clocking == Clocking::exact && mod.getSamplePosition() < start)
                tick (start);
            mod.setTransport (Transport { host.bpm, host.ppq, host.playing }, start);
            trBpm = host.bpm;
            trPpq = host.ppq;
            trPlaying = host.playing;
            trStart = start;
            // In the lagging scheme the transport takes effect at `start`, which the clock has not
            // reached yet; the reference re-anchors there (it can extrapolate both ways).
            reanchor (start, true);
            if (clocking == Clocking::lagging)
                while (mod.getSamplePosition() + kTick <= end)
                    tick (mod.getSamplePosition() + kTick);
            else
                while (mod.getSamplePosition() < end - 1)
                    tick (std::min (end - 1, (mod.getSamplePosition() / kTick + 1) * kTick));
            if (host.playing)
                host.ppq += (double) n * host.bpm / (60.0 * sampleRate);
            host.position = end;
        }
        CHECK_MSG (worst <= 1.0e-6, "%s clock: phase off by %.3g cycles", nameOf (clocking), worst);
        CHECK (compared > 20000);
    }
}

TFW_MAIN()
