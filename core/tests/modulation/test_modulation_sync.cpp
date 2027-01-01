// Tempo-synced LFOs against a simulated host: locked to the song position while it plays
// (every division, any block size, loops and jumps), free-running at the tempo while it is
// stopped, and no phase jumps when the tempo or the transport state changes.
//
// The host model: blocks of some length; before each block the transport (tempo, song position
// at the first sample of the block, playing or not) is handed over with the sample position of
// the block start, and the modulation is advanced in control blocks of 32 samples that sit on
// multiples of 32 of the absolute sample counter, as the engine does.

#include "tfw.h"

#include "ejder/Modulation.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace ejder;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr int kBlock = 32;
const ModulationEngine::Levels kSilence {};

double frac (double x) { return x - std::floor (x); }
double sawUp (double cycles) { return 2.0 * frac (cycles) - 1.0; }
bool nearWrap (double cycles) { return std::min (frac (cycles), 1.0 - frac (cycles)) < 1.0e-9; }

ModParams syncedLfo1 (LfoShape shape, int division, double phase = 0.0)
{
    ModParams p;
    p.lfos[0].shape = shape;
    p.lfos[0].tempoSync = true;
    p.lfos[0].syncDivision = division;
    p.lfos[0].phase = phase;
    p.lfos[0].rateHz = 13.0; // must be ignored while synced
    return p;
}

/** A host timeline and the engine-like way of driving the modulation from it. */
struct Host
{
    explicit Host (double sampleRateToUse) : sampleRate (sampleRateToUse) {}

    // Where the modulation's clock is, relative to the audio being processed: `lagging` advances
    // to a control tick when the audio reaches it, `leading` is one control block ahead.
    enum class Scheme
    {
        lagging,
        leading
    };

    /** Processes one host block. onTick (position) is called after every control-rate advance. */
    template <typename OnTick>
    void processBlock (ModulationEngine& mod, int numSamples, Scheme scheme, OnTick&& onTick)
    {
        // The transport that will be in force from this block on, for the reference calculation.
        anchorSample = blockStart;
        anchorPpq = ppq;
        anchorBpm = bpm;
        anchorPlaying = playing;
        mod.setTransport (Transport { bpm, ppq, playing }, blockStart);

        const std::int64_t blockEnd = blockStart + numSamples;
        const std::int64_t lead = scheme == Scheme::leading ? kBlock : 0;
        // Control ticks that the audio of this block reaches.
        while (mod.getSamplePosition() - lead + kBlock <= blockEnd)
        {
            mod.advance (kSilence, kBlock);
            onTick (mod.getSamplePosition());
        }

        if (playing)
            ppq += numSamples * bpm / (60.0 * sampleRate);
        blockStart = blockEnd;
    }

    /** Song position at a sample according to the transport handed over last. */
    double songPositionAt (std::int64_t sample) const
    {
        return anchorPlaying ? anchorPpq + (double) (sample - anchorSample) * anchorBpm / (60.0 * sampleRate) : anchorPpq;
    }

    double sampleRate;
    double bpm = 120.0, ppq = 0.0;
    bool playing = true;
    std::int64_t blockStart = 0;

    std::int64_t anchorSample = 0;
    double anchorPpq = 0.0, anchorBpm = 120.0;
    bool anchorPlaying = false;
};
} // namespace

//======================================================================================
TEST_CASE ("playing: one cycle per division, phase = song position, for every division and block size")
{
    const double sampleRate = 48000.0;
    std::printf ("    division   quarter notes   cycles per second at 128 bpm   largest error\n");
    for (int division = 0; division < kNumSyncDivisions; ++division)
    {
        const double quarterNotes = kSyncDivisions[division].quarterNotes, offset = 0.3;
        double worst = 0.0;
        int compared = 0;
        for (int blockSize : { 7, 32, 100, 441, 512, 1024 })
        {
            for (Host::Scheme scheme : { Host::Scheme::lagging, Host::Scheme::leading })
            {
                ModulationEngine mod;
                mod.prepare (sampleRate);
                mod.setParams (syncedLfo1 (LfoShape::SawUp, division, offset));
                Host host (sampleRate);
                host.bpm = 128.0;
                host.ppq = 17.25; // somewhere in the song
                while (host.blockStart < 3 * 48000)
                {
                    host.processBlock (mod, blockSize, scheme, [&] (std::int64_t position)
                    {
                        const double cycles = host.songPositionAt (position) / quarterNotes + offset;
                        if (nearWrap (cycles))
                            return;
                        worst = std::max (worst, std::abs (mod.sourceValue (ModSource::Lfo1) - sawUp (cycles)));
                        ++compared;
                    });
                }
            }
        }
        std::printf ("    %-8s   %7.4f         %8.4f                       %.2e\n", kSyncDivisions[division].name, quarterNotes,
                     128.0 / 60.0 / quarterNotes, worst);
        CHECK_MSG (worst <= 2.0e-6, "%s: off by %.3g", kSyncDivisions[division].name, worst);
        CHECK (compared > 50000);
    }

    // In plain numbers: at 120 bpm a "1/4" LFO is at the start of its cycle on every beat, a
    // "1 bar" LFO every four beats, and "1/8T" three times per beat.
    for (int division : { 8, 3, 13 })
    {
        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (syncedLfo1 (LfoShape::SawUp, division));
        const double quarterNotes = kSyncDivisions[division].quarterNotes;
        for (double beats : { 0.0, 1.0, 2.5, 4.0, 4.0 / 3.0, 100.75 })
        {
            mod.setTransport (Transport { 120.0, beats, true }, mod.getSamplePosition());
            const double expected = sawUp (beats / quarterNotes);
            if (! nearWrap (beats / quarterNotes))
                CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), expected, 1.0e-6);
            // half a beat later (12000 samples at 120 bpm and 48 kHz)
            for (int i = 0; i < 375; ++i)
                mod.advance (kSilence, kBlock);
            if (! nearWrap ((beats + 0.5) / quarterNotes))
                CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp ((beats + 0.5) / quarterNotes), 1.0e-6);
        }
    }
}

TEST_CASE ("a loop sounds the same on every pass, random shapes included; jumps are followed at once")
{
    // 120 bpm at 48 kHz: a beat is 24000 samples. The host loops over beats 8 .. 16 (192000
    // samples, a whole number of 512-sample blocks).
    const double sampleRate = 48000.0;
    ModParams params;
    const LfoShape shapes[] = { LfoShape::Sine, LfoShape::SampleAndHold, LfoShape::SmoothRandom, LfoShape::SawDown };
    const int divisions[] = { 3, 11, 8, 6 };
    for (int l = 0; l < kNumLfos; ++l)
    {
        params.lfos[(size_t) l].shape = shapes[l];
        params.lfos[(size_t) l].tempoSync = true;
        params.lfos[(size_t) l].syncDivision = divisions[l];
        params.lfos[(size_t) l].phase = 0.07 * (l + 1);
    }

    for (Host::Scheme scheme : { Host::Scheme::lagging, Host::Scheme::leading })
    {
        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (params);
        Host host (sampleRate);
        host.ppq = 8.0;

        // Four passes. The first one starts from the reset state (and, with the leading clock,
        // contains the extra tick that establishes the lead), so the comparison is between
        // passes 2, 3 and 4.
        std::vector<float> passes[4];
        for (auto& pass : passes)
        {
            host.ppq = 8.0; // the play head jumps back to the loop start
            for (int block = 0; block < 375; ++block)
                host.processBlock (mod, 512, scheme, [&] (std::int64_t)
                {
                    for (int l = 0; l < kNumLfos; ++l)
                        pass.push_back (mod.sourceValue ((ModSource) ((int) ModSource::Lfo1 + l)));
                });
        }
        CHECK (passes[1].size() == 4u * 6000u);
        CHECK (passes[2] == passes[1]);
        CHECK (passes[3] == passes[1]);

        // The pattern is not trivially constant: the S&H LFO (1/8 notes) takes 16 values per pass.
        int changes = 0;
        for (size_t i = 4 + 1; i < passes[1].size(); i += 4)
            changes += passes[1][i] != passes[1][i - 4];
        CHECK (changes == 15 || changes == 16);
    }

    // A jump of the play head: the very next value is the one of the new position.
    ModulationEngine mod;
    mod.prepare (sampleRate);
    mod.setParams (syncedLfo1 (LfoShape::SawUp, 8)); // 1/4
    Host host (sampleRate);
    for (double target : { 3.2, 64.9, 0.1, -1.75 }) // the last one: a count-in before bar 1
    {
        for (int block = 0; block < 5; ++block)
            host.processBlock (mod, 512, Host::Scheme::lagging, [] (std::int64_t) {});
        host.ppq = target;
        bool first = true;
        host.processBlock (mod, 512, Host::Scheme::lagging, [&] (std::int64_t position)
        {
            if (first)
                CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (host.songPositionAt (position)), 1.0e-6);
            first = false;
        });
        CHECK (! first);
    }
}

//======================================================================================
TEST_CASE ("stopped: runs on at the tempo from where it was; starting snaps to the song; no jumps otherwise")
{
    const double sampleRate = 48000.0;
    const int division = 8; // 1/4: one cycle per beat
    ModulationEngine mod;
    mod.prepare (sampleRate);
    mod.setParams (syncedLfo1 (LfoShape::SawUp, division));

    // Reference: the position in cycles, integrated by hand.
    double cycles = 0.0;
    const auto runBlocks = [&] (int numBlocks, double cyclesPerSecond)
    {
        double worst = 0.0;
        for (int i = 0; i < numBlocks; ++i)
        {
            mod.advance (kSilence, kBlock);
            cycles += cyclesPerSecond * kBlock / sampleRate;
            if (! nearWrap (cycles))
                worst = std::max (worst, std::abs (mod.sourceValue (ModSource::Lfo1) - sawUp (cycles)));
        }
        return worst;
    };

    // Never played: runs at the default 120 bpm (2 cycles per second) from the start of a cycle.
    CHECK (runBlocks (700, 2.0) <= 1.0e-6);

    // Stopped at 90 bpm: 1.5 cycles per second, continuing from the same phase. The song
    // position reported while stopped (here 33) does not matter.
    mod.setTransport (Transport { 90.0, 33.0, false }, mod.getSamplePosition());
    CHECK (runBlocks (1000, 1.5) <= 1.0e-6);

    // The tempo changes while stopped: the speed follows, the phase does not jump.
    const float beforeTempoChange = mod.sourceValue (ModSource::Lfo1);
    mod.setTransport (Transport { 150.0, 33.0, false }, mod.getSamplePosition());
    CHECK (mod.sourceValue (ModSource::Lfo1) == beforeTempoChange);
    CHECK (runBlocks (1000, 2.5) <= 1.0e-6);

    // Play: the LFO snaps to the song position (10.625 beats -> 0.625 into its cycle).
    mod.setTransport (Transport { 150.0, 10.625, true }, mod.getSamplePosition());
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (10.625), 1.0e-6);
    cycles = 10.625;
    CHECK (runBlocks (900, 2.5) <= 1.0e-6);

    // Stop: it carries on from exactly there, whatever position the host reports now.
    const float beforeStop = mod.sourceValue (ModSource::Lfo1);
    mod.setTransport (Transport { 150.0, 2.0, false }, mod.getSamplePosition());
    CHECK (mod.sourceValue (ModSource::Lfo1) == beforeStop);
    CHECK (runBlocks (900, 2.5) <= 1.0e-6);

    // A free-running LFO ignores the transport altogether.
    ModParams freeParams;
    freeParams.lfos[0].shape = LfoShape::SawUp;
    freeParams.lfos[0].rateHz = 0.7;
    freeParams.lfos[0].syncDivision = 16;
    ModulationEngine freeLfo;
    freeLfo.prepare (sampleRate);
    freeLfo.setParams (freeParams);
    double worst = 0.0;
    for (int i = 1; i <= 3000; ++i)
    {
        if (i % 100 == 0)
            freeLfo.setTransport (Transport { 60.0 + i * 0.05, i * 0.37, (i / 100) % 2 == 0 }, freeLfo.getSamplePosition());
        freeLfo.advance (kSilence, kBlock);
        const double c = 0.7 * i * kBlock / sampleRate;
        if (! nearWrap (c))
            worst = std::max (worst, std::abs (freeLfo.sourceValue (ModSource::Lfo1) - sawUp (c)));
    }
    CHECK (worst <= 1.0e-6);
}

TEST_CASE ("tempo changes while playing are followed without phase jumps")
{
    // The host ramps the tempo from 80 to 180 bpm, a little per block, and integrates the song
    // position itself. A one-bar sine must stay a smooth curve: no step larger than its slope
    // at the fastest tempo allows, and always at the song position.
    const double sampleRate = 44100.0;
    const int division = 3; // 1 bar = 4 quarter notes
    for (Host::Scheme scheme : { Host::Scheme::lagging, Host::Scheme::leading })
    {
        ModulationEngine mod;
        mod.prepare (sampleRate);
        mod.setParams (syncedLfo1 (LfoShape::Sine, division));
        Host host (sampleRate);
        host.bpm = 80.0;

        double largestStep = 0.0, worstError = 0.0, previous = mod.sourceValue (ModSource::Lfo1);
        for (int block = 0; block < 2000; ++block)
        {
            host.bpm = 80.0 + 100.0 * block / 2000.0;
            host.processBlock (mod, 256, scheme, [&] (std::int64_t position)
            {
                const double value = mod.sourceValue (ModSource::Lfo1);
                largestStep = std::max (largestStep, std::abs (value - previous));
                previous = value;
                worstError = std::max (worstError, std::abs (value - std::sin (2.0 * kPi * host.songPositionAt (position) / 4.0)));
            });
        }
        const double steepest = 2.0 * kPi * (180.0 / 60.0 / 4.0) * kBlock / sampleRate; // per control block at 180 bpm
        CHECK_MSG (largestStep <= steepest * 1.01, "step of %.6f, the slope allows %.6f", largestStep, steepest);
        CHECK (largestStep > steepest * 0.5); // the bound is not vacuous
        // (With the modulation clock one control block ahead of the audio, the ticks past the
        // end of a block are extrapolated at that block's tempo, in the reference as well.)
        CHECK_MSG (worstError <= 2.0e-6, "off the song position by %.3g", worstError);
    }
}

TEST_CASE ("switching sync and division: keeps the phase when stopped, snaps to the song when playing")
{
    const double sampleRate = 48000.0;
    ModParams params;
    params.lfos[0].shape = LfoShape::SawUp;
    params.lfos[0].rateHz = 2.0;
    ModulationEngine mod;
    mod.prepare (sampleRate);
    mod.setParams (params);

    // Free at 2 Hz for 0.3 s: 0.6 cycles.
    for (int i = 0; i < 450; ++i)
        mod.advance (kSilence, kBlock);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (0.6), 1.0e-6);

    // Sync on while stopped (default tempo 120 bpm, division 1/2 = 2 beats: 1 cycle per second).
    params.lfos[0].tempoSync = true;
    params.lfos[0].syncDivision = 5;
    mod.setParams (params);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (0.6), 1.0e-6);
    for (int i = 0; i < 300; ++i)
        mod.advance (kSilence, kBlock);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (0.6 + 0.2), 1.0e-6);

    // Another division while stopped: 1/8 = half a beat, 4 cycles per second, same phase.
    params.lfos[0].syncDivision = 11;
    mod.setParams (params);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (0.8), 1.0e-6);
    for (int i = 0; i < 150; ++i)
        mod.advance (kSilence, kBlock);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (0.8 + 0.4), 1.0e-6);

    // Playing from beat 6.3 (at the current sample). Division 1/8: 12.6 cycles into the song.
    const double beatsPerSample = 120.0 / (60.0 * sampleRate);
    mod.setTransport (Transport { 120.0, 6.3, true }, mod.getSamplePosition());
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (12.6), 1.0e-6);
    for (int i = 0; i < 100; ++i)
        mod.advance (kSilence, kBlock);
    double beats = 6.3 + 3200.0 * beatsPerSample;
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (beats / 0.5), 1.0e-6);

    // Division changed while playing: straight to the song position in the new division
    // (1/4.: 1.5 beats per cycle).
    params.lfos[0].syncDivision = 6;
    mod.setParams (params);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (beats / 1.5), 1.0e-6);

    // Sync off while playing: free again at 2 Hz, continuing from that phase.
    params.lfos[0].tempoSync = false;
    mod.setParams (params);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (beats / 1.5), 1.0e-6);
    for (int i = 0; i < 150; ++i)
        mod.advance (kSilence, kBlock);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (beats / 1.5 + 0.2), 1.0e-6);

    // Sync on again while playing: back onto the song, which has moved on by those 4800 samples.
    beats += 4800.0 * beatsPerSample;
    params.lfos[0].tempoSync = true;
    mod.setParams (params);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (beats / 1.5), 1.0e-6);
}

TEST_CASE ("a transport that starts in the future takes effect exactly at its sample")
{
    const double sampleRate = 48000.0;
    ModulationEngine mod;
    mod.prepare (sampleRate);
    mod.setParams (syncedLfo1 (LfoShape::SawUp, 8)); // 1/4, stopped at 120 bpm: 2 cycles per second

    for (int i = 0; i < 100; ++i)
        mod.advance (kSilence, kBlock); // position 3200
    const double cyclesAt3200 = 2.0 * 3200.0 / sampleRate;

    // The host announces: playing from beat 40.5 at sample 3250 (18 samples into the next control block).
    mod.setTransport (Transport { 120.0, 40.5, true }, 3250);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (cyclesAt3200), 1.0e-6); // nothing yet

    mod.advance (kSilence, 16); // 3216: still before the start
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (2.0 * 3216.0 / sampleRate), 1.0e-6);

    mod.advance (kSilence, 48); // 3264: 14 samples after the start
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (40.5 + 14.0 * 2.0 / sampleRate), 1.0e-6);

    // The other way round: stopping at a sample in the future keeps the phase reached there.
    mod.setTransport (Transport { 60.0, 0.0, false }, 3300); // stops at 3300, tempo now 60 bpm
    mod.advance (kSilence, 64); // 3328
    const double atStop = 40.5 + 50.0 * 2.0 / sampleRate; // beats at sample 3300
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (atStop + 28.0 * 1.0 / sampleRate), 1.0e-6);

    // A transport whose block started in the past applies as if it had been known then:
    // playing from beat 7 at sample 3300, read at 3328.
    mod.setTransport (Transport { 120.0, 7.0, true }, 3300);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (7.0 + 28.0 * 2.0 / sampleRate), 1.0e-6);

    // Two announcements before the clock reaches either: both take effect, each at its sample.
    // Stopped until 3210, then playing from beat 10 at 120 bpm, stopped again at 3220, now at
    // 60 bpm (one cycle per second); read at 3232.
    {
        ModulationEngine twice;
        twice.prepare (sampleRate);
        twice.setParams (syncedLfo1 (LfoShape::SawUp, 8));
        for (int i = 0; i < 100; ++i)
            twice.advance (kSilence, kBlock);
        twice.setTransport (Transport { 120.0, 10.0, true }, 3210);
        twice.setTransport (Transport { 60.0, 99.0, false }, 3220);
        twice.advance (kSilence, kBlock);
        CHECK_NEAR (twice.sourceValue (ModSource::Lfo1), sawUp (10.0 + 10.0 * 2.0 / sampleRate + 12.0 * 1.0 / sampleRate), 1.0e-6);
    }

    // reset() also forgets a transport that has not started yet.
    {
        ModulationEngine fresh;
        fresh.prepare (sampleRate);
        fresh.setParams (syncedLfo1 (LfoShape::SawUp, 8));
        fresh.setTransport (Transport { 120.0, 5.5, true }, 100);
        fresh.reset();
        fresh.advance (kSilence, 200);
        CHECK_NEAR (fresh.sourceValue (ModSource::Lfo1), sawUp (2.0 * 200.0 / sampleRate), 1.0e-6); // stopped, 120 bpm, from 0
    }

    // Unusable tempo or position: 120 bpm and beat 0 are assumed instead.
    const double nan = std::nan ("");
    mod.setTransport (Transport { nan, nan, true }, mod.getSamplePosition());
    for (int i = 0; i < 100; ++i)
        mod.advance (kSilence, kBlock);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (3200.0 * 2.0 / sampleRate), 1.0e-6);
    mod.setTransport (Transport { -5.0, 0.25, true }, mod.getSamplePosition());
    for (int i = 0; i < 100; ++i)
        mod.advance (kSilence, kBlock);
    CHECK_NEAR (mod.sourceValue (ModSource::Lfo1), sawUp (0.25 + 3200.0 * 2.0 / sampleRate), 1.0e-6);
}

TFW_MAIN()
