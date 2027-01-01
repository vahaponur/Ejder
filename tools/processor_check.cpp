// Headless self-test of the processor layer (parameters, state, undo, band structure edits,
// modulation helpers, presets, latency, buses, real-time safety). It drives EjderAudioProcessor
// directly, the way a hostile host would, and prints one PASS / FAIL line per test.
//
//   ejder_processor_check             run everything; exit code 0 only if every test passed
//   ejder_processor_check WORD...     run only the tests whose name contains one of the words
//   ejder_processor_check --list      print the test names
//   ejder_processor_check --measure   print what the processor layer costs (times and sizes)
//
// The tests are engine-agnostic: they pass with the pass-through stub engine and are meant to keep
// passing with the real one. A few exact checks need to see inside the engine and only run when
// the stub is linked (the tool detects that and says so).
//
// Build the tool with -DEJDER_SANITIZE=thread or address,undefined to run the same tests under the
// sanitizers; the allocation / lock probe is switched off in those builds because the sanitizers
// replace the same functions.

#include "PluginProcessor.h"
#include "PresetManager.h"
#include "ui/Display.h"
#include "ui/ModDock.h"
#include "ui/Overlays.h"
#include "ui/Widgets.h"

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_gui_basics/juce_gui_basics.h>

#include "platform.h"

#if JUCE_MAC
 #include <dlfcn.h>
 #include <pthread.h>
#endif

#include <atomic>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <new>
#include <set>
#include <thread>
#include <vector>

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter();

//======================================================================================
// Real-time probe: counts heap operations and mutex locks made by one chosen thread.
//
// Everything under test (plugin code, JUCE, the engine) is linked statically into this
// executable, so definitions of malloc & co. placed here take precedence over the system's for
// all of that code; they count and forward. This is how the test proves that processBlock does
// not allocate or lock.
//======================================================================================
#if defined (__has_feature)
 #if __has_feature (address_sanitizer) || __has_feature (thread_sanitizer)
  #define EJDER_CHECK_RT_PROBE 0
 #endif
#endif

// Replacing malloc like this is a macOS affair (two-level namespaces, dlsym that does not allocate).
// The code under test is the same everywhere.
#if ! JUCE_MAC && ! defined (EJDER_CHECK_RT_PROBE)
 #define EJDER_CHECK_RT_PROBE 0
#endif

#ifndef EJDER_CHECK_RT_PROBE
 #define EJDER_CHECK_RT_PROBE 1
#endif

namespace rtprobe
{
static std::atomic<std::thread::id> watchedThread {};
static std::atomic<int> heapOperations { 0 }, mutexLocks { 0 };

/** Starts / stops counting what the calling thread does. */
static void watchThisThread (bool shouldWatch) noexcept
{
    watchedThread.store (shouldWatch ? std::this_thread::get_id() : std::thread::id {}, std::memory_order_relaxed);
}

static void resetCounts() noexcept
{
    heapOperations.store (0);
    mutexLocks.store (0);
}

#if EJDER_CHECK_RT_PROBE
static inline bool onWatchedThread() noexcept
{
    return watchedThread.load (std::memory_order_relaxed) == std::this_thread::get_id();
}

static inline void noteHeapOperation() noexcept
{
    if (onWatchedThread())
        heapOperations.fetch_add (1, std::memory_order_relaxed);
}

static inline void noteMutexLock() noexcept
{
    if (onWatchedThread())
        mutexLocks.fetch_add (1, std::memory_order_relaxed);
}

template <typename Function>
static Function* systemFunction (const char* name) noexcept
{
    return reinterpret_cast<Function*> (dlsym (RTLD_NEXT, name));
}
#endif
} // namespace rtprobe

#if EJDER_CHECK_RT_PROBE
extern "C"
{
void* malloc (size_t size)
{
    static const auto real = rtprobe::systemFunction<void* (size_t)> ("malloc");
    rtprobe::noteHeapOperation();
    return real (size);
}

void* calloc (size_t count, size_t size)
{
    static const auto real = rtprobe::systemFunction<void* (size_t, size_t)> ("calloc");
    rtprobe::noteHeapOperation();
    return real (count, size);
}

void* realloc (void* block, size_t size)
{
    static const auto real = rtprobe::systemFunction<void* (void*, size_t)> ("realloc");
    rtprobe::noteHeapOperation();
    return real (block, size);
}

int posix_memalign (void** result, size_t alignment, size_t size)
{
    static const auto real = rtprobe::systemFunction<int (void**, size_t, size_t)> ("posix_memalign");
    rtprobe::noteHeapOperation();
    return real (result, alignment, size);
}

void free (void* block)
{
    static const auto real = rtprobe::systemFunction<void (void*)> ("free");

    if (block != nullptr)
        rtprobe::noteHeapOperation();

    real (block);
}

int pthread_mutex_lock (pthread_mutex_t* mutex)
{
    static const auto real = rtprobe::systemFunction<int (pthread_mutex_t*)> ("pthread_mutex_lock");
    rtprobe::noteMutexLock();
    return real (mutex);
}
} // extern "C"

void* operator new (std::size_t size)
{
    if (auto* block = malloc (size != 0 ? size : 1))
        return block;

    throw std::bad_alloc();
}

void* operator new[] (std::size_t size) { return operator new (size); }

void* operator new (std::size_t size, std::align_val_t alignment)
{
    void* block = nullptr;

    if (posix_memalign (&block, juce::jmax (sizeof (void*), (size_t) alignment), size != 0 ? size : 1) == 0)
        return block;

    throw std::bad_alloc();
}

void* operator new[] (std::size_t size, std::align_val_t alignment) { return operator new (size, alignment); }

void operator delete (void* block) noexcept { free (block); }
void operator delete[] (void* block) noexcept { free (block); }
void operator delete (void* block, std::size_t) noexcept { free (block); }
void operator delete[] (void* block, std::size_t) noexcept { free (block); }
void operator delete (void* block, std::align_val_t) noexcept { free (block); }
void operator delete[] (void* block, std::align_val_t) noexcept { free (block); }
void operator delete (void* block, std::size_t, std::align_val_t) noexcept { free (block); }
void operator delete[] (void* block, std::size_t, std::align_val_t) noexcept { free (block); }
#endif

//======================================================================================
namespace
{
namespace idx = params::index;
namespace tgt = ejder::target;
using params::BandField;
using params::EnvField;
using params::LfoField;
using params::ModField;

//======================================================================================
// Mini test framework
//======================================================================================
int numChecksInTest = 0, numFailuresInTest = 0;
juce::StringArray failuresInTest;
juce::String noteForTest;

void expect (bool condition, const juce::String& message)
{
    ++numChecksInTest;

    if (! condition)
    {
        if (++numFailuresInTest <= 12)
            failuresInTest.add (message);
    }
}

bool same (float a, float b) noexcept { return juce::exactlyEqual (a, b); }
bool same (double a, double b) noexcept { return juce::exactlyEqual (a, b); }

void expectNear (double actual, double expected, double tolerance, const juce::String& message)
{
    expect (std::abs (actual - expected) <= tolerance,
            message + ": got " + juce::String (actual, 6) + ", expected " + juce::String (expected, 6));
}

void expectText (const juce::String& actual, const juce::String& expected, const juce::String& message)
{
    expect (actual == expected, message + ": got \"" + actual + "\", expected \"" + expected + "\"");
}

/** Remark printed after the test name (which engine, what was skipped ...). */
void note (const juce::String& text) { noteForTest = text; }

/** Runs the message loop for a while: timers, AsyncUpdaters and change messages are delivered. */
void pump (double seconds = 0.02)
{
    pumpMessages (seconds);
}

/** Runs the message loop until the condition holds, but not for ever: how soon the interface follows
    a change depends on how busy the machine is. Returns whether it holds. */
bool pumpUntil (const std::function<bool()>& condition, double maxSeconds = 5.0)
{
    for (double waited = 0.0; waited < maxSeconds && ! condition(); waited += 0.02)
        pump (0.02);

    return condition();
}

/** Long enough for the processor's housekeeping timer (80 ms) to fire at least twice. */
void pumpPastHousekeeping() { pump (0.25); }

//======================================================================================
// Helpers
//======================================================================================
juce::RangedAudioParameter& parameter (EjderAudioProcessor& p, int parameterIndex)
{
    return p.getParameterBank().parameter (parameterIndex);
}

/** Sets a parameter the way a host or a control does: normalised, notifying. */
void setPlain (EjderAudioProcessor& p, int parameterIndex, float plainValue)
{
    auto& param = parameter (p, parameterIndex);
    param.setValueNotifyingHost (param.convertTo0to1 (plainValue));
}

float getPlain (EjderAudioProcessor& p, int parameterIndex)
{
    return p.getParameterBank().get (parameterIndex);
}

params::Values valuesOf (EjderAudioProcessor& p)
{
    params::Values values;
    p.getParameterBank().capture (values);
    return values;
}

const juce::String& idOf (int parameterIndex) { return params::definition (parameterIndex).id; }

/** A random legal value of a parameter (on its grid). */
float randomValue (juce::Random& random, int parameterIndex)
{
    const auto& d = params::definition (parameterIndex);

    if (d.isDiscrete())
        return (float) random.nextInt (juce::Range<int> ((int) d.min, (int) d.max + 1));

    // logarithmic parameters: spread evenly over the octaves
    const double x = random.nextDouble();
    const double v = d.logarithmic ? (double) d.min * std::pow ((double) d.max / (double) d.min, x)
                                   : (double) d.min + ((double) d.max - (double) d.min) * x;
    return params::sanitise (parameterIndex, v);
}

void randomiseAll (EjderAudioProcessor& p, juce::Random& random)
{
    for (int i = 0; i < idx::count; ++i)
        setPlain (p, i, randomValue (random, i));
}

void expectSameValues (const params::Values& actual, const params::Values& expected, const juce::String& context)
{
    int numDifferent = 0;
    juce::String firstDifferences;

    for (int i = 0; i < idx::count; ++i)
    {
        if (! same (actual[(size_t) i], expected[(size_t) i]))
        {
            if (++numDifferent <= 4)
                firstDifferences << " " << idOf (i) << "=" << params::floatToString (actual[(size_t) i])
                                 << " (expected " << params::floatToString (expected[(size_t) i]) << ")";
        }
    }

    expect (numDifferent == 0, context + ": " + juce::String (numDifferent) + " parameters differ:" + firstDifferences);
}

bool allValuesLegal (EjderAudioProcessor& p)
{
    for (int i = 0; i < idx::count; ++i)
    {
        const auto& d = params::definition (i);
        const float v = getPlain (p, i);

        if (! std::isfinite (v) || v < d.min || v > d.max || ! same (v, params::sanitise (i, (double) v)))
            return false;
    }

    return true;
}

/** Deletes an editor the way a plugin wrapper does. */
void destroyEditor (EjderAudioProcessor& p, std::unique_ptr<juce::AudioProcessorEditor>& editor)
{
    if (editor != nullptr)
        p.editorBeingDeleted (editor.get());

    editor.reset();
}

/** Starts a test from a clean undo history: files what is still pending, then clears. */
void forgetHistory (EjderAudioProcessor& p)
{
    juce::ignoreUnused (p.getValueTreeState().copyState()); // makes the APVTS file pending parameter changes
    p.getUndoManager().clearUndoHistory();
}

juce::MemoryBlock stateOf (EjderAudioProcessor& p)
{
    juce::MemoryBlock block;
    p.getStateInformation (block);
    return block;
}

void restoreState (EjderAudioProcessor& p, const juce::MemoryBlock& block)
{
    p.setStateInformation (block.getData(), (int) block.getSize());
}

//======================================================================================
/** Feeds noise through a processor and looks at what comes out. */
struct AudioRun
{
    explicit AudioRun (EjderAudioProcessor& processorToUse, int seed = 1) : processor (processorToUse), random (seed) {}

    void prepare (double sampleRate, int blockSize)
    {
        processor.setRateAndBufferSizeDetails (sampleRate, blockSize);
        processor.prepareToPlay (sampleRate, blockSize);
    }

    /** Processes one block of noise. */
    void block (int numSamples, bool bypassed = false)
    {
        const int numChannels = juce::jmax (processor.getTotalNumInputChannels(), processor.getTotalNumOutputChannels());
        const int numMain = processor.getMainBusNumOutputChannels();

        buffer.setSize (numChannels, numSamples, false, false, true);

        for (int ch = 0; ch < numChannels; ++ch)
            for (int i = 0; i < numSamples; ++i)
                buffer.setSample (ch, i, amplitude * (2.0f * random.nextFloat() - 1.0f));

        for (int ch = 0; ch < numMain; ++ch)
            for (int i = 0; i < numSamples; ++i)
                inputEnergy += (double) buffer.getSample (ch, i) * (double) buffer.getSample (ch, i);

        if (bypassed)
            processor.processBlockBypassed (buffer, midi);
        else
            processor.processBlock (buffer, midi);

        for (int ch = 0; ch < numMain; ++ch)
        {
            for (int i = 0; i < numSamples; ++i)
            {
                const float s = buffer.getSample (ch, i);

                if (! std::isfinite (s))
                    allFinite = false;
                else
                    outputEnergy += (double) s * (double) s;

                peak = juce::jmax (peak, std::abs (s));
            }
        }
    }

    void run (int totalSamples, int blockSize, bool bypassed = false)
    {
        for (int done = 0; done < totalSamples; done += blockSize)
            block (blockSize, bypassed);
    }

    void resetStatistics()
    {
        inputEnergy = outputEnergy = 0.0;
        peak = 0.0f;
        allFinite = true;
    }

    /** Output level relative to the input level in dB (over everything since resetStatistics()). */
    double gainDb() const
    {
        return 10.0 * std::log10 (juce::jmax (1.0e-30, outputEnergy) / juce::jmax (1.0e-30, inputEnergy));
    }

    EjderAudioProcessor& processor;
    juce::Random random;
    juce::AudioBuffer<float> buffer;
    juce::MidiBuffer midi;
    float amplitude = 0.25f;
    double inputEnergy = 0.0, outputEnergy = 0.0;
    float peak = 0.0f;
    bool allFinite = true;
};

/** A play head that reports whatever the test tells it to. */
struct TestPlayHead final : public juce::AudioPlayHead
{
    juce::Optional<PositionInfo> getPosition() const override
    {
        if (! available)
            return {};

        PositionInfo info;
        info.setIsPlaying (playing);

        if (hasBpm)
            info.setBpm (bpm);
        if (hasPpq)
            info.setPpqPosition (ppq);
        if (hasSeconds)
            info.setTimeInSeconds (seconds);

        return info;
    }

    bool available = true, playing = false, hasBpm = false, hasPpq = false, hasSeconds = false;
    double bpm = 120.0, ppq = 0.0, seconds = 0.0;
};

/** True if the engine linked into this tool is the pass-through stub (core/stub). */
bool engineIsStub()
{
    static const bool isStub = []
    {
        EjderAudioProcessor p;
        setPlain (p, idx::band (0, BandField::style), (float) (int) ejder::Style::HardClip);
        setPlain (p, idx::band (0, BandField::drive), 100.0f);
        setPlain (p, idx::quality, 0.0f);
        p.setRateAndBufferSizeDetails (48000.0, 256);
        p.prepareToPlay (48000.0, 256);

        juce::AudioBuffer<float> buffer (2, 256), reference;
        juce::MidiBuffer midi;
        bool identical = true;

        for (int n = 0; n < 8; ++n)
        {
            for (int ch = 0; ch < 2; ++ch)
                for (int i = 0; i < 256; ++i)
                    buffer.setSample (ch, i, 0.9f * std::sin (0.05f * (float) (n * 256 + i)));

            reference.makeCopyOf (buffer);
            p.processBlock (buffer, midi);

            for (int ch = 0; ch < 2; ++ch)
                for (int i = 0; i < 256; ++i)
                    identical = identical && same (buffer.getSample (ch, i), reference.getSample (ch, i));
        }

        return identical; // full drive into a hard clipper and nothing changed: that is not a real engine
    }();

    return isStub;
}

/** Reads the engine-side value that belongs to a host parameter out of an EngineParams. Written
    out field by field, independently of the snapshot code it is used to verify. */
double engineField (const ejder::EngineParams& e, int parameterIndex)
{
    if (parameterIndex == idx::inputGain)      return e.global.inputGainDb;
    if (parameterIndex == idx::outputGain)     return e.global.outputGainDb;
    if (parameterIndex == idx::mix)            return e.global.mix;
    if (parameterIndex == idx::bypass)         return e.global.bypass ? 1.0 : 0.0;
    if (parameterIndex == idx::quality)        return (double) (int) e.global.quality;
    if (parameterIndex == idx::numBands)       return (double) e.global.numBands;
    if (parameterIndex == idx::crossoverSlope) return (double) (int) e.global.crossoverSlope;
    if (parameterIndex == idx::crossoverMode)  return (double) (int) e.global.crossoverMode;

    if (parameterIndex >= idx::firstCrossover && parameterIndex < idx::crossoverSlope)
        return e.global.crossoverHz[(size_t) (parameterIndex - idx::firstCrossover)];

    if (parameterIndex >= idx::firstBand && parameterIndex < idx::firstLfo)
    {
        const auto& b = e.bands[(size_t) ((parameterIndex - idx::firstBand) / params::kNumBandFields)];

        switch ((BandField) ((parameterIndex - idx::firstBand) % params::kNumBandFields))
        {
            case BandField::style:        return (double) (int) b.style;
            case BandField::drive:        return b.drive;
            case BandField::mix:          return b.mix;
            case BandField::level:        return b.levelDb;
            case BandField::pan:          return b.pan;
            case BandField::width:        return b.width;
            case BandField::feedback:     return b.feedback;
            case BandField::feedbackFreq: return b.feedbackFreqHz;
            case BandField::dynamics:     return b.dynamics;
            case BandField::toneBass:     return b.toneBassDb;
            case BandField::toneMid:      return b.toneMidDb;
            case BandField::toneTreble:   return b.toneTrebleDb;
            case BandField::tonePresence: return b.tonePresenceDb;
            case BandField::enabled:      return b.enabled ? 1.0 : 0.0;
            case BandField::mute:         return b.mute ? 1.0 : 0.0;
            case BandField::solo:         return b.solo ? 1.0 : 0.0;
        }
    }

    if (parameterIndex >= idx::firstLfo && parameterIndex < idx::firstEnv)
    {
        const auto& l = e.mod.lfos[(size_t) ((parameterIndex - idx::firstLfo) / params::kNumLfoFields)];

        switch ((LfoField) ((parameterIndex - idx::firstLfo) % params::kNumLfoFields))
        {
            case LfoField::shape:    return (double) (int) l.shape;
            case LfoField::sync:     return l.tempoSync ? 1.0 : 0.0;
            case LfoField::rate:     return l.rateHz;
            case LfoField::division: return (double) l.syncDivision;
            case LfoField::phase:    return l.phase;
        }
    }

    if (parameterIndex >= idx::firstEnv && parameterIndex < idx::firstMod)
    {
        const auto& v = e.mod.envs[(size_t) ((parameterIndex - idx::firstEnv) / params::kNumEnvFields)];

        switch ((EnvField) ((parameterIndex - idx::firstEnv) % params::kNumEnvFields))
        {
            case EnvField::source:      return (double) (int) v.source;
            case EnvField::attack:      return v.attackMs;
            case EnvField::release:     return v.releaseMs;
            case EnvField::sensitivity: return v.sensitivityDb;
        }
    }

    if (parameterIndex >= idx::firstMod && parameterIndex < idx::count)
    {
        const auto& s = e.mod.slots[(size_t) ((parameterIndex - idx::firstMod) / params::kNumModFields)];

        switch ((ModField) ((parameterIndex - idx::firstMod) % params::kNumModFields))
        {
            case ModField::source: return (double) (int) s.source;
            case ModField::target: return (double) s.target;
            case ModField::depth:  return s.depth;
        }
    }

    return std::numeric_limits<double>::quiet_NaN();
}

/** Field-by-field comparisons (the defaulted operator== of the engine's structs compares doubles
    with ==, which this project's warning flags reject). */
bool sameSnapshot (const ejder::EngineParams& a, const ejder::EngineParams& b)
{
    for (int i = 0; i < idx::count; ++i)
        if (! same (engineField (a, i), engineField (b, i)))
            return false;

    return true;
}

bool bandIsAtEngineDefaults (const ejder::EngineParams& e, int band)
{
    const ejder::EngineParams defaults;

    for (int f = 0; f < params::kNumBandFields; ++f)
        if (! same (engineField (e, idx::band (band, (BandField) f)), engineField (defaults, idx::band (band, (BandField) f))))
            return false;

    return true;
}

bool lfoIsAtEngineDefaults (const ejder::EngineParams& e, int lfo)
{
    const ejder::EngineParams defaults;

    for (int f = 0; f < params::kNumLfoFields; ++f)
        if (! same (engineField (e, idx::lfo (lfo, (LfoField) f)), engineField (defaults, idx::lfo (lfo, (LfoField) f))))
            return false;

    return true;
}

/** The factor between a parameter's plain value and its engine value, as the specification
    states it (percent -> 0..1, pan and dynamics -100..100 -> -1..1, degrees -> turns). */
double specScale (int parameterIndex)
{
    const auto& id = idOf (parameterIndex);

    if (id == "mix" || id.endsWith ("_drive") || id.endsWith ("_mix") || id.endsWith ("_pan") || id.endsWith ("_width")
        || id.endsWith ("_fb") || id.endsWith ("_dyn") || id.endsWith ("_depth"))
        return 100.0;

    if (id.endsWith ("_phase"))
        return 360.0;

    return 1.0;
}

//======================================================================================
// 1. Construction and destruction
//======================================================================================
void testLifecycle()
{
    for (int i = 0; i < 25; ++i)
    {
        EjderAudioProcessor p;
        expect (p.getParameters().size() == idx::count, "a fresh instance has all parameters");
    }

    for (int i = 0; i < 6; ++i)
    {
        auto p = std::make_unique<EjderAudioProcessor>();
        const int blockSize = 64 << i;
        AudioRun audio (*p, i + 1);
        audio.prepare (i % 2 == 0 ? 44100.0 : 96000.0, blockSize);
        audio.run (4 * blockSize, blockSize);
        expect (audio.allFinite, "output of a fresh instance is finite");

        if (i % 3 != 0)
            p->releaseResources(); // hosts do not always release before destroying

        p.reset();
        pump (0.005);
    }

    {
        // the way the plugin wrappers create it
        std::unique_ptr<juce::AudioProcessor> p (createPluginFilter());
        expect (dynamic_cast<EjderAudioProcessor*> (p.get()) != nullptr, "createPluginFilter() returns the processor");
    }

    {
        auto a = std::make_unique<EjderAudioProcessor>();
        auto b = std::make_unique<EjderAudioProcessor>();
        setPlain (*a, idx::inputGain, 6.0f);
        expect (same (getPlain (*a, idx::inputGain), 6.0f) && same (getPlain (*b, idx::inputGain), 0.0f), "instances do not share parameters");
        a.reset();
        pump();
        expect (same (getPlain (*b, idx::inputGain), 0.0f), "an instance survives the destruction of another");
    }

    {
        // destroyed while work for the message thread is still queued
        auto p = std::make_unique<EjderAudioProcessor>();
        const auto state = stateOf (*p);

        std::thread worker ([&]
        {
            restoreState (*p, state);
            setPlain (*p, idx::quality, 3.0f);
        });
        worker.join();

        p.reset();
        pumpPastHousekeeping(); // nothing may fire into the dead object
    }

    {
        // the placeholder editor, and the editor size travelling through the ui tree
        EjderAudioProcessor p;
        std::unique_ptr<juce::AudioProcessorEditor> editor (p.createEditorAndMakeActive());
        expect (editor != nullptr, "the processor creates an editor");

        if (editor != nullptr)
        {
            expect (editor->getWidth() >= 960 && editor->getHeight() >= 620, "editor has at least the minimum size");
            editor->setSize (1000, 700);
            expect ((int) p.getUiState().getProperty (UiIDs::editorWidth) == 1000
                    && (int) p.getUiState().getProperty (UiIDs::editorHeight) == 700, "editor size is written to the ui tree");
        }

        destroyEditor (p, editor);

        // a second editor opens at the size the first one left behind
        editor.reset (p.createEditorAndMakeActive());
        expect (editor != nullptr && editor->getWidth() == 1000 && editor->getHeight() == 700, "a new editor restores the stored size");
        destroyEditor (p, editor);
    }

    pump();
}

//======================================================================================
// 2. The parameter table against the specification (docs/ARCHITECTURE.md section 5)
//======================================================================================
struct SpecParameter
{
    juce::String id;
    float min, max, defaultValue;
};

std::vector<SpecParameter> specifiedParameters()
{
    std::vector<SpecParameter> spec;

    // Global
    spec.push_back ({ "in_gain", -24.0f, 24.0f, 0.0f });
    spec.push_back ({ "out_gain", -24.0f, 24.0f, 0.0f });
    spec.push_back ({ "mix", 0.0f, 100.0f, 100.0f });
    spec.push_back ({ "bypass", 0.0f, 1.0f, 0.0f });
    spec.push_back ({ "quality", 0.0f, 3.0f, 1.0f });
    spec.push_back ({ "num_bands", 1.0f, 6.0f, 1.0f });

    const float crossoverDefaults[] = { 120.0f, 500.0f, 2000.0f, 6000.0f, 12000.0f };
    for (int i = 0; i < 5; ++i)
        spec.push_back ({ "xover" + juce::String (i + 1) + "_freq", 30.0f, 18000.0f, crossoverDefaults[i] });

    spec.push_back ({ "xover_slope", 0.0f, 3.0f, 2.0f });
    spec.push_back ({ "xover_mode", 0.0f, 1.0f, 0.0f });

    // Per band
    const SpecParameter bandSpec[] = {
        { "style", 0.0f, 24.0f, 1.0f },        { "drive", 0.0f, 100.0f, 0.0f },       { "mix", 0.0f, 100.0f, 100.0f },
        { "level", -24.0f, 24.0f, 0.0f },      { "pan", -100.0f, 100.0f, 0.0f },      { "width", 0.0f, 200.0f, 100.0f },
        { "fb", 0.0f, 100.0f, 0.0f },          { "fb_freq", 20.0f, 20000.0f, 250.0f }, { "dyn", -100.0f, 100.0f, 0.0f },
        { "tone_bass", -12.0f, 12.0f, 0.0f },  { "tone_mid", -12.0f, 12.0f, 0.0f },   { "tone_treble", -12.0f, 12.0f, 0.0f },
        { "tone_presence", -12.0f, 12.0f, 0.0f }, { "enabled", 0.0f, 1.0f, 1.0f },    { "mute", 0.0f, 1.0f, 0.0f },
        { "solo", 0.0f, 1.0f, 0.0f }
    };

    for (int b = 1; b <= 6; ++b)
        for (const auto& s : bandSpec)
            spec.push_back ({ "band" + juce::String (b) + "_" + s.id, s.min, s.max, s.defaultValue });

    // Modulation
    for (int i = 1; i <= 4; ++i)
    {
        const auto prefix = "lfo" + juce::String (i) + "_";
        spec.push_back ({ prefix + "shape", 0.0f, 6.0f, 0.0f });
        spec.push_back ({ prefix + "sync", 0.0f, 1.0f, 0.0f });
        spec.push_back ({ prefix + "rate", 0.01f, 40.0f, 1.0f });
        spec.push_back ({ prefix + "div", 0.0f, 16.0f, 8.0f });
        spec.push_back ({ prefix + "phase", 0.0f, 360.0f, 0.0f });
    }

    for (int i = 1; i <= 2; ++i)
    {
        const auto prefix = "env" + juce::String (i) + "_";
        spec.push_back ({ prefix + "source", 0.0f, 7.0f, 0.0f });
        spec.push_back ({ prefix + "attack", 0.1f, 500.0f, 10.0f });
        spec.push_back ({ prefix + "release", 5.0f, 5000.0f, 200.0f });
        spec.push_back ({ prefix + "sens", -24.0f, 24.0f, 0.0f });
    }

    for (int i = 1; i <= 16; ++i)
    {
        const auto prefix = "mod" + juce::String (i) + "_";
        spec.push_back ({ prefix + "src", 0.0f, 6.0f, 0.0f });
        spec.push_back ({ prefix + "dst", 0.0f, 80.0f, 0.0f });
        spec.push_back ({ prefix + "depth", -100.0f, 100.0f, 0.0f });
    }

    return spec;
}

juce::StringArray choicesOf (EjderAudioProcessor& p, const juce::String& id)
{
    if (auto* choice = dynamic_cast<juce::AudioParameterChoice*> (p.getValueTreeState().getParameter (id)))
        return choice->choices;

    return {};
}

void testParameterLayout()
{
    EjderAudioProcessor p;
    const auto spec = specifiedParameters();
    const auto& hostParameters = p.getParameters();

    expect ((int) spec.size() == 185 && idx::count == 185, "185 parameters are specified");
    expect (hostParameters.size() == (int) spec.size(), "the processor has exactly the specified parameters, has " + juce::String (hostParameters.size()));

    std::set<juce::String> names;
    std::set<int> hashes;

    for (const auto& s : spec)
    {
        auto* param = p.getValueTreeState().getParameter (s.id);
        expect (param != nullptr, "parameter " + s.id + " exists");

        if (param == nullptr)
            continue;

        const auto& range = param->getNormalisableRange();
        expect (same (range.start, s.min) && same (range.end, s.max),
                s.id + " range is " + juce::String (range.start) + " .. " + juce::String (range.end));
        expect (same (param->convertFrom0to1 (param->getDefaultValue()), s.defaultValue),
                s.id + " default is " + juce::String (param->convertFrom0to1 (param->getDefaultValue())));
        expect (same (param->convertFrom0to1 (param->getValue()), s.defaultValue), s.id + " starts at its default");
        expect (param->getVersionHint() == 1, s.id + " has version hint 1");
        expect (same (param->convertFrom0to1 (0.0f), s.min) && same (param->convertFrom0to1 (1.0f), s.max), s.id + " reaches both ends of its range");

        const auto name = param->getName (64);
        expect (name.isNotEmpty() && name.length() <= 24, s.id + " has a short readable name (\"" + name + "\")");
        expect (names.insert (name).second, "name \"" + name + "\" is used once");
        expect (hashes.insert (s.id.hashCode() & 0x7fffffff).second, s.id + " has a unique VST3 / AU parameter hash");

        // the table, the host order and the index helpers agree
        const int position = params::indexOf (s.id);
        expect (position >= 0 && hostParameters[position] == param, s.id + " sits at its table position in the host's list");
        expect (position >= 0 && &parameter (p, juce::jmax (0, position)) == param, s.id + " is resolved by the parameter bank");
    }

    // positions computed from ParamIDs
    for (int b = 0; b < ejder::kMaxBands; ++b)
    {
        expect (params::indexOf (ParamIDs::forBand (b, ParamIDs::band::style)) == idx::band (b, BandField::style), "band style index");
        expect (params::indexOf (ParamIDs::forBand (b, ParamIDs::band::feedbackFreq)) == idx::band (b, BandField::feedbackFreq), "band fb_freq index");
        expect (params::indexOf (ParamIDs::forBand (b, ParamIDs::band::tonePresence)) == idx::band (b, BandField::tonePresence), "band presence index");
        expect (params::indexOf (ParamIDs::forBand (b, ParamIDs::band::solo)) == idx::band (b, BandField::solo), "band solo index");
    }

    for (int c = 0; c < ejder::kMaxCrossovers; ++c)
        expect (params::indexOf (ParamIDs::forCrossover (c)) == idx::crossover (c), "crossover index");

    for (int i = 0; i < ejder::kNumLfos; ++i)
        expect (params::indexOf (ParamIDs::forLfo (i, ParamIDs::lfo::phase)) == idx::lfo (i, LfoField::phase), "lfo index");

    for (int i = 0; i < ejder::kNumEnvelopes; ++i)
        expect (params::indexOf (ParamIDs::forEnv (i, ParamIDs::env::sensitivity)) == idx::env (i, EnvField::sensitivity), "env index");

    for (int i = 0; i < ejder::kNumModSlots; ++i)
        expect (params::indexOf (ParamIDs::forModSlot (i, ParamIDs::mod::depth)) == idx::mod (i, ModField::depth), "mod slot index");

    expect (params::indexOf (ParamIDs::numBands) == idx::numBands && params::indexOf (ParamIDs::bypass) == idx::bypass
            && params::indexOf (ParamIDs::quality) == idx::quality && params::indexOf (ParamIDs::crossoverMode) == idx::crossoverMode
            && params::indexOf (ParamIDs::crossoverSlope) == idx::crossoverSlope && params::indexOf (ParamIDs::inputGain) == idx::inputGain
            && params::indexOf (ParamIDs::outputGain) == idx::outputGain && params::indexOf (ParamIDs::mix) == idx::mix,
            "global parameter indices");
    expect (params::indexOf ("no_such_parameter") == -1, "unknown IDs are not found");

    // names as a host lists them
    const auto nameOf = [&p] (const juce::String& id) { return p.getValueTreeState().getParameter (id)->getName (64); };
    expectText (nameOf ("band2_drive"), "B2 Drive", "name");
    expectText (nameOf ("lfo1_rate"), "LFO 1 Rate", "name");
    expectText (nameOf ("mod3_depth"), "Mod 3 Depth", "name");
    expectText (nameOf ("band6_fb_freq"), "B6 Feedback Freq", "name");
    expectText (nameOf ("xover4_freq"), "Crossover 4", "name");
    expectText (nameOf ("env2_sens"), "Env 2 Sensitivity", "name");
    expectText (nameOf ("mod16_dst"), "Mod 16 Target", "name");

    // groups, in order
    juce::StringArray groups;
    int numGroupedParameters = 0;

    for (const auto* node : p.getParameterTree())
    {
        if (const auto* group = node->getGroup())
        {
            groups.add (group->getName());
            numGroupedParameters += group->getParameters (true).size();
        }
        else
        {
            expect (false, "every parameter is inside a group");
        }
    }

    const juce::StringArray expectedGroups { "Global", "Crossover", "Band 1", "Band 2", "Band 3", "Band 4", "Band 5", "Band 6",
                                             "LFO 1", "LFO 2", "LFO 3", "LFO 4", "Envelope 1", "Envelope 2", "Modulation" };
    expect (groups == expectedGroups, "parameter groups are " + groups.joinIntoString (", "));
    expect (numGroupedParameters == idx::count, "all parameters are grouped");

    for (int i = 0; i < idx::count; ++i)
    {
        const auto& d = params::definition (i);
        const bool isBandParameter = d.id.startsWith ("band");
        expect (! isBandParameter || d.group == "Band " + d.id.substring (4, 5), d.id + " is in its band's group");
        expect (parameter (p, i).isAutomatable() == (i != idx::quality && i != idx::crossoverMode),
                d.id + (parameter (p, i).isAutomatable() ? " is automatable" : " is not automatable"));
    }

    // choices
    juce::StringArray styleNames;
    for (const auto& style : ejder::kStyleInfo)
        styleNames.add (style.name);

    expect (choicesOf (p, "band4_style") == styleNames && styleNames.size() == 25, "the style choice lists the 25 names of kStyleInfo");
    expectText (parameter (p, idx::band (0, BandField::style)).getCurrentValueAsText(), "Warm Pentode", "default style");
    expect (choicesOf (p, "xover_slope") == juce::StringArray ({ "6 dB/oct", "12 dB/oct", "24 dB/oct", "48 dB/oct" }), "slope choices");
    expect (choicesOf (p, "xover_mode") == juce::StringArray ({ "Minimum Phase", "Linear Phase" }), "crossover mode choices");
    expect (choicesOf (p, "quality") == juce::StringArray ({ "Eco (1x)", "Normal (2x)", "High (4x)", "Ultra (8x)" }), "quality choices");
    expectText (parameter (p, idx::quality).getCurrentValueAsText(), "Normal (2x)", "default quality");
    expectText (parameter (p, idx::crossoverSlope).getCurrentValueAsText(), "24 dB/oct", "default slope");
    expectText (parameter (p, idx::lfo (0, LfoField::division)).getCurrentValueAsText(), "1/4", "default LFO division");
    expect (choicesOf (p, "lfo3_shape") == juce::StringArray ({ "Sine", "Triangle", "Saw Up", "Saw Down", "Square", "S&H", "Drift" }), "LFO shapes");
    expect (choicesOf (p, "lfo2_div").size() == ejder::kNumSyncDivisions && choicesOf (p, "lfo2_div")[0] == "8 bars"
            && choicesOf (p, "lfo2_div")[16] == "1/32", "LFO divisions");
    expect (choicesOf (p, "env1_source") == juce::StringArray ({ "Input", "Side-chain", "Band 1", "Band 2", "Band 3", "Band 4", "Band 5", "Band 6" }), "envelope sources");
    expect (choicesOf (p, "mod9_src") == juce::StringArray ({ "None", "LFO 1", "LFO 2", "LFO 3", "LFO 4", "ENV 1", "ENV 2" }), "modulation sources");

    // the 81 modulation targets
    const auto targets = choicesOf (p, "mod1_dst");
    expect (targets.size() == 81 && targets.size() == tgt::count && targets == params::modTargetNames(), "81 modulation targets");

    if (targets.size() == 81)
    {
        expectText (targets[tgt::none], "None", "target name");
        expectText (targets[tgt::globalMix], "Global Mix", "target name");
        expectText (targets[tgt::inputGain], "Input Gain", "target name");
        expectText (targets[tgt::outputGain], "Output Gain", "target name");
        expectText (targets[tgt::crossover (0)], "Crossover 1", "target name");
        expectText (targets[tgt::crossover (4)], "Crossover 5", "target name");
        expectText (targets[tgt::band (0, ejder::BandTarget::Drive)], "Band 1 Drive", "target name");
        expectText (targets[tgt::band (1, ejder::BandTarget::FeedbackFreq)], "Band 2 Feedback Freq", "target name");
        expectText (targets[tgt::band (5, ejder::BandTarget::TonePresence)], "Band 6 Tone Presence", "target name");
        expect (std::set<juce::String> (targets.begin(), targets.end()).size() == 81, "target names are unique");
    }

    // every target maps to the parameter it moves, with the same range and curve as the engine uses
    expect (params::parameterIndexForTarget (tgt::none) == -1 && params::parameterIndexForTarget (tgt::count) == -1
            && params::parameterIndexForTarget (-5) == -1, "no parameter for an invalid target");
    int numModulatable = 0;

    for (int t = 1; t < tgt::count; ++t)
    {
        const int parameterIndex = params::parameterIndexForTarget (t);
        expect (parameterIndex >= 0 && params::targetForParameterIndex (parameterIndex) == t, "target " + juce::String (t) + " maps to a parameter and back");

        if (parameterIndex < 0)
            continue;

        const auto& d = params::definition (parameterIndex);
        const auto engineRange = tgt::rangeOf (t);
        expect (same (params::toEngineUnits (parameterIndex, d.min), engineRange.min)
                && same (params::toEngineUnits (parameterIndex, d.max), engineRange.max)
                && d.logarithmic == engineRange.logarithmic,
                d.id + " has the range of its modulation target");

        // "B2 Drive" (parameter) is "Band 2 Drive" (target); the others carry the same name
        if (tgt::isBand (t))
            expectText (d.name.replaceFirstOccurrenceOf ("B", "Band "), params::modTargetNames()[t], "target and parameter name");
        else if (t != tgt::globalMix)
            expectText (d.name, params::modTargetNames()[t], "target and parameter name");
    }

    for (int i = 0; i < idx::count; ++i)
        if (params::targetForParameterIndex (i) != tgt::none)
            ++numModulatable;

    expect (numModulatable == 80, "80 parameters can be modulated");

    // the logarithmic parameters really are logarithmic: the geometric centre sits at 0.5
    for (const auto* id : { "xover3_freq", "band2_fb_freq", "lfo1_rate", "env1_attack", "env2_release" })
    {
        auto* param = p.getValueTreeState().getParameter (id);
        const auto& range = param->getNormalisableRange();
        expectNear ((double) param->convertTo0to1 (std::sqrt (range.start * range.end)), 0.5, 1.0e-4, juce::String (id) + " at its geometric centre");
    }

    expectNear ((double) parameter (p, idx::band (0, BandField::level)).convertTo0to1 (0.0f), 0.5, 1.0e-6, "a linear parameter at its centre");

    // bypass
    expect (p.getBypassParameter() == &parameter (p, idx::bypass), "getBypassParameter() returns the bypass parameter");
    expect (params::definition (idx::bypass).storedInPresets == false, "bypass is not part of presets");
}

//======================================================================================
// 3. Text conversion, both directions, through the functions a host calls
//======================================================================================
juce::String textFor (EjderAudioProcessor& p, int parameterIndex, float plainValue)
{
    auto& param = parameter (p, parameterIndex);
    return param.getText (param.convertTo0to1 (plainValue), 64);
}

float valueFor (EjderAudioProcessor& p, int parameterIndex, const juce::String& text)
{
    auto& param = parameter (p, parameterIndex);
    return param.convertFrom0to1 (param.getValueForText (text));
}

void testTextConversion()
{
    EjderAudioProcessor p;
    const auto degree = juce::String::fromUTF8 ("\xc2\xb0");

    const int crossover = idx::crossover (1), feedbackFreq = idx::band (0, BandField::feedbackFreq), rate = idx::lfo (0, LfoField::rate);
    const int level = idx::band (2, BandField::level), tone = idx::band (0, BandField::toneMid), drive = idx::band (1, BandField::drive);
    const int width = idx::band (0, BandField::width), pan = idx::band (3, BandField::pan), dynamics = idx::band (0, BandField::dynamics);
    const int attack = idx::env (0, EnvField::attack), release = idx::env (1, EnvField::release), phase = idx::lfo (2, LfoField::phase);
    const int depth = idx::mod (4, ModField::depth), style = idx::band (0, BandField::style), target = idx::mod (0, ModField::target);
    const int division = idx::lfo (1, LfoField::division), enabled = idx::band (0, BandField::enabled);

    struct Shown { int parameterIndex; float value; juce::String text; };
    const Shown shown[] = {
        // frequencies
        { crossover, 120.0f, "120 Hz" },        { crossover, 2500.0f, "2.50 kHz" },     { crossover, 30.0f, "30.0 Hz" },
        { crossover, 18000.0f, "18.0 kHz" },    { crossover, 999.0f, "999 Hz" },        { crossover, 1000.0f, "1.00 kHz" },
        { feedbackFreq, 20.0f, "20.0 Hz" },     { feedbackFreq, 250.0f, "250 Hz" },     { feedbackFreq, 12345.0f, "12.3 kHz" },
        { rate, 0.01f, "0.01 Hz" },             { rate, 1.0f, "1.00 Hz" },              { rate, 12.5f, "12.5 Hz" },
        { rate, 40.0f, "40.0 Hz" },
        // decibels
        { level, 3.5f, "+3.5 dB" },             { level, 0.0f, "0.0 dB" },              { level, -12.0f, "-12.0 dB" },
        { level, -0.04f, "0.0 dB" },            { level, 24.0f, "+24.0 dB" },           { tone, -6.25f, "-6.3 dB" },
        // percent
        { drive, 35.0f, "35 %" },               { drive, 35.5f, "35.5 %" },             { drive, 100.0f, "100 %" },
        { drive, 0.0f, "0 %" },                 { width, 200.0f, "200 %" },             { idx::mix, 62.5f, "62.5 %" },
        { depth, 50.0f, "+50 %" },              { depth, -25.0f, "-25 %" },             { depth, 0.0f, "0 %" },
        // pan
        { pan, -30.0f, "L 30" },                { pan, 0.0f, "C" },                     { pan, 30.0f, "R 30" },
        { pan, -100.0f, "L 100" },              { pan, 100.0f, "R 100" },               { pan, 0.3f, "C" },
        // dynamics
        { dynamics, -40.0f, "Gate 40 %" },      { dynamics, 0.0f, "Off" },              { dynamics, 40.0f, "Comp 40 %" },
        { dynamics, 100.0f, "Comp 100 %" },     { dynamics, -100.0f, "Gate 100 %" },
        // times
        { attack, 12.0f, "12 ms" },             { attack, 0.1f, "0.1 ms" },             { attack, 0.25f, "0.25 ms" },
        { attack, 5.0f, "5.0 ms" },             { attack, 12.5f, "12.5 ms" },           { attack, 250.0f, "250 ms" },
        { release, 1500.0f, "1.5 s" },          { release, 1000.0f, "1.0 s" },          { release, 5000.0f, "5.0 s" },
        { release, 2250.0f, "2.25 s" },         { release, 200.0f, "200 ms" },
        // the rest
        { phase, 90.0f, "90" + degree },        { phase, 0.0f, "0" + degree },          { phase, 360.0f, "360" + degree },
        { idx::numBands, 3.0f, "3" },           { style, 3.0f, "Smooth Tape" },         { style, 24.0f, "Shred" },
        { target, 0.0f, "None" },               { target, 21.0f, "Band 2 Drive" },      { division, 8.0f, "1/4" },
        { enabled, 1.0f, "On" },                { enabled, 0.0f, "Off" },               { idx::crossoverMode, 1.0f, "Linear Phase" },
    };

    for (const auto& s : shown)
        expectText (textFor (p, s.parameterIndex, s.value), s.text, idOf (s.parameterIndex) + " at " + juce::String (s.value));

    struct Typed { int parameterIndex; juce::String text; float value; };
    const Typed typed[] = {
        // frequencies: Hz and kHz in every usual spelling
        { crossover, "2.5k", 2500.0f },         { crossover, "2.5 kHz", 2500.0f },      { crossover, "2k5", 2500.0f },
        { crossover, "2,5k", 2500.0f },         { crossover, "120", 120.0f },           { crossover, "120 Hz", 120.0f },
        { crossover, "120hz", 120.0f },         { crossover, "1.2K", 1200.0f },         { crossover, "2.50 kHz", 2500.0f },
        { crossover, "50000", 18000.0f },       { crossover, "5", 30.0f },              { rate, "0.5", 0.5f },
        { rate, "2 Hz", 2.0f },                 { feedbackFreq, "1k", 1000.0f },        { feedbackFreq, "440", 440.0f },
        // decibels
        { level, "+3.5 dB", 3.5f },             { level, "3.5", 3.5f },                 { level, "-3,5db", -3.5f },
        { level, "-6 dB", -6.0f },              { level, "99", 24.0f },                 { level, "0.0 dB", 0.0f },
        // percent
        { drive, "35", 35.0f },                 { drive, "35%", 35.0f },                { drive, "12.5 %", 12.5f },
        { drive, "250", 100.0f },               { depth, "+50 %", 50.0f },              { depth, "-25", -25.0f },
        // pan
        { pan, "L 30", -30.0f },                { pan, "30L", -30.0f },                 { pan, "l30", -30.0f },
        { pan, "R 15", 15.0f },                 { pan, "C", 0.0f },                     { pan, "center", 0.0f },
        { pan, "-20", -20.0f },                 { pan, "45", 45.0f },                   { pan, "left", -100.0f },
        // dynamics
        { dynamics, "Gate 40 %", -40.0f },      { dynamics, "comp 25", 25.0f },         { dynamics, "Off", 0.0f },
        { dynamics, "-10", -10.0f },            { dynamics, "60", 60.0f },              { dynamics, "Comp 40 %", 40.0f },
        // times
        { attack, "12 ms", 12.0f },             { attack, "12", 12.0f },                { attack, "0.5ms", 0.5f },
        { release, "1.5 s", 1500.0f },          { release, "1.5s", 1500.0f },           { release, "200", 200.0f },
        { release, "0.5 sec", 500.0f },         { release, "2,25 s", 2250.0f },
        // the rest
        { phase, "90", 90.0f },                 { phase, "180" + degree, 180.0f },      { idx::numBands, "4", 4.0f },
        { idx::numBands, "9", 6.0f },           { style, "Smooth Tape", 3.0f },         { style, "hot tape", 4.0f },
        { style, "op amp", 8.0f },              { style, "Op-Amp", 8.0f },              { style, "shred", 24.0f },
        { idx::quality, "2x", 1.0f },           { idx::quality, "ultra", 3.0f },        { idx::quality, "High (4x)", 2.0f },
        { idx::crossoverSlope, "48", 3.0f },    { idx::crossoverSlope, "6 dB/oct", 0.0f }, { idx::crossoverMode, "linear", 1.0f },
        { target, "band 2 drive", 21.0f },      { target, "Crossover 3", 6.0f },        { target, "Global Mix", 1.0f },
        { division, "1/8T", 13.0f },            { division, "1/4.", 6.0f },             { division, "1/4", 8.0f },
        { division, "4 bars", 1.0f },           { idx::lfo (0, LfoField::shape), "s&h", 5.0f }, { idx::env (0, EnvField::source), "sidechain", 1.0f },
        { idx::mod (0, ModField::source), "env 2", 6.0f }, { enabled, "off", 0.0f },    { enabled, "On", 1.0f },
        { enabled, "0", 0.0f },                 { enabled, "yes", 1.0f },
    };

    for (const auto& t : typed)
    {
        const float value = valueFor (p, t.parameterIndex, t.text);
        expect (std::abs (value - t.value) <= 1.0e-4f * juce::jmax (1.0f, std::abs (t.value)),
                idOf (t.parameterIndex) + ": \"" + t.text + "\" gives " + juce::String (value) + ", expected " + juce::String (t.value));
    }

    // Text that makes no sense gives the default (a host cannot be told "no"); nothing may crash.
    const juce::String nonsense[] = { "", " ", "garbage", "####", "--", ".", "e", "k", "%", juce::String::repeatedString ("9", 5000),
                                      juce::String::repeatedString ("x", 20000), juce::String::fromUTF8 ("\xe2\x88\x9e"), "nan", "inf", "-inf", "1e999" };

    for (int i = 0; i < idx::count; ++i)
    {
        auto& param = parameter (p, i);

        for (const auto& text : nonsense)
        {
            const float normalised = param.getValueForText (text);
            expect (std::isfinite (normalised) && normalised >= 0.0f && normalised <= 1.0f, idOf (i) + ": \"" + text.substring (0, 12) + "\" gives a legal value");
        }
    }

    expect (same (valueFor (p, level, "garbage"), 0.0f) && same (valueFor (p, crossover, "?"), 500.0f)
            && same (valueFor (p, idx::band (0, BandField::mix), ""), 100.0f), "unreadable text gives the default");

    // Round trip for every parameter: the text of a value parses back to a value with the same text,
    // and the value moves by no more than the display resolution.
    juce::Random random (20261128);

    for (int i = 0; i < idx::count; ++i)
    {
        const auto& d = params::definition (i);
        auto& param = parameter (p, i);
        std::vector<float> values { d.min, d.max, d.defaultValue };

        for (int n = 0; n < (d.isDiscrete() ? (int) (d.max - d.min) + 1 : 40); ++n)
            values.push_back (d.isDiscrete() ? d.min + (float) n : randomValue (random, i));

        for (const float value : values)
        {
            const auto text = textFor (p, i, value);
            const float back = valueFor (p, i, text);
            const auto textAgain = textFor (p, i, back);

            double tolerance = 0.0;
            switch (d.kind)
            {
                case params::Kind::percent:
                case params::Kind::signedPercent:
                case params::Kind::decibels:
                case params::Kind::degrees:   tolerance = 0.0501; break;
                case params::Kind::pan:
                case params::Kind::dynamics:  tolerance = 0.501; break;
                case params::Kind::frequency: tolerance = juce::jmax (0.0051 * (double) value, 0.00051); break; // three significant digits
                case params::Kind::time:      tolerance = juce::jmax (0.0051 * (double) value, 0.0051); break;
                case params::Kind::integer:
                case params::Kind::choice:
                case params::Kind::toggle:    tolerance = 0.0; break;
            }

            expect (text.isNotEmpty() && textAgain == text, d.id + ": \"" + text + "\" reads back as \"" + textAgain + "\"");
            expect (std::abs ((double) back - (double) value) <= tolerance,
                    d.id + ": " + juce::String (value) + " -> \"" + text + "\" -> " + juce::String (back));
        }

        expect (param.getText (param.getValue(), 3).length() <= 3 && param.getText (param.getValue(), 1).length() == 1
                && param.getText (param.getValue(), 0) == param.getText (param.getValue(), 1024),
                d.id + " honours the maximum text length");
        expectText (params::formatValue (i, d.defaultValue), textFor (p, i, d.defaultValue), d.id + " formatValue agrees with the host text");
        expect (params::parseValue (i, "?!").has_value() == false, d.id + ": parseValue reports unreadable text");
    }
}

//======================================================================================
// 4. The value grid: what a parameter holds survives every conversion bit for bit
//======================================================================================
void testValueGrid()
{
    EjderAudioProcessor p;
    juce::Random random (7);

    for (int i = 0; i < idx::count; ++i)
    {
        const auto& d = params::definition (i);
        auto& param = parameter (p, i);
        int numBad = 0;
        juce::String firstBad;

        for (int n = 0; n < 4000; ++n)
        {
            // any normalised value a host may send ...
            const float normalised = n == 0 ? 0.0f : (n == 1 ? 1.0f : random.nextFloat());
            const float held = param.convertFrom0to1 (normalised);

            // ... gives a value that is a fixed point of: sanitise, normalise + denormalise, text and back
            const bool ok = std::isfinite (held) && held >= d.min && held <= d.max
                         && same (params::sanitise (i, (double) held), held)
                         && same (param.convertFrom0to1 (param.convertTo0to1 (held)), held)
                         && same ((float) params::stringToNumber (params::floatToString (held)).value_or (-1.0e30), held);

            if (! ok && ++numBad == 1)
                firstBad = params::floatToString (held);
        }

        expect (numBad == 0, d.id + ": " + juce::String (numBad) + " values do not survive a round trip, e.g. " + firstBad);

        // arbitrary numbers are made legal
        for (const double wild : { -1.0e30, -1.0, 0.0, 0.123456789, 1.0e30, (double) d.min - 1.0e-3, (double) d.max + 1.0e-3,
                                   std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                                   -std::numeric_limits<double>::infinity() })
        {
            const float legal = params::sanitise (i, wild);
            expect (std::isfinite (legal) && legal >= d.min && legal <= d.max, d.id + ": sanitise makes any number legal");
        }

        expect (same (params::sanitise (i, std::numeric_limits<double>::quiet_NaN()), d.defaultValue), d.id + ": NaN becomes the default");
    }

    // the grids themselves
    expect (same (params::sanitise (idx::band (0, BandField::drive), 35.4999), 35.5f), "linear parameters snap to 0.01");
    expect (same (params::sanitise (idx::band (0, BandField::level), 3.5000019), 3.5f), "3.5 dB is exactly 3.5");
    expect (same (params::sanitise (idx::crossover (0), 2503.7449), 2503.7f), "logarithmic parameters snap to five significant digits");
    expect (same (params::sanitise (idx::crossover (0), 123.456789), 123.46f), "five significant digits below 1 kHz");
    expect (same (params::sanitise (idx::lfo (0, LfoField::rate), 0.0123456), 0.012346f), "five significant digits for small values");
    expect (same (params::sanitise (idx::band (0, BandField::style), 3.4), 3.0f), "choices snap to whole numbers");

    expectText (params::floatToString (35.5f), "35.5", "shortest text of a float");
    expectText (params::floatToString (2503.7f), "2503.7", "shortest text of a float");
    expectText (params::floatToString (-0.01f), "-0.01", "shortest text of a float");
    expectText (params::floatToString (18000.0f), "18000", "shortest text of a float");
    expect (! params::stringToNumber ("1/4").has_value() && ! params::stringToNumber ("12 Hz").has_value()
            && ! params::stringToNumber ("").has_value() && ! params::stringToNumber ("nan").has_value()
            && ! params::stringToNumber ("1e999").has_value() && params::stringToNumber (" -1.5e2 ").has_value(),
            "stringToNumber only accepts complete, finite numbers");
}

//======================================================================================
// 5. The engine snapshot
//======================================================================================
void testSnapshot()
{
    EjderAudioProcessor p;

    expect (sameSnapshot (p.getEngineParams(), ejder::EngineParams()), "the default parameters are exactly the engine's defaults");

    // literal expectations for the unit conversions
    setPlain (p, idx::band (1, BandField::style), (float) (int) ejder::Style::HotTape);
    setPlain (p, idx::band (1, BandField::drive), 35.0f);
    setPlain (p, idx::band (1, BandField::mix), 100.0f);
    setPlain (p, idx::band (1, BandField::level), -7.25f);
    setPlain (p, idx::band (1, BandField::pan), -100.0f);
    setPlain (p, idx::band (1, BandField::width), 200.0f);
    setPlain (p, idx::band (1, BandField::feedback), 12.5f);
    setPlain (p, idx::band (1, BandField::feedbackFreq), 2500.0f);
    setPlain (p, idx::band (1, BandField::dynamics), 40.0f);
    setPlain (p, idx::band (1, BandField::toneTreble), 6.0f);
    setPlain (p, idx::band (1, BandField::enabled), 0.0f);
    setPlain (p, idx::band (1, BandField::solo), 1.0f);
    setPlain (p, idx::band (5, BandField::drive), 0.0f);
    setPlain (p, idx::band (5, BandField::dynamics), -100.0f);
    setPlain (p, idx::band (5, BandField::pan), 50.0f);
    setPlain (p, idx::numBands, 4.0f);
    setPlain (p, idx::crossover (2), 3000.0f);
    setPlain (p, idx::crossoverSlope, 3.0f);
    setPlain (p, idx::crossoverMode, 1.0f);
    setPlain (p, idx::quality, 3.0f);
    setPlain (p, idx::inputGain, 6.0f);
    setPlain (p, idx::outputGain, -3.5f);
    setPlain (p, idx::mix, 50.0f);
    setPlain (p, idx::bypass, 1.0f);
    setPlain (p, idx::lfo (3, LfoField::shape), (float) (int) ejder::LfoShape::SampleAndHold);
    setPlain (p, idx::lfo (3, LfoField::sync), 1.0f);
    setPlain (p, idx::lfo (3, LfoField::rate), 0.25f);
    setPlain (p, idx::lfo (3, LfoField::division), 13.0f);
    setPlain (p, idx::lfo (3, LfoField::phase), 180.0f);
    setPlain (p, idx::env (1, EnvField::source), (float) (int) ejder::EnvSource::Band3);
    setPlain (p, idx::env (1, EnvField::attack), 0.5f);
    setPlain (p, idx::env (1, EnvField::release), 1500.0f);
    setPlain (p, idx::env (1, EnvField::sensitivity), -6.0f);
    setPlain (p, idx::mod (15, ModField::source), (float) (int) ejder::ModSource::Env2);
    setPlain (p, idx::mod (15, ModField::target), (float) tgt::band (2, ejder::BandTarget::ToneMid));
    setPlain (p, idx::mod (15, ModField::depth), -50.0f);
    setPlain (p, idx::mod (0, ModField::source), (float) (int) ejder::ModSource::Lfo1);
    setPlain (p, idx::mod (0, ModField::target), (float) tgt::crossover (1));
    setPlain (p, idx::mod (0, ModField::depth), 100.0f);

    const auto e = p.getEngineParams();
    const auto& band = e.bands[1];

    expect (band.style == ejder::Style::HotTape, "style index becomes the Style enum");
    expect (same (band.drive, 0.35), "35 % drive is exactly 0.35, is " + juce::String (band.drive, 17));
    expect (same (band.mix, 1.0), "100 % is exactly 1");
    expect (same (band.levelDb, -7.25), "level stays in dB");
    expect (same (band.pan, -1.0), "pan -100 is -1");
    expect (same (band.width, 2.0), "200 % width is 2");
    expect (same (band.feedback, 0.125), "12.5 % feedback is 0.125");
    expect (same (band.feedbackFreqHz, 2500.0), "feedback frequency stays in Hz");
    expect (same (band.dynamics, 0.4), "dynamics +40 is 0.4");
    expect (same (band.toneTrebleDb, 6.0) && same (band.toneBassDb, 0.0), "tone stays in dB");
    expect (! band.enabled && band.solo && ! band.mute, "band switches");
    expect (same (e.bands[5].drive, 0.0) && same (e.bands[5].dynamics, -1.0) && same (e.bands[5].pan, 0.5), "band 6 values");
    expect (bandIsAtEngineDefaults (e, 0), "an untouched band keeps the engine defaults");
    expect (e.global.numBands == 4, "band count");
    expect (same (e.global.crossoverHz[2], 3000.0) && same (e.global.crossoverHz[0], 120.0), "crossover frequencies stay in Hz");
    expect (e.global.crossoverSlope == ejder::CrossoverSlope::dB48 && e.global.crossoverMode == ejder::CrossoverMode::LinearPhase
            && e.global.quality == ejder::Quality::x8, "slope, mode and quality enums");
    expect (same (e.global.inputGainDb, 6.0) && same (e.global.outputGainDb, -3.5) && same (e.global.mix, 0.5) && e.global.bypass, "global values");
    expect (e.mod.lfos[3].shape == ejder::LfoShape::SampleAndHold && e.mod.lfos[3].tempoSync && same (e.mod.lfos[3].rateHz, 0.25)
            && e.mod.lfos[3].syncDivision == 13 && same (e.mod.lfos[3].phase, 0.5), "LFO 4: 180 degrees is phase 0.5");
    expect (lfoIsAtEngineDefaults (e, 0), "an untouched LFO keeps the engine defaults");
    expect (e.mod.envs[1].source == ejder::EnvSource::Band3 && same (e.mod.envs[1].attackMs, 0.5) && same (e.mod.envs[1].releaseMs, 1500.0)
            && same (e.mod.envs[1].sensitivityDb, -6.0), "envelope 2");
    expect (e.mod.slots[15].source == ejder::ModSource::Env2 && e.mod.slots[15].target == tgt::band (2, ejder::BandTarget::ToneMid)
            && same (e.mod.slots[15].depth, -0.5), "slot 16: -50 % depth is -0.5");
    expect (e.mod.slots[0].source == ejder::ModSource::Lfo1 && e.mod.slots[0].target == tgt::crossover (1) && same (e.mod.slots[0].depth, 1.0), "slot 1");
    expect (e.mod.slots[0].isActive() && ! e.mod.slots[7].isActive(), "slot activity");

    // every field of everything, with random values, against the field-by-field reader
    juce::Random random (99);

    for (int round = 0; round < 25; ++round)
    {
        randomiseAll (p, random);
        const auto snapshot = p.getEngineParams();
        int numWrong = 0;
        juce::String firstWrong;

        for (int i = 0; i < idx::count; ++i)
        {
            const double expected = (double) getPlain (p, i) / specScale (i);

            if (! same (engineField (snapshot, i), expected) || ! same (params::toEngineUnits (i, getPlain (p, i)), expected))
                if (++numWrong == 1)
                    firstWrong = idOf (i) + " = " + juce::String (getPlain (p, i)) + " arrives as " + juce::String (engineField (snapshot, i), 9);
        }

        expect (numWrong == 0, juce::String (numWrong) + " fields of the snapshot are wrong, e.g. " + firstWrong);
    }

    // The audio thread hands the engine the same thing. The stub engine reports its parameters back.
    if (engineIsStub())
    {
        AudioRun audio (p);
        audio.prepare (48000.0, 128);
        setPlain (p, idx::bypass, 0.0f);
        audio.run (256, 128);
        const auto snapshot = p.getEngineParams();
        int numWrong = 0;

        for (int t = 1; t < tgt::count; ++t)
            if (! same (p.getModulatedValue (t), (float) engineField (snapshot, params::parameterIndexForTarget (t))))
                ++numWrong;

        expect (numWrong == 0, "the audio thread hands the engine the same snapshot (" + juce::String (numWrong) + " targets differ)");
        expect (same (p.getBandMeters (0).heat, (float) snapshot.bands[0].drive), "band meters are forwarded from the engine");
    }
    else
    {
        note ("real engine: the read-back through the stub was skipped");
    }
}

//======================================================================================
// 6. Audio: sample rates, block sizes, odd buffers, meters, transport
//======================================================================================
void testProcessing()
{
    juce::Random random (4242);

    for (const double sampleRate : { 44100.0, 48000.0, 96000.0, 192000.0 })
    {
        for (const int blockSize : { 1, 2, 3, 16, 64, 100, 256, 512, 1024, 4096 })
        {
            EjderAudioProcessor p;
            randomiseAll (p, random);
            setPlain (p, idx::bypass, 0.0f);

            AudioRun audio (p, blockSize);
            audio.prepare (sampleRate, blockSize);
            audio.run (juce::jmax (4 * blockSize, 1024), blockSize);

            expect (audio.allFinite && audio.peak < 1.0e4f,
                    "finite, bounded output at " + juce::String (sampleRate) + " Hz, block " + juce::String (blockSize));
            expect (same (p.getCurrentSampleRate(), sampleRate), "getCurrentSampleRate() follows prepareToPlay");
        }
    }

    {
        // one instance through everything a host may do between and during blocks
        EjderAudioProcessor p;
        AudioRun audio (p, 5);
        audio.prepare (48000.0, 512);

        for (const int blockSize : { 512, 1, 7, 33, 4096, 0, 128, 8192, 2, 512 }) // larger than announced, and empty
        {
            audio.block (blockSize);
            randomiseAll (p, random);
            setPlain (p, idx::bypass, 0.0f);
        }

        // prepared again without a release, at another rate (hosts do)
        audio.prepare (96000.0, 64);
        audio.run (640, 64);
        audio.prepare (44100.0, 1024);
        audio.run (2048, 1024);
        p.reset();
        audio.run (1024, 1024);
        expect (audio.allFinite && audio.peak < 1.0e4f, "finite output across block size changes, re-preparation and reset");

        // rates a sane host never sends, and the extremes it might
        for (const double oddRate : { 0.0, -48000.0, 8000.0, 22050.0, 384000.0 })
        {
            audio.prepare (oddRate, oddRate > 0.0 ? 256 : 0);
            audio.run (1024, 256);
            expect (p.getCurrentSampleRate() > 0.0 && std::isfinite (p.getLatencyMs()) && std::isfinite (p.getTailLengthSeconds()),
                    "a usable sample rate is assumed for " + juce::String (oddRate));
        }

        expect (audio.allFinite, "finite output at odd sample rates");

        // release twice, reset while released, process while released, prepare again
        p.releaseResources();
        p.releaseResources();
        p.reset();
        audio.block (64);
        audio.prepare (48000.0, 256);
        audio.run (512, 256);
        expect (audio.allFinite, "finite output after repeated release and reset");

        // a buffer with fewer channels than the layout: must not touch memory it was not given
        juce::AudioBuffer<float> small (1, 256);
        small.clear();
        juce::MidiBuffer midi;
        p.processBlock (small, midi);
        juce::AudioBuffer<float> none (0, 256);
        p.processBlock (none, midi);
        expect (true, "undersized buffers are survived");
    }

    {
        // processBlock before prepareToPlay and after releaseResources passes audio through
        EjderAudioProcessor p;
        juce::AudioBuffer<float> buffer (2, 64);
        juce::MidiBuffer midi;

        for (int i = 0; i < 64; ++i)
        {
            buffer.setSample (0, i, 0.5f);
            buffer.setSample (1, i, -0.5f);
        }

        p.processBlock (buffer, midi);
        expect (same (buffer.getSample (0, 10), 0.5f) && same (buffer.getSample (1, 10), -0.5f), "unprepared: audio passes through untouched");

        AudioRun audio (p);
        audio.prepare (48000.0, 64);
        audio.run (256, 64);
        p.releaseResources();
        p.processBlock (buffer, midi);
        expect (same (buffer.getSample (0, 10), 0.5f), "released: audio passes through untouched");
    }

    {
        // meters
        EjderAudioProcessor p;
        expect (same (p.getInputLevelDb (0), -100.0f) && same (p.getOutputLevelDb (1), -100.0f), "meters start at the floor");

        AudioRun audio (p);
        audio.amplitude = 0.25f; // peaks just below -12 dBFS
        audio.prepare (48000.0, 256);
        audio.run (48000 / 4, 256);

        for (int ch = 0; ch < 2; ++ch)
        {
            expectNear ((double) p.getInputLevelDb (ch), -12.04, 1.0, "input meter, channel " + juce::String (ch));
            expectNear ((double) p.getInputPeakHoldDb (ch), -12.04, 0.5, "input peak hold, channel " + juce::String (ch));
            expect (p.getOutputLevelDb (ch) > -40.0f && p.getOutputLevelDb (ch) < 12.0f, "output meter shows the signal");
            expect (p.getOutputPeakHoldDb (ch) >= p.getOutputLevelDb (ch) - 0.01f, "peak hold is at least the level");
        }

        // silence: the level falls (about 29 dB per second), the hold stays until it is reset
        audio.amplitude = 0.0f;
        audio.run (48000, 256);
        expect (p.getInputLevelDb (0) < -35.0f, "the input meter releases, now " + juce::String (p.getInputLevelDb (0)));
        expectNear ((double) p.getInputPeakHoldDb (0), -12.04, 0.5, "the peak hold stays");
        p.resetPeakHolds();
        expect (same (p.getInputPeakHoldDb (0), -100.0f), "resetPeakHolds() takes effect at once");
        audio.run (512, 256);
        expect (p.getInputPeakHoldDb (0) < -90.0f, "and stays reset while silence is processed");

        expect (p.getNumMainChannels() == 2 && ! p.hasSidechainInput(), "default layout: stereo, no side-chain");
        p.releaseResources();
        expect (same (p.getInputLevelDb (0), -100.0f), "meters return to the floor when audio stops");
    }

    {
        // NaN and infinity at the input never reach the host
        EjderAudioProcessor p;
        AudioRun audio (p);
        audio.prepare (48000.0, 128);
        audio.run (512, 128);

        juce::AudioBuffer<float> buffer (2, 128);
        juce::MidiBuffer midi;
        buffer.clear();
        buffer.setSample (0, 5, std::numeric_limits<float>::quiet_NaN());
        buffer.setSample (1, 77, std::numeric_limits<float>::infinity());
        p.processBlock (buffer, midi);

        bool finite = true;
        for (int ch = 0; ch < 2; ++ch)
            for (int i = 0; i < 128; ++i)
                finite = finite && std::isfinite (buffer.getSample (ch, i));

        expect (finite, "non-finite input does not produce non-finite output");

        if (engineIsStub())
            expect (p.getNumOutputFaults() == 1, "the output guard caught the fault of the pass-through stub");

        audio.resetStatistics();
        audio.run (48000, 128);
        expect (audio.allFinite, "the plugin recovers after non-finite input");
    }
}

void testTransport()
{
    EjderAudioProcessor p;
    TestPlayHead playHead;
    AudioRun audio (p);
    audio.prepare (48000.0, 256);

    auto transport = p.getHostTransport();
    expect (same (transport.bpm, 120.0) && same (transport.ppqPosition, 0.0) && ! transport.playing, "defaults before any block: 120 bpm, stopped");

    // no play head at all
    audio.block (256);
    transport = p.getHostTransport();
    expect (same (transport.bpm, 120.0) && ! transport.playing, "without a play head: 120 bpm, stopped");

    p.setPlayHead (&playHead);

    // a play head that knows nothing
    playHead.available = false;
    audio.block (256);
    transport = p.getHostTransport();
    expect (same (transport.bpm, 120.0) && ! transport.playing, "a play head without a position: defaults");

    // everything
    playHead.available = true;
    playHead.playing = true;
    playHead.hasBpm = true;
    playHead.bpm = 140.0;
    playHead.hasPpq = true;
    playHead.ppq = 16.5;
    audio.block (256);
    transport = p.getHostTransport();
    expect (same (transport.bpm, 140.0) && same (transport.ppqPosition, 16.5) && transport.playing, "tempo, position and play state are forwarded");

    // stopped
    playHead.playing = false;
    audio.block (256);
    expect (! p.getHostTransport().playing && same (p.getHostTransport().bpm, 140.0), "stopped transport");

    // no ppq but seconds: the position is derived from the tempo
    playHead.playing = true;
    playHead.hasPpq = false;
    playHead.hasSeconds = true;
    playHead.seconds = 3.0;
    audio.block (256);
    transport = p.getHostTransport();
    expect (same (transport.ppqPosition, 3.0 * 140.0 / 60.0) && transport.playing, "ppq derived from seconds");

    // playing but no position at all: synced LFOs cannot lock, so they are told to free-run
    playHead.hasSeconds = false;
    audio.block (256);
    transport = p.getHostTransport();
    expect (! transport.playing && same (transport.bpm, 140.0), "no position: reported as stopped, tempo kept");

    // a host that stops reporting the tempo, or reports nonsense: the last good tempo stays
    playHead.hasPpq = true;

    for (const double nonsense : { 0.0, -10.0, 1.0e9, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity() })
    {
        playHead.bpm = nonsense;
        audio.block (256);
        expect (same (p.getHostTransport().bpm, 140.0), "nonsense tempo is ignored");
    }

    playHead.hasBpm = false;
    playHead.ppq = std::numeric_limits<double>::quiet_NaN();
    audio.block (256);
    transport = p.getHostTransport();
    expect (same (transport.bpm, 140.0) && std::isfinite (transport.ppqPosition) && ! transport.playing, "nonsense position is ignored");

    expect (audio.allFinite, "finite output with every kind of transport");
    p.setPlayHead (nullptr);
}

//======================================================================================
// 7. Bus layouts
//======================================================================================
juce::AudioProcessor::BusesLayout makeLayout (const juce::AudioChannelSet& mainIn, const juce::AudioChannelSet& mainOut,
                                              const juce::AudioChannelSet& sidechain)
{
    juce::AudioProcessor::BusesLayout layout;
    layout.inputBuses.add (mainIn);
    layout.inputBuses.add (sidechain);
    layout.outputBuses.add (mainOut);
    return layout;
}

void testBusLayouts()
{
    using Set = juce::AudioChannelSet;
    const auto off = Set::disabled();

    {
        EjderAudioProcessor p;
        expect (p.getBusCount (true) == 2 && p.getBusCount (false) == 1, "two input buses (main, side-chain), one output bus");
        expect (p.getBus (true, 0)->isEnabledByDefault() && ! p.getBus (true, 1)->isEnabledByDefault(), "the side-chain is off by default");
        expect (p.getMainBusNumInputChannels() == 2 && p.getMainBusNumOutputChannels() == 2 && p.getTotalNumInputChannels() == 2, "default: stereo in, stereo out");
        expectText (p.getBus (true, 1)->getName(), "Sidechain", "side-chain bus name");
    }

    // supported: mono -> mono and stereo -> stereo, each with no / mono / stereo side-chain
    for (const auto& main : { Set::mono(), Set::stereo() })
    {
        for (const auto& sidechain : { off, Set::mono(), Set::stereo() })
        {
            EjderAudioProcessor p;
            const auto layout = makeLayout (main, main, sidechain);
            const auto description = main.getDescription() + " + side-chain " + sidechain.getDescription();

            expect (p.checkBusesLayoutSupported (layout), description + " is supported");
            expect (p.setBusesLayout (layout), description + " can be set");
            expect (p.getTotalNumInputChannels() == main.size() + sidechain.size() && p.getTotalNumOutputChannels() == main.size(), description + ": channel counts");

            AudioRun audio (p, 3);
            audio.prepare (48000.0, 128);
            audio.run (2048, 128);
            expect (audio.allFinite, description + ": finite output");
            expect (p.getNumMainChannels() == main.size() && p.hasSidechainInput() == (sidechain.size() > 0), description + ": the processor knows its layout");
            expectNear ((double) p.getInputLevelDb (0), -12.04, 1.5, description + ": input meter");
            expect (std::abs (p.getInputLevelDb (1) - p.getInputLevelDb (0)) < (main.size() == 1 ? 1.0e-6f : 3.0f), description + ": second meter channel");

            // the side-chain channels are inputs only: the host's buffer must keep what it sent there
            if (sidechain.size() > 0)
            {
                juce::AudioBuffer<float> buffer (main.size() + sidechain.size(), 64);
                juce::MidiBuffer midi;

                for (int ch = 0; ch < buffer.getNumChannels(); ++ch)
                    for (int i = 0; i < 64; ++i)
                        buffer.setSample (ch, i, 0.1f * (float) (ch + 1));

                p.processBlock (buffer, midi);
                expect (same (buffer.getSample (main.size(), 20), 0.1f * (float) (main.size() + 1)), description + ": side-chain channels are left alone");
            }
        }
    }

    // nothing else
    {
        EjderAudioProcessor p;
        const std::pair<juce::AudioProcessor::BusesLayout, const char*> unsupported[] = {
            { makeLayout (Set::mono(), Set::stereo(), off), "mono -> stereo" },
            { makeLayout (Set::stereo(), Set::mono(), off), "stereo -> mono" },
            { makeLayout (off, Set::stereo(), off), "no input" },
            { makeLayout (Set::stereo(), off, off), "no output" },
            { makeLayout (off, off, off), "nothing" },
            { makeLayout (off, off, Set::stereo()), "side-chain only" },
            { makeLayout (Set::createLCR(), Set::createLCR(), off), "LCR" },
            { makeLayout (Set::quadraphonic(), Set::quadraphonic(), off), "quad" },
            { makeLayout (Set::create5point1(), Set::create5point1(), off), "5.1" },
            { makeLayout (Set::create7point1(), Set::create7point1(), Set::stereo()), "7.1" },
            { makeLayout (Set::discreteChannels (2), Set::discreteChannels (2), off), "two discrete channels" },
            { makeLayout (Set::discreteChannels (3), Set::discreteChannels (3), off), "three discrete channels" },
            { makeLayout (Set::stereo(), Set::stereo(), Set::createLCR()), "stereo with a three-channel side-chain" },
            { makeLayout (Set::stereo(), Set::stereo(), Set::quadraphonic()), "stereo with a quad side-chain" },
            { makeLayout (Set::mono(), Set::mono(), Set::create5point1()), "mono with a 5.1 side-chain" },
            { makeLayout (Set::stereo(), Set::create5point1(), off), "stereo -> 5.1" },
        };

        for (const auto& [layout, description] : unsupported)
        {
            expect (! p.isBusesLayoutSupported (layout), juce::String (description) + " is refused");
            expect (! p.setBusesLayout (layout), juce::String (description) + " cannot be set");
        }

        // malformed layouts (wrong number of buses) are refused as well
        juce::AudioProcessor::BusesLayout twoOutputs = makeLayout (Set::stereo(), Set::stereo(), off);
        twoOutputs.outputBuses.add (Set::stereo());
        juce::AudioProcessor::BusesLayout threeInputs = makeLayout (Set::stereo(), Set::stereo(), Set::stereo());
        threeInputs.inputBuses.add (Set::stereo());
        juce::AudioProcessor::BusesLayout empty;
        expect (! p.isBusesLayoutSupported (twoOutputs) && ! p.isBusesLayoutSupported (threeInputs) && ! p.isBusesLayoutSupported (empty), "malformed layouts are refused");

        expect (p.getMainBusNumInputChannels() == 2 && p.getTotalNumInputChannels() == 2, "refused layouts leave the default in place");

        // what hosts do with optional buses
        expect (p.enableAllBuses() && p.getTotalNumInputChannels() == 4, "enableAllBuses() switches the stereo side-chain on");
        expect (p.disableNonMainBuses() && p.getTotalNumInputChannels() == 2, "disableNonMainBuses() switches it off again");
    }
}

//======================================================================================
// 8. Latency and bypass
//======================================================================================
void testLatency()
{
    using ejder::CrossoverMode;
    using ejder::Quality;

    {
        EjderAudioProcessor p;
        expect (p.getLatencySamples() == ejder::Engine::latencyFor (CrossoverMode::MinimumPhase, Quality::x2, 44100.0),
                "a fresh instance reports the latency of its defaults at 44.1 kHz");
    }

    for (const double sampleRate : { 44100.0, 48000.0, 96000.0, 192000.0 })
    {
        EjderAudioProcessor p;
        AudioRun audio (p);
        audio.prepare (sampleRate, 256);
        expect (p.getLatencySamples() == ejder::Engine::latencyFor (CrossoverMode::MinimumPhase, Quality::x2, sampleRate),
                "prepareToPlay reports the latency at " + juce::String (sampleRate));

        for (int mode = 0; mode < ejder::kNumCrossoverModes; ++mode)
        {
            for (int quality = 0; quality < ejder::kNumQualities; ++quality)
            {
                setPlain (p, idx::crossoverMode, (float) mode);
                setPlain (p, idx::quality, (float) quality);
                pump (0.03); // the AsyncUpdater

                const int expected = ejder::Engine::latencyFor ((CrossoverMode) mode, (Quality) quality, sampleRate);
                expect (p.getLatencySamples() == expected, "latency follows mode " + juce::String (mode) + " / quality " + juce::String (quality)
                                                               + " at " + juce::String (sampleRate) + ": " + juce::String (p.getLatencySamples())
                                                               + ", expected " + juce::String (expected));
                expectNear (p.getLatencyMs(), 1000.0 * expected / sampleRate, 1.0e-9, "latency in milliseconds");

                // processing does not disturb it
                audio.run (512, 256);
                expect (p.getLatencySamples() == expected, "latency is stable while processing");
            }
        }
    }

    {
        // The parameter changes on another thread (for a real host: the audio thread, with automation).
        // Nothing may be reported from that thread; the message thread catches up by itself.
        EjderAudioProcessor p;
        AudioRun audio (p);
        audio.prepare (48000.0, 256);
        pump (0.03);
        const int before = p.getLatencySamples();

        std::thread other ([&]
        {
            setPlain (p, idx::crossoverMode, 1.0f);
            setPlain (p, idx::quality, 0.0f);
        });
        other.join();

        const int expected = ejder::Engine::latencyFor (CrossoverMode::LinearPhase, Quality::x1, 48000.0);
        expect (p.getLatencySamples() == before, "nothing is reported from the thread that changed the parameter");
        pumpPastHousekeeping();
        expect (p.getLatencySamples() == expected && expected != before, "the message thread reports the new latency");
    }

    {
        // a new sample rate changes the latency without any parameter change
        EjderAudioProcessor p;
        setPlain (p, idx::crossoverMode, 1.0f);
        setPlain (p, idx::quality, 2.0f);
        AudioRun audio (p);

        for (const double sampleRate : { 44100.0, 192000.0, 48000.0, 96000.0 })
        {
            audio.prepare (sampleRate, 512);
            expect (p.getLatencySamples() == ejder::Engine::latencyFor (CrossoverMode::LinearPhase, Quality::x4, sampleRate),
                    "linear phase latency at " + juce::String (sampleRate));
        }
    }

    {
        // restoring a state brings its latency along
        EjderAudioProcessor source, dest;
        setPlain (source, idx::crossoverMode, 1.0f);
        setPlain (source, idx::quality, 3.0f);
        AudioRun audio (dest);
        audio.prepare (48000.0, 256);
        restoreState (dest, stateOf (source));
        pump (0.03);
        expect (dest.getLatencySamples() == ejder::Engine::latencyFor (CrossoverMode::LinearPhase, Quality::x8, 48000.0), "a restored state sets the latency");
    }

    {
        // the tail covers the latency and grows with feedback
        EjderAudioProcessor p;
        AudioRun audio (p);
        audio.prepare (48000.0, 256);
        const double dry = p.getTailLengthSeconds();
        expect (std::isfinite (dry) && dry >= p.getLatencySamples() / 48000.0 && dry < 2.0, "tail without feedback: " + juce::String (dry, 3) + " s");

        setPlain (p, idx::band (0, BandField::feedback), 50.0f);
        const double half = p.getTailLengthSeconds();
        setPlain (p, idx::band (0, BandField::feedback), 100.0f);
        const double full = p.getTailLengthSeconds();
        expect (half > dry + 0.5 && full > half && full < 30.0, "tail grows with feedback: " + juce::String (half, 2) + " s, " + juce::String (full, 2) + " s");

        setPlain (p, idx::band (0, BandField::enabled), 0.0f);
        expectNear (p.getTailLengthSeconds(), dry, 1.0e-9, "a bypassed band's feedback does not count");
        setPlain (p, idx::band (0, BandField::enabled), 1.0f);
        setPlain (p, idx::band (0, BandField::feedback), 0.0f);
        setPlain (p, idx::band (3, BandField::feedback), 100.0f); // band 4 is not active
        expectNear (p.getTailLengthSeconds(), dry, 1.0e-9, "an inactive band's feedback does not count");

        // modulation can raise the feedback
        setPlain (p, idx::mod (0, ModField::source), 1.0f);
        setPlain (p, idx::mod (0, ModField::target), (float) tgt::band (0, ejder::BandTarget::Feedback));
        setPlain (p, idx::mod (0, ModField::depth), -60.0f);
        expect (p.getTailLengthSeconds() > dry + 0.5, "modulated feedback counts");

        setPlain (p, idx::crossoverMode, 1.0f);
        pump (0.03);
        expect (p.getTailLengthSeconds() >= p.getLatencySamples() / 48000.0 + 0.2, "the tail includes the linear-phase latency");
    }
}

void testBypass()
{
    EjderAudioProcessor p;
    setPlain (p, idx::crossoverMode, 1.0f);
    setPlain (p, idx::quality, 2.0f);
    setPlain (p, idx::outputGain, 12.0f); // one clean band: the plugin is a +12 dB gain (plus its latency)

    AudioRun audio (p);
    audio.prepare (48000.0, 256);
    pump (0.03);
    const int latency = p.getLatencySamples();
    expect (latency == ejder::Engine::latencyFor (ejder::CrossoverMode::LinearPhase, ejder::Quality::x4, 48000.0) && latency > 0, "linear phase has latency");

    const auto settledGain = [&] (bool viaProcessBlockBypassed)
    {
        audio.run (48000, 256, viaProcessBlockBypassed); // let cross-fades and smoothing settle
        audio.resetStatistics();
        audio.run (48000, 256, viaProcessBlockBypassed);
        return audio.gainDb();
    };

    expectNear (settledGain (false), 12.0, 0.5, "active: +12 dB");

    // the bypass parameter
    setPlain (p, idx::bypass, 1.0f);
    pump (0.03);
    expectNear (settledGain (false), 0.0, 0.5, "bypass parameter: unity gain");
    expect (p.getLatencySamples() == latency, "the bypass parameter keeps the latency");
    expect (p.getEngineParams().global.bypass, "the bypass parameter reaches the engine");

    setPlain (p, idx::bypass, 0.0f);
    expectNear (settledGain (false), 12.0, 0.5, "active again: +12 dB");

    // processBlockBypassed with the parameter off
    expectNear (settledGain (true), 0.0, 0.5, "processBlockBypassed: unity gain");
    pump (0.03);
    expect (p.getLatencySamples() == latency, "processBlockBypassed keeps the latency");
    expect (! p.getEngineParams().global.bypass && same (getPlain (p, idx::bypass), 0.0f), "processBlockBypassed does not touch the parameter");
    expectNear (settledGain (false), 12.0, 0.5, "and processBlock is active afterwards");
    expect (audio.allFinite, "finite output through all bypass switches");

    if (engineIsStub())
        note ("stub engine: bypass is checked by level only (the stub does not delay)");
}

//======================================================================================
// 9. State
//======================================================================================
juce::MemoryBlock binaryFromXml (const juce::XmlElement& xml)
{
    juce::MemoryBlock block;
    juce::AudioProcessor::copyXmlToBinary (xml, block);
    return block;
}

void testStateRoundTrip()
{
    juce::Random random (2026);

    for (int round = 0; round < 8; ++round)
    {
        EjderAudioProcessor source;
        randomiseAll (source, random);

        // things outside the parameters: ui properties of every type, a child tree of the editor's own
        auto ui = source.getUiState();
        ui.setProperty (UiIDs::editorWidth, 1300 + round, nullptr);
        ui.setProperty (UiIDs::editorHeight, 800, nullptr);
        ui.setProperty (UiIDs::selectedBand, round % 6, nullptr);
        ui.setProperty (UiIDs::modDockOpen, round % 2 == 0, nullptr);
        ui.setProperty ("analyzerSpeed", 0.75, nullptr);
        ui.setProperty ("note", juce::String::fromUTF8 ("caf\xc3\xa9 <&\"'> \xf0\x9f\x90\x89"), nullptr);
        juce::ValueTree child ("bandViews");
        child.setProperty ("collapsed", "1,0,1", nullptr);
        ui.appendChild (child, nullptr);

        const auto saved = stateOf (source);
        expect (saved.getSize() > 1000, "the state is not empty");

        EjderAudioProcessor dest;
        randomiseAll (dest, random); // whatever it had must be gone afterwards
        dest.getUiState().setProperty ("stale", 1, nullptr);
        restoreState (dest, saved);

        expectSameValues (valuesOf (dest), valuesOf (source), "restored parameters");

        for (int i = 0; i < idx::count; ++i)
            if (! same (parameter (dest, i).getValue(), parameter (source, i).getValue()))
                expect (false, idOf (i) + ": normalised value differs after restore");

        expect (dest.getUiState().toXmlString() == juce::ValueTree::fromXml (source.getUiState().toXmlString()).toXmlString(),
                "the ui tree is restored (properties, children, special characters)");
        expect ((int) dest.getUiState().getProperty (UiIDs::editorWidth) == 1300 + round, "ui properties convert back to numbers");
        expect (! dest.getUiState().hasProperty ("stale"), "the ui tree is replaced, not merged");

        // what a host does to verify a plugin: save again and compare the bytes
        expect (stateOf (dest) == saved, "saving the restored state gives identical bytes");
        expect (sameSnapshot (dest.getEngineParams(), source.getEngineParams()), "the engine snapshot is restored");
    }

    {
        // the format: an XML ValueTree with a version, the parameters and the ui child
        EjderAudioProcessor p;
        const auto xml = juce::AudioProcessor::getXmlFromBinary (stateOf (p).getData(), (int) stateOf (p).getSize());
        expect (xml != nullptr && xml->hasTagName ("EjderState"), "the state is XML with the root EjderState");

        if (xml != nullptr)
        {
            const auto tree = juce::ValueTree::fromXml (*xml);
            expect (tree.isValid() && (int) tree.getProperty ("version") >= 1, "the state carries a version attribute");
            expect (tree.getChildWithName ("Parameters").getNumChildren() == idx::count, "all parameters are in the state");
            expect (tree.getChildWithName ("ui").isValid(), "the ui child tree is in the state");
            expect (tree.getChildWithName ("Parameters").getChildWithProperty ("id", "bypass").isValid(), "bypass is part of the session state");
            expectText (tree.getChildWithName ("Parameters").getChildWithProperty ("id", "xover2_freq").getProperty ("value").toString(), "500", "values are stored as plain numbers");
        }
    }

    {
        // Forward and backward compatibility: a state from a later version (unknown parameters,
        // attributes and children) and from an earlier one (parameters missing).
        EjderAudioProcessor source;
        randomiseAll (source, random);
        auto xml = juce::AudioProcessor::getXmlFromBinary (stateOf (source).getData(), (int) stateOf (source).getSize());
        expect (xml != nullptr, "state can be read as XML");

        if (xml != nullptr)
        {
            xml->setAttribute ("version", 99);
            xml->setAttribute ("somethingNew", "yes");
            xml->createNewChildElement ("FutureSection")->setAttribute ("x", 1);

            auto* parameters = xml->getChildByName ("Parameters");
            auto* future = parameters->createNewChildElement ("PARAM");
            future->setAttribute ("id", "band1_future_knob");
            future->setAttribute ("value", 0.5);
            parameters->createNewChildElement ("SomethingElse");

            // "older" state: three parameters are missing
            const juce::StringArray missing { "band3_drive", "mod5_dst", "xover_slope" };
            for (const auto& id : missing)
                parameters->removeChildElement (parameters->getChildByAttribute ("id", id), true);

            // values may be text, and may be out of range or nonsense
            parameters->getChildByAttribute ("id", "band2_style")->setAttribute ("value", "Hot Tape");
            parameters->getChildByAttribute ("id", "lfo1_div")->setAttribute ("value", "1/8T");
            parameters->getChildByAttribute ("id", "band1_fb_freq")->setAttribute ("value", "2.5 kHz");
            parameters->getChildByAttribute ("id", "in_gain")->setAttribute ("value", "1e30");
            parameters->getChildByAttribute ("id", "out_gain")->setAttribute ("value", "-1e30");
            parameters->getChildByAttribute ("id", "band1_level")->setAttribute ("value", "nan");
            parameters->getChildByAttribute ("id", "band1_pan")->setAttribute ("value", "inf");
            parameters->getChildByAttribute ("id", "num_bands")->setAttribute ("value", "77");
            parameters->getChildByAttribute ("id", "mod1_dst")->setAttribute ("value", "-3");
            parameters->getChildByAttribute ("id", "band1_drive")->setAttribute ("value", "12.3456789");
            parameters->getChildByAttribute ("id", "band4_mix")->setAttribute ("value", "");

            auto expected = valuesOf (source);
            for (const auto& id : missing)
                expected[(size_t) params::indexOf (id)] = params::definition (params::indexOf (id)).defaultValue;

            expected[(size_t) idx::band (1, BandField::style)] = 4.0f;
            expected[(size_t) idx::lfo (0, LfoField::division)] = 13.0f;
            expected[(size_t) idx::band (0, BandField::feedbackFreq)] = 2500.0f;
            expected[(size_t) idx::inputGain] = 24.0f;
            expected[(size_t) idx::outputGain] = -24.0f;
            expected[(size_t) idx::band (0, BandField::level)] = 0.0f;  // unreadable: default
            expected[(size_t) idx::band (0, BandField::pan)] = 0.0f;
            expected[(size_t) idx::numBands] = 6.0f;
            expected[(size_t) idx::mod (0, ModField::target)] = 0.0f;
            expected[(size_t) idx::band (0, BandField::drive)] = 12.35f;
            expected[(size_t) idx::band (3, BandField::mix)] = 100.0f;

            EjderAudioProcessor dest;
            randomiseAll (dest, random);
            restoreState (dest, binaryFromXml (*xml));
            expectSameValues (valuesOf (dest), expected, "state from another version");
            expect (allValuesLegal (dest), "every restored value is legal");
        }
    }

    {
        // restoring clears the undo history and is not itself an undo step
        EjderAudioProcessor p;
        const auto clean = stateOf (p);
        p.splitBand (0, 1000.0);
        p.addModulation (ejder::ModSource::Lfo1, tgt::globalMix, 0.5);
        expect (p.canUndo(), "edits can be undone");
        restoreState (p, clean);
        pump (0.03);
        expect (! p.canUndo() && ! p.canRedo(), "restoring a state clears the undo history");
        expect (p.getNumBands() == 1, "and restores the parameters");
        setPlain (p, idx::inputGain, 3.0f);
        pump (0.6); // the APVTS notices the change on its own timer
        expect (p.undo() && same (getPlain (p, idx::inputGain), 0.0f), "undo works again after a restore");
    }
}

void testStateFromOtherThreads()
{
    juce::Random random (31);
    EjderAudioProcessor source;
    randomiseAll (source, random);
    source.getUiState().setProperty (UiIDs::selectedBand, 4, nullptr);
    source.getPresetManager().loadPreset (2);
    randomiseAll (source, random);
    const auto saved = stateOf (source);

    EjderAudioProcessor dest;
    randomiseAll (dest, random);
    dest.splitBand (0, 700.0);
    juce::MemoryBlock readBack;
    params::Values valuesOnThread {};

    std::thread host ([&]
    {
        restoreState (dest, saved);
        dest.getParameterBank().capture (valuesOnThread);
        dest.getStateInformation (readBack);
    });
    host.join();

    // before the message thread has done anything:
    expectSameValues (valuesOnThread, valuesOf (source), "parameters are restored synchronously on the calling thread");
    expect (readBack == saved, "a state read back on the same thread is byte-identical, ui tree included");
    expect (stateOf (dest) == saved, "and so is a state read on the message thread right afterwards");
    expect ((int) dest.getUiState().getProperty (UiIDs::selectedBand) == 4, "the ui tree has been restored by then");
    expect (! dest.canUndo(), "the undo history is cleared");
    expectText (dest.getPresetManager().getCurrentPresetName(), source.getPresetManager().getCurrentPresetName(), "the preset name is restored");

    // a restore that waits while the editor writes to the ui tree: the restored tree wins
    EjderAudioProcessor third;
    std::thread host2 ([&] { restoreState (third, saved); });
    host2.join();
    third.getUiState().setProperty (UiIDs::selectedBand, 1, nullptr); // lands on the tree that is about to be replaced
    pumpPastHousekeeping();
    expect ((int) third.getUiState().getProperty (UiIDs::selectedBand) == 4, "a pending restore is not lost to a late ui write");
    expect (stateOf (third) == saved, "the state is intact");

    // reading from another thread sees ui changes made on the message thread (after the loop has run)
    third.getUiState().setProperty (UiIDs::selectedBand, 2, nullptr);
    pump (0.05);
    juce::MemoryBlock fromThread;
    std::thread host3 ([&] { third.getStateInformation (fromThread); });
    host3.join();
    expect (fromThread == stateOf (third) && fromThread != saved, "another thread reads the current ui tree");

    // many threads at once
    EjderAudioProcessor fourth;
    std::vector<std::thread> threads;
    std::atomic<int> numGood { 0 };

    for (int t = 0; t < 6; ++t)
    {
        threads.emplace_back ([&, t]
        {
            for (int n = 0; n < 40; ++n)
            {
                if ((n + t) % 2 == 0)
                {
                    restoreState (fourth, saved);
                }
                else
                {
                    juce::MemoryBlock block;
                    fourth.getStateInformation (block);

                    if (juce::AudioProcessor::getXmlFromBinary (block.getData(), (int) block.getSize()) != nullptr)
                        ++numGood;
                }
            }
        });
    }

    for (auto& thread : threads)
        thread.join();

    pumpPastHousekeeping();
    expect (numGood.load() == 6 * 20, "every concurrently read state is well-formed");
    expect (stateOf (fourth) == saved, "concurrent restores of one state end in that state");
}

void testStateGarbage()
{
    juce::Random random (666);
    EjderAudioProcessor p;
    randomiseAll (p, random);
    p.getUiState().setProperty (UiIDs::selectedBand, 3, nullptr);
    const auto good = stateOf (p);
    const auto goodValues = valuesOf (p);
    AudioRun audio (p);
    audio.prepare (48000.0, 128);

    int numUnchanged = 0, numTried = 0;
    const auto tryData = [&] (const void* data, int size)
    {
        p.setStateInformation (data, size);
        ++numTried;

        bool unchanged = true;
        for (int i = 0; i < idx::count; ++i)
            unchanged = unchanged && same (getPlain (p, i), goodValues[(size_t) i]);

        if (unchanged)
            ++numUnchanged;

        return unchanged;
    };

    // nothing at all
    tryData (nullptr, 0);
    tryData (nullptr, 100);
    tryData (good.getData(), 0);
    tryData (good.getData(), -5);
    expect (numUnchanged == numTried, "empty data changes nothing");

    // random bytes, with and without the right magic number in front
    for (int n = 0; n < 400; ++n)
    {
        juce::MemoryBlock junk ((size_t) (1 + random.nextInt (5000)));
        for (size_t i = 0; i < junk.getSize(); ++i)
            junk[i] = (char) random.nextInt (256);

        if (n % 2 == 0 && junk.getSize() >= 8)
            junk.copyFrom (good.getData(), 0, 8); // magic number and length of a real state

        tryData (junk.getData(), (int) junk.getSize());
    }

    expect (numUnchanged == numTried, "random bytes change nothing (" + juce::String (numTried - numUnchanged) + " did)");

    // every kind of truncation
    for (int size = 0; size < (int) good.getSize(); size += (size < 80 ? 1 : 53))
        tryData (good.getData(), size);

    tryData (good.getData(), (int) good.getSize() - 1);
    tryData (good.getData(), (int) good.getSize() - 3);
    tryData (good.getData(), (int) good.getSize() - 12);
    expect (numUnchanged == numTried, "truncated states change nothing (" + juce::String (numTried - numUnchanged) + " did)");

    // a real state with bytes knocked out: it may load or not, but must stay legal and never crash
    for (int n = 0; n < 300; ++n)
    {
        juce::MemoryBlock damaged (good);

        for (int k = 0; k < 1 + random.nextInt (6); ++k)
            damaged[(size_t) random.nextInt ((int) damaged.getSize())] = (char) random.nextInt (256);

        p.setStateInformation (damaged.getData(), (int) damaged.getSize());
        expect (allValuesLegal (p), "a damaged state leaves legal parameter values");
    }

    pump (0.03);
    restoreState (p, good);
    pump (0.03);
    expect (stateOf (p) == good, "a good state loads after all that");
    numUnchanged = numTried = 0;

    // well-formed XML that is not ours, or ours without content
    const auto tryXml = [&] (const juce::String& text)
    {
        if (const auto xml = juce::parseXML (text))
            return tryData (binaryFromXml (*xml).getData(), (int) binaryFromXml (*xml).getSize());

        expect (false, "test XML is well-formed: " + text.substring (0, 40));
        return false;
    };

    tryXml ("<SomebodyElse version=\"1\"><Parameters><PARAM id=\"in_gain\" value=\"6\"/></Parameters></SomebodyElse>");
    tryXml ("<EjderState/>");
    tryXml ("<EjderState version=\"1\"><ui editorWidth=\"5\"/></EjderState>");
    tryXml ("<EjderState version=\"1\"><Parameters/></EjderState>");
    tryXml ("<EjderState version=\"1\"><Parameters><PARAM id=\"nobody\" value=\"1\"/><PARAM value=\"2\"/><PARAM id=\"in_gain\"/></Parameters></EjderState>");
    tryXml ("<EjderState version=\"1\"><PARAM id=\"in_gain\" value=\"6\"/></EjderState>");
    tryXml ("<Parameters><PARAM id=\"in_gain\" value=\"6\"/></Parameters>");
    expect (numUnchanged == numTried, "foreign or empty XML changes nothing");
    expect ((int) p.getUiState().getProperty (UiIDs::selectedBand) == 3, "and leaves the ui tree alone");

    // ours, with a hostile ui tree: the parameters load, the ui tree is dropped
    {
        juce::String deep, wide;
        for (int i = 0; i < 400; ++i)
            deep << "<n>";
        for (int i = 0; i < 400; ++i)
            deep << "</n>";
        for (int i = 0; i < 6000; ++i)
            wide << "<c i=\"" << i << "\"/>";

        for (const auto& uiContent : { deep, wide })
        {
            const bool unchanged = tryXml ("<EjderState version=\"1\"><Parameters><PARAM id=\"in_gain\" value=\"6\"/></Parameters>"
                                           "<ui editorWidth=\"1000\">" + uiContent + "</ui></EjderState>");
            pump (0.03);
            expect (! unchanged && same (getPlain (p, idx::inputGain), 6.0f) && same (getPlain (p, idx::outputGain), 0.0f),
                    "a state with one parameter loads it and resets the rest");
            expect (p.getUiState().getNumChildren() == 0 && ! p.getUiState().hasProperty (UiIDs::editorWidth), "an absurd ui tree is dropped");
            expect (stateOf (p).getSize() < 20000, "and does not come back out");
        }
    }

    // a ui tree of reasonable size with odd content is kept as it is (the editor validates what it reads)
    tryXml ("<EjderState version=\"1\"><Parameters><PARAM id=\"in_gain\" value=\"3\"/></Parameters>"
            "<ui editorWidth=\"-999999\" selectedBand=\"banana\"><preset name=\"\" slot=\"7\" reference=\";;=;x=1;in_gain=\" otherValues=\"junk\"/></ui></EjderState>");
    pump (0.03);
    auto& presets = p.getPresetManager();
    expect (presets.getCurrentPresetName() == "Init" && presets.getActiveSlot() == 1, "odd preset bookkeeping is read defensively");
    expect (presets.isModified(), "a nonsense reference means 'modified'");
    presets.switchSlot();
    presets.switchSlot();
    presets.copyActiveSlotToOther();
    expect (allValuesLegal (p), "A/B with a nonsense stored slot keeps the parameters legal");

    std::unique_ptr<juce::AudioProcessorEditor> editor (p.createEditorAndMakeActive());
    expect (editor != nullptr && editor->getWidth() >= 960, "the editor survives a nonsense size in the ui tree");
    destroyEditor (p, editor);

    audio.run (1024, 128);
    expect (audio.allFinite && allValuesLegal (p), "the processor still works");
}

//======================================================================================
// 10. Undo / redo of ordinary parameter changes
//======================================================================================
void testUndoRedo()
{
    EjderAudioProcessor p;
    auto& undoManager = p.getUndoManager();
    auto& drive = parameter (p, idx::band (0, BandField::drive));
    auto& level = parameter (p, idx::band (0, BandField::level));

    expect (&undoManager == p.getValueTreeState().undoManager, "the APVTS uses the processor's UndoManager");
    expect (! p.canUndo() && ! p.canRedo() && ! p.undo() && ! p.redo(), "nothing to undo on a fresh instance");

    // a knob gesture as an attachment performs it
    const auto gesture = [&] (juce::RangedAudioParameter& param, std::initializer_list<float> plainValues)
    {
        undoManager.beginNewTransaction();
        param.beginChangeGesture();
        for (const float v : plainValues)
            param.setValueNotifyingHost (param.convertTo0to1 (v));
        param.endChangeGesture();
    };

    gesture (drive, { 10.0f, 25.0f, 40.0f });
    gesture (level, { -3.0f, -6.0f });

    // no message loop has run, so the APVTS has not even seen these changes yet
    expect (p.undo() && same (getPlain (p, idx::band (0, BandField::level)), 0.0f) && same (getPlain (p, idx::band (0, BandField::drive)), 40.0f),
            "undo reverts the last gesture as a whole, even one made a moment ago");
    expect (p.undo() && same (getPlain (p, idx::band (0, BandField::drive)), 0.0f), "undo reverts the gesture before it");
    expect (! p.undo(), "the history ends there");
    expect (p.redo() && same (getPlain (p, idx::band (0, BandField::drive)), 40.0f), "redo");
    expect (p.redo() && same (getPlain (p, idx::band (0, BandField::level)), -6.0f), "redo again");
    expect (! p.redo(), "nothing left to redo");

    // a change without a gesture (host automation, a script) is filed by the APVTS's own timer
    undoManager.beginNewTransaction();
    setPlain (p, idx::band (0, BandField::drive), 77.0f);
    pump (0.6);
    expect (undoManager.canUndo() && undoManager.getNumActionsInCurrentTransaction() == 1, "the APVTS files parameter changes in the history by itself");
    expect (p.undo() && same (getPlain (p, idx::band (0, BandField::drive)), 40.0f), "undo after the timer");

    // a change after an undo ends the redo history
    gesture (level, { 5.0f });
    expect (! p.redo() && same (getPlain (p, idx::band (0, BandField::level)), 5.0f), "a new change discards redo");

    // undo and redo leave the tree and the parameters in agreement: no phantom steps appear
    expect (p.undo(), "undo");
    pump (0.6);
    expect (p.canRedo(), "idling after an undo does not destroy the redo history");
    expect (p.redo() && same (getPlain (p, idx::band (0, BandField::level)), 5.0f), "redo after idling");

    // ScopedEdit: several parameters, one step, nested scopes join
    const auto before = valuesOf (p);
    {
        EjderAudioProcessor::ScopedEdit outer (p, "Outer");
        outer.set (idx::inputGain, 3.3333f);
        {
            EjderAudioProcessor::ScopedEdit inner (p, "Inner");
            inner.set (idx::outputGain, -99.0f);
            inner.set (idx::band (0, BandField::style), 7.4f);
        }
        outer.set (idx::crossover (0), 1234.5678f);
    }

    expect (same (getPlain (p, idx::inputGain), 3.33f) && same (getPlain (p, idx::outputGain), -24.0f)
            && same (getPlain (p, idx::band (0, BandField::style)), 7.0f) && same (getPlain (p, idx::crossover (0)), 1234.6f),
            "ScopedEdit sanitises what it sets");
    expectText (undoManager.getUndoDescription(), "Outer", "nested scopes form one transaction named by the outer scope");
    expect (p.undo(), "undo the scoped edit");
    expectSameValues (valuesOf (p), before, "one undo reverts the whole scoped edit");
    expect (p.redo() && same (getPlain (p, idx::outputGain), -24.0f), "redo the scoped edit");

    // an edit that changes nothing leaves no step behind
    p.undo();
    const auto description = undoManager.getUndoDescription();
    {
        EjderAudioProcessor::ScopedEdit nothing (p, "Nothing");
        nothing.set (idx::inputGain, getPlain (p, idx::inputGain));
    }
    expectText (undoManager.getUndoDescription(), description, "an edit without changes creates no undo step");
}

//======================================================================================
// 11. Band structure edits
//======================================================================================

/** A layout with numBands bands, random band settings and modulation routings placed below, at
    and above the edit position. */
void makeStructureScene (EjderAudioProcessor& p, juce::Random& random, int numBands, int position)
{
    for (int i = 0; i < idx::count; ++i)
        setPlain (p, i, randomValue (random, i));

    setPlain (p, idx::numBands, (float) numBands);

    // active crossovers two octaves apart (room for a split everywhere); the unused ones hold junk
    static constexpr float frequencies[] = { 100.0f, 400.0f, 1600.0f, 6400.0f, 16000.0f };
    for (int c = 0; c < ejder::kMaxCrossovers; ++c)
        setPlain (p, idx::crossover (c), c < numBands - 1 ? frequencies[c] : randomValue (random, idx::crossover (c)));

    const auto slot = [&] (int index, ejder::ModSource source, int target, float depth)
    {
        setPlain (p, idx::mod (index, ModField::source), (float) (int) source);
        setPlain (p, idx::mod (index, ModField::target), (float) target);
        setPlain (p, idx::mod (index, ModField::depth), depth);
    };

    using ejder::BandTarget;
    using ejder::ModSource;
    const auto band = [] (int b, BandTarget t) { return tgt::band (juce::jlimit (0, ejder::kMaxBands - 1, b), t); };
    const auto crossover = [] (int c) { return tgt::crossover (juce::jlimit (0, ejder::kMaxCrossovers - 1, c)); };

    slot (0, ModSource::Lfo1, band (position - 1, BandTarget::Drive), 10.0f);         // below (or at)
    slot (1, ModSource::Lfo2, band (position, BandTarget::Mix), -20.0f);              // at
    slot (2, ModSource::Lfo3, band (position + 1, BandTarget::Level), 30.0f);         // above
    slot (3, ModSource::Env1, band (position + 2, BandTarget::FeedbackFreq), 40.0f);  // further above
    slot (4, ModSource::Env2, band (numBands - 1, BandTarget::Pan), -50.0f);          // the top band
    slot (5, ModSource::Lfo4, band (numBands, BandTarget::Width), 60.0f);             // the first unused band
    slot (6, ModSource::Lfo1, band (5, BandTarget::TonePresence), 70.0f);             // the last band slot
    slot (7, ModSource::Lfo2, crossover (position - 1), 15.0f);                       // below
    slot (8, ModSource::Lfo3, crossover (position), -25.0f);                          // at
    slot (9, ModSource::Env1, crossover (position + 1), 35.0f);                       // above
    slot (10, ModSource::Env2, crossover (numBands - 1), 45.0f);                      // the first unused crossover
    slot (11, ModSource::Lfo4, tgt::globalMix, 55.0f);                                // not affected by structure
    slot (12, ModSource::Lfo1, tgt::inputGain, -65.0f);
    slot (13, ModSource::None, band (position + 1, BandTarget::Dynamics), 5.0f);      // half configured: target only
    slot (14, ModSource::Lfo2, tgt::none, 75.0f);                                     // half configured: source only
    slot (15, ModSource::None, tgt::none, 0.0f);                                      // empty

    setPlain (p, idx::env (0, EnvField::source), (float) ((int) ejder::EnvSource::Band1 + juce::jmin (5, position + 1)));
    setPlain (p, idx::env (1, EnvField::source), (float) ((int) ejder::EnvSource::Band1 + position));
}

void clearSlotIn (params::Values& v, int slot)
{
    v[(size_t) idx::mod (slot, ModField::source)] = 0.0f;
    v[(size_t) idx::mod (slot, ModField::target)] = 0.0f;
    v[(size_t) idx::mod (slot, ModField::depth)] = 0.0f;
}

/** What the specification says a split of band k at frequency f does, written as "new from old". */
params::Values expectedAfterSplit (const params::Values& old, int k, float frequency)
{
    auto v = old;
    const int n = juce::roundToInt (old[(size_t) idx::numBands]);

    v[(size_t) idx::numBands] = (float) (n + 1);

    // bands 0..k stay; band k+1 is a copy of k; old bands k+1..n-1 are now k+2..n
    for (int b = k + 1; b <= n; ++b)
        for (int f = 0; f < params::kNumBandFields; ++f)
            v[(size_t) idx::band (b, (BandField) f)] = old[(size_t) idx::band (b - 1, (BandField) f)];

    // crossovers 0..k-1 stay; the new one is k; old k..n-2 are now k+1..n-1
    v[(size_t) idx::crossover (k)] = frequency;
    for (int c = k + 1; c <= n - 1; ++c)
        v[(size_t) idx::crossover (c)] = old[(size_t) idx::crossover (c - 1)];

    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
    {
        const int target = juce::roundToInt (old[(size_t) idx::mod (slot, ModField::target)]);
        auto& newTarget = v[(size_t) idx::mod (slot, ModField::target)];

        if (tgt::isBand (target))
        {
            const int b = tgt::bandIndexOf (target);

            if (b > k && b < n)
                newTarget = (float) tgt::band (b + 1, tgt::bandTargetOf (target)); // follows its band
            else if (b == n)
                clearSlotIn (v, slot); // pointed at nothing; something real moves in
        }
        else if (tgt::isCrossover (target))
        {
            const int c = target - tgt::firstCrossover;

            if (c >= k && c <= n - 2)
                newTarget = (float) tgt::crossover (c + 1);
            else if (c == n - 1)
                clearSlotIn (v, slot);
        }
    }

    for (int e = 0; e < ejder::kNumEnvelopes; ++e)
    {
        auto& source = v[(size_t) idx::env (e, EnvField::source)];
        const int b = juce::roundToInt (source) - (int) ejder::EnvSource::Band1;

        if (b > k && b < n)
            source += 1.0f;
    }

    return v;
}

/** The same for removing crossover k. */
params::Values expectedAfterRemove (const params::Values& old, int k)
{
    auto v = old;
    const int n = juce::roundToInt (old[(size_t) idx::numBands]);

    v[(size_t) idx::numBands] = (float) (n - 1);

    // bands 0..k stay (k is the merged band and keeps its settings); old k+2..n-1 are now k+1..n-2
    for (int b = k + 1; b <= n - 2; ++b)
        for (int f = 0; f < params::kNumBandFields; ++f)
            v[(size_t) idx::band (b, (BandField) f)] = old[(size_t) idx::band (b + 1, (BandField) f)];

    // the freed slot is clean
    for (int f = 0; f < params::kNumBandFields; ++f)
        v[(size_t) idx::band (n - 1, (BandField) f)] = params::definition (idx::band (n - 1, (BandField) f)).defaultValue;

    // crossovers 0..k-1 stay; old k+1..n-2 are now k..n-3
    for (int c = k; c <= n - 3; ++c)
        v[(size_t) idx::crossover (c)] = old[(size_t) idx::crossover (c + 1)];

    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
    {
        const int target = juce::roundToInt (old[(size_t) idx::mod (slot, ModField::target)]);
        auto& newTarget = v[(size_t) idx::mod (slot, ModField::target)];

        if (tgt::isBand (target))
        {
            const int b = tgt::bandIndexOf (target);

            if (b == k + 1)
                clearSlotIn (v, slot); // its band is gone
            else if (b > k + 1 && b < n)
                newTarget = (float) tgt::band (b - 1, tgt::bandTargetOf (target));
        }
        else if (tgt::isCrossover (target))
        {
            const int c = target - tgt::firstCrossover;

            if (c == k)
                clearSlotIn (v, slot); // its crossover is gone
            else if (c > k && c <= n - 2)
                newTarget = (float) tgt::crossover (c - 1);
        }
    }

    for (int e = 0; e < ejder::kNumEnvelopes; ++e)
    {
        auto& source = v[(size_t) idx::env (e, EnvField::source)];
        const int b = juce::roundToInt (source) - (int) ejder::EnvSource::Band1;

        if (b >= k + 1 && b < n)
            source -= 1.0f; // the follower of the dropped band listens to the merged one
    }

    return v;
}

bool crossoversAreLegal (EjderAudioProcessor& p)
{
    const int numBands = p.getNumBands();

    for (int c = 0; c < numBands - 1; ++c)
    {
        const double f = p.getCrossoverFrequency (c);

        if (f < ejder::kMinCrossoverHz || f > ejder::kMaxCrossoverHz)
            return false;

        if (c > 0 && f < p.getCrossoverFrequency (c - 1) * ejder::kMinCrossoverRatio)
            return false;
    }

    return true;
}

void testSplitBand()
{
    juce::Random random (11);
    int numSplits = 0;

    for (int numBands = 1; numBands <= 5; ++numBands)
    {
        for (int band = 0; band < numBands; ++band)
        {
            EjderAudioProcessor p;
            makeStructureScene (p, random, numBands, band);
            forgetHistory (p);
            const auto before = valuesOf (p);
            const auto context = "split band " + juce::String (band) + " of " + juce::String (numBands);

            const auto range = p.getSplitRange (band);
            expect (! range.isEmpty(), context + ": the band can be split");
            const double frequency = std::sqrt (range.getStart() * range.getEnd());
            expect (p.canSplitBand (band, frequency), context + ": canSplitBand");

            expect (p.splitBand (band, frequency), context + ": succeeds");
            ++numSplits;

            const float inserted = getPlain (p, idx::crossover (band));
            expect (std::abs ((double) inserted - frequency) <= 1.0e-4 * frequency, context + ": the crossover sits at the requested frequency");

            const auto after = valuesOf (p);
            expectSameValues (after, expectedAfterSplit (before, band, inserted), context);
            expect (p.getNumBands() == numBands + 1 && crossoversAreLegal (p), context + ": the new layout is legal");

            // the two halves are identical in every setting
            for (int f = 0; f < params::kNumBandFields; ++f)
                expect (same (getPlain (p, idx::band (band, (BandField) f)), getPlain (p, idx::band (band + 1, (BandField) f)))
                            && same (getPlain (p, idx::band (band, (BandField) f)), before[(size_t) idx::band (band, (BandField) f)]),
                        context + ": both halves keep the settings of the split band");

            // one named transaction; undo and redo are exact
            expectText (p.getUndoManager().getUndoDescription(), "Split Band", context + ": undo name");
            expect (p.undo(), context + ": undo");
            expectSameValues (valuesOf (p), before, context + ": after undo");
            expect (! p.canUndo(), context + ": the split was a single transaction");
            expect (p.redo(), context + ": redo");
            expectSameValues (valuesOf (p), after, context + ": after redo");

            // and again after the message loop has run (nothing drifts)
            pump (0.03);
            expect (p.undo(), context + ": undo again");
            expectSameValues (valuesOf (p), before, context + ": after the second undo");
        }
    }

    expect (numSplits == 15, "every position of every band count was split");

    {
        // refusals: nothing changes and no undo step appears
        EjderAudioProcessor p;
        makeStructureScene (p, random, 3, 1); // crossovers at 100 and 400 Hz
        forgetHistory (p);
        const auto before = valuesOf (p);

        expect (! p.splitBand (1, 110.0), "too close to the crossover below (100 Hz * 1.26 = 126 Hz)");
        expect (! p.splitBand (1, 125.9), "just inside the forbidden zone below");
        expect (! p.splitBand (1, 330.0), "too close to the crossover above (400 Hz / 1.26 = 317 Hz)");
        expect (! p.splitBand (1, 50.0) && ! p.splitBand (1, 5000.0), "outside the band");
        expect (! p.splitBand (0, 20.0) && ! p.splitBand (2, 19000.0), "outside 30 Hz .. 18 kHz");
        expect (! p.splitBand (3, 1000.0) && ! p.splitBand (-1, 1000.0) && ! p.splitBand (17, 1000.0), "a band that does not exist");
        expect (! p.splitBand (1, std::numeric_limits<double>::quiet_NaN()) && ! p.splitBand (1, std::numeric_limits<double>::infinity()), "a frequency that is not a number");
        expect (p.getSplitRange (5).isEmpty() && p.getSplitRange (-1).isEmpty() && ! p.canSplitBand (1, 110.0), "getSplitRange / canSplitBand agree");
        expectSameValues (valuesOf (p), before, "refused splits change nothing");
        expect (! p.canUndo(), "refused splits leave no undo step");

        // the limits themselves are accepted, and the result is exactly legal
        const auto range = p.getSplitRange (1);
        expectNear (range.getStart(), 126.0, 1.0e-9, "split range starts a third of an octave above the lower crossover");
        expectNear (range.getEnd(), 400.0 / 1.26, 1.0e-9, "and ends a third of an octave below the upper one");
        expect (p.splitBand (1, range.getStart()) && crossoversAreLegal (p), "splitting at the lower limit");
        p.undo();
        expect (p.splitBand (1, range.getEnd()) && crossoversAreLegal (p), "splitting at the upper limit");
        p.undo();
        expectSameValues (valuesOf (p), before, "back where we started");
    }

    {
        // six bands is the limit
        EjderAudioProcessor p;
        for (const double f : { 100.0, 300.0, 1000.0, 3000.0, 9000.0 })
            expect (p.splitBand (p.getNumBands() - 1, f), "building six bands");

        expect (p.getNumBands() == 6 && crossoversAreLegal (p), "six bands");
        const auto before = valuesOf (p);

        for (int band = 0; band < 6; ++band)
            expect (! p.splitBand (band, 0.5 * (p.getSplitRange (band).getStart() + 50.0)) && p.getSplitRange (band).isEmpty() && ! p.canSplitBand (band, 2000.0), "no split with six bands");

        expectSameValues (valuesOf (p), before, "refused splits change nothing");

        // a band squeezed between close crossovers has no room
        EjderAudioProcessor q;
        q.splitBand (0, 1000.0);
        q.splitBand (1, 1400.0); // 1000 * 1.26 = 1260, 1400 / 1.26 = 1111: nothing fits between
        expect (q.getNumBands() == 3 && q.getSplitRange (1).isEmpty() && ! q.splitBand (1, 1200.0), "a band narrower than two thirds of an octave cannot be split");
    }
}

void testRemoveCrossover()
{
    juce::Random random (12);
    int numRemovals = 0;

    for (int numBands = 2; numBands <= 6; ++numBands)
    {
        for (int crossover = 0; crossover < numBands - 1; ++crossover)
        {
            EjderAudioProcessor p;
            makeStructureScene (p, random, numBands, crossover);
            forgetHistory (p);
            const auto before = valuesOf (p);
            const auto context = "remove crossover " + juce::String (crossover) + " of " + juce::String (numBands) + " bands";

            expect (p.removeCrossover (crossover), context + ": succeeds");
            ++numRemovals;

            const auto after = valuesOf (p);
            expectSameValues (after, expectedAfterRemove (before, crossover), context);
            expect (p.getNumBands() == numBands - 1 && crossoversAreLegal (p), context + ": the new layout is legal");

            for (int f = 0; f < params::kNumBandFields; ++f)
                expect (same (getPlain (p, idx::band (crossover, (BandField) f)), before[(size_t) idx::band (crossover, (BandField) f)]),
                        context + ": the lower band keeps its settings");

            expectText (p.getUndoManager().getUndoDescription(), "Remove Crossover", context + ": undo name");
            expect (p.undo(), context + ": undo");
            expectSameValues (valuesOf (p), before, context + ": after undo");
            expect (! p.canUndo(), context + ": the removal was a single transaction");
            expect (p.redo(), context + ": redo");
            expectSameValues (valuesOf (p), after, context + ": after redo");
            pump (0.03);
            expect (p.undo(), context + ": undo again");
            expectSameValues (valuesOf (p), before, context + ": after the second undo");
        }
    }

    expect (numRemovals == 15, "every crossover of every band count was removed");

    {
        EjderAudioProcessor p;
        makeStructureScene (p, random, 3, 0);
        forgetHistory (p);
        const auto before = valuesOf (p);
        expect (! p.removeCrossover (2) && ! p.removeCrossover (4) && ! p.removeCrossover (-1) && ! p.removeCrossover (99), "inactive or invalid crossovers are refused");
        expectSameValues (valuesOf (p), before, "refused removals change nothing");
        expect (! p.canUndo(), "and leave no undo step");

        EjderAudioProcessor single;
        expect (! single.removeCrossover (0), "a single band has no crossover to remove");
    }

    {
        // split, then remove the new crossover: everything that was active is back
        EjderAudioProcessor p;
        makeStructureScene (p, random, 4, 2);
        forgetHistory (p);
        const auto before = valuesOf (p);
        expect (p.splitBand (2, 800.0) && p.removeCrossover (2), "split, then remove the new crossover");
        const auto after = valuesOf (p);

        expect (same (after[(size_t) idx::numBands], before[(size_t) idx::numBands]), "the band count is back");

        for (int b = 0; b < 4; ++b)
            for (int f = 0; f < params::kNumBandFields; ++f)
                expect (same (after[(size_t) idx::band (b, (BandField) f)], before[(size_t) idx::band (b, (BandField) f)]), "active band settings are back");

        for (int c = 0; c < 3; ++c)
            expect (same (after[(size_t) idx::crossover (c)], before[(size_t) idx::crossover (c)]), "active crossovers are back");

        for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
        {
            const int target = juce::roundToInt (before[(size_t) idx::mod (slot, ModField::target)]);
            const bool pointedAtSomethingReal = (tgt::isBand (target) && tgt::bandIndexOf (target) < 4)
                                             || (tgt::isCrossover (target) && target - tgt::firstCrossover < 3)
                                             || (target > tgt::none && target < tgt::firstCrossover);

            if (pointedAtSomethingReal)
                for (int f = 0; f < params::kNumModFields; ++f)
                    expect (same (after[(size_t) idx::mod (slot, (ModField) f)], before[(size_t) idx::mod (slot, (ModField) f)]),
                            "routing " + juce::String (slot) + " is back where it was");
        }

        for (int e = 0; e < ejder::kNumEnvelopes; ++e)
            expect (same (after[(size_t) idx::env (e, EnvField::source)], before[(size_t) idx::env (e, EnvField::source)]), "envelope sources are back");

        expect (p.undo() && p.undo() && ! p.canUndo(), "two steps back");
        expectSameValues (valuesOf (p), before, "two undos restore everything, unused slots included");
    }
}

void testCrossoverFrequency()
{
    EjderAudioProcessor p;
    p.splitBand (0, 200.0);
    p.splitBand (1, 2000.0);
    p.splitBand (2, 8000.0);
    forgetHistory (p);
    const double ratio = ejder::kMinCrossoverRatio;

    // clamped against the neighbours, which do not move
    expect (p.setCrossoverFrequency (1, 100.0), "move below the lower neighbour");
    expect (p.getCrossoverFrequency (1) >= 200.0 * ratio && p.getCrossoverFrequency (1) < 200.0 * ratio * 1.0002, "clamped a third of an octave above it: " + juce::String (p.getCrossoverFrequency (1), 4));
    expect (same (p.getCrossoverFrequency (0), 200.0) && same (p.getCrossoverFrequency (2), 8000.0), "the neighbours stay where they are");
    expectText (p.getUndoManager().getUndoDescription(), "Move Crossover", "undo name");

    expect (p.setCrossoverFrequency (1, 20000.0), "move above the upper neighbour");
    expect (p.getCrossoverFrequency (1) * ratio <= 8000.0 && p.getCrossoverFrequency (1) > 8000.0 / ratio * 0.9998, "clamped a third of an octave below it: " + juce::String (p.getCrossoverFrequency (1), 4));

    expect (p.setCrossoverFrequency (0, 1.0) && same (p.getCrossoverFrequency (0), 30.0), "the lowest crossover stops at 30 Hz");
    expect (p.setCrossoverFrequency (2, 1.0e9) && same (p.getCrossoverFrequency (2), 18000.0), "the highest crossover stops at 18 kHz");
    expect (p.setCrossoverFrequency (1, 1000.0) && same (p.getCrossoverFrequency (1), 1000.0), "a free position is taken as it is");
    expect (p.setCrossoverFrequency (1, 1234.5678) && same (p.getCrossoverFrequency (1), (double) 1234.6f), "on the parameter's grid");
    expect (crossoversAreLegal (p), "the layout stays legal");
    expect (! p.setCrossoverFrequency (3, 5000.0) && ! p.setCrossoverFrequency (-1, 5000.0) && ! p.setCrossoverFrequency (5, 5000.0), "inactive crossovers are refused");
    expect (same (p.constrainCrossoverFrequency (1, std::numeric_limits<double>::quiet_NaN()), p.getCrossoverFrequency (1)), "NaN constrains to the current value");

    // constrain is a pure function and agrees with what set does
    const double wanted = p.constrainCrossoverFrequency (1, 40.0);
    expect (same (p.getCrossoverFrequency (1), (double) 1234.6f), "constrainCrossoverFrequency() changes nothing");
    p.setCrossoverFrequency (1, 40.0);
    expect (same (p.getCrossoverFrequency (1), wanted) && wanted >= 30.0 * ratio, "set uses the constrained value");

    // every step was one transaction
    int numSteps = 0;
    while (p.undo())
        ++numSteps;

    expect (numSteps == 7, "seven moves, seven undo steps (" + juce::String (numSteps) + ")");
    expect (same (p.getCrossoverFrequency (0), 200.0) && same (p.getCrossoverFrequency (1), 2000.0) && same (p.getCrossoverFrequency (2), 8000.0), "all undone");

    // a drag is one transaction however many steps it has
    forgetHistory (p);
    p.beginCrossoverDrag (1);
    double last = 0.0;

    for (const double f : { 1900.0, 1500.0, 900.0, 400.0, 100.0, 250.0, 300.0 })
    {
        last = p.dragCrossover (1, f);
        expect (same (p.getCrossoverFrequency (1), last), "the crossover follows the drag");
        expect (last >= 200.0 * ratio && crossoversAreLegal (p), "and is held back by its neighbour");
        pump (0.002);
    }

    p.endCrossoverDrag (1);
    expect (same (last, 300.0), "the drag ends at 300 Hz");
    expectText (p.getUndoManager().getUndoDescription(), "Move Crossover", "undo name of a drag");
    expect (p.undo() && same (p.getCrossoverFrequency (1), 2000.0), "one undo reverts the whole drag");
    expect (! p.canUndo(), "the drag was a single transaction");
    expect (p.redo() && same (p.getCrossoverFrequency (1), 300.0), "redo restores its end point");

    // a drag that never got its mouse-up (the editor was closed) does not block the next one
    forgetHistory (p);
    p.beginCrossoverDrag (1);
    p.dragCrossover (1, 500.0);
    p.beginCrossoverDrag (2);
    p.dragCrossover (2, 9000.0);
    p.endCrossoverDrag (2);
    expect (same (p.getCrossoverFrequency (1), 500.0) && same (p.getCrossoverFrequency (2), 9000.0), "a second drag ends the first");
    expect (p.undo() && same (p.getCrossoverFrequency (2), 8000.0) && same (p.getCrossoverFrequency (1), 500.0), "each drag is its own undo step");
    expect (p.undo() && same (p.getCrossoverFrequency (1), 300.0) && ! p.canUndo(), "two drags, two steps");

    // drags of crossovers that cannot be dragged do nothing
    p.beginCrossoverDrag (4);
    expect (same (p.dragCrossover (4, 5000.0), 5000.0) && same (p.getCrossoverFrequency (4), 12000.0), "an inactive crossover is not dragged");
    p.endCrossoverDrag (4);
    p.dragCrossover (0, 50.0);
    expect (same (p.getCrossoverFrequency (0), 200.0), "dragCrossover without beginCrossoverDrag only reports the constrained value");

    // neighbours that a host has automated too close together: the crossover stays put
    setPlain (p, idx::crossover (0), 1000.0f);
    setPlain (p, idx::crossover (1), 900.0f);
    setPlain (p, idx::crossover (2), 950.0f);
    expect (same (p.constrainCrossoverFrequency (1, 5000.0), 900.0), "no room between the neighbours: no move");
}

void testBandHelpers()
{
    juce::Random random (13);
    EjderAudioProcessor p;
    makeStructureScene (p, random, 4, 1);
    forgetHistory (p);
    const auto before = valuesOf (p);
    const int numSettings = (int) BandField::enabled + 1; // style .. enabled

    // copy: the sound settings and "enabled", not mute and solo
    expect (p.copyBand (0, 2), "copyBand");
    for (int f = 0; f < params::kNumBandFields; ++f)
    {
        const bool copied = f < numSettings;
        expect (same (getPlain (p, idx::band (2, (BandField) f)), before[(size_t) idx::band (copied ? 0 : 2, (BandField) f)]),
                juce::String (copied ? "copied: " : "kept: ") + idOf (idx::band (2, (BandField) f)));
    }

    auto expected = before;
    for (int f = 0; f < numSettings; ++f)
        expected[(size_t) idx::band (2, (BandField) f)] = before[(size_t) idx::band (0, (BandField) f)];
    expectSameValues (valuesOf (p), expected, "copyBand touches nothing else");
    expectText (p.getUndoManager().getUndoDescription(), "Copy Band", "undo name");
    expect (p.undo() && ! p.canUndo(), "one undo step");
    expectSameValues (valuesOf (p), before, "copy undone");

    expect (p.copyBand (3, 1, true), "copyBand including mute and solo");
    for (int f = 0; f < params::kNumBandFields; ++f)
        expect (same (getPlain (p, idx::band (1, (BandField) f)), before[(size_t) idx::band (3, (BandField) f)]), "everything copied");
    p.undo();

    expect (! p.copyBand (1, 1) && ! p.copyBand (-1, 2) && ! p.copyBand (0, 6), "invalid copies are refused");

    // reset
    expect (p.resetBand (1), "resetBand");
    expected = before;
    for (int f = 0; f < numSettings; ++f)
        expected[(size_t) idx::band (1, (BandField) f)] = params::definition (idx::band (1, (BandField) f)).defaultValue;
    expectSameValues (valuesOf (p), expected, "resetBand resets the settings and nothing else");
    expectText (p.getUndoManager().getUndoDescription(), "Reset Band", "undo name");
    expect (p.undo(), "undo");

    expect (p.resetBand (1, true), "resetBand including mute and solo");
    expect (same (getPlain (p, idx::band (1, BandField::mute)), 0.0f) && same (getPlain (p, idx::band (1, BandField::solo)), 0.0f), "mute and solo are reset");
    expect (p.undo() && ! p.resetBand (6) && ! p.resetBand (-1), "invalid resets are refused");
    expectSameValues (valuesOf (p), before, "reset undone");

    // swap: everything, and the modulation follows
    expect (p.swapBands (0, 3), "swapBands");
    expected = before;

    for (int f = 0; f < params::kNumBandFields; ++f)
    {
        expected[(size_t) idx::band (0, (BandField) f)] = before[(size_t) idx::band (3, (BandField) f)];
        expected[(size_t) idx::band (3, (BandField) f)] = before[(size_t) idx::band (0, (BandField) f)];
    }

    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
    {
        const int target = juce::roundToInt (before[(size_t) idx::mod (slot, ModField::target)]);

        if (tgt::isBand (target) && tgt::bandIndexOf (target) == 0)
            expected[(size_t) idx::mod (slot, ModField::target)] = (float) tgt::band (3, tgt::bandTargetOf (target));
        else if (tgt::isBand (target) && tgt::bandIndexOf (target) == 3)
            expected[(size_t) idx::mod (slot, ModField::target)] = (float) tgt::band (0, tgt::bandTargetOf (target));
    }

    expectSameValues (valuesOf (p), expected, "swapBands swaps all settings and re-points the routings");
    expectText (p.getUndoManager().getUndoDescription(), "Swap Bands", "undo name");
    expect (p.undo() && ! p.canUndo(), "one undo step");
    expectSameValues (valuesOf (p), before, "swap undone");

    expect (p.swapBands (1, 2, false), "swapBands without the modulation");
    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
        expect (same (getPlain (p, idx::mod (slot, ModField::target)), before[(size_t) idx::mod (slot, ModField::target)]), "routings stay");
    expect (p.swapBands (1, 2, false), "swap back");
    expectSameValues (valuesOf (p), before, "two swaps are the identity");
    expect (! p.swapBands (2, 2) && ! p.swapBands (0, 6) && ! p.swapBands (-1, 0), "invalid swaps are refused");

    // helpers combined into one undo step
    forgetHistory (p);
    {
        EjderAudioProcessor::ScopedEdit edit (p, "Clean Band");
        p.resetBand (1, true);
        p.clearModulationsOfBand (1);
    }
    expectText (p.getUndoManager().getUndoDescription(), "Clean Band", "combined helpers carry the outer name");
    expect (p.getModulationSlotsForTarget (tgt::band (1, ejder::BandTarget::Mix)).empty(), "the band's routings are gone");
    expect (p.undo() && ! p.canUndo(), "one undo step for the combination");
    expectSameValues (valuesOf (p), before, "combination undone");
}

//======================================================================================
// 12. Modulation helpers
//======================================================================================
bool slotIs (EjderAudioProcessor& p, int slot, ejder::ModSource source, int target, double depth)
{
    const auto s = p.getModulationSlot (slot);
    return s.source == source && s.target == target && same (s.depth, depth)
        && same (getPlain (p, idx::mod (slot, ModField::source)), (float) (int) source)
        && same (getPlain (p, idx::mod (slot, ModField::target)), (float) target)
        && same (getPlain (p, idx::mod (slot, ModField::depth)), (float) (depth * 100.0));
}

void testModulationHelpers()
{
    using ejder::BandTarget;
    using ejder::ModSource;

    EjderAudioProcessor p;
    p.splitBand (0, 500.0);
    p.splitBand (1, 4000.0);
    forgetHistory (p);
    const auto empty = valuesOf (p);

    const int drive1 = tgt::band (0, BandTarget::Drive), mix2 = tgt::band (1, BandTarget::Mix), pan3 = tgt::band (2, BandTarget::Pan);

    expect (p.getNumFreeModulationSlots() == 16, "all sixteen slots are free at first");

    // add: first free slot; depth in engine units (-1 .. +1) lands in the parameter as percent
    expect (p.addModulation (ModSource::Lfo1, drive1, 0.5) == 0 && slotIs (p, 0, ModSource::Lfo1, drive1, 0.5), "first routing uses slot 0, +0.5 is 50 %");
    expectText (p.getUndoManager().getUndoDescription(), "Add Modulation", "undo name");
    expect (p.addModulation (ModSource::Env1, drive1, -0.25) == 1 && slotIs (p, 1, ModSource::Env1, drive1, -0.25), "another source to the same target uses slot 1");
    expect (p.addModulation (ModSource::Lfo1, mix2, 1.0) == 2 && slotIs (p, 2, ModSource::Lfo1, mix2, 1.0), "the same source to another target uses slot 2");
    expect (p.addModulation (ModSource::Lfo2, tgt::crossover (0), 0.1) == 3, "a crossover target");
    expect (p.addModulation (ModSource::Env2, tgt::globalMix, -1.0) == 4, "a global target");

    // the same source and target again: the existing slot is re-used and its depth replaced
    expect (p.addModulation (ModSource::Lfo1, drive1, -0.75) == 0 && slotIs (p, 0, ModSource::Lfo1, drive1, -0.75), "an existing routing is updated, not duplicated");
    expect (p.getModulationSlotsForTarget (drive1) == std::vector<int> ({ 0, 1 }), "slots of a target");
    expect (p.getModulationSlotsForSource (ModSource::Lfo1) == std::vector<int> ({ 0, 2 }), "slots of a source");
    expect (p.findModulationSlot (ModSource::Env1, drive1) == 1 && p.findModulationSlot (ModSource::Env1, mix2) == -1
            && p.findModulationSlot (ModSource::None, drive1) == -1, "findModulationSlot");
    expect (p.getModulationSlotsForTarget (pan3).empty() && p.getModulationSlotsForTarget (tgt::none).empty()
            && p.getModulationSlotsForSource (ModSource::None).empty(), "no slots for an unrouted target");

    // depth is clamped; nonsense is refused without touching anything
    expect (p.addModulation (ModSource::Lfo3, pan3, 7.0) == 5 && slotIs (p, 5, ModSource::Lfo3, pan3, 1.0), "depth is clamped to +1");
    const auto beforeInvalid = valuesOf (p);
    const auto undoNameBefore = p.getUndoManager().getUndoDescription();
    expect (p.addModulation (ModSource::None, drive1, 0.5) == -1 && p.addModulation (ModSource::Lfo1, tgt::none, 0.5) == -1
            && p.addModulation (ModSource::Lfo1, tgt::count, 0.5) == -1 && p.addModulation (ModSource::Lfo1, -4, 0.5) == -1
            && p.addModulation ((ModSource) 42, drive1, 0.5) == -1
            && p.addModulation (ModSource::Lfo1, drive1, std::numeric_limits<double>::quiet_NaN()) == -1,
            "invalid routings are refused");
    expect (! p.removeModulation (-1) && ! p.removeModulation (16), "invalid slots are refused");
    expect (p.clearModulationsOfTarget (tgt::none) == 0 && p.clearModulationsOfSource (ModSource::None) == 0 && p.clearModulationsOfBand (9) == 0
            && p.clearModulationsOfTarget (tgt::band (2, BandTarget::Width)) == 0, "clearing nothing clears nothing");
    expectSameValues (valuesOf (p), beforeInvalid, "refused calls change nothing");
    expectText (p.getUndoManager().getUndoDescription(), undoNameBefore, "and leave no undo step");
    expect (p.getModulationSlot (-3).source == ModSource::None && p.getModulationSlot (99).target == tgt::none, "getModulationSlot of an invalid index is empty");

    // remove frees the slot for the next routing
    expect (p.removeModulation (1) && slotIs (p, 1, ModSource::None, tgt::none, 0.0), "removeModulation clears the slot");
    expectText (p.getUndoManager().getUndoDescription(), "Remove Modulation", "undo name");
    expect (p.addModulation (ModSource::Lfo4, pan3, 0.2) == 1, "the freed slot is used next");

    // each call is one undo step
    expect (p.undo() && slotIs (p, 1, ModSource::None, tgt::none, 0.0), "undo of add");
    expect (p.undo() && slotIs (p, 1, ModSource::Env1, drive1, -0.25), "undo of remove");
    expect (p.redo() && p.redo() && slotIs (p, 1, ModSource::Lfo4, pan3, 0.2), "redo both");

    // a half-configured slot (source without target) counts as free
    setPlain (p, idx::mod (6, ModField::source), 3.0f);
    expect (p.addModulation (ModSource::Env2, tgt::outputGain, 0.3) == 6 && slotIs (p, 6, ModSource::Env2, tgt::outputGain, 0.3), "a slot without a target is free");

    // fill all sixteen
    for (int slot = 7; slot < ejder::kNumModSlots; ++slot)
        expect (p.addModulation (ModSource::Lfo2, tgt::band (2, (BandTarget) (slot - 7)), 0.01 * slot) == slot, "filling slot " + juce::String (slot));

    const auto full = valuesOf (p);
    const auto undoNameFull = p.getUndoManager().getUndoDescription();
    expect (p.getNumFreeModulationSlots() == 0, "no free slot is left");
    expect (p.addModulation (ModSource::Lfo3, tgt::inputGain, 0.5) == -1, "a seventeenth routing is refused (-1)");
    expectSameValues (valuesOf (p), full, "and changes nothing");
    expectText (p.getUndoManager().getUndoDescription(), undoNameFull, "and leaves no undo step");
    expect (p.addModulation (ModSource::Lfo2, tgt::band (2, BandTarget::Drive), -0.4) == 7, "but an existing routing can still be updated");

    // clearing by band, by target, by source: one undo step each
    forgetHistory (p);
    const auto beforeClear = valuesOf (p);
    expect (p.clearModulationsOfBand (2) == 11, "clearModulationsOfBand: the nine routings of slots 7..15 plus the two pan routings");
    expectText (p.getUndoManager().getUndoDescription(), "Clear Modulation", "undo name");
    expect (p.getModulationSlotsForSource (ModSource::Lfo2) == std::vector<int> ({ 3 }), "only the crossover routing of LFO 2 is left");
    expect (p.undo() && ! p.canUndo(), "one undo step");
    expectSameValues (valuesOf (p), beforeClear, "clear undone");

    expect (p.clearModulationsOfTarget (pan3) == 3 && p.getModulationSlotsForTarget (pan3).empty(), "clearModulationsOfTarget");
    expect (p.clearModulationsOfSource (ModSource::Lfo1) == 2 && p.getModulationSlotsForSource (ModSource::Lfo1).empty(), "clearModulationsOfSource");
    expect (p.undo() && p.undo() && ! p.canUndo(), "two undo steps");
    expectSameValues (valuesOf (p), beforeClear, "both undone");

    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
        p.removeModulation (slot);

    auto cleared = valuesOf (p);
    expectSameValues (cleared, empty, "removing every routing gives back the empty matrix");

    // live read-outs, forwarded from the engine
    p.addModulation (ModSource::Lfo1, drive1, 0.5);
    p.addModulation (ModSource::Env1, mix2, 0.5);
    AudioRun audio (p);
    audio.prepare (48000.0, 256);
    bool rangesOk = true;

    for (int block = 0; block < 200; ++block)
    {
        audio.block (256);

        for (int source = 1; source < ejder::kNumModSources; ++source)
        {
            const float value = p.getModSourceValue ((ModSource) source);
            const bool isEnvelope = source >= (int) ModSource::Env1;
            rangesOk = rangesOk && std::isfinite (value) && value <= 1.0f && value >= (isEnvelope ? 0.0f : -1.0f);
        }

        for (int t = 1; t < tgt::count; ++t)
        {
            const auto range = tgt::rangeOf (t);
            const float value = p.getModulatedValue (t);
            rangesOk = rangesOk && std::isfinite (value) && value >= (float) range.min - 1.0e-3f && value <= (float) range.max + 1.0e-3f;
        }
    }

    expect (rangesOk, "modulation read-outs stay inside their ranges");
    expect (same (p.getModSourceValue (ModSource::None), 0.0f), "the source None reads 0");
    expect (audio.allFinite, "finite output with modulation");
}

//======================================================================================
// 13. Presets
//======================================================================================
//======================================================================================
// Loudness of the factory presets (real engine): pink noise at -18 dBFS RMS in, level out.
//======================================================================================
/** Mean square after the K-weighting filter of ITU-R BS.1770 (48 kHz coefficients): the measure
    behind LUFS, without the gating (the test signal is stationary). */
struct KWeightedLevel
{
    void add (float sample) noexcept
    {
        const double x = (double) sample;
        const double y1 = 1.53512485958697 * x + s1[0];
        s1[0] = -2.69169618940638 * x + 1.69065929318241 * y1 + s1[1];
        s1[1] = 1.19839281085285 * x - 0.73248077421585 * y1;
        const double y2 = y1 + s2[0];
        s2[0] = -2.0 * y1 + 1.99004745483398 * y2 + s2[1];
        s2[1] = y1 - 0.99007225036621 * y2;
        sum += y2 * y2;
        ++count;
    }

    double s1[2] {}, s2[2] {}, sum = 0.0;
    juce::int64 count = 0;
};

struct PinkNoise
{
    explicit PinkNoise (juce::int64 seed) : random (seed) {}

    float next() noexcept // Paul Kellet's filter; RMS about 0.36 for white noise in -1 .. 1
    {
        const float w = 2.0f * random.nextFloat() - 1.0f;
        b0 = 0.99886f * b0 + w * 0.0555179f;
        b1 = 0.99332f * b1 + w * 0.0750759f;
        b2 = 0.96900f * b2 + w * 0.1538520f;
        b3 = 0.86650f * b3 + w * 0.3104856f;
        b4 = 0.55000f * b4 + w * 0.5329522f;
        b5 = -0.7616f * b5 - w * 0.0168980f;
        const float pink = b0 + b1 + b2 + b3 + b4 + b5 + b6 + w * 0.5362f;
        b6 = w * 0.115926f;
        return pink * 0.11f;
    }

    juce::Random random;
    float b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;
};

struct PresetLevel
{
    double rmsChangeDb = 0.0, loudnessChangeDb = 0.0, peakDb = -200.0, minWindowDb = 0.0;
    bool finite = true;
};

/** Runs stereo pink noise (independent channels, levelDb dBFS RMS each) through the processor as it
    is set up and compares output with input over `seconds` after one second of settling. The
    transport plays at 120 bpm, so tempo-synced modulation moves. minWindowDb is the quietest
    400 ms of the output relative to the input level: a preset that falls silent shows up there. */
PresetLevel measurePresetLevel (EjderAudioProcessor& p, double levelDb = -18.0, double seconds = 6.0)
{
    const double sampleRate = 48000.0;
    const int blockSize = 512;
    p.setRateAndBufferSizeDetails (sampleRate, blockSize);
    p.prepareToPlay (sampleRate, blockSize);

    PinkNoise left (11), right (23);
    std::vector<float> noiseL ((size_t) blockSize), noiseR ((size_t) blockSize);

    // calibrate the generator to the RMS level asked for
    double energy = 0.0;
    {
        PinkNoise probe (11);
        for (int i = 0; i < 480000; ++i)
        {
            const double v = (double) probe.next();
            energy += v * v;
        }
    }
    const float gain = (float) (std::pow (10.0, levelDb / 20.0) / std::sqrt (energy / 480000.0));

    juce::AudioBuffer<float> buffer (juce::jmax (p.getTotalNumInputChannels(), p.getTotalNumOutputChannels()), blockSize);
    juce::MidiBuffer midi;
    KWeightedLevel inK[2], outK[2];
    double inSquares = 0.0, outSquares = 0.0, windowSquares = 0.0, quietestWindow = 1.0e30;
    juce::int64 measured = 0, windowCount = 0;
    float peak = 0.0f;
    PresetLevel result;

    struct Playing final : juce::AudioPlayHead
    {
        juce::Optional<PositionInfo> getPosition() const override
        {
            PositionInfo info;
            info.setBpm (120.0);
            info.setIsPlaying (true);
            info.setTimeInSamples (samples);
            info.setPpqPosition ((double) samples / 48000.0 * 2.0);
            return info;
        }

        juce::int64 samples = 0;
    } playHead;

    p.setPlayHead (&playHead);
    const juce::int64 settle = (juce::int64) sampleRate, total = settle + (juce::int64) (seconds * sampleRate);

    for (juce::int64 done = 0; done < total; done += blockSize)
    {
        buffer.clear();

        for (int i = 0; i < blockSize; ++i)
        {
            noiseL[(size_t) i] = gain * left.next();
            noiseR[(size_t) i] = gain * right.next();
        }

        buffer.copyFrom (0, 0, noiseL.data(), blockSize);
        buffer.copyFrom (1, 0, noiseR.data(), blockSize);
        playHead.samples = done;
        p.processBlock (buffer, midi);

        if (done < settle)
            continue;

        for (int i = 0; i < blockSize; ++i)
        {
            const float in[2] = { noiseL[(size_t) i], noiseR[(size_t) i] };

            for (int ch = 0; ch < 2; ++ch)
            {
                const float out = buffer.getSample (ch, i);
                result.finite = result.finite && std::isfinite (out);
                const float safe = std::isfinite (out) ? out : 0.0f;
                inK[ch].add (in[ch]);
                outK[ch].add (safe);
                inSquares += (double) in[ch] * (double) in[ch];
                outSquares += (double) safe * (double) safe;
                windowSquares += (double) safe * (double) safe;
                peak = juce::jmax (peak, std::abs (safe));
            }

            ++measured;

            if (++windowCount == 19200) // 400 ms
            {
                quietestWindow = juce::jmin (quietestWindow, windowSquares / (2.0 * 19200.0));
                windowSquares = 0.0;
                windowCount = 0;
            }
        }
    }

    p.setPlayHead (nullptr);
    const double inMean = inSquares / (2.0 * (double) measured);
    result.rmsChangeDb = 10.0 * std::log10 (juce::jmax (1.0e-30, outSquares) / juce::jmax (1.0e-30, inSquares));
    result.loudnessChangeDb = 10.0 * std::log10 (juce::jmax (1.0e-30, outK[0].sum + outK[1].sum) / juce::jmax (1.0e-30, inK[0].sum + inK[1].sum));
    result.peakDb = 20.0 * std::log10 (juce::jmax (1.0e-10f, peak));
    result.minWindowDb = 10.0 * std::log10 (juce::jmax (1.0e-30, quietestWindow) / juce::jmax (1.0e-30, inMean));
    return result;
}

void testFactoryPresets()
{
    EjderAudioProcessor p;
    auto& presets = p.getPresetManager();
    presets.setUserPresetDirectory (juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("ejder_check_no_such_folder"));

    expect (presets.getNumFactoryPresets() == 18, "18 factory presets, found " + juce::String (presets.getNumFactoryPresets()));
    expect (presets.getNumPresets() == presets.getNumFactoryPresets(), "no user presets in an empty folder");
    expectText (presets.getCurrentPresetName(), "Init", "a fresh instance is at Init");
    expect (! presets.isModified() && presets.getCurrentPresetIndex() == -1 && presets.getActiveSlot() == 0, "Init: unmodified, slot A");

    std::set<juce::String> names, stylesUsed, categories;
    std::set<int> bandCounts;
    bool syncedLfoOnDrive = false, syncedLfoOnMix = false, syncedLfoOnCrossover = false, envelopeOnDrive = false, linearPhase = false;

    setPlain (p, idx::bypass, 1.0f); // must survive every preset
    p.getUiState().setProperty (UiIDs::selectedBand, 2, nullptr);
    forgetHistory (p);
    AudioRun audio (p);
    audio.prepare (48000.0, 256);

    for (int i = 0; i < presets.getNumFactoryPresets(); ++i)
    {
        const auto info = presets.getPreset (i);
        const auto context = "factory preset \"" + info.name + "\"";

        expect (info.isFactory && info.name.isNotEmpty() && info.category.isNotEmpty() && info.description.isNotEmpty() && info.author.isNotEmpty(),
                context + " has a name, category, author and description");
        expect (names.insert (info.name).second, context + " has a unique name");
        expect (info.name.containsOnly (" abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-'"), context + " has a plain English name");
        categories.insert (info.category);

        const auto problems = presets.getPresetProblems (i);
        expect (problems.isEmpty(), context + " is well-formed: " + problems.joinIntoString ("; "));

        const auto previous = valuesOf (p);
        const auto previousName = presets.getCurrentPresetName();
        expect (presets.loadPreset (i), context + " loads");
        expectText (presets.getCurrentPresetName(), info.name, "current preset name");
        expect (presets.getCurrentPresetIndex() == i && presets.isCurrentPresetFactory() && ! presets.isModified(), context + " is current and unmodified");
        expect (allValuesLegal (p), context + " leaves legal values");
        expect (same (getPlain (p, idx::bypass), 1.0f), context + " does not touch bypass");

        // structure and levels
        const auto e = p.getEngineParams();
        const int numBands = e.global.numBands;
        bandCounts.insert (numBands);
        expect (numBands >= 1 && numBands <= 5, context + " uses one to five bands");
        expect (crossoversAreLegal (p), context + " has ascending, well separated crossovers");
        expect (std::abs (e.global.outputGainDb) <= 6.0 && std::abs (e.global.inputGainDb) <= 6.0, context + " keeps the global gains moderate");
        linearPhase = linearPhase || e.global.crossoverMode == ejder::CrossoverMode::LinearPhase;

        bool anythingDriven = false;
        for (int b = 0; b < numBands; ++b)
        {
            const auto& band = e.bands[(size_t) b];
            expect (band.levelDb <= 3.0 && band.levelDb >= -12.0, context + " band " + juce::String (b + 1) + " level is moderate");
            expect (! band.solo, context + " has no soloed band");
            anythingDriven = anythingDriven || (band.drive > 0.0 && ! band.mute && band.enabled);

            if (band.drive > 0.0)
                stylesUsed.insert (ejder::styleInfo (band.style).name);
        }

        expect (anythingDriven, context + " actually distorts something");

        // inactive bands are left at their defaults (nothing hidden)
        for (int b = numBands; b < ejder::kMaxBands; ++b)
            expect (bandIsAtEngineDefaults (e, b), context + " leaves unused band " + juce::String (b + 1) + " at its defaults");

        for (const auto& slot : e.mod.slots)
        {
            if (! slot.isActive())
                continue;

            const bool isLfo = slot.source >= ejder::ModSource::Lfo1 && slot.source <= ejder::ModSource::Lfo4;
            const bool synced = isLfo && e.mod.lfos[(size_t) ((int) slot.source - 1)].tempoSync;
            const bool isBandTarget = tgt::isBand (slot.target);

            syncedLfoOnDrive = syncedLfoOnDrive || (synced && isBandTarget && tgt::bandTargetOf (slot.target) == ejder::BandTarget::Drive);
            syncedLfoOnMix = syncedLfoOnMix || (synced && ((isBandTarget && tgt::bandTargetOf (slot.target) == ejder::BandTarget::Mix) || slot.target == tgt::globalMix));
            syncedLfoOnCrossover = syncedLfoOnCrossover || (synced && tgt::isCrossover (slot.target));
            envelopeOnDrive = envelopeOnDrive || (! isLfo && isBandTarget && tgt::bandTargetOf (slot.target) == ejder::BandTarget::Drive && slot.depth > 0.0);
        }

        // it runs
        setPlain (p, idx::bypass, 0.0f);
        audio.resetStatistics();
        audio.run (24000, 256);
        expect (audio.allFinite, context + " produces finite output");

        if (engineIsStub())
            expect (audio.gainDb() <= 6.01 && audio.gainDb() >= -6.01, context + ": stub gain " + juce::String (audio.gainDb(), 2) + " dB");

        setPlain (p, idx::bypass, 1.0f);
        forgetHistory (p);
        expect (presets.loadPreset (i == 0 ? 1 : 0) && presets.loadPreset (i), context + " loads again after another preset");

        // loading is one undo transaction
        expectText (p.getUndoManager().getUndoDescription(), "Load Preset", context + ": undo name");
        expect (p.undo() && presets.getCurrentPresetIndex() == (i == 0 ? 1 : 0) && ! presets.isModified(), context + ": undo returns to the preset before, name included");
        expect (p.redo() && presets.getCurrentPresetIndex() == i && ! presets.isModified(), context + ": redo returns to it");
        juce::ignoreUnused (previous, previousName);
    }

    // Levels with the real engine: a preset must not jump in loudness against the dry signal at the
    // reference level, and none may fall silent (stereo pink noise at -18 dBFS RMS, 4 s each).
    if (! engineIsStub())
    {
        setPlain (p, idx::bypass, 0.0f);

        for (int i = 0; i < presets.getNumFactoryPresets(); ++i)
        {
            presets.loadPreset (i);
            pump (0.01);
            const auto level = measurePresetLevel (p, -18.0, 4.0);
            const auto context = "factory preset \"" + presets.getPreset (i).name + "\"";
            expect (level.finite, context + " stays finite with pink noise");
            expect (std::abs (level.loudnessChangeDb) <= 3.0 && std::abs (level.rmsChangeDb) <= 3.0,
                    context + " changes the level by " + juce::String (level.rmsChangeDb, 2) + " dB RMS / " + juce::String (level.loudnessChangeDb, 2)
                        + " dB K-weighted (allowed: 3 dB)");
            expect (level.minWindowDb > -9.0, context + " never drops out (quietest 400 ms: " + juce::String (level.minWindowDb, 1) + " dB)");
            expect (level.peakDb < 0.0, context + " does not clip the reference signal (peak " + juce::String (level.peakDb, 1) + " dBFS)");
        }

        setPlain (p, idx::bypass, 1.0f);
        audio.prepare (48000.0, 256);
        forgetHistory (p);
    }

    expect ((int) p.getUiState().getProperty (UiIDs::selectedBand) == 2, "presets do not touch the editor's ui state");
    expect (bandCounts == std::set<int> ({ 1, 2, 3, 4, 5 }), "the factory bank uses one to five bands");
    expect (stylesUsed.size() >= 18, "the factory bank uses a range of styles (" + juce::String ((int) stylesUsed.size()) + " of 25)");
    expect (categories.size() >= 6, "the factory bank covers a range of uses (" + juce::String ((int) categories.size()) + " categories)");
    expect (syncedLfoOnDrive && syncedLfoOnMix && syncedLfoOnCrossover, "tempo-synced LFOs on drive, mix and a crossover are present");
    expect (envelopeOnDrive, "an envelope follower opening the drive is present");
    expect (linearPhase, "a linear-phase preset is present");
    expect (presets.getCategories().size() == (int) categories.size(), "getCategories()");

    // Init, next, previous
    expect (presets.loadInit(), "loadInit");
    expectText (presets.getCurrentPresetName(), "Init", "name after Init");
    auto expected = params::defaultValues();
    expected[(size_t) idx::bypass] = 1.0f;
    expectSameValues (valuesOf (p), expected, "Init resets every parameter except bypass");
    expect (! presets.isModified() && presets.getCurrentPresetIndex() == -1, "Init is unmodified and not in the list");
    expectText (p.getUndoManager().getUndoDescription(), "Initialise", "undo name of Init");

    expect (presets.loadNext() && presets.getCurrentPresetIndex() == 0, "next from Init is the first preset");
    expect (presets.loadNext() && presets.getCurrentPresetIndex() == 1, "next");
    expect (presets.loadPrevious() && presets.loadPrevious() && presets.getCurrentPresetIndex() == 17, "previous wraps around to the last");
    expect (presets.loadNext() && presets.getCurrentPresetIndex() == 0, "next wraps around to the first");
    presets.loadInit();
    expect (presets.loadPrevious() && presets.getCurrentPresetIndex() == 17, "previous from Init is the last preset");
    expect (! presets.loadPreset (-1) && ! presets.loadPreset (18) && presets.getPreset (99).name.isEmpty(), "invalid indices are refused");
    expect (presets.findPreset (presets.getPreset (5).name, true) == 5 && presets.findPreset ("No Such Preset", true) == -1, "findPreset");
    expect (! presets.deleteUserPreset (3) && ! presets.renameUserPreset (3, "Mine"), "factory presets cannot be deleted or renamed");

    // the modified flag
    presets.loadPreset (4);
    const float drive = getPlain (p, idx::band (0, BandField::drive));
    setPlain (p, idx::band (0, BandField::drive), drive + 5.0f);
    expect (presets.isModified(), "changing a parameter marks the preset as modified");
    setPlain (p, idx::band (0, BandField::drive), drive);
    expect (! presets.isModified(), "changing it back clears the mark");
    setPlain (p, idx::bypass, 0.0f);
    expect (! presets.isModified(), "bypass does not count");

    // the change message
    struct Counter final : public juce::ChangeListener
    {
        void changeListenerCallback (juce::ChangeBroadcaster*) override { ++count; }
        int count = 0;
    } counter;

    pumpPastHousekeeping();
    presets.addChangeListener (&counter);
    setPlain (p, idx::inputGain, 2.0f);
    pumpPastHousekeeping();
    expect (counter.count >= 1 && presets.isModified(), "a change message is sent when the modified flag flips");
    counter.count = 0;
    presets.loadPreset (7);
    pump (0.05);
    expect (counter.count >= 1, "a change message is sent when a preset is loaded");
    presets.removeChangeListener (&counter);
    expect (! presets.getUserPresetDirectory().exists(), "nothing was written anywhere");
}

void testFormerPresetFolder()
{
    const auto root = juce::File::getSpecialLocation (juce::File::tempDirectory)
                          .getChildFile ("ejder_former_presets_" + juce::String::toHexString (juce::Random::getSystemRandom().nextInt64()));
    const auto former = root.getChildFile ("Old/Ejder"), current = root.getChildFile ("New/Ejder");

    expect (! PresetManager::adoptFormerPresets (former, current) && ! root.exists(), "no old presets: nothing is created");
    expect (former.createDirectory().wasOk() && former.getChildFile ("Mine.txt").replaceWithText ("a"), "old preset");
    expect (PresetManager::adoptFormerPresets (former, current), "the old presets are copied");
    expect (current.getChildFile ("Mine.txt").loadFileAsString() == "a" && former.getChildFile ("Mine.txt").existsAsFile(), "the copy is complete and the old folder stays");
    expect (current.getParentDirectory().getNumberOfChildFiles (juce::File::findFilesAndDirectories) == 1, "no leftovers");
    former.getChildFile ("Late.txt").replaceWithText ("b");
    expect (! PresetManager::adoptFormerPresets (former, current) && ! current.getChildFile ("Late.txt").exists(), "an existing folder is never touched");
    expect (PresetManager::getFormerUserPresetDirectory() != PresetManager::getDefaultUserPresetDirectory(), "the folders differ");
    root.deleteRecursively();
}

void testUserPresets()
{
    const auto folder = juce::File::getSpecialLocation (juce::File::tempDirectory)
                            .getChildFile ("ejder_processor_check_" + juce::String::toHexString (juce::Random::getSystemRandom().nextInt64()))
                            .getChildFile ("Presets").getChildFile ("Ejder");
    juce::Random random (88);

    {
        EjderAudioProcessor p;
        auto& presets = p.getPresetManager();

       #if JUCE_MAC
        const juce::String expectedFolder = "/Library/Audio/Presets/Asynced Labs/Ejder";
       #else
        const juce::String expectedFolder = "/Asynced Labs/Ejder/Presets";
       #endif
        expect (PresetManager::getDefaultUserPresetDirectory().getFullPathName().replaceCharacter ('\\', '/').endsWith (expectedFolder), "default user preset folder");
        expect (presets.getUserPresetDirectory() == PresetManager::getDefaultUserPresetDirectory(), "a new manager points at the default folder");

        presets.setUserPresetDirectory (folder);
        presets.setDeletedPresetsGoToTrash (false);
        const int numFactory = presets.getNumFactoryPresets();

        expect (presets.getNumPresets() == numFactory, "an absent folder means no user presets");
        presets.rescanUserPresets();
        presets.loadPreset (0);
        expect (! folder.exists(), "listing and loading never create the folder");

        // save
        randomiseAll (p, random);
        setPlain (p, idx::bypass, 1.0f);
        p.getUiState().setProperty (UiIDs::editorWidth, 1444, nullptr);
        const auto saved = valuesOf (p);
        forgetHistory (p);

        expect (presets.saveUserPreset ("My Sound", "Keys", "A test."), "saveUserPreset");
        const auto file = folder.getChildFile ("My Sound.ejderpreset");
        expect (folder.isDirectory() && file.existsAsFile(), "the folder is created by the first save and holds the file");
        expect (presets.getNumPresets() == numFactory + 1 && presets.getCurrentPresetIndex() == numFactory, "the preset is listed after the factory presets and is current");
        expectText (presets.getCurrentPresetName(), "My Sound", "current name after saving");
        expect (! presets.isCurrentPresetFactory() && ! presets.isModified(), "a saved preset is a user preset and unmodified");
        expect (! p.canUndo(), "saving is not an undo step");
        expect (presets.userPresetExists ("My Sound") && ! presets.userPresetExists ("Other"), "userPresetExists");

        const auto info = presets.getPreset (numFactory);
        expect (info.name == "My Sound" && info.category == "Keys" && info.description == "A test." && ! info.isFactory && info.file == file, "preset info");

        // (random settings rarely make a sensible band layout, but every single value must read back cleanly)
        for (const auto& problem : presets.getPresetProblems (numFactory))
            expect (! problem.contains ("cannot read") && ! problem.contains ("outside") && ! problem.contains ("unknown"), "a saved preset reads back: " + problem);

        // what is in the file: every parameter except bypass, nothing of the ui tree
        const auto text = file.loadFileAsString();
        const auto xml = juce::parseXML (text);
        expect (xml != nullptr && xml->hasTagName ("EjderPreset") && xml->getIntAttribute ("version") == 1, "the file is an EjderPreset");
        expect (xml != nullptr && xml->getChildByName ("Parameters") != nullptr
                && xml->getChildByName ("Parameters")->getNumChildElements() == idx::count - 1, "it stores every parameter but one");
        expect (! text.contains ("\"bypass\"") && ! text.contains ("editorWidth") && ! text.contains ("<ui"), "no bypass, no ui state");

        // load it back over something else
        presets.loadInit();
        setPlain (p, idx::bypass, 0.0f);
        expect (presets.loadPreset (numFactory), "the user preset loads");
        auto expected = saved;
        expected[(size_t) idx::bypass] = 0.0f;
        expectSameValues (valuesOf (p), expected, "a user preset restores every parameter except bypass");
        expect ((int) p.getUiState().getProperty (UiIDs::editorWidth) == 1444, "and leaves the ui state alone");
        expect (! presets.isModified(), "freshly loaded: unmodified");
        expect (p.undo() && presets.getCurrentPresetName() == "Init", "loading a user preset is one undo step");
        p.redo();

        // overwrite under the same name
        setPlain (p, idx::inputGain, getPlain (p, idx::inputGain) > 0.0f ? -7.0f : 7.0f);
        expect (presets.isModified(), "modified before saving again");
        expect (presets.saveUserPreset (" My Sound  "), "saving under the same name (untrimmed)");
        expect (presets.getNumPresets() == numFactory + 1 && ! presets.isModified(), "overwrites instead of adding");
        expectText (presets.getPreset (numFactory).category, "User", "a preset without a category is filed under User");

        // names: made legal, or refused
        expect (! presets.saveUserPreset ("") && ! presets.saveUserPreset ("   ") && ! presets.saveUserPreset ("///") && ! presets.saveUserPreset ("..."), "empty names are refused");
        expectText (PresetManager::makeLegalName ("  a/b:c*d?  "), "abcd", "illegal characters are removed");
        expectText (PresetManager::makeLegalName ("../../etc/passwd"), "etcpasswd", "no path can be smuggled into a name");
        expect (PresetManager::makeLegalName (juce::String::repeatedString ("x", 500)).length() <= 80, "names are limited in length");
        expect (presets.saveUserPreset ("../Escape"), "a name with path characters is saved under its legal form");
        expect (folder.getChildFile ("..Escape.ejderpreset").existsAsFile() || folder.getChildFile ("Escape.ejderpreset").existsAsFile(), "inside the preset folder");
        expect (! folder.getParentDirectory().getChildFile ("Escape.ejderpreset").exists(), "and nowhere else");

        expect (presets.saveUserPreset ("Alpha") && presets.saveUserPreset ("beta 2") && presets.saveUserPreset ("Beta 10"), "more presets");
        juce::StringArray userNames;
        for (int i = numFactory; i < presets.getNumPresets(); ++i)
            userNames.add (presets.getPreset (i).name);
        expect (userNames.size() == 5 && userNames.indexOf ("Alpha") < userNames.indexOf ("beta 2") && userNames.indexOf ("beta 2") < userNames.indexOf ("Beta 10"),
                "user presets are sorted naturally: " + userNames.joinIntoString (", "));

        // next / previous run through factory and user presets
        presets.loadPreset (numFactory - 1);
        expect (presets.loadNext() && presets.getCurrentPresetIndex() == numFactory && ! presets.isCurrentPresetFactory(), "next steps from the factory bank into the user presets");
        presets.loadPreset (presets.getNumPresets() - 1);
        expect (presets.loadNext() && presets.getCurrentPresetIndex() == 0, "and wraps around at the end");
        expect (presets.loadPrevious() && presets.getCurrentPresetIndex() == presets.getNumPresets() - 1, "previous wraps the other way");

        // rename
        const int alpha = presets.findPreset ("Alpha", false);
        presets.loadPreset (alpha);
        expect (presets.renameUserPreset (alpha, "Omega"), "renameUserPreset");
        expect (folder.getChildFile ("Omega.ejderpreset").existsAsFile() && ! folder.getChildFile ("Alpha.ejderpreset").exists(), "the file is renamed");
        expectText (presets.getCurrentPresetName(), "Omega", "the current preset follows its new name");
        expect (presets.findPreset ("Omega", false) >= numFactory && presets.findPreset ("Alpha", false) == -1 && ! presets.isModified(), "the list is updated");
        const int omega = presets.findPreset ("Omega", false);
        expect (! presets.renameUserPreset (omega, "My Sound") && ! presets.renameUserPreset (omega, "") && ! presets.renameUserPreset (omega, "Omega")
                && ! presets.renameUserPreset (999, "X"), "renaming to a taken, empty or unchanged name is refused");
        expect (folder.getChildFile ("Omega.ejderpreset").existsAsFile() && folder.getChildFile ("My Sound.ejderpreset").existsAsFile(), "refused renames change nothing");

        // files that appear or break outside the plugin
        folder.getChildFile ("Broken.ejderpreset").replaceWithText ("<EjderPreset version=\"1\"><Parameters><PARAM id=");
        folder.getChildFile ("Foreign.ejderpreset").replaceWithText ("<SomethingElse/>");
        folder.getChildFile ("notes.txt").replaceWithText ("not a preset");
        folder.getChildFile ("Annotated.ejderpreset").replaceWithText ("<EjderPreset version=\"1\">a note<Parameters>stray text"
                                                                       "<PARAM id=\"band1_drive\" value=\"12\">more</PARAM></Parameters></EjderPreset>");
        folder.getChildFile ("Sparse.ejderpreset").replaceWithText ("<EjderPreset version=\"7\" category=\"Odd\"><Parameters>"
                                                                    "<PARAM id=\"band1_style\" value=\"Fuzz\"/><PARAM id=\"band1_drive\" value=\"250\"/>"
                                                                    "<PARAM id=\"from_the_future\" value=\"1\"/><PARAM id=\"num_bands\" value=\"two\"/>"
                                                                    "</Parameters><Extra/></EjderPreset>");
        const int countBefore = presets.getNumPresets();
        presets.rescanUserPresets();
        expect (presets.getNumPresets() == countBefore + 2, "only well-formed preset files are listed");
        expect (presets.loadPreset (presets.findPreset ("Annotated", false)) && same (getPlain (p, idx::band (0, BandField::drive)), 12.0f),
                "text between the elements of a hand-edited preset is ignored");
        const int sparse = presets.findPreset ("Sparse", false);
        expect (sparse >= 0 && presets.getPreset (sparse).category == "Odd", "a hand-written preset is found");
        expect (presets.getPresetProblems (sparse).size() == 3, "its problems are reported: " + presets.getPresetProblems (sparse).joinIntoString ("; "));
        expect (presets.loadPreset (sparse), "and it loads anyway");
        expected = params::defaultValues();
        expected[(size_t) idx::bypass] = getPlain (p, idx::bypass);
        expected[(size_t) idx::band (0, BandField::style)] = (float) (int) ejder::Style::Fuzz;
        expected[(size_t) idx::band (0, BandField::drive)] = 100.0f;
        expectSameValues (valuesOf (p), expected, "what it does not mention is at its default, what is out of range is clamped");

        // a preset file from anywhere
        const auto elsewhere = folder.getParentDirectory().getChildFile ("Dropped In.ejderpreset");
        expect (folder.getChildFile ("My Sound.ejderpreset").copyFileTo (elsewhere) && presets.loadPresetFile (elsewhere), "loadPresetFile");
        expectText (presets.getCurrentPresetName(), "Dropped In", "it is named after its file");
        expect (presets.getCurrentPresetIndex() == -1 && ! presets.isModified(), "it is not in the list, and unmodified");
        expect (! presets.loadPresetFile (folder.getChildFile ("Broken.ejderpreset")) && ! presets.loadPresetFile (folder.getChildFile ("nothing.ejderpreset"))
                && ! presets.loadPresetFile (folder.getChildFile ("notes.txt")), "broken, missing and foreign files are refused");
        expectText (presets.getCurrentPresetName(), "Dropped In", "a refused file changes nothing");

        // delete
        const int mySound = presets.findPreset ("My Sound", false);
        presets.loadPreset (mySound);
        const int countBeforeDelete = presets.getNumPresets();
        expect (presets.deleteUserPreset (mySound), "deleteUserPreset");
        expect (! folder.getChildFile ("My Sound.ejderpreset").exists() && presets.getNumPresets() == countBeforeDelete - 1, "the file and the list entry are gone");
        expect (presets.getCurrentPresetName() == "My Sound" && presets.getCurrentPresetIndex() == -1, "the sound stays; its preset is no longer in the list");
        expect (presets.loadNext() && presets.getCurrentPresetIndex() == 0, "next from an unlisted preset starts at the top");
        expect (! presets.deleteUserPreset (999) && ! presets.deleteUserPreset (-1), "invalid indices are refused");

        // the preset name is part of the session
        presets.loadPreset (presets.findPreset ("Omega", false));
        setPlain (p, idx::outputGain, getPlain (p, idx::outputGain) > 0.0f ? -1.0f : 1.0f);
        const auto session = stateOf (p);

        EjderAudioProcessor q;
        q.getPresetManager().setUserPresetDirectory (folder);
        restoreState (q, session);
        expectText (q.getPresetManager().getCurrentPresetName(), "Omega", "the preset name is restored with the session");
        expect (q.getPresetManager().isModified() && ! q.getPresetManager().isCurrentPresetFactory(), "and so is the fact that it was modified");
        q.getPresetManager().loadPreset (q.getPresetManager().getCurrentPresetIndex());
        expect (! q.getPresetManager().isModified(), "reloading it clears the mark");
    }

    expect (folder.getParentDirectory().getParentDirectory().deleteRecursively(), "temporary folder removed");
}

void testCompareAB()
{
    juce::Random random (5);
    EjderAudioProcessor p;
    auto& presets = p.getPresetManager();
    presets.setUserPresetDirectory (juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("ejder_check_no_such_folder"));

    presets.loadPreset (3);
    setPlain (p, idx::bypass, 1.0f);
    forgetHistory (p);
    const auto a = valuesOf (p);
    const auto nameA = presets.getCurrentPresetName();

    // a fresh instance has identical slots: the first switch changes nothing but the slot
    expect (presets.getActiveSlot() == 0, "starts on A");
    presets.switchSlot();
    expect (presets.getActiveSlot() == 1, "switched to B");
    expectSameValues (valuesOf (p), a, "B starts as a copy of A");
    expectText (presets.getCurrentPresetName(), nameA, "with the same preset name");
    expectText (p.getUndoManager().getUndoDescription(), "Switch A/B", "undo name");

    // make B different
    presets.loadPreset (9);
    randomiseAll (p, random);
    setPlain (p, idx::bypass, 0.0f);
    const auto b = valuesOf (p);
    const auto nameB = presets.getCurrentPresetName();
    expect (presets.isModified(), "B is a modified preset");

    presets.switchSlot();
    auto expectedA = a;
    expectedA[(size_t) idx::bypass] = 0.0f; // bypass is not part of a slot
    expect (presets.getActiveSlot() == 0, "back on A");
    expectSameValues (valuesOf (p), expectedA, "A is recalled exactly");
    expect (presets.getCurrentPresetName() == nameA && ! presets.isModified(), "with its preset name and unmodified state");

    presets.setActiveSlot (1);
    expectSameValues (valuesOf (p), b, "B is recalled exactly");
    expect (presets.getCurrentPresetName() == nameB && presets.isModified(), "with its preset name and modified state");
    presets.setActiveSlot (1);
    presets.setActiveSlot (7);
    expect (presets.getActiveSlot() == 1, "setActiveSlot to the active slot does nothing");

    // a switch is one undo step, slot indicator included
    expect (p.undo() && presets.getActiveSlot() == 0 && presets.getCurrentPresetName() == nameA, "undo of a switch");
    expectSameValues (valuesOf (p), expectedA, "parameters after undo");
    expect (p.redo() && presets.getActiveSlot() == 1, "redo of a switch");
    expectSameValues (valuesOf (p), b, "parameters after redo");

    // copy B to A
    presets.copyActiveSlotToOther();
    expectText (p.getUndoManager().getUndoDescription(), "Copy B to A", "undo name of a copy");
    expectSameValues (valuesOf (p), b, "copying does not change what is live");
    presets.switchSlot();
    expectSameValues (valuesOf (p), b, "A is now a copy of B");
    expect (presets.getCurrentPresetName() == nameB && presets.isModified() && presets.getActiveSlot() == 0, "name and modified state were copied too");
    expect (p.undo() && p.undo(), "undo the switch and the copy");
    presets.switchSlot();
    expectSameValues (valuesOf (p), expectedA, "after undoing the copy, A is A again");
    setPlain (p, idx::inputGain, getPlain (p, idx::inputGain) > 0.0f ? -4.0f : 4.0f); // so that A and B differ
    presets.copyActiveSlotToOther();
    expectText (p.getUndoManager().getUndoDescription(), "Copy A to B", "undo name of the opposite copy");
    const auto undoNameAfterCopy = p.getUndoManager().getUndoDescription();
    presets.copyActiveSlotToOther();
    expect (p.getUndoManager().getUndoDescription() == undoNameAfterCopy && ! p.canRedo(), "copying identical slots is not an undo step");

    // both slots travel with the session
    presets.switchSlot(); // B
    presets.loadPreset (12);
    presets.switchSlot(); // A
    presets.loadPreset (15);
    const auto liveA = valuesOf (p);
    presets.switchSlot();
    const auto liveB = valuesOf (p);
    const auto session = stateOf (p);

    EjderAudioProcessor q;
    restoreState (q, session);
    auto& restored = q.getPresetManager();
    expect (restored.getActiveSlot() == 1, "the active slot is restored");
    expectSameValues (valuesOf (q), liveB, "the live slot is restored");
    restored.switchSlot();
    expectSameValues (valuesOf (q), liveA, "the stored slot is restored");
    expectText (restored.getCurrentPresetName(), presets.getPreset (15).name, "with its preset name");
    expect (! restored.isModified(), "and its reference");
    expect (stateOf (q) != session, "the switch is part of the state");
    restored.switchSlot();
    expect (stateOf (q) == session, "switching back gives the original session, byte for byte");
}

//======================================================================================
// 14. Real-time safety of the audio callback
//======================================================================================
void testRealtimeSafety()
{
    // does the probe see what it should?
    if (EJDER_CHECK_RT_PROBE)
    {
        static void* volatile escape = nullptr;
        juce::CriticalSection lock;
        rtprobe::resetCounts();
        rtprobe::watchThisThread (true);
        escape = std::malloc (64);
        std::free (escape);
        escape = new int[4];
        delete[] static_cast<int*> (escape);
        {
            const juce::ScopedLock sl (lock);
        }
        rtprobe::watchThisThread (false);
        expect (rtprobe::heapOperations.load() == 4 && rtprobe::mutexLocks.load() == 1,
                "the probe counts heap operations and locks (" + juce::String (rtprobe::heapOperations.load()) + ", " + juce::String (rtprobe::mutexLocks.load()) + ")");
    }

    EjderAudioProcessor p;
    p.getPresetManager().setUserPresetDirectory (juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("ejder_check_no_such_folder"));
    p.getPresetManager().loadPreset (15); // a preset with bands, feedback and modulation
    p.setAnalyzerActive (true);
    TestPlayHead playHead;
    playHead.playing = playHead.hasBpm = playHead.hasPpq = true;
    p.setPlayHead (&playHead);

    using Set = juce::AudioChannelSet;
    expect (p.setBusesLayout (makeLayout (Set::stereo(), Set::stereo(), Set::stereo())), "stereo with side-chain");
    p.setRateAndBufferSizeDetails (48000.0, 256);
    p.prepareToPlay (48000.0, 256);

    std::atomic<bool> stop { false };
    std::atomic<int> blocksDone { 0 };
    int heapInProcess = 0, locksInProcess = 0, heapInCallback = 0;
    juce::Random random (17);

    // The "audio thread": only this thread is watched, and only while it is inside the callbacks.
    std::thread audioThread ([&]
    {
        juce::AudioBuffer<float> buffer (4, 512);
        juce::MidiBuffer midi;
        juce::Random noise (3);
        int n = 0;

        while (! stop.load())
        {
            const int numSamples = 1 + (n * 37) % 512;
            buffer.setSize (4, numSamples, false, false, true);

            for (int ch = 0; ch < 4; ++ch)
                for (int i = 0; i < numSamples; ++i)
                    buffer.setSample (ch, i, noise.nextFloat() * 0.5f - 0.25f);

            playHead.ppq += 0.01;

            rtprobe::resetCounts();
            rtprobe::watchThisThread (true);

            if (n % 5 == 4)
                p.processBlockBypassed (buffer, midi);
            else
                p.processBlock (buffer, midi);

            rtprobe::watchThisThread (false);
            heapInProcess += rtprobe::heapOperations.load();
            locksInProcess += rtprobe::mutexLocks.load();

            // What a plugin wrapper does with host automation: it changes parameters on the audio
            // thread, and the processor's parameter callback runs right there. Latency-relevant
            // parameters included. JUCE itself takes a (never contended) listener lock for this;
            // the processor must add neither a lock of its own nor an allocation.
            if (n % 3 == 0)
            {
                rtprobe::resetCounts();
                rtprobe::watchThisThread (true);
                parameter (p, idx::quality).setValueNotifyingHost ((float) (n % 4) / 3.0f);
                parameter (p, idx::crossoverMode).setValueNotifyingHost ((float) ((n / 3) % 2));
                parameter (p, idx::band (0, BandField::drive)).setValueNotifyingHost ((float) (n % 100) / 100.0f);
                rtprobe::watchThisThread (false);
                heapInCallback += rtprobe::heapOperations.load();
            }

            ++n;
            blocksDone.store (n);
        }
    });

    // Meanwhile the message thread edits, loads presets, undoes, and a host thread saves and restores.
    const auto saved = stateOf (p);
    std::thread hostThread ([&]
    {
        juce::Random r (9);

        while (! stop.load())
        {
            juce::MemoryBlock block;
            p.getStateInformation (block);

            if (r.nextInt (4) == 0)
                restoreState (p, saved);

            parameter (p, r.nextInt (idx::count)).setValueNotifyingHost (r.nextFloat());
            juce::Thread::sleep (1);
        }
    });

    const auto start = juce::Time::getMillisecondCounter();
    int edits = 0;

    while (juce::Time::getMillisecondCounter() - start < 1500 || blocksDone.load() < 600)
    {
        switch (edits % 8)
        {
            case 0: p.splitBand (random.nextInt (p.getNumBands()), 40.0 * std::pow (400.0, random.nextDouble())); break;
            case 1: p.addModulation ((ejder::ModSource) (1 + random.nextInt (6)), 1 + random.nextInt (tgt::count - 1), random.nextDouble() * 2.0 - 1.0); break;
            case 2: p.getPresetManager().loadPreset (random.nextInt (18)); break;
            case 3: p.undo(); break;
            case 4: p.removeCrossover (random.nextInt (5)); break;
            case 5: p.swapBands (random.nextInt (6), random.nextInt (6)); break;
            case 6: p.redo(); break;
            case 7: p.getPresetManager().switchSlot(); break;
            default: break;
        }

        ++edits;
        pump (0.002);
    }

    stop.store (true);
    audioThread.join();
    hostThread.join();
    pumpPastHousekeeping();

    if (EJDER_CHECK_RT_PROBE)
    {
        expect (heapInProcess == 0, "processBlock (processor and engine) made " + juce::String (heapInProcess) + " heap operations in " + juce::String (blocksDone.load()) + " blocks");
        expect (locksInProcess == 0, "processBlock (processor and engine) took " + juce::String (locksInProcess) + " locks");
        expect (heapInCallback == 0, "parameter changes on the audio thread made " + juce::String (heapInCallback) + " heap operations");
    }
    else
    {
        note ("the scenario ran, but in this build heap operations and locks cannot be counted");
    }

    expect (blocksDone.load() >= 600 && edits > 100, "the test ran: " + juce::String (blocksDone.load()) + " blocks, " + juce::String (edits) + " edits");
    expect (allValuesLegal (p), "parameters are legal afterwards");
    expect (p.getLatencySamples() == ejder::Engine::latencyFor ((ejder::CrossoverMode) p.getParameterBank().getIndex (idx::crossoverMode),
                                                                (ejder::Quality) p.getParameterBank().getIndex (idx::quality), 48000.0),
            "the latency changed on the audio thread was reported by the message thread");
    p.setPlayHead (nullptr);
}

//======================================================================================
// 15. Threads: audio, message and host threads all at once (the test to run under ThreadSanitizer)
//======================================================================================
void testThreadStress()
{
    EjderAudioProcessor p;
    auto& presets = p.getPresetManager();
    presets.setUserPresetDirectory (juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("ejder_check_no_such_folder"));
    juce::Random random (1234);

    // two different sessions for the host threads to throw at the plugin
    presets.loadPreset (10);
    p.getUiState().setProperty (UiIDs::selectedBand, 1, nullptr);
    const auto sessionA = stateOf (p);
    presets.loadPreset (17);
    presets.switchSlot();
    presets.loadPreset (1);
    p.getUiState().setProperty (UiIDs::selectedBand, 3, nullptr);
    const auto sessionB = stateOf (p);

    AudioRun audio (p);
    audio.prepare (48000.0, 128);

    std::atomic<bool> stop { false };
    std::atomic<int> numBlocks { 0 }, numStates { 0 }, numBadStates { 0 };
    std::atomic<bool> audioFinite { true };

    // Only the stub engine reports its parameters back exactly, which lets the audio thread verify
    // that it never sees a band swap half done.
    const bool checkAtomicity = engineIsStub();
    std::atomic<int> numTornSnapshots { 0 };
    std::atomic<bool> swapping { false };

    std::thread audioThread ([&]
    {
        juce::AudioBuffer<float> buffer (2, 128);
        juce::MidiBuffer midi;
        juce::Random noise (2);

        while (! stop.load())
        {
            for (int ch = 0; ch < 2; ++ch)
                for (int i = 0; i < 128; ++i)
                    buffer.setSample (ch, i, noise.nextFloat() * 0.4f - 0.2f);

            p.processBlock (buffer, midi);

            for (int ch = 0; ch < 2; ++ch)
                for (int i = 0; i < 128; ++i)
                    if (! std::isfinite (buffer.getSample (ch, i)))
                        audioFinite.store (false);

            if (checkAtomicity && swapping.load())
            {
                // bands 0 and 1 hold (drive 10 %, level -10 dB) and (drive 90 %, level +10 dB) in some order
                const float drive0 = p.getModulatedValue (tgt::band (0, ejder::BandTarget::Drive));
                const float level0 = p.getModulatedValue (tgt::band (0, ejder::BandTarget::Level));
                const float drive1 = p.getModulatedValue (tgt::band (1, ejder::BandTarget::Drive));
                const float level1 = p.getModulatedValue (tgt::band (1, ejder::BandTarget::Level));
                const bool lowFirst = same (drive0, 0.1f) && same (level0, -10.0f) && same (drive1, 0.9f) && same (level1, 10.0f);
                const bool highFirst = same (drive0, 0.9f) && same (level0, 10.0f) && same (drive1, 0.1f) && same (level1, -10.0f);

                if (! lowFirst && ! highFirst)
                    ++numTornSnapshots;
            }

            ++numBlocks;
        }
    });

    const auto runHostThread = [&]
    {
        while (! stop.load())
        {
            juce::MemoryBlock block;
            p.getStateInformation (block);
            ++numStates;

            const auto xml = juce::AudioProcessor::getXmlFromBinary (block.getData(), (int) block.getSize());
            if (xml == nullptr || ! xml->hasTagName ("EjderState") || xml->getChildByName ("Parameters") == nullptr
                || xml->getChildByName ("Parameters")->getNumChildElements() != idx::count || xml->getChildByName ("ui") == nullptr)
                ++numBadStates;

            // (the engine's own getters are left out: the stub engine is not written for concurrent readers)
            juce::ignoreUnused (p.getTailLengthSeconds(), p.getInputLevelDb (0), p.getOutputPeakHoldDb (1), p.getHostTransport(),
                                p.getCurrentSampleRate(), p.getNumOutputFaults());
        }
    };

    //---- phase 1: band swaps against the audio thread --------------------------------------
    restoreState (p, sessionA);
    pump (0.05);
    presets.loadInit();
    p.splitBand (0, 1000.0);
    setPlain (p, idx::band (0, BandField::drive), 10.0f);
    setPlain (p, idx::band (0, BandField::level), -10.0f);
    setPlain (p, idx::band (1, BandField::drive), 90.0f);
    setPlain (p, idx::band (1, BandField::level), 10.0f);
    juce::Thread::sleep (30);
    swapping.store (true);
    juce::Thread::sleep (10);

    for (int n = 0; n < 4000; ++n)
        p.swapBands (0, 1);

    juce::Thread::sleep (10);
    swapping.store (false);
    const int blocksInPhase1 = numBlocks.load();

    //---- phase 2: everything at once --------------------------------------------------------
    std::thread hostThread1 (runHostThread), hostThread2 (runHostThread);

    std::thread restoringThread ([&]
    {
        juce::Random r (5);

        while (! stop.load())
        {
            restoreState (p, r.nextBool() ? sessionA : sessionB);
            juce::Thread::sleep (3);

            for (int n = 0; n < 20; ++n)
                parameter (p, r.nextInt (idx::count)).setValueNotifyingHost (r.nextFloat());
        }
    });

    const auto start = juce::Time::getMillisecondCounter();
    int edits = 0;

    while (juce::Time::getMillisecondCounter() - start < 2000)
    {
        switch (random.nextInt (14))
        {
            case 0:  p.splitBand (random.nextInt (p.getNumBands()), 40.0 * std::pow (400.0, random.nextDouble())); break;
            case 1:  p.removeCrossover (random.nextInt (5)); break;
            case 2:  p.setCrossoverFrequency (random.nextInt (5), 30.0 * std::pow (600.0, random.nextDouble())); break;
            case 3:  p.addModulation ((ejder::ModSource) (1 + random.nextInt (6)), 1 + random.nextInt (tgt::count - 1), random.nextDouble() * 2.0 - 1.0); break;
            case 4:  p.removeModulation (random.nextInt (16)); break;
            case 5:  presets.loadPreset (random.nextInt (presets.getNumPresets())); break;
            case 6:  p.undo(); break;
            case 7:  p.redo(); break;
            case 8:  presets.switchSlot(); break;
            case 9:  presets.copyActiveSlotToOther(); break;
            case 10: p.swapBands (random.nextInt (6), random.nextInt (6)); break;
            case 11: p.getUiState().setProperty (UiIDs::selectedBand, random.nextInt (6), nullptr); break;
            case 12: restoreState (p, stateOf (p)); break;
            case 13: juce::ignoreUnused (presets.isModified(), presets.getCurrentPresetName(), p.getEngineParams(), p.getLatencyMs()); break;
            default: break;
        }

        ++edits;
        pump (0.001);
    }

    stop.store (true);
    audioThread.join();
    hostThread1.join();
    hostThread2.join();
    restoringThread.join();
    pumpPastHousekeeping();

    expect (audioFinite.load(), "the audio output stayed finite");
    expect (numBadStates.load() == 0, juce::String (numBadStates.load()) + " of " + juce::String (numStates.load()) + " states read by host threads were malformed");
    expect (allValuesLegal (p), "every parameter is legal afterwards");
    expect (numBlocks.load() > 500 && numStates.load() > 100 && edits > 200,
            "the test ran: " + juce::String (numBlocks.load()) + " blocks, " + juce::String (numStates.load()) + " states, " + juce::String (edits) + " edits");

    if (checkAtomicity)
        expect (numTornSnapshots.load() == 0 && blocksInPhase1 > 50,
                "the audio thread never saw a half-applied edit (" + juce::String (numTornSnapshots.load()) + " torn in " + juce::String (blocksInPhase1) + " blocks)");
    else
        note ("real engine: the half-applied-edit check needs the stub and was skipped");

    // and the plugin is still in working order
    restoreState (p, sessionB);
    pump (0.05);
    expect (stateOf (p) == sessionB, "a session restores exactly after the stress");
    audio.resetStatistics();
    audio.run (4096, 128);
    expect (audio.allFinite, "audio still runs");
}

//======================================================================================
// 16. The rest of the AudioProcessor contract
//======================================================================================
void testProcessorBasics()
{
    EjderAudioProcessor p;
    expectText (p.getName(), "Ejder", "plugin name");
    expect (! p.acceptsMidi() && ! p.producesMidi() && ! p.isMidiEffect(), "an effect without MIDI");
    expect (p.hasEditor(), "has an editor");
    expect (! p.supportsDoublePrecisionProcessing(), "single precision");

    expect (p.getNumPrograms() == 1 && p.getCurrentProgram() == 0, "one program");
    p.setCurrentProgram (5);
    p.changeProgramName (0, "x");
    expect (p.getCurrentProgram() == 0 && p.getProgramName (0).isNotEmpty(), "the program API is inert");

    expect (&p.getUndoManager() == p.getValueTreeState().undoManager, "one UndoManager");
    expect (p.getUiState().isValid() && p.getUiState().hasType (UiIDs::tree) && p.getUiState() == p.getUiState(), "the ui tree handle is stable");
    expect (p.getNumBands() == 1 && same (p.getCrossoverFrequency (0), 120.0) && same (p.getCrossoverFrequency (9), 0.0), "band structure getters");
    expect (! p.isAnalyzerActive(), "the analyzer taps are off until the editor asks");
    p.setAnalyzerActive (true);
    expect (p.isAnalyzerActive() && p.getNumOutputFaults() == 0, "analyzer switch, no output faults");

    AudioRun audio (p);
    audio.prepare (44100.0, 512);
    audio.run (4096, 512);
    expect (audio.allFinite, "runs with the analyzer taps enabled");
    expect (p.getBandMeters (0).inputDb <= 24.0f && p.getBandMeters (7).heat >= 0.0f, "band meters can be read for any index");
    expectNear (p.getLatencyMs(), 1000.0 * p.getLatencySamples() / 44100.0, 1.0e-9, "latency in milliseconds");
}

//======================================================================================
// --measure: what the processor layer costs (it says nothing about the engine)
//======================================================================================
/** The first descendant of a component that has the given type (and passes the test). */
template <typename Type>
Type* findDescendant (juce::Component& root, const std::function<bool (Type&)>& accept = nullptr)
{
    for (auto* child : root.getChildren())
    {
        if (auto* typed = dynamic_cast<Type*> (child); typed != nullptr && (accept == nullptr || accept (*typed)))
            return typed;

        if (auto* found = findDescendant<Type> (*child, accept))
            return found;
    }

    return nullptr;
}

template <typename Function>
double microsecondsPerCall (int numCalls, Function&& function)
{
    const auto start = juce::Time::getHighResolutionTicks();

    for (int i = 0; i < numCalls; ++i)
        function (i);

    return 1.0e6 * juce::Time::highResolutionTicksToSeconds (juce::Time::getHighResolutionTicks() - start) / numCalls;
}

void printMeasurements()
{
    const auto line = [] (const juce::String& what, const juce::String& value)
    {
        std::cout << "  " << what.paddedRight (' ', 58) << value << "\n";
    };

    std::cout << "\nMeasurements (" << (engineIsStub() ? "stub engine" : "real engine") << ", this machine, one thread)\n";

    EjderAudioProcessor p;
    auto& presets = p.getPresetManager();
    presets.setUserPresetDirectory (juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("ejder_check_no_such_folder"));

    line ("host parameters", juce::String (p.getParameters().size()));
    line ("sizeof (ejder::EngineParams)", juce::String ((int) sizeof (ejder::EngineParams)) + " bytes");

    //---- audio thread --------------------------------------------------------------------
    volatile double sink = 0.0;
    line ("engine snapshot from 185 atomics", juce::String (juce::roundToInt (microsecondsPerCall (200000, [&] (int) { sink = sink + p.getEngineParams().global.mix; }) * 1000.0)) + " ns");

    presets.loadPreset (17); // five bands, feedback, modulation
    juce::MidiBuffer midi;

    for (const int blockSize : { 64, 512 })
    {
        p.setRateAndBufferSizeDetails (48000.0, blockSize);
        p.prepareToPlay (48000.0, blockSize);
        juce::AudioBuffer<float> buffer (2, blockSize);
        juce::Random noise (1);

        for (int ch = 0; ch < 2; ++ch)
            for (int i = 0; i < blockSize; ++i)
                buffer.setSample (ch, i, noise.nextFloat() * 0.2f - 0.1f);

        const double micros = microsecondsPerCall (100000, [&] (int) { p.processBlock (buffer, midi); });
        line ("processBlock, stereo, " + juce::String (blockSize) + " samples at 48 kHz",
              juce::String (micros, 2) + " us  = " + juce::String (100.0 * micros / (1.0e6 * blockSize / 48000.0), 3) + " % of real time");
    }

    //---- state ---------------------------------------------------------------------------
    {
        EjderAudioProcessor fresh;
        line ("state size, fresh instance", juce::String ((int) stateOf (fresh).getSize()) + " bytes");
    }

    presets.loadInit();
    presets.loadPreset (17);
    presets.switchSlot();
    presets.loadPreset (14);
    const auto state = stateOf (p);
    line ("state size, preset loaded in both A/B slots", juce::String ((int) state.getSize()) + " bytes");
    line ("getStateInformation", juce::String (juce::roundToInt (microsecondsPerCall (300, [&] (int) { juce::MemoryBlock block; p.getStateInformation (block); }))) + " us");
    line ("setStateInformation (message thread, complete)", juce::String (juce::roundToInt (microsecondsPerCall (300, [&] (int) { restoreState (p, state); }))) + " us");

    //---- edits ---------------------------------------------------------------------------
    line ("load a factory preset (184 parameters, undoable)", juce::String (juce::roundToInt (microsecondsPerCall (200, [&] (int i) { presets.loadPreset (i % 18); }))) + " us");
    line ("undo / redo of a preset load", juce::String (juce::roundToInt (microsecondsPerCall (200, [&] (int i) { if (i % 2 == 0) p.undo(); else p.redo(); }))) + " us");
    presets.loadInit();
    line ("split a band + remove the crossover again", juce::String (juce::roundToInt (microsecondsPerCall (200, [&] (int) { p.splitBand (0, 1000.0); p.removeCrossover (0); }))) + " us");
    line ("add + remove a modulation routing", juce::String (juce::roundToInt (microsecondsPerCall (200, [&] (int) { p.removeModulation (p.addModulation (ejder::ModSource::Lfo1, tgt::globalMix, 0.5)); }))) + " us");
    line ("switch A/B", juce::String (juce::roundToInt (microsecondsPerCall (200, [&] (int) { presets.switchSlot(); }))) + " us");
    line ("file pending parameter changes in the undo history", juce::String (microsecondsPerCall (2000, [&] (int) { juce::ignoreUnused (p.getValueTreeState().copyState()); }), 1) + " us");
    line ("PresetManager::isModified()", juce::String (juce::roundToInt (microsecondsPerCall (20000, [&] (int) { sink = sink + (presets.isModified() ? 1.0 : 0.0); }) * 1000.0)) + " ns");

    {
        // The editor, painted whole by JUCE's software renderer (a host window paints through
        // CoreGraphics and only what changed: this is an upper bound for one frame).
        EjderAudioProcessor q;
        setPlain (q, idx::numBands, 6.0f);
        q.getUiState().setProperty (UiIDs::modDockOpen, true, nullptr);
        std::unique_ptr<juce::AudioProcessorEditor> editor (q.createEditorAndMakeActive());
        editor->setSize (1180, 740);
        pump (0.1);

        for (const float scale : { 1.0f, 2.0f })
            line ("editor: whole repaint, 6 bands + dock, " + juce::String ((int) scale) + "x",
                  juce::String (microsecondsPerCall (20, [&] (int) { sink = sink + editor->createComponentSnapshot (editor->getLocalBounds(), false, scale).getWidth(); }) / 1000.0, 2) + " ms");

        if (auto* display = findDescendant<ui::Display> (*editor))
            line ("editor: the display alone, 2x",
                  juce::String (microsecondsPerCall (40, [&] (int) { sink = sink + display->createComponentSnapshot (display->getLocalBounds(), false, 2.0f).getWidth(); }) / 1000.0, 2) + " ms");

        destroyEditor (q, editor);
    }

    std::cout << std::endl;
}

void printPresetLevels (double levelDb)
{
    EjderAudioProcessor p;
    auto& presets = p.getPresetManager();
    presets.setUserPresetDirectory (juce::File::getSpecialLocation (juce::File::tempDirectory).getChildFile ("ejder_check_no_such_folder"));
    std::cout << "factory presets, stereo pink noise at " << levelDb << " dBFS RMS, 48 kHz, 6 s, transport playing at 120 bpm\n"
              << "preset                    RMS change   loudness change   peak dBFS   quietest 400 ms\n";

    for (int i = -1; i < presets.getNumFactoryPresets(); ++i)
    {
        if (i < 0)
            presets.loadInit();
        else
            presets.loadPreset (i);

        pump (0.02);
        const auto level = measurePresetLevel (p, levelDb);
        const auto name = i < 0 ? juce::String ("Init") : presets.getPreset (i).name;
        std::cout << name.paddedRight (' ', 26) << juce::String (level.rmsChangeDb, 2).paddedLeft (' ', 8) << " dB"
                  << juce::String (level.loudnessChangeDb, 2).paddedLeft (' ', 13) << " dB" << juce::String (level.peakDb, 1).paddedLeft (' ', 11)
                  << juce::String (level.minWindowDb, 1).paddedLeft (' ', 15) << " dB" << (level.finite ? "" : "   NOT FINITE") << "\n";
    }

    std::cout << std::endl;
}

//======================================================================================
// The editor: view state, gestures and teardown (what a scripted snapshot run cannot show)
//======================================================================================
juce::MouseEvent mouseEventFor (juce::Component& c, juce::Point<float> position, juce::Point<float> downPosition, int clicks, bool dragged)
{
    const auto now = juce::Time::getCurrentTime();
    return juce::MouseEvent (juce::Desktop::getInstance().getMainMouseSource(), position, juce::ModifierKeys::leftButtonModifier,
                             juce::MouseInputSource::defaultPressure, juce::MouseInputSource::defaultOrientation,
                             juce::MouseInputSource::defaultRotation, juce::MouseInputSource::defaultTiltX,
                             juce::MouseInputSource::defaultTiltY, &c, &c, now, downPosition, now, clicks, dragged);
}

struct GestureCounter final : juce::AudioProcessorListener
{
    void audioProcessorParameterChanged (juce::AudioProcessor*, int, float) override {}
    void audioProcessorChanged (juce::AudioProcessor*, const ChangeDetails&) override {}
    void audioProcessorParameterChangeGestureBegin (juce::AudioProcessor*, int) override { ++open; ++begun; }
    void audioProcessorParameterChangeGestureEnd (juce::AudioProcessor*, int) override { --open; }

    int open = 0, begun = 0;
};

void testEditor()
{
    const auto dockShows = [] (juce::AudioProcessorEditor* editor, bool open, bool matrix)
    {
        if (editor == nullptr)
            return false;

        auto* dock = findDescendant<ui::ModDock> (*editor);
        auto* row = findDescendant<ui::SlotRow> (*editor);
        auto* tile = findDescendant<ui::SourceTile> (*editor);
        return dock != nullptr && row != nullptr && tile != nullptr
               && dock->getHeight() == (open ? ui::ModDock::barHeight + ui::ModDock::contentHeight : ui::ModDock::barHeight)
               && row->isVisible() == (open && matrix) && tile->isVisible() == (open && ! matrix);
    };

    {
        // which panels are open travels with the ui tree: new editor, reloaded session, restore under an open editor
        EjderAudioProcessor p;
        std::unique_ptr<juce::AudioProcessorEditor> editor (p.createEditorAndMakeActive());
        expect (dockShows (editor.get(), false, false), "a fresh editor has the dock closed");

        auto* toggle = editor != nullptr ? findDescendant<ui::Button> (*editor, [] (ui::Button& b) { return dynamic_cast<ui::ModDock*> (b.getParentComponent()) != nullptr; })
                                         : nullptr;
        expect (toggle != nullptr, "the dock has its buttons");

        if (toggle != nullptr)
        {
            const juce::Point<float> at (5.0f, 5.0f);
            toggle->mouseDown (mouseEventFor (*toggle, at, at, 1, false));
            toggle->mouseUp (mouseEventFor (*toggle, at, at, 1, false));
            expect (pumpUntil ([&] { return dockShows (editor.get(), true, false); }), "the dock's button opens it on the source view");
        }

        p.getUiState().setProperty (UiIDs::modMatrixOpen, true, nullptr);
        expect (pumpUntil ([&] { return dockShows (editor.get(), true, true); }), "the matrix flag switches the view");
        destroyEditor (p, editor);

        editor.reset (p.createEditorAndMakeActive());
        expect (dockShows (editor.get(), true, true), "a reopened editor comes back with the dock open on the matrix");
        destroyEditor (p, editor);

        const auto saved = stateOf (p);
        EjderAudioProcessor q;
        restoreState (q, saved);
        pumpPastHousekeeping();
        editor.reset (q.createEditorAndMakeActive());
        expect (dockShows (editor.get(), true, true), "... and so does the editor of a reloaded session");
        destroyEditor (q, editor);

        EjderAudioProcessor r;
        editor.reset (r.createEditorAndMakeActive());
        expect (dockShows (editor.get(), false, false), "(another fresh editor)");
        restoreState (r, saved);
        expect (pumpUntil ([&] { return dockShows (editor.get(), true, true); }), "an open editor follows a session that is restored under it");
        destroyEditor (r, editor);
    }

    {
        // the matrix: add a routing into a free slot, then change its source and its target
        EjderAudioProcessor p;
        p.getUiState().setProperty (UiIDs::modDockOpen, true, nullptr);
        p.getUiState().setProperty (UiIDs::modMatrixOpen, true, nullptr);
        std::unique_ptr<juce::AudioProcessorEditor> editor (p.createEditorAndMakeActive());
        auto* row = editor != nullptr ? findDescendant<ui::SlotRow> (*editor) : nullptr; // slot 1
        auto* menu = editor != nullptr ? findDescendant<ui::MenuOverlay> (*editor) : nullptr;
        expect (row != nullptr && menu != nullptr && row->getWidth() > 150, "matrix rows are laid out");

        if (row != nullptr && menu != nullptr)
        {
            const auto click = [row] (float x)
            {
                const juce::Point<float> at (x, (float) row->getHeight() * 0.5f);
                row->mouseDown (mouseEventFor (*row, at, at, 1, false));
                row->mouseUp (mouseEventFor (*row, at, at, 1, false));
            };
            const auto choose = [menu] (int itemNumber) // the n-th choosable entry, by keyboard
            {
                for (int i = 0; i < itemNumber; ++i)
                    menu->keyPressed (juce::KeyPress (juce::KeyPress::downKey));

                menu->keyPressed (juce::KeyPress (juce::KeyPress::returnKey));
            };

            click (60.0f);
            expect (menu->isVisible(), "a free slot opens the source menu");
            choose (1); // LFO 1
            expect (menu->isVisible(), "... which leads to the target menu");
            choose (4); // Mix, Input Gain, Output Gain, Band 1 Drive
            pump (0.05);
            auto slot = p.getModulationSlot (0);
            expect (! menu->isVisible() && slot.source == ejder::ModSource::Lfo1 && slot.target == ejder::target::band (0, ejder::BandTarget::Drive),
                    "the new routing is in the slot that was clicked");
            expectNear (slot.depth, 0.25, 1.0e-6, "with the default depth");

            click (40.0f); // the source cell
            choose (2);    // LFO 2
            pump (0.05);
            expect (p.getModulationSlot (0).source == ejder::ModSource::Lfo2, "the source cell changes the source");

            click (100.0f); // the target cell
            choose (1);     // Mix
            pump (0.05);
            slot = p.getModulationSlot (0);
            expect (slot.target == ejder::target::globalMix && slot.source == ejder::ModSource::Lfo2, "the target cell changes the target");
            expectNear (slot.depth, 0.25, 1.0e-6, "the depth is kept");

            expect (p.undo() && p.undo() && p.undo(), "three undo steps");
            pump (0.05);
            slot = p.getModulationSlot (0);
            expect (slot.source == ejder::ModSource::None && slot.target == ejder::target::none, "... take the routing away again");
        }

        destroyEditor (p, editor);
    }

    {
        // gestures stay balanced whatever happens to the control in the middle of a drag
        EjderAudioProcessor p;
        GestureCounter gestures;
        p.addListener (&gestures);
        setPlain (p, idx::numBands, 3.0f);
        setPlain (p, idx::band (0, BandField::drive), 70.0f);
        std::unique_ptr<juce::AudioProcessorEditor> editor (p.createEditorAndMakeActive());
        pump (0.1);

        const auto driveKnob = [&editor] (int band)
        {
            return findDescendant<ui::Knob> (*editor, [band] (ui::Knob& k) { return k.getParameterIndex() == idx::band (band, BandField::drive); });
        };

        const juce::Point<float> at (12.0f, 12.0f), moved (12.0f, 2.0f);
        auto* knob = driveKnob (0);
        expect (knob != nullptr && driveKnob (2) != nullptr, "one drive knob per band");

        if (knob != nullptr)
        {
            // double-click = default; the hand never holds perfectly still on the second press
            knob->mouseDown (mouseEventFor (*knob, at, at, 1, false));
            knob->mouseUp (mouseEventFor (*knob, at, at, 1, false));
            knob->mouseDown (mouseEventFor (*knob, at, at, 2, false));
            knob->mouseDoubleClick (mouseEventFor (*knob, at, at, 2, false));
            knob->mouseDrag (mouseEventFor (*knob, moved, at, 2, true));
            knob->mouseUp (mouseEventFor (*knob, moved, at, 2, true));
            expectNear (getPlain (p, idx::band (0, BandField::drive)), 0.0, 1.0e-6,
                        "a double-click resets the knob and a wobble on the second press does not undo that");
            expect (gestures.open == 0, "no gesture is left open by a double-click");

            // a normal drag
            const int begunBefore = gestures.begun;
            knob->mouseDown (mouseEventFor (*knob, at, at, 1, false));
            knob->mouseDrag (mouseEventFor (*knob, moved, at, 1, true));
            expect (gestures.open == 1 && gestures.begun == begunBefore + 1 && getPlain (p, idx::band (0, BandField::drive)) > 1.0f, "a drag is one gesture");
            knob->mouseUp (mouseEventFor (*knob, moved, at, 1, true));
            expect (gestures.open == 0, "... that ends with the mouse-up");
        }

        if (auto* last = driveKnob (2))
        {
            // the band under the mouse disappears (host automation of the band count)
            last->mouseDown (mouseEventFor (*last, at, at, 1, false));
            last->mouseDrag (mouseEventFor (*last, moved, at, 1, true));
            expect (gestures.open == 1, "(dragging a knob of band 3)");
            setPlain (p, idx::numBands, 2.0f);
            pump (0.15);
            expect (driveKnob (2) == nullptr && gestures.open == 0, "a strip that is removed in the middle of a drag ends the gesture");
        }

        if (auto* display = findDescendant<ui::Display> (*editor))
        {
            // crossover 1 (120 Hz): where the display draws it
            const float plotLeft = 1.0f, plotWidth = (float) display->getWidth() - 2.0f;
            const auto xOf = [=] (double hz) { return plotLeft + plotWidth * (float) (std::log (hz / 20.0) / std::log (1000.0)); };
            const float y = (float) display->getHeight() - 60.0f;
            const juce::Point<float> onLine (xOf (120.0), y), dragged (xOf (120.0) + 30.0f, y);

            display->mouseDown (mouseEventFor (*display, onLine, onLine, 1, false));
            display->mouseDrag (mouseEventFor (*display, dragged, onLine, 1, true));
            expect (gestures.open == 1 && getPlain (p, idx::crossover (0)) > 125.0f, "dragging a crossover line is a gesture on its parameter");
            display->mouseUp (mouseEventFor (*display, dragged, onLine, 1, true));
            expect (gestures.open == 0, "... that ends with the mouse-up");
            pump (0.1);

            // double-click removes a crossover; the wobble must not grab the one that takes its index
            setPlain (p, idx::numBands, 3.0f);
            p.setCrossoverFrequency (0, 120.0);
            pump (0.15);
            const float second = getPlain (p, idx::crossover (1));
            display->mouseDown (mouseEventFor (*display, onLine, onLine, 1, false));
            display->mouseUp (mouseEventFor (*display, onLine, onLine, 1, false));
            display->mouseDown (mouseEventFor (*display, onLine, onLine, 2, false));
            display->mouseDoubleClick (mouseEventFor (*display, onLine, onLine, 2, false));
            pump (0.1);
            display->mouseDrag (mouseEventFor (*display, dragged, onLine, 2, true));
            display->mouseUp (mouseEventFor (*display, dragged, onLine, 2, true));
            expect (p.getNumBands() == 2 && same (getPlain (p, idx::crossover (0)), second) && gestures.open == 0,
                    "double-click removes the crossover and leaves its neighbour where it was");

            // the editor is closed in the middle of a crossover drag
            const juce::Point<float> onSecond (xOf ((double) second), y), draggedSecond (xOf ((double) second) + 20.0f, y);
            display->mouseDown (mouseEventFor (*display, onSecond, onSecond, 1, false));
            display->mouseDrag (mouseEventFor (*display, draggedSecond, onSecond, 1, true));
            expect (gestures.open == 1, "(dragging a crossover)");
        }
        else
        {
            expect (false, "the editor has a display");
        }

        destroyEditor (p, editor);
        expect (gestures.open == 0, "closing the editor in the middle of a drag ends the gesture");

        // ... and in the middle of a knob drag, with a menu open
        editor.reset (p.createEditorAndMakeActive());
        pump (0.05);

        if (auto* k = driveKnob (0))
        {
            k->mouseDown (mouseEventFor (*k, at, at, 1, false));
            k->mouseDrag (mouseEventFor (*k, moved, at, 1, true));
        }

        if (auto* choice = findDescendant<ui::ChoiceButton> (*editor))
        {
            const juce::Point<float> inside (4.0f, 4.0f);
            choice->mouseDown (mouseEventFor (*choice, inside, inside, 1, false));
            choice->mouseUp (mouseEventFor (*choice, inside, inside, 1, false));
        }

        auto* menu = findDescendant<ui::MenuOverlay> (*editor);
        expect (gestures.open == 1 && menu != nullptr && menu->isVisible(), "(a drag in progress and a menu open)");
        destroyEditor (p, editor);
        pump (0.1);
        expect (gestures.open == 0, "closing the editor with a menu open and a knob held ends the gesture");
        p.removeListener (&gestures);
    }

    pump();
}

//======================================================================================
struct Test
{
    const char* name;
    void (*run)();
};

const Test allTests[] = {
    { "lifecycle: construct, prepare, process, destroy", testLifecycle },
    { "basics: name, MIDI, programs, accessors", testProcessorBasics },
    { "parameters: table against the specification", testParameterLayout },
    { "parameters: text conversion in both directions", testTextConversion },
    { "parameters: value grid and exact round trips", testValueGrid },
    { "snapshot: engine units for every parameter", testSnapshot },
    { "audio: sample rates, block sizes, meters, bad input", testProcessing },
    { "audio: host transport", testTransport },
    { "buses: supported and unsupported layouts", testBusLayouts },
    { "latency: follows mode, quality and sample rate", testLatency },
    { "bypass: parameter and processBlockBypassed", testBypass },
    { "state: round trip, format, other versions", testStateRoundTrip },
    { "state: from host threads", testStateFromOtherThreads },
    { "state: garbage, truncated and hostile data", testStateGarbage },
    { "undo: gestures, timer, scoped edits", testUndoRedo },
    { "structure: split band at every position", testSplitBand },
    { "structure: remove crossover at every position", testRemoveCrossover },
    { "structure: crossover frequency and drags", testCrossoverFrequency },
    { "structure: copy, reset and swap bands", testBandHelpers },
    { "modulation: routing helpers and read-outs", testModulationHelpers },
    { "presets: factory bank", testFactoryPresets },
    { "presets: from before the company was renamed", testFormerPresetFolder },
    { "presets: user presets in a temporary folder", testUserPresets },
    { "presets: A/B compare", testCompareAB },
    { "editor: view state, matrix, gestures and teardown", testEditor },
    { "realtime: no allocation or lock on the audio thread", testRealtimeSafety },
    { "threads: audio, message and host threads at once", testThreadStress },
};
} // namespace

int main (int argc, char** argv)
{
    juce::StringArray filters;
    for (int i = 1; i < argc; ++i)
        filters.add (juce::String::fromUTF8 (argv[i]));

    if (filters.contains ("--list"))
    {
        for (const auto& test : allTests)
            std::cout << test.name << "\n";
        return 0;
    }

    int numPassed = 0, numFailed = 0, numChecks = 0;

    if (filters.contains ("--presets"))
    {
        const juce::ScopedJuceInitialiser_GUI juceInitialiser;
        // "--presets" alone: the reference level of -18 dBFS; "--presets -8": any other level
        const int at = filters.indexOf ("--presets");
        printPresetLevels (at + 1 < filters.size() ? filters[at + 1].getDoubleValue() : -18.0);
        return 0;
    }

    if (filters.contains ("--measure"))
    {
        const juce::ScopedJuceInitialiser_GUI juceInitialiser;
        printMeasurements();
        return 0;
    }

    {
        const juce::ScopedJuceInitialiser_GUI juceInitialiser;

        std::cout << "ejder_processor_check - engine: " << (engineIsStub() ? "pass-through stub" : "real")
                  << ", allocation probe: " << (EJDER_CHECK_RT_PROBE ? "on" : "off (sanitizer build)") << "\n";

        for (const auto& test : allTests)
        {
            bool selected = filters.isEmpty();
            for (const auto& filter : filters)
                selected = selected || juce::String (test.name).containsIgnoreCase (filter);

            if (! selected)
                continue;

            numChecksInTest = numFailuresInTest = 0;
            failuresInTest.clear();
            noteForTest.clear();

            const auto startTime = juce::Time::getMillisecondCounterHiRes();
            test.run();
            pump (0.02);
            const auto seconds = (juce::Time::getMillisecondCounterHiRes() - startTime) / 1000.0;

            const bool passed = numFailuresInTest == 0;
            std::cout << (passed ? "PASS  " : "FAIL  ") << test.name << "  (" << numChecksInTest << " checks, " << juce::String (seconds, 2) << " s)";

            if (noteForTest.isNotEmpty())
                std::cout << "  [" << noteForTest << "]";

            std::cout << "\n";

            for (const auto& failure : failuresInTest)
                std::cout << "        - " << failure << "\n";

            if (numFailuresInTest > failuresInTest.size())
                std::cout << "        - ... and " << (numFailuresInTest - failuresInTest.size()) << " more\n";

            std::cout.flush();
            numChecks += numChecksInTest;
            (passed ? numPassed : numFailed)++;
        }

        pump (0.05);

        // JUCE creates a temporary folder named after the executable when it is asked for one: leave nothing behind
        const auto temporaryFolder = juce::File::getSpecialLocation (juce::File::tempDirectory);
        if (temporaryFolder.getNumberOfChildFiles (juce::File::findFilesAndDirectories) == 0)
            temporaryFolder.deleteFile();
    }

    std::cout << "\n" << numPassed << " tests passed, " << numFailed << " failed (" << numChecks << " checks)\n";
    return numFailed == 0 && numPassed > 0 ? 0 : 1;
}
