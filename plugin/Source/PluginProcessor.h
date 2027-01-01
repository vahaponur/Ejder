#pragma once

// The Ejder audio processor: everything between the host and the DSP engine, and everything the
// editor needs from the processor.
//
// THREADS
//   audio thread     processBlock / processBlockBypassed. Wait-free: no locks, no allocation, no
//                    strings. Reads the parameters through cached atomics (params::Bank).
//   message thread   the editor, undo / redo, band structure edits, presets, and everything that
//                    touches a juce::ValueTree (the APVTS tree, the "ui" tree).
//   host threads     hosts call get/setStateInformation, prepareToPlay and parameter setters from
//                    threads of their own. Those entry points only touch atomics and one mutex-
//                    protected snapshot; whatever must happen to a ValueTree is finished on the
//                    message thread through the juce::AsyncUpdater.
//
// The section "EDITOR-FACING API" below is the interface the editor is written against. Unless a
// function says otherwise it must be called on the message thread.

#include "LevelMeter.h"
#include "Parameters.h"

#include <ejder/Analyzer.h>
#include <ejder/Engine.h>
#include <juce_audio_processors/juce_audio_processors.h>

#include <array>
#include <atomic>
#include <memory>
#include <vector>

class PresetManager;

//======================================================================================
/** Names inside the "ui" state tree (see EjderAudioProcessor::getUiState()).

    The tree belongs to the editor: add whatever properties and children the UI needs. The names
    below are the ones the specification lists; using them keeps sessions readable. The child
    "preset" is owned by the PresetManager (current preset name, A/B slots): do not write to it. */
namespace UiIDs
{
inline const juce::Identifier tree { "ui" };

inline const juce::Identifier editorWidth { "editorWidth" };   // int, pixels (default 1180)
inline const juce::Identifier editorHeight { "editorHeight" }; // int, pixels (default 740)
inline const juce::Identifier selectedBand { "selectedBand" }; // int, 0-based
inline const juce::Identifier modDockOpen { "modDockOpen" };   // bool: modulation dock expanded
inline const juce::Identifier modMatrixOpen { "modMatrixOpen" }; // bool: matrix view of the 16 slots
inline const juce::Identifier analyzerOn { "analyzerOn" };     // bool: spectrum display enabled

inline const juce::Identifier preset { "preset" }; // child tree owned by PresetManager
} // namespace UiIDs

//======================================================================================
class EjderAudioProcessor final : public juce::AudioProcessor,
                                  private juce::AudioProcessorListener,
                                  private juce::ValueTree::Listener,
                                  private juce::AsyncUpdater,
                                  private juce::Timer
{
public:
    EjderAudioProcessor();
    ~EjderAudioProcessor() override;

    //==================================================================================
    // juce::AudioProcessor
    //==================================================================================
    void prepareToPlay (double sampleRate, int samplesPerBlock) override;
    void releaseResources() override;
    void reset() override;

    /** Mono -> mono or stereo -> stereo on the main bus, each with no, a mono or a stereo
        side-chain input. Nothing else. */
    bool isBusesLayoutSupported (const BusesLayout& layouts) const override;

    void processBlock (juce::AudioBuffer<float>&, juce::MidiBuffer&) override;

    /** Runs the engine with its bypass forced on, so the signal stays delayed by the reported
        latency and the switch is cross-faded. */
    void processBlockBypassed (juce::AudioBuffer<float>&, juce::MidiBuffer&) override;

    /** The "bypass" parameter. Hosts toggle it instead of calling processBlockBypassed(). */
    juce::AudioProcessorParameter* getBypassParameter() const override;

    bool hasEditor() const override { return true; }

    const juce::String getName() const override { return JucePlugin_Name; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    bool isMidiEffect() const override { return false; }

    /** Latency plus the longest ring-out the current settings can produce (the resonant feedback
        paths dominate). Lock-free; any thread. */
    double getTailLengthSeconds() const override;

    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram (int) override {}
    const juce::String getProgramName (int) override { return "Default"; }
    void changeProgramName (int, const juce::String&) override {}

    /** State = <EjderState version=".."> <Parameters>...</Parameters> <ui>...</ui> </EjderState>,
        wrapped with copyXmlToBinary(). Both functions may be called from any thread. Loading is
        forward compatible (unknown parameters and attributes are ignored, missing parameters take
        their defaults) and ignores anything that is not a well-formed Ejder state. */
    void getStateInformation (juce::MemoryBlock& destData) override;
    void setStateInformation (const void* data, int sizeInBytes) override;

    //==================================================================================
    // EDITOR-FACING API
    //==================================================================================

    //---- Parameters, undo, UI state ---------------------------------------------------

    /** All host parameters (IDs: ParamIDs.h, table: params::definitions()). Attach controls with
        the usual juce::ParameterAttachment / SliderAttachment classes.
        Never call replaceState() on it: state goes through get/setStateInformation. */
    juce::AudioProcessorValueTreeState& getValueTreeState() noexcept { return apvts; }

    /** Every parameter resolved by index (params::index): parameter objects and lock-free values
        without string lookups. */
    const params::Bank& getParameterBank() const noexcept { return bank; }

    /** The one UndoManager, shared with the APVTS. Parameter changes made through attachments end
        up in it automatically: call beginNewTransaction() when a gesture starts and bracket the
        gesture with the parameter's beginChangeGesture() / endChangeGesture(), as the JUCE
        attachments do (the processor files a gesture's changes under its transaction the moment
        the gesture ends). It is a ChangeBroadcaster: listen to it to enable the undo / redo
        buttons. Prefer undo() / redo() below to calling the manager's own. */
    juce::UndoManager& getUndoManager() noexcept { return undoManager; }

    /** Undo / redo one transaction. Unlike UndoManager::undo() these first move parameter changes
        the APVTS has not written into its tree yet into the history (so the most recent knob move
        is what gets undone) and apply the whole transaction to the audio thread as one step. */
    bool undo();
    bool redo();
    bool canUndo() const { return undoManager.canUndo(); }
    bool canRedo() const { return undoManager.canRedo(); }

    /** The "ui" child of the plugin state: editor size, selected band, open panels ... (UiIDs).
        Saved with the session, not with presets. Read and write it directly and listen to it with
        a juce::ValueTree::Listener. Things to know:
          - The returned handle stays valid for the processor's lifetime. Restoring a session
            replaces the tree's properties and children, not the tree: a listener on this tree
            sees the changes; handles to child trees have to be fetched again.
          - Pass a nullptr UndoManager when writing: view state is not undoable.
          - After a session has been restored every property is a string (it went through XML),
            and a session is outside data: read with var's conversions and validate, e.g.
            juce::jlimit (960, 4000, (int) ui.getProperty (UiIDs::editorWidth, 1180)).
          - Writing does not mark the host's project as changed (resizing a window should not).
            Where a change deserves it, call
            updateHostDisplay (ChangeDetails().withNonParameterStateChanged (true)). */
    juce::ValueTree getUiState() noexcept { return uiState; }

    /** Factory and user presets, the current preset name, the "modified" flag and A/B compare. */
    PresetManager& getPresetManager() noexcept { return *presetManager; }

    //---- What the engine is doing -----------------------------------------------------

    /** The current parameters converted to engine units, exactly as the audio thread hands them
        to the engine. Cheap (185 atomic loads). */
    ejder::EngineParams getEngineParams() const noexcept;

    /** Number of active bands (1 .. 6) and the frequency of an active or inactive crossover. */
    int getNumBands() const noexcept;
    double getCrossoverFrequency (int crossoverIndex) const noexcept;

    /** Engine meters of one band (input / output level, dynamics gain, heat). Lock-free. */
    ejder::Engine::BandMeters getBandMeters (int bandIndex) const noexcept { return engine.getBandMeters (bandIndex); }

    /** Plugin input (before the engine) and output (what the host receives) peak meters in dBFS:
        instant attack, ~300 ms release, floor -100. channel 0 = left, 1 = right; a mono instance
        shows the same value on both. Lock-free. */
    float getInputLevelDb (int channel) const noexcept { return inputMeter.getLevelDb (channel); }
    float getOutputLevelDb (int channel) const noexcept { return outputMeter.getLevelDb (channel); }

    /** Highest peak since resetPeakHolds(), for peak-hold / clip indicators. Lock-free; the reset
        may be called from any thread too. */
    float getInputPeakHoldDb (int channel) const noexcept { return inputMeter.getPeakHoldDb (channel); }
    float getOutputPeakHoldDb (int channel) const noexcept { return outputMeter.getPeakHoldDb (channel); }
    void resetPeakHolds() noexcept;

    /** Channels of the main bus (1 or 2) as of the last prepareToPlay(). */
    int getNumMainChannels() const noexcept { return mainChannels.load (std::memory_order_relaxed); }

    /** True if the host has enabled the side-chain input (as of the last prepareToPlay()). */
    bool hasSidechainInput() const noexcept { return sidechainChannels.load (std::memory_order_relaxed) > 0; }

    /** Latency reported to the host, for the header read-out. getLatencySamples() (AudioProcessor)
        gives samples; this gives milliseconds at the current sample rate. */
    double getLatencyMs() const noexcept;

    /** Sample rate of the last prepareToPlay() (44100 before the first one). Lock-free. */
    double getCurrentSampleRate() const noexcept { return currentSampleRate.load (std::memory_order_relaxed); }

    /** Tempo, song position (at the start of the last block) and play state as last read from the
        host on the audio thread: 120 bpm, 0, stopped when the host gives none. For LFO scopes and
        sync read-outs. Lock-free. */
    ejder::Transport getHostTransport() const noexcept;

    /** Live modulation read-outs, forwarded from the engine. Lock-free.
        getModSourceValue: LFOs -1 .. +1, envelopes 0 .. 1.
        getModulatedValue: the effective value of a modulation target (ejder::target) in ENGINE
        units, i.e. the base parameter with all modulation applied. params::fromEngineUnits
        (params::parameterIndexForTarget (target), value) converts it to the parameter's units. */
    float getModSourceValue (ejder::ModSource source) const noexcept { return engine.getModSourceValue (source); }
    float getModulatedValue (int target) const noexcept { return engine.getModulatedValue (target); }

    /** How many output blocks contained NaN / infinity and were replaced by silence (a safety net
        behind the engine; anything other than 0 is an engine bug worth reporting). */
    int getNumOutputFaults() const noexcept { return outputFaults.load (std::memory_order_relaxed); }

    //---- Editing several parameters as one step ---------------------------------------

    /** Groups parameter changes into ONE named undo transaction that the audio thread receives as
        a single step (it keeps using the previous parameter snapshot until the scope ends) and
        that the host is told about with proper begin / end gestures.

        All structure edits and modulation helpers below use it. Scopes nest: an inner scope joins
        the outer transaction, so several helpers can be combined into one undo step:

            {
                EjderAudioProcessor::ScopedEdit edit (processor, "Reset Band");
                processor.resetBand (band);
                processor.clearModulationsOfBand (band);
            }

        Keep a scope short (one function, never across a mouse drag): the audio thread does not
        see any parameter change, from anywhere, while one is open. */
    class ScopedEdit
    {
    public:
        ScopedEdit (EjderAudioProcessor&, const juce::String& undoTransactionName);
        ~ScopedEdit();

        /** Sets a parameter (params::index) to a value in plain units; the value is sanitised. */
        void set (int parameterIndex, float plainValue);

    private:
        EjderAudioProcessor& owner;
        JUCE_DECLARE_NON_COPYABLE (ScopedEdit)
    };

    //---- Band structure ---------------------------------------------------------------
    // Bands are numbered from 0 (lowest). Crossover k sits between band k and band k + 1; with n
    // bands the crossovers 0 .. n - 2 are active. Each edit is one named undo transaction.

    /** The frequencies at which the band can be split: at least ejder::kMinCrossoverRatio away from
        the crossovers around it and inside 30 Hz .. 18 kHz. Empty if there are six bands already,
        the band does not exist or it is too narrow. */
    juce::Range<double> getSplitRange (int bandIndex) const;
    bool canSplitBand (int bandIndex, double frequencyHz) const;

    /** Inserts a crossover at frequencyHz inside the band. The new upper band (bandIndex + 1) copies
        ALL settings of the band that was split, so the sound does not change; bands and crossovers
        above move up by one; modulation slots and envelope sources that pointed at a moved band or
        crossover are re-indexed and keep pointing at the same thing (routings to the band that was
        split stay on its lower half). Returns false, changing nothing, if canSplitBand() is false.
        Undo name: "Split Band". */
    bool splitBand (int bandIndex, double frequencyHz);

    /** Removes crossover crossoverIndex, merging the bands on either side of it. The lower band's
        settings are kept and the upper band's are dropped; bands and crossovers above move down by
        one; modulation slots are re-indexed, and slots that pointed at the dropped band or at the
        removed crossover are cleared (an envelope follower that listened to the dropped band
        listens to the merged one). The band slot that becomes free is reset to defaults.
        Returns false if the crossover is not active. Undo name: "Remove Crossover". */
    bool removeCrossover (int crossoverIndex);

    /** The nearest frequency crossover crossoverIndex may take: inside 30 Hz .. 18 kHz and at least
        ejder::kMinCrossoverRatio away from its active neighbours, which stay where they are
        (clamping, not pushing). */
    double constrainCrossoverFrequency (int crossoverIndex, double frequencyHz) const;

    /** Moves an active crossover to the constrained frequency in one step (typed value, reset).
        Returns false if the crossover is not active. Undo name: "Move Crossover". */
    bool setCrossoverFrequency (int crossoverIndex, double frequencyHz);

    /** Dragging a crossover line: begin (mouse down) opens one undo transaction and a host gesture,
        dragCrossover (mouse drag) moves it to the constrained frequency and returns that frequency,
        end (mouse up) closes both. One crossover at a time: beginning another drag ends the
        previous one. Without a begin, dragCrossover only reports the constrained frequency. */
    void beginCrossoverDrag (int crossoverIndex);
    double dragCrossover (int crossoverIndex, double frequencyHz);
    void endCrossoverDrag (int crossoverIndex);

    /** Copies one band's settings to another: the 13 sound parameters and "enabled"; mute and solo
        only if asked. Undo name: "Copy Band". */
    bool copyBand (int sourceBand, int destBand, bool includeMuteAndSolo = false);

    /** Resets a band's 13 sound parameters and "enabled" to their defaults; mute and solo only if
        asked. Modulation routings are left alone (see clearModulationsOfBand). Undo name: "Reset Band". */
    bool resetBand (int bandIndex, bool includeMuteAndSolo = false);

    /** Swaps ALL settings of two bands (mute and solo included). Modulation slots that target one
        of the two bands follow the settings to the other band unless told otherwise.
        Undo name: "Swap Bands". */
    bool swapBands (int bandA, int bandB, bool modulationFollows = true);

    //---- Modulation routing -----------------------------------------------------------
    // The 16 slots are host parameters (mod<n>_src / _dst / _depth); these helpers edit them as
    // undoable steps. Targets are ejder::target numbers, depths are in ENGINE units: -1 .. +1 of
    // the target's full normalised range (the parameter itself is in percent).

    /** Routes source to target with the given depth and returns the slot index. If a slot with the
        same source and target exists its depth is replaced (no duplicates); otherwise the first
        free slot (source or target "None") is used. Returns -1, changing nothing, if all 16 slots
        are in use or source / target are invalid. Undo name: "Add Modulation". */
    int addModulation (ejder::ModSource source, int target, double depth);

    /** Clears a slot (source None, target None, depth 0). Undo name: "Remove Modulation". */
    bool removeModulation (int slot);

    /** Clears every slot that points at the target / comes from the source / points at any target
        of the band. Each returns the number of slots cleared. Undo name: "Clear Modulation". */
    int clearModulationsOfTarget (int target);
    int clearModulationsOfSource (ejder::ModSource source);
    int clearModulationsOfBand (int bandIndex);

    /** Slot indices routed to a target / from a source (slots whose source or target is None are
        not listed; a depth of 0 does not matter). */
    std::vector<int> getModulationSlotsForTarget (int target) const;
    std::vector<int> getModulationSlotsForSource (ejder::ModSource source) const;

    /** The slot that routes source to target, or -1. */
    int findModulationSlot (ejder::ModSource source, int target) const;

    /** How many of the 16 slots addModulation() could still use. */
    int getNumFreeModulationSlots() const noexcept;

    /** Current contents of a slot in engine units. */
    ejder::ModSlot getModulationSlot (int slot) const noexcept;

    //---- Spectrum analyzer ---------------------------------------------------------------

    /** The audio thread feeds the two analyzer taps only while this is on. The editor switches it
        on while a spectrum display is visible. Any thread. */
    void setAnalyzerActive (bool shouldBeActive) noexcept { analyzerActive.store (shouldBeActive, std::memory_order_relaxed); }
    bool isAnalyzerActive() const noexcept { return analyzerActive.load (std::memory_order_relaxed); }

    /** Mono copies of the main-bus input (before the engine and the input gain) and of the output
        (what the host receives, bypassed or not) for the spectrum display. The editor is the one
        consumer: hand them to ejder::SpectrumAnalyzer::update() on the message thread. The FIFOs
        are allocated once, in the constructor, so they can be pulled at any time; a restart of the
        audio only clears them (the consumer sees a gap). When getCurrentSampleRate() changes,
        prepare the SpectrumAnalyzer again. */
    ejder::AnalyzerFifo& getAnalyzerInputFifo() noexcept { return analyzerInputFifo; }
    ejder::AnalyzerFifo& getAnalyzerOutputFifo() noexcept { return analyzerOutputFifo; }

private:
    //==================================================================================
    // ANALYZER HOOK POINTS (bodies in PluginProcessor.cpp)
    //
    //   analyzerPrepare      prepareToPlay(), before audio starts: clears both FIFOs
    //   analyzerInputTap     HOOK 1/2: the main-bus input, BEFORE the engine (before input gain)
    //   analyzerOutputTap    HOOK 2/2: the main-bus output, AFTER the engine (what the host gets,
    //                        bypassed or not)
    // The taps run on the audio thread and are wait-free (AnalyzerFifo::push).
    //==================================================================================
    void analyzerPrepare (double sampleRate, int numChannels);
    void analyzerInputTap (const float* const* channels, int numChannels, int numSamples) noexcept;
    void analyzerOutputTap (const float* const* channels, int numChannels, int numSamples) noexcept;

    //==================================================================================
    juce::AudioProcessorEditor* createEditor() override;

    // juce::AudioProcessorListener: the processor listens to its own parameters.
    void audioProcessorParameterChanged (juce::AudioProcessor*, int parameterIndex, float newValue) override; // any thread
    void audioProcessorChanged (juce::AudioProcessor*, const ChangeDetails&) override {}
    void audioProcessorParameterChangeGestureEnd (juce::AudioProcessor*, int parameterIndex) override;
    void handleAsyncUpdate() override;
    void timerCallback() override;
    void valueTreePropertyChanged (juce::ValueTree&, const juce::Identifier&) override;
    void valueTreeChildAdded (juce::ValueTree&, juce::ValueTree&) override;
    void valueTreeChildRemoved (juce::ValueTree&, juce::ValueTree&, int) override;

    void process (juce::AudioBuffer<float>&, bool forceBypass) noexcept;
    ejder::Transport readTransport() noexcept;

    // Parameter snapshots that never show half of a multi-parameter edit (see the .cpp).
    struct ScopedParameterWrite;
    template <typename Reader>
    bool readConsistently (Reader&&) const noexcept; // one attempt: the audio thread
    template <typename Reader>
    void readWhenQuiet (Reader&&) const noexcept;    // waits for edits to finish: every other thread

    // Message-thread housekeeping.
    bool isBusyEditing() const noexcept;
    void runMessageThreadTasks();
    void finishPendingRestore();
    void refreshUiSnapshot();
    void uiStateChanged();
    int computeLatency() const noexcept;
    void flushParametersToTree();

    bool isActiveCrossover (int crossoverIndex) const noexcept;

    //==================================================================================
    juce::UndoManager undoManager;
    juce::AudioProcessorValueTreeState apvts;
    params::Bank bank;
    std::array<juce::ValueTree, (size_t) params::index::count> parameterTrees; // the APVTS child of each parameter
    juce::ValueTree uiState;
    std::unique_ptr<PresetManager> presetManager;
    int editDepth = 0;            // message thread: nesting of ScopedEdit
    int draggedCrossover = -1;    // message thread

    ejder::Engine engine;

    // Audio thread.
    ejder::EngineParams audioParams, audioScratch;
    ejder::CrossoverMode lastMode = ejder::CrossoverMode::MinimumPhase; // what the reported latency was last checked against
    ejder::Quality lastQuality = ejder::Quality::x2;
    double lastBpm = 120.0;
    std::atomic<bool> prepared { false };

    // Written when audio is (re)started, read by the audio thread and the editor.
    std::atomic<int> mainChannels { 2 }, sidechainChannels { 0 };
    std::atomic<double> currentSampleRate { 44100.0 };

    // Audio thread -> editor.
    LevelMeter inputMeter, outputMeter;
    std::atomic<double> hostBpm { 120.0 }, hostPpq { 0.0 };
    std::atomic<bool> hostPlaying { false };
    std::atomic<int> outputFaults { 0 };
    std::atomic<bool> analyzerActive { false };
    ejder::AnalyzerFifo analyzerInputFifo, analyzerOutputFifo; // audio thread pushes, editor pulls

    // Multi-parameter writes in progress (any non-audio thread) and their generation counter.
    mutable std::atomic<int> activeWriters { 0 };
    mutable std::atomic<unsigned int> writeGeneration { 0 };

    // Work waiting for the message thread.
    std::atomic<bool> latencyDirty { false };
    std::atomic<bool> uiSnapshotDirty { false };

    // The message thread's ID, noted whenever we are certainly on it. juce::MessageManager's own
    // "is this the message thread?" takes a mutex, which the audio thread must not do.
    std::atomic<juce::Thread::ThreadID> messageThreadId { nullptr };

    // The "ui" tree as other threads may see it: an immutable copy, swapped under the lock.
    juce::CriticalSection stateLock;
    juce::ValueTree uiSnapshot;
    bool restorePending = false; // uiSnapshot holds a restored tree the message thread has not applied yet

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (EjderAudioProcessor)
};
