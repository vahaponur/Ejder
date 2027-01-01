#include "PluginProcessor.h"

#include "PluginEditor.h"
#include "PresetManager.h"

#include <cmath>
#include <optional>

namespace
{
namespace idx = params::index;
namespace tgt = ejder::target;
using params::BandField;
using params::EnvField;
using params::ModField;

//======================================================================================
// State format
//======================================================================================
constexpr int stateVersion = 1; // raise when the meaning of existing content changes; additions need no bump
const char* const stateTag = "EjderState";
const char* const versionAttribute = "version";
const char* const pluginVersionAttribute = "pluginVersion";

/** Undo history: bounded by size, but never fewer than this many steps (a preset load is ~200 actions). */
constexpr int undoUnitsToKeep = 400000;
constexpr int undoTransactionsToKeep = 60;

/** Message-thread housekeeping period. Parameter callbacks that arrive on the audio thread only set
    a flag (they must not post a message); this timer is what picks the flag up. */
constexpr int housekeepingIntervalMs = 80;

struct DecodedState
{
    params::Values values {};
    juce::ValueTree ui;
};

/** A restored "ui" tree comes from outside: refuse anything absurdly large or deep. */
bool isReasonableTree (const juce::ValueTree& tree, int depth, int& nodeBudget)
{
    if (depth > 12 || --nodeBudget < 0 || tree.getNumProperties() > 512)
        return false;

    for (const auto& child : tree)
        if (! isReasonableTree (child, depth + 1, nodeBudget))
            return false;

    return true;
}

/** Pure function of the bytes: safe on any thread, and never trusts its input. */
std::optional<DecodedState> decodeState (const void* data, int sizeInBytes)
{
    // copyXmlToBinary() writes eight bytes of header and then the XML as text. Whatever arrives
    // here must at least be text before it is treated as such.
    constexpr int headerSize = 8;

    if (data == nullptr || sizeInBytes <= headerSize
        || ! juce::CharPointer_UTF8::isValidString (static_cast<const char*> (data) + headerSize, sizeInBytes - headerSize))
        return {};

    const auto xml = juce::AudioProcessor::getXmlFromBinary (data, sizeInBytes);
    if (xml == nullptr || ! xml->hasTagName (stateTag))
        return {};

    const auto tree = params::treeFromXml (*xml);
    if (! tree.isValid())
        return {};

    DecodedState state;

    // Start from the defaults: parameters that were added after this state was written (and
    // anything unreadable) end up at their default. Unknown parameters are skipped.
    state.values = params::defaultValues();

    if (params::valuesFromTree (tree.getChildWithName (params::ids::parameters), state.values) == 0)
        return {}; // not a single parameter: this is not a state of ours

    const auto ui = tree.getChildWithName (UiIDs::tree);
    int nodeBudget = 4096;
    state.ui = (ui.isValid() && isReasonableTree (ui, 0, nodeBudget)) ? ui.createCopy() : juce::ValueTree (UiIDs::tree);
    return state;
}

//======================================================================================
// Crossover frequencies
//======================================================================================

/** Distance between neighbouring values of the crossover parameters (five significant digits). */
double crossoverGridStep (double hz) noexcept
{
    return std::pow (10.0, std::floor (std::log10 (hz)) - 4.0);
}

/** The value a crossover parameter would hold for `hz`, provided it keeps its distance to the
    neighbouring crossovers (0 = no neighbour on that side). The test is made on the stored float
    values, so the layout it accepts is exactly legal, not legal up to rounding. */
std::optional<float> legalCrossoverValue (double hz, double lowerNeighbour, double upperNeighbour) noexcept
{
    if (! std::isfinite (hz))
        return {};

    const auto isTooLow = [=] (double f)
    {
        return f < ejder::kMinCrossoverHz || (lowerNeighbour > 0.0 && f < lowerNeighbour * ejder::kMinCrossoverRatio);
    };
    const auto isTooHigh = [=] (double f)
    {
        return f > ejder::kMaxCrossoverHz || (upperNeighbour > 0.0 && f * ejder::kMinCrossoverRatio > upperNeighbour);
    };

    float value = params::sanitise (idx::crossover (0), hz);

    // Snapping to the parameter grid may have crossed a limit by less than a grid step: step back.
    for (int attempt = 0; attempt < 4; ++attempt)
    {
        const double f = (double) value;
        const bool low = isTooLow (f), high = isTooHigh (f);

        if (! low && ! high)
            return value;
        if (low && high)
            break; // the neighbours leave no room at all

        value = params::sanitise (idx::crossover (0), f + (low ? 1.0 : -1.0) * crossoverGridStep (f));
    }

    return {};
}

//======================================================================================
// Pieces of the structure edits
//======================================================================================
void copyBandFields (const params::Bank& bank, EjderAudioProcessor::ScopedEdit& edit, int sourceBand, int destBand, int numFields)
{
    for (int f = 0; f < numFields; ++f)
        edit.set (idx::band (destBand, (BandField) f), bank.get (idx::band (sourceBand, (BandField) f)));
}

void resetBandFields (EjderAudioProcessor::ScopedEdit& edit, int band, int numFields)
{
    for (int f = 0; f < numFields; ++f)
    {
        const int parameterIndex = idx::band (band, (BandField) f);
        edit.set (parameterIndex, params::definition (parameterIndex).defaultValue);
    }
}

/** "style" .. "enabled": what copyBand() and resetBand() treat as a band's settings. */
constexpr int numBandSettingFields = (int) BandField::enabled + 1;

void clearSlot (EjderAudioProcessor::ScopedEdit& edit, int slot)
{
    edit.set (idx::mod (slot, ModField::source), (float) (int) ejder::ModSource::None);
    edit.set (idx::mod (slot, ModField::target), (float) tgt::none);
    edit.set (idx::mod (slot, ModField::depth), 0.0f);
}

/** Re-points every modulation slot: `map` returns the new target, or -1 if the slot must be cleared. */
template <typename Map>
void remapSlotTargets (const params::Bank& bank, EjderAudioProcessor::ScopedEdit& edit, Map&& map)
{
    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
    {
        const int target = bank.getIndex (idx::mod (slot, ModField::target));
        if (target == tgt::none)
            continue;

        const int mapped = map (target);

        if (mapped < 0)
            clearSlot (edit, slot);
        else if (mapped != target)
            edit.set (idx::mod (slot, ModField::target), (float) mapped);
    }
}

/** Re-points the envelope followers that listen to a band: `map` takes and returns a band index. */
template <typename Map>
void remapEnvelopeSources (const params::Bank& bank, EjderAudioProcessor::ScopedEdit& edit, Map&& map)
{
    constexpr int firstBandSource = (int) ejder::EnvSource::Band1;

    for (int e = 0; e < ejder::kNumEnvelopes; ++e)
    {
        const int source = bank.getIndex (idx::env (e, EnvField::source));
        if (source < firstBandSource)
            continue;

        const int mapped = firstBandSource + map (source - firstBandSource);
        if (mapped != source)
            edit.set (idx::env (e, EnvField::source), (float) mapped);
    }
}

bool isValidSlot (int slot) noexcept { return slot >= 0 && slot < ejder::kNumModSlots; }
bool isValidBand (int band) noexcept { return band >= 0 && band < ejder::kMaxBands; }

/** Clears the slots `matches (source, target)` selects, as one transaction; opens none if there is nothing to clear. */
template <typename Predicate>
int clearSlotsWhere (EjderAudioProcessor& processor, const juce::String& transactionName, Predicate&& matches)
{
    const auto& bank = processor.getParameterBank();
    std::array<int, (size_t) ejder::kNumModSlots> found {};
    int numFound = 0;

    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
    {
        const int source = bank.getIndex (idx::mod (slot, ModField::source));
        const int target = bank.getIndex (idx::mod (slot, ModField::target));

        if ((source != (int) ejder::ModSource::None || target != tgt::none) && matches (source, target))
            found[(size_t) numFound++] = slot;
    }

    if (numFound == 0)
        return 0;

    EjderAudioProcessor::ScopedEdit edit (processor, transactionName);
    for (int i = 0; i < numFound; ++i)
        clearSlot (edit, found[(size_t) i]);

    return numFound;
}
} // namespace

//======================================================================================
// Consistent parameter snapshots
//
// A band split or a preset load changes dozens of parameters one after another. If the audio
// thread read them in the middle it would process one block with, say, the new band count and
// the old band settings: an audible glitch. A sequence lock avoids that without ever blocking the
// audio thread: writers announce themselves (activeWriters) and bump a generation counter when
// they start and when they finish; a reader accepts what it read only if no writer was active and
// the generation did not move meanwhile. The audio thread simply keeps its previous snapshot for
// the block otherwise. Several writers on different threads are fine (they are counted).
//======================================================================================
struct EjderAudioProcessor::ScopedParameterWrite
{
    explicit ScopedParameterWrite (const EjderAudioProcessor& p) noexcept : owner (p)
    {
        owner.activeWriters.fetch_add (1);
        owner.writeGeneration.fetch_add (1);
    }

    ~ScopedParameterWrite()
    {
        owner.writeGeneration.fetch_add (1);
        owner.activeWriters.fetch_sub (1);
    }

    const EjderAudioProcessor& owner;
    JUCE_DECLARE_NON_COPYABLE (ScopedParameterWrite)
};

template <typename Reader>
bool EjderAudioProcessor::readConsistently (Reader&& read) const noexcept
{
    const auto generation = writeGeneration.load();

    if (activeWriters.load() != 0)
        return false;

    read();

    return activeWriters.load() == 0 && writeGeneration.load() == generation;
}

template <typename Reader>
void EjderAudioProcessor::readWhenQuiet (Reader&& read) const noexcept
{
    // Never the audio thread. An edit takes far less than a millisecond, so a few retries always
    // succeed - unless this thread is the one editing, in which case waiting would be pointless.
    const bool ownEdit = juce::MessageManager::existsAndIsCurrentThread() && isBusyEditing();

    for (int attempt = 0; attempt < 100 && ! ownEdit; ++attempt)
    {
        if (readConsistently (read))
            return;

        juce::Thread::sleep (1);
    }

    read();
}

//======================================================================================
EjderAudioProcessor::EjderAudioProcessor()
    : AudioProcessor (BusesProperties()
                          .withInput ("Input", juce::AudioChannelSet::stereo(), true)
                          .withOutput ("Output", juce::AudioChannelSet::stereo(), true)
                          .withInput ("Sidechain", juce::AudioChannelSet::stereo(), false)), // optional: off until the host enables it
      undoManager (undoUnitsToKeep, undoTransactionsToKeep),
      apvts (*this, &undoManager, params::ids::parameters, params::createLayout()),
      bank (apvts),
      uiState (UiIDs::tree)
{
    const int analyzerCapacity = ejder::SpectrumAnalyzer::recommendedFifoCapacity (192000.0);
    analyzerInputFifo.prepare (analyzerCapacity); // see "ANALYZER HOOK POINTS"
    analyzerOutputFifo.prepare (analyzerCapacity);

    // The APVTS starts its mirror of each parameter value from the un-snapped default (a JUCE
    // legacy: "500 Hz" would read 500.00003 until the parameter is first moved). One notification
    // per parameter makes every mirror hold exactly what its parameter holds; the tree follows,
    // and the history starts empty.
    for (auto* param : getParameters())
        param->sendValueChangedMessageToListeners (param->getValue());

    flushParametersToTree();
    undoManager.clearUndoHistory();

    // The APVTS keeps one child tree per parameter. Writing a parameter through its child is what
    // makes an edit undoable, so remember where each one is.
    for (const auto& child : apvts.state)
    {
        const int parameterIndex = params::indexOf (child[params::ids::id].toString());

        if (child.hasType (params::ids::param) && parameterIndex >= 0)
            parameterTrees[(size_t) parameterIndex] = child;
    }

    bank.fillEngineParams (audioParams);
    audioScratch = audioParams;

    uiSnapshot = uiState.createCopy();
    uiState.addListener (this);

    // The processor listens to its own parameters: for the two that change the latency, and for
    // the end of gestures. (A juce::AudioProcessorListener rather than APVTS listeners: this
    // callback is a plain virtual call, also on the audio thread, whereas the listener lists of
    // the APVTS allocate the first time they are called.)
    addListener (this);
    lastMode = audioParams.global.crossoverMode;
    lastQuality = audioParams.global.quality;
    setLatencySamples (computeLatency());

    presetManager = std::make_unique<PresetManager> (*this);

    if (juce::MessageManager::existsAndIsCurrentThread())
        messageThreadId.store (juce::Thread::getCurrentThreadId(), std::memory_order_relaxed);

    startTimer (housekeepingIntervalMs);
}

EjderAudioProcessor::~EjderAudioProcessor()
{
    stopTimer();
    cancelPendingUpdate();
    removeListener (this);
    uiState.removeListener (this);
    presetManager.reset();
}

//======================================================================================
// Audio
//======================================================================================
bool EjderAudioProcessor::isBusesLayoutSupported (const BusesLayout& layouts) const
{
    const auto mono = juce::AudioChannelSet::mono();
    const auto stereo = juce::AudioChannelSet::stereo();

    if (layouts.inputBuses.size() > 2 || layouts.outputBuses.size() != 1)
        return false;

    const auto mainOut = layouts.getMainOutputChannelSet();
    if (mainOut != mono && mainOut != stereo)
        return false;

    if (layouts.getMainInputChannelSet() != mainOut)
        return false;

    const auto sidechain = layouts.getChannelSet (true, 1); // disabled if the layout has no second input bus
    return sidechain.isDisabled() || sidechain == mono || sidechain == stereo;
}

void EjderAudioProcessor::prepareToPlay (double sampleRate, int samplesPerBlock)
{
    const double rate = sampleRate > 0.0 ? sampleRate : 44100.0;
    const int numMain = juce::jlimit (1, 2, getMainBusNumOutputChannels());
    const int numSidechain = getBusCount (true) > 1 ? juce::jlimit (0, 2, getChannelCountOfBus (true, 1)) : 0;

    prepared.store (false);
    currentSampleRate.store (rate);
    mainChannels.store (numMain);
    sidechainChannels.store (numSidechain);

    readWhenQuiet ([this] { bank.fillEngineParams (audioParams); }); // the first snapshot must be a whole one
    audioScratch = audioParams;
    lastMode = audioParams.global.crossoverMode;
    lastQuality = audioParams.global.quality;

    engine.prepare (rate, juce::jmax (1, samplesPerBlock), numMain);
    engine.setParams (audioParams);
    engine.setNonRealtime (isNonRealtime());
    engine.reset(); // start from silence with the parameters above, not by gliding to them

    inputMeter.prepare (rate);
    outputMeter.prepare (rate);
    analyzerPrepare (rate, numMain);

    // The sample rate is one of the three things the latency depends on. Hosts call prepareToPlay
    // from the thread that sets up audio, and reporting the latency from here is what they expect.
    setLatencySamples (computeLatency());

    prepared.store (true);
}

void EjderAudioProcessor::releaseResources()
{
    prepared.store (false);
    inputMeter.reset();
    outputMeter.reset();
}

void EjderAudioProcessor::reset()
{
    if (prepared.load())
        engine.reset();

    inputMeter.reset();
    outputMeter.reset();
}

void EjderAudioProcessor::processBlock (juce::AudioBuffer<float>& buffer, juce::MidiBuffer&)
{
    process (buffer, false);
}

void EjderAudioProcessor::processBlockBypassed (juce::AudioBuffer<float>& buffer, juce::MidiBuffer&)
{
    process (buffer, true);
}

ejder::Transport EjderAudioProcessor::readTransport() noexcept
{
    ejder::Transport transport;
    transport.bpm = lastBpm; // a host that stops reporting the tempo most likely still has the same one
    transport.ppqPosition = 0.0;
    transport.playing = false;

    if (auto* playHead = getPlayHead())
    {
        if (const auto position = playHead->getPosition())
        {
            if (const auto bpm = position->getBpm(); bpm.hasValue() && std::isfinite (*bpm) && *bpm >= 1.0 && *bpm <= 2000.0)
                lastBpm = transport.bpm = *bpm;

            // Synced LFOs lock to the song position while the host plays. Without a position they
            // cannot lock, so the transport is reported as stopped and they free-run at the tempo.
            if (const auto ppq = position->getPpqPosition(); ppq.hasValue() && std::isfinite (*ppq))
            {
                transport.ppqPosition = *ppq;
                transport.playing = position->getIsPlaying();
            }
            else if (const auto seconds = position->getTimeInSeconds(); seconds.hasValue() && std::isfinite (*seconds))
            {
                transport.ppqPosition = *seconds * transport.bpm / 60.0; // exact for a constant tempo
                transport.playing = position->getIsPlaying();
            }
        }
    }

    hostBpm.store (transport.bpm, std::memory_order_relaxed);
    hostPpq.store (transport.ppqPosition, std::memory_order_relaxed);
    hostPlaying.store (transport.playing, std::memory_order_relaxed);
    return transport;
}

void EjderAudioProcessor::process (juce::AudioBuffer<float>& buffer, bool forceBypass) noexcept
{
    const juce::ScopedNoDenormals noDenormals;

    const int numSamples = buffer.getNumSamples();
    const int numBufferChannels = buffer.getNumChannels();

    // Output channels without a matching input channel would otherwise carry whatever was in the buffer.
    for (int ch = getTotalNumInputChannels(); ch < juce::jmin (getTotalNumOutputChannels(), numBufferChannels); ++ch)
        buffer.clear (ch, 0, numSamples);

    // The newest parameters - unless a multi-parameter edit is half way through, in which case the
    // engine keeps the previous snapshot for this block.
    if (readConsistently ([this] { bank.fillEngineParams (audioScratch); }))
        audioParams = audioScratch;

    // A second line of defence for the latency report: whatever way the two parameters changed,
    // the audio thread sees it here and leaves a note for the message thread.
    if (audioParams.global.crossoverMode != lastMode || audioParams.global.quality != lastQuality)
    {
        lastMode = audioParams.global.crossoverMode;
        lastQuality = audioParams.global.quality;
        latencyDirty.store (true, std::memory_order_release);
    }

    const auto transport = readTransport();

    const int numMain = mainChannels.load (std::memory_order_relaxed);
    if (! prepared.load (std::memory_order_relaxed) || numSamples <= 0 || numBufferChannels < numMain)
        return;

    // Main bus first, then the side-chain channels (if the host enabled that bus and delivers it).
    float* io[2] = { buffer.getWritePointer (0), buffer.getWritePointer (numMain - 1) };

    int numSidechain = sidechainChannels.load (std::memory_order_relaxed);
    if (numBufferChannels < numMain + numSidechain)
        numSidechain = 0;

    const float* sidechain[2] = { nullptr, nullptr };
    for (int ch = 0; ch < numSidechain; ++ch)
        sidechain[ch] = buffer.getReadPointer (numMain + ch);

    inputMeter.process (io, numMain, numSamples);

    //---- ANALYZER HOOK 1/2: input tap, before the engine --------------------------------
    if (analyzerActive.load (std::memory_order_relaxed))
        analyzerInputTap (io, numMain, numSamples);

    if (forceBypass)
    {
        // processBlockBypassed: the engine's own bypass keeps the latency and cross-fades
        audioScratch = audioParams;
        audioScratch.global.bypass = true;
    }

    engine.setParams (forceBypass ? audioScratch : audioParams);
    engine.setTransport (transport);
    engine.setNonRealtime (isNonRealtime());
    engine.process (io, numMain, numSamples, numSidechain > 0 ? sidechain : nullptr, numSidechain);

    // The engine promises finite output. Should that promise ever be broken, silence is the only
    // safe thing to hand to a host (the meter scan below finds NaN and infinity for free).
    if (! outputMeter.process (io, numMain, numSamples))
    {
        for (int ch = 0; ch < numMain; ++ch)
            buffer.clear (ch, 0, numSamples);

        outputFaults.fetch_add (1, std::memory_order_relaxed);
    }

    //---- ANALYZER HOOK 2/2: output tap, after the engine --------------------------------
    if (analyzerActive.load (std::memory_order_relaxed))
        analyzerOutputTap (io, numMain, numSamples);
}

//======================================================================================
// ANALYZER HOOK POINTS
//
// The FIFOs get their memory once, in the constructor (AnalyzerFifo::prepare must not run while
// the editor pulls, and hosts call prepareToPlay from threads of their own while the editor is
// open). The capacity covers half a second at 192 kHz, about 0.5 MB per FIFO; at higher rates a
// stalled editor simply loses audio earlier, which the FIFO reports as a gap.
//======================================================================================
void EjderAudioProcessor::analyzerPrepare (double sampleRate, int numChannels)
{
    juce::ignoreUnused (sampleRate, numChannels);
    analyzerInputFifo.clear(); // the stream restarts: what is queued belongs to the old one
    analyzerOutputFifo.clear();
}

void EjderAudioProcessor::analyzerInputTap (const float* const* channels, int numChannels, int numSamples) noexcept
{
    analyzerInputFifo.push (channels[0], numChannels > 1 ? channels[1] : nullptr, numSamples);
}

void EjderAudioProcessor::analyzerOutputTap (const float* const* channels, int numChannels, int numSamples) noexcept
{
    analyzerOutputFifo.push (channels[0], numChannels > 1 ? channels[1] : nullptr, numSamples);
}

//======================================================================================
juce::AudioProcessorParameter* EjderAudioProcessor::getBypassParameter() const
{
    return &bank.parameter (idx::bypass);
}

double EjderAudioProcessor::getTailLengthSeconds() const
{
    const double latencySeconds = (double) computeLatency() / currentSampleRate.load (std::memory_order_relaxed);

    // The strongest feedback any active band can reach, modulation included.
    const int numBands = getNumBands();
    std::array<double, (size_t) ejder::kMaxBands> feedback {};

    for (int b = 0; b < numBands; ++b)
        if (bank.getBool (idx::band (b, BandField::enabled)))
            feedback[(size_t) b] = (double) bank.get (idx::band (b, BandField::feedback)) / 100.0;

    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
    {
        const int target = bank.getIndex (idx::mod (slot, ModField::target));

        if (bank.getIndex (idx::mod (slot, ModField::source)) != (int) ejder::ModSource::None
            && tgt::isBand (target) && tgt::bandTargetOf (target) == ejder::BandTarget::Feedback
            && tgt::bandIndexOf (target) < numBands)
        {
            feedback[(size_t) tgt::bandIndexOf (target)] += std::abs ((double) bank.get (idx::mod (slot, ModField::depth))) / 100.0;
        }
    }

    double strongest = 0.0;
    for (const double f : feedback)
        strongest = juce::jmax (strongest, juce::jmin (1.0, f));

    // Without feedback only short things ring: the crossover filters (a 48 dB/oct split at 30 Hz
    // decays within tens of milliseconds), DC blockers and the dynamics release. A feedback path
    // rings for seconds near 100 %; at exactly 100 % it may sustain, and six seconds is where we
    // stop asking the host to keep processing silence.
    const double ringOut = 0.25 + (strongest > 0.0 ? 0.75 + 5.0 * strongest : 0.0);
    return latencySeconds + ringOut;
}

//======================================================================================
// State
//======================================================================================
void EjderAudioProcessor::getStateInformation (juce::MemoryBlock& destData)
{
    params::Values values;
    readWhenQuiet ([&] { bank.capture (values); });

    juce::XmlElement root (stateTag);
    root.setAttribute (versionAttribute, stateVersion);
    root.setAttribute (pluginVersionAttribute, EJDER_VERSION_STRING);
    root.addChildElement (params::valuesToTree (values, true).createXml().release());

    // The ui tree belongs to the message thread. Any other thread gets the snapshot instead: an
    // immutable copy that is swapped under a lock.
    std::unique_ptr<juce::XmlElement> ui;

    if (juce::MessageManager::existsAndIsCurrentThread())
    {
        finishPendingRestore();

        bool liveTreeIsCurrent = false;
        {
            const juce::ScopedLock lock (stateLock);
            liveTreeIsCurrent = ! restorePending;
        }

        if (liveTreeIsCurrent)
            ui = uiState.createXml();
    }

    if (ui == nullptr)
    {
        juce::ValueTree snapshot;
        {
            const juce::ScopedLock lock (stateLock);
            snapshot = uiSnapshot;
        }

        ui = snapshot.createXml();
    }

    if (ui != nullptr)
        root.addChildElement (ui.release());

    copyXmlToBinary (root, destData);
}

void EjderAudioProcessor::setStateInformation (const void* data, int sizeInBytes)
{
    const auto decoded = decodeState (data, sizeInBytes);
    if (! decoded)
        return; // garbage, truncated or foreign data: keep what we have

    // 1. The parameters, right here on the calling thread: a host that restores a session from a
    //    worker thread and starts rendering straight away must hear the restored sound, and the
    //    plugin wrappers only suppress their "the plugin changed a parameter" echo while this
    //    function runs. Parameters are atomics, so this is safe on any thread; the write guard
    //    makes the audio thread see either the old or the new state, never a mixture.
    {
        const ScopedParameterWrite write (*this);

        for (int i = 0; i < idx::count; ++i)
        {
            auto& parameter = bank.parameter (i);
            const float normalised = parameter.convertTo0to1 (decoded->values[(size_t) i]);

            if (! juce::exactlyEqual (parameter.getValue(), normalised))
                parameter.setValueNotifyingHost (normalised);
        }
    }

    // 2. Everything that lives in a ValueTree (the ui tree, the APVTS tree behind the undo
    //    history) belongs to the message thread. Park the restored ui tree where
    //    getStateInformation() finds it at once, and let the message thread do the rest.
    {
        const juce::ScopedLock lock (stateLock);
        uiSnapshot = decoded->ui;
        restorePending = true;
    }

    latencyDirty.store (true, std::memory_order_release);

    if (juce::MessageManager::existsAndIsCurrentThread() && ! isBusyEditing())
        runMessageThreadTasks();
    else
        triggerAsyncUpdate();
}

bool EjderAudioProcessor::isBusyEditing() const noexcept
{
    return editDepth > 0 || undoManager.isPerformingUndoRedo();
}

void EjderAudioProcessor::finishPendingRestore()
{
    if (isBusyEditing())
        return; // re-entered from a host callback in the middle of an edit: the async update will do it

    juce::ValueTree restored;
    {
        const juce::ScopedLock lock (stateLock);

        if (! restorePending)
            return;

        restorePending = false;
        restored = uiSnapshot;
    }

    // The parameters already have their restored values. Bring the APVTS tree in line with them,
    // then drop the history: undoing across a session load would mix two unrelated states.
    flushParametersToTree();
    uiState.copyPropertiesAndChildrenFrom (restored, nullptr);
    undoManager.clearUndoHistory();
}

void EjderAudioProcessor::refreshUiSnapshot()
{
    auto copy = uiState.createCopy();

    const juce::ScopedLock lock (stateLock);

    if (! restorePending) // a restored tree that is still waiting wins over the tree it replaces
        uiSnapshot = std::move (copy);
}

void EjderAudioProcessor::runMessageThreadTasks()
{
    // (only ever called on the message thread: remember which thread that is, see audioProcessorParameterChanged)
    messageThreadId.store (juce::Thread::getCurrentThreadId(), std::memory_order_relaxed);

    finishPendingRestore();

    if (latencyDirty.exchange (false, std::memory_order_acq_rel))
        setLatencySamples (computeLatency());

    if (uiSnapshotDirty.exchange (false, std::memory_order_acq_rel))
        refreshUiSnapshot();
}

void EjderAudioProcessor::handleAsyncUpdate()
{
    runMessageThreadTasks();
}

void EjderAudioProcessor::timerCallback()
{
    runMessageThreadTasks();
    presetManager->checkModifiedChanged();
}

void EjderAudioProcessor::audioProcessorParameterChanged (juce::AudioProcessor*, int parameterIndex, float)
{
    if (parameterIndex != idx::crossoverMode && parameterIndex != idx::quality)
        return;

    // "xover_mode" or "quality" changed, on whichever thread changed it - with host automation that
    // is the audio thread. setLatencySamples() must run on the message thread, and getting there
    // must not cost the audio thread anything: posting a message (which is what triggerAsyncUpdate()
    // does) takes a lock and may allocate, and even asking the MessageManager whether this is the
    // message thread takes a mutex. So: raise a flag; if this is the message thread (compared
    // against the ID we noted ourselves), schedule the update right away; otherwise the
    // housekeeping timer finds the flag a few milliseconds later.
    latencyDirty.store (true, std::memory_order_release);

    if (juce::Thread::getCurrentThreadId() == messageThreadId.load (std::memory_order_relaxed))
        triggerAsyncUpdate();
}

void EjderAudioProcessor::audioProcessorParameterChangeGestureEnd (juce::AudioProcessor*, int)
{
    // A control has just finished a gesture. Left alone, the APVTS files the gesture's changes in
    // the undo history up to half a second later - by which time the next gesture may already have
    // opened the next transaction, and two knob moves would undo as one. File them now.
    // (Gestures come from the editor, on the message thread. The thread test is the lock-free one.)
    if (juce::Thread::getCurrentThreadId() == messageThreadId.load (std::memory_order_relaxed) && ! isBusyEditing())
        flushParametersToTree();
}

void EjderAudioProcessor::uiStateChanged()
{
    uiSnapshotDirty.store (true, std::memory_order_release);
    triggerAsyncUpdate(); // coalesces any number of changes into one copy
}

void EjderAudioProcessor::valueTreePropertyChanged (juce::ValueTree&, const juce::Identifier&) { uiStateChanged(); }
void EjderAudioProcessor::valueTreeChildAdded (juce::ValueTree&, juce::ValueTree&) { uiStateChanged(); }
void EjderAudioProcessor::valueTreeChildRemoved (juce::ValueTree&, juce::ValueTree&, int) { uiStateChanged(); }

int EjderAudioProcessor::computeLatency() const noexcept
{
    const auto mode = (ejder::CrossoverMode) bank.getIndex (idx::crossoverMode);
    const auto quality = (ejder::Quality) bank.getIndex (idx::quality);
    return juce::jmax (0, ejder::Engine::latencyFor (mode, quality, currentSampleRate.load (std::memory_order_relaxed)));
}

double EjderAudioProcessor::getLatencyMs() const noexcept
{
    return 1000.0 * (double) getLatencySamples() / currentSampleRate.load (std::memory_order_relaxed);
}

void EjderAudioProcessor::resetPeakHolds() noexcept
{
    inputMeter.resetPeakHold();
    outputMeter.resetPeakHold();
}

ejder::Transport EjderAudioProcessor::getHostTransport() const noexcept
{
    ejder::Transport transport;
    transport.bpm = hostBpm.load (std::memory_order_relaxed);
    transport.ppqPosition = hostPpq.load (std::memory_order_relaxed);
    transport.playing = hostPlaying.load (std::memory_order_relaxed);
    return transport;
}

ejder::EngineParams EjderAudioProcessor::getEngineParams() const noexcept
{
    ejder::EngineParams snapshot;
    bank.fillEngineParams (snapshot);
    return snapshot;
}

int EjderAudioProcessor::getNumBands() const noexcept
{
    return juce::jlimit (1, ejder::kMaxBands, bank.getIndex (idx::numBands));
}

double EjderAudioProcessor::getCrossoverFrequency (int crossoverIndex) const noexcept
{
    if (crossoverIndex < 0 || crossoverIndex >= ejder::kMaxCrossovers)
        return 0.0;

    return (double) bank.get (idx::crossover (crossoverIndex));
}

juce::AudioProcessorEditor* EjderAudioProcessor::createEditor()
{
    return new EjderAudioProcessorEditor (*this);
}

//======================================================================================
// Undo and multi-parameter edits
//======================================================================================
void EjderAudioProcessor::flushParametersToTree()
{
    // The APVTS copies changed parameter values into its tree - and so into the undo history - on
    // a timer, up to half a second late. Before a new transaction starts (or one is undone) those
    // changes have to be in the history, or they would be filed under the wrong transaction.
    // copyState() is the one public call that makes the APVTS do this; the copy is not needed.
    if (! undoManager.isPerformingUndoRedo())
        juce::ignoreUnused (apvts.copyState());
}

bool EjderAudioProcessor::undo()
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (isBusyEditing())
        return false;

    finishPendingRestore();
    flushParametersToTree();

    const ScopedParameterWrite write (*this);
    return undoManager.undo();
}

bool EjderAudioProcessor::redo()
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (isBusyEditing())
        return false;

    finishPendingRestore();
    flushParametersToTree(); // a change made after the undo ends the redo history, as it should

    const ScopedParameterWrite write (*this);
    return undoManager.redo();
}

EjderAudioProcessor::ScopedEdit::ScopedEdit (EjderAudioProcessor& p, const juce::String& undoTransactionName)
    : owner (p)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (owner.editDepth == 0)
    {
        owner.finishPendingRestore();
        owner.flushParametersToTree(); // what happened before this edit belongs to earlier transactions
        owner.undoManager.beginNewTransaction (undoTransactionName);
        owner.activeWriters.fetch_add (1);
        owner.writeGeneration.fetch_add (1);
    }

    ++owner.editDepth;
}

EjderAudioProcessor::ScopedEdit::~ScopedEdit()
{
    if (--owner.editDepth == 0)
    {
        owner.writeGeneration.fetch_add (1);
        owner.activeWriters.fetch_sub (1);

        // whatever changes next (a knob, automation) is a transaction of its own
        owner.undoManager.beginNewTransaction();
    }
}

void EjderAudioProcessor::ScopedEdit::set (int parameterIndex, float plainValue)
{
    if (parameterIndex < 0 || parameterIndex >= idx::count)
    {
        jassertfalse;
        return;
    }

    const float value = params::sanitise (parameterIndex, (double) plainValue);
    auto& parameter = owner.bank.parameter (parameterIndex);
    auto& tree = owner.parameterTrees[(size_t) parameterIndex];

    // (somebody replaced the APVTS state behind our back: find the parameter's new child)
    if (! tree.isValid() || tree.getParent() != owner.apvts.state)
        tree = owner.apvts.state.getChildWithProperty (params::ids::id, params::definition (parameterIndex).id);

    if (! tree.isValid())
    {
        // Only if a future JUCE lays out the APVTS tree differently: still correct, just not undoable.
        jassertfalse;
        parameter.setValueNotifyingHost (parameter.convertTo0to1 (value));
        return;
    }

    if (juce::exactlyEqual ((float) tree.getProperty (params::ids::value), value))
        return;

    // Writing the tree property (with the UndoManager) is what records the undo step; the APVTS
    // listens to its tree and moves the parameter, which notifies the host. The gesture brackets
    // make that a well-formed edit for hosts that insist on them.
    parameter.beginChangeGesture();
    tree.setProperty (params::ids::value, value, &owner.undoManager);
    parameter.endChangeGesture();
}

//======================================================================================
// Band structure
//======================================================================================
bool EjderAudioProcessor::isActiveCrossover (int crossoverIndex) const noexcept
{
    return crossoverIndex >= 0 && crossoverIndex < getNumBands() - 1;
}

juce::Range<double> EjderAudioProcessor::getSplitRange (int bandIndex) const
{
    const int numBands = getNumBands();

    if (numBands >= ejder::kMaxBands || bandIndex < 0 || bandIndex >= numBands)
        return {};

    double lowest = ejder::kMinCrossoverHz, highest = ejder::kMaxCrossoverHz;

    if (bandIndex > 0)
        lowest = juce::jmax (lowest, getCrossoverFrequency (bandIndex - 1) * ejder::kMinCrossoverRatio);

    if (bandIndex < numBands - 1)
        highest = juce::jmin (highest, getCrossoverFrequency (bandIndex) / ejder::kMinCrossoverRatio);

    return highest > lowest ? juce::Range<double> (lowest, highest) : juce::Range<double>();
}

namespace
{
/** The crossover value splitBand() would insert, or nothing if the band cannot be split there. */
std::optional<float> splitValue (const EjderAudioProcessor& processor, int bandIndex, double frequencyHz)
{
    const auto range = processor.getSplitRange (bandIndex);

    // (the tiny margin lets the end points of getSplitRange() through whatever their rounding)
    if (range.isEmpty() || ! std::isfinite (frequencyHz)
        || frequencyHz < range.getStart() * (1.0 - 1.0e-9) || frequencyHz > range.getEnd() * (1.0 + 1.0e-9))
        return {};

    const int numBands = processor.getNumBands();
    return legalCrossoverValue (frequencyHz,
                                bandIndex > 0 ? processor.getCrossoverFrequency (bandIndex - 1) : 0.0,
                                bandIndex < numBands - 1 ? processor.getCrossoverFrequency (bandIndex) : 0.0);
}
} // namespace

bool EjderAudioProcessor::canSplitBand (int bandIndex, double frequencyHz) const
{
    return splitValue (*this, bandIndex, frequencyHz).has_value();
}

bool EjderAudioProcessor::splitBand (int bandIndex, double frequencyHz)
{
    JUCE_ASSERT_MESSAGE_THREAD

    const auto frequency = splitValue (*this, bandIndex, frequencyHz);
    if (! frequency)
        return false;

    const int numBands = getNumBands(); // before the split; the new crossover gets index bandIndex
    ScopedEdit edit (*this, "Split Band");

    // The band itself and everything above it move up one place, top first, so that nothing is
    // overwritten before it has been copied. That leaves bandIndex and bandIndex + 1 identical:
    // the two halves of the band that was split.
    for (int b = numBands - 1; b >= bandIndex; --b)
        copyBandFields (bank, edit, b, b + 1, params::kNumBandFields);

    for (int c = numBands - 2; c >= bandIndex; --c)
        edit.set (idx::crossover (c + 1), bank.get (idx::crossover (c)));

    edit.set (idx::crossover (bandIndex), *frequency);
    edit.set (idx::numBands, (float) (numBands + 1));

    // Routings follow what they pointed at. A slot aimed at the first unused band or crossover
    // pointed at nothing; now that something real moves in there, it is cleared instead of
    // silently coming alive.
    remapSlotTargets (bank, edit, [bandIndex, numBands] (int target)
    {
        if (tgt::isBand (target))
        {
            const int b = tgt::bandIndexOf (target);
            return b == numBands ? -1 : (b > bandIndex && b < numBands ? target + ejder::kNumBandTargets : target);
        }

        if (tgt::isCrossover (target))
        {
            const int c = target - tgt::firstCrossover;
            return c == numBands - 1 ? -1 : (c >= bandIndex && c < numBands - 1 ? target + 1 : target);
        }

        return target;
    });

    remapEnvelopeSources (bank, edit, [bandIndex, numBands] (int b) { return b > bandIndex && b < numBands ? b + 1 : b; });
    return true;
}

bool EjderAudioProcessor::removeCrossover (int crossoverIndex)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (! isActiveCrossover (crossoverIndex))
        return false;

    const int numBands = getNumBands(); // before the merge
    const int dropped = crossoverIndex + 1; // the upper of the two bands; the lower one keeps its settings
    ScopedEdit edit (*this, "Remove Crossover");

    for (int b = dropped + 1; b < numBands; ++b)
        copyBandFields (bank, edit, b, b - 1, params::kNumBandFields);

    // The top slot is free now. Leave it clean: a soloed or muted band nobody can see must not
    // linger, and a later split or band-count automation should start from defaults.
    resetBandFields (edit, numBands - 1, params::kNumBandFields);

    for (int c = crossoverIndex + 1; c < numBands - 1; ++c)
        edit.set (idx::crossover (c - 1), bank.get (idx::crossover (c)));

    edit.set (idx::numBands, (float) (numBands - 1));

    remapSlotTargets (bank, edit, [crossoverIndex, dropped, numBands] (int target)
    {
        if (tgt::isBand (target))
        {
            const int b = tgt::bandIndexOf (target);
            return b == dropped ? -1 : (b > dropped && b < numBands ? target - ejder::kNumBandTargets : target);
        }

        if (tgt::isCrossover (target))
        {
            const int c = target - tgt::firstCrossover;
            return c == crossoverIndex ? -1 : (c > crossoverIndex && c < numBands - 1 ? target - 1 : target);
        }

        return target;
    });

    // An envelope follower cannot point at nothing: one that listened to the dropped band listens
    // to the merged band, which now covers that frequency range.
    remapEnvelopeSources (bank, edit, [dropped, numBands] (int b) { return b >= dropped && b < numBands ? b - 1 : b; });
    return true;
}

double EjderAudioProcessor::constrainCrossoverFrequency (int crossoverIndex, double frequencyHz) const
{
    if (crossoverIndex < 0 || crossoverIndex >= ejder::kMaxCrossovers)
        return frequencyHz;

    const double current = getCrossoverFrequency (crossoverIndex);
    if (! std::isfinite (frequencyHz))
        return current;

    // only active neighbours hold the crossover back; an inactive crossover has none
    const bool active = isActiveCrossover (crossoverIndex);
    const double lower = active && crossoverIndex > 0 ? getCrossoverFrequency (crossoverIndex - 1) : 0.0;
    const double upper = active && isActiveCrossover (crossoverIndex + 1) ? getCrossoverFrequency (crossoverIndex + 1) : 0.0;

    double lowest = ejder::kMinCrossoverHz, highest = ejder::kMaxCrossoverHz;
    if (lower > 0.0)
        lowest = juce::jmax (lowest, lower * ejder::kMinCrossoverRatio);
    if (upper > 0.0)
        highest = juce::jmin (highest, upper / ejder::kMinCrossoverRatio);

    if (highest < lowest)
        return current; // the neighbours are already too close (a host automated them there): stay put

    if (const auto value = legalCrossoverValue (juce::jlimit (lowest, highest, frequencyHz), lower, upper))
        return (double) *value;

    return current;
}

bool EjderAudioProcessor::setCrossoverFrequency (int crossoverIndex, double frequencyHz)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (! isActiveCrossover (crossoverIndex))
        return false;

    ScopedEdit edit (*this, "Move Crossover");
    edit.set (idx::crossover (crossoverIndex), (float) constrainCrossoverFrequency (crossoverIndex, frequencyHz));
    return true;
}

void EjderAudioProcessor::beginCrossoverDrag (int crossoverIndex)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (draggedCrossover >= 0)
        endCrossoverDrag (draggedCrossover); // a drag that never got its mouse-up (the editor was closed mid-drag)

    if (isBusyEditing() || ! isActiveCrossover (crossoverIndex))
        return;

    finishPendingRestore();
    flushParametersToTree();
    undoManager.beginNewTransaction ("Move Crossover");
    bank.parameter (idx::crossover (crossoverIndex)).beginChangeGesture();
    draggedCrossover = crossoverIndex;
}

double EjderAudioProcessor::dragCrossover (int crossoverIndex, double frequencyHz)
{
    JUCE_ASSERT_MESSAGE_THREAD

    const double constrained = constrainCrossoverFrequency (crossoverIndex, frequencyHz);

    if (crossoverIndex == draggedCrossover && crossoverIndex >= 0)
    {
        // A single parameter: set it directly; the APVTS files the change under the open transaction.
        auto& parameter = bank.parameter (idx::crossover (crossoverIndex));
        const float normalised = parameter.convertTo0to1 ((float) constrained);

        if (! juce::exactlyEqual (parameter.getValue(), normalised))
            parameter.setValueNotifyingHost (normalised);
    }

    return constrained;
}

void EjderAudioProcessor::endCrossoverDrag (int crossoverIndex)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (crossoverIndex != draggedCrossover || crossoverIndex < 0)
        return;

    draggedCrossover = -1;
    bank.parameter (idx::crossover (crossoverIndex)).endChangeGesture(); // (files the drag in the undo history, see audioProcessorParameterChangeGestureEnd)
    flushParametersToTree();
    undoManager.beginNewTransaction();
}

bool EjderAudioProcessor::copyBand (int sourceBand, int destBand, bool includeMuteAndSolo)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (! isValidBand (sourceBand) || ! isValidBand (destBand) || sourceBand == destBand)
        return false;

    ScopedEdit edit (*this, "Copy Band");
    copyBandFields (bank, edit, sourceBand, destBand, includeMuteAndSolo ? params::kNumBandFields : numBandSettingFields);
    return true;
}

bool EjderAudioProcessor::resetBand (int bandIndex, bool includeMuteAndSolo)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (! isValidBand (bandIndex))
        return false;

    ScopedEdit edit (*this, "Reset Band");
    resetBandFields (edit, bandIndex, includeMuteAndSolo ? params::kNumBandFields : numBandSettingFields);
    return true;
}

bool EjderAudioProcessor::swapBands (int bandA, int bandB, bool modulationFollows)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (! isValidBand (bandA) || ! isValidBand (bandB) || bandA == bandB)
        return false;

    ScopedEdit edit (*this, "Swap Bands");

    for (int f = 0; f < params::kNumBandFields; ++f)
    {
        const int a = idx::band (bandA, (BandField) f), b = idx::band (bandB, (BandField) f);
        const float valueA = bank.get (a), valueB = bank.get (b);
        edit.set (a, valueB);
        edit.set (b, valueA);
    }

    if (modulationFollows)
    {
        remapSlotTargets (bank, edit, [bandA, bandB] (int target)
        {
            if (! tgt::isBand (target))
                return target;

            const int b = tgt::bandIndexOf (target);
            return b == bandA ? tgt::band (bandB, tgt::bandTargetOf (target))
                              : (b == bandB ? tgt::band (bandA, tgt::bandTargetOf (target)) : target);
        });
    }

    return true;
}

//======================================================================================
// Modulation routing
//======================================================================================
ejder::ModSlot EjderAudioProcessor::getModulationSlot (int slot) const noexcept
{
    ejder::ModSlot result;

    if (isValidSlot (slot))
    {
        result.source = (ejder::ModSource) bank.getIndex (idx::mod (slot, ModField::source));
        result.target = bank.getIndex (idx::mod (slot, ModField::target));
        result.depth = (double) bank.get (idx::mod (slot, ModField::depth)) / 100.0;
    }

    return result;
}

int EjderAudioProcessor::findModulationSlot (ejder::ModSource source, int target) const
{
    if (source == ejder::ModSource::None || target == tgt::none)
        return -1;

    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
        if (bank.getIndex (idx::mod (slot, ModField::source)) == (int) source
            && bank.getIndex (idx::mod (slot, ModField::target)) == target)
            return slot;

    return -1;
}

int EjderAudioProcessor::getNumFreeModulationSlots() const noexcept
{
    int numFree = 0;

    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
        if (bank.getIndex (idx::mod (slot, ModField::source)) == (int) ejder::ModSource::None
            || bank.getIndex (idx::mod (slot, ModField::target)) == tgt::none)
            ++numFree;

    return numFree;
}

std::vector<int> EjderAudioProcessor::getModulationSlotsForTarget (int target) const
{
    std::vector<int> slots;

    if (target != tgt::none)
        for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
            if (bank.getIndex (idx::mod (slot, ModField::target)) == target
                && bank.getIndex (idx::mod (slot, ModField::source)) != (int) ejder::ModSource::None)
                slots.push_back (slot);

    return slots;
}

std::vector<int> EjderAudioProcessor::getModulationSlotsForSource (ejder::ModSource source) const
{
    std::vector<int> slots;

    if (source != ejder::ModSource::None)
        for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
            if (bank.getIndex (idx::mod (slot, ModField::source)) == (int) source
                && bank.getIndex (idx::mod (slot, ModField::target)) != tgt::none)
                slots.push_back (slot);

    return slots;
}

int EjderAudioProcessor::addModulation (ejder::ModSource source, int target, double depth)
{
    JUCE_ASSERT_MESSAGE_THREAD

    const int sourceIndex = (int) source;

    if (sourceIndex <= (int) ejder::ModSource::None || sourceIndex >= ejder::kNumModSources
        || target <= tgt::none || target >= tgt::count || ! std::isfinite (depth))
        return -1;

    // an existing routing of this source to this target is adjusted, never duplicated
    int slot = findModulationSlot (source, target);

    for (int s = 0; slot < 0 && s < ejder::kNumModSlots; ++s)
        if (bank.getIndex (idx::mod (s, ModField::source)) == (int) ejder::ModSource::None
            || bank.getIndex (idx::mod (s, ModField::target)) == tgt::none)
            slot = s;

    if (slot < 0)
        return -1; // all 16 slots are in use

    ScopedEdit edit (*this, "Add Modulation");
    edit.set (idx::mod (slot, ModField::source), (float) sourceIndex);
    edit.set (idx::mod (slot, ModField::target), (float) target);
    edit.set (idx::mod (slot, ModField::depth), (float) (juce::jlimit (-1.0, 1.0, depth) * 100.0));
    return slot;
}

bool EjderAudioProcessor::removeModulation (int slot)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (! isValidSlot (slot))
        return false;

    ScopedEdit edit (*this, "Remove Modulation");
    clearSlot (edit, slot);
    return true;
}

int EjderAudioProcessor::clearModulationsOfTarget (int target)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (target <= tgt::none || target >= tgt::count)
        return 0;

    return clearSlotsWhere (*this, "Clear Modulation", [target] (int, int slotTarget) { return slotTarget == target; });
}

int EjderAudioProcessor::clearModulationsOfSource (ejder::ModSource source)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (source == ejder::ModSource::None)
        return 0;

    return clearSlotsWhere (*this, "Clear Modulation", [source] (int slotSource, int) { return slotSource == (int) source; });
}

int EjderAudioProcessor::clearModulationsOfBand (int bandIndex)
{
    JUCE_ASSERT_MESSAGE_THREAD

    if (! isValidBand (bandIndex))
        return 0;

    return clearSlotsWhere (*this, "Clear Modulation", [bandIndex] (int, int slotTarget)
    {
        return tgt::isBand (slotTarget) && tgt::bandIndexOf (slotTarget) == bandIndex;
    });
}

//======================================================================================
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
    return new EjderAudioProcessor();
}
