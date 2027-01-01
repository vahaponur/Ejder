#pragma once

// Presets and A/B compare.
//
//   Factory presets  embedded binary data: every plugin/Assets/*.ejderpreset, in file-name order.
//   User presets     files in ~/Library/Audio/Presets/Asynced Labs/Ejder/ (created on first save).
//   Init             all parameters at their defaults; always available, not a file.
//
// A preset stores every parameter except "bypass" and nothing of the "ui" tree. File format:
//
//   <EjderPreset version="1" name="Hearth Glow" category="Master" author=".." description="..">
//     <Parameters>
//       <PARAM id="num_bands" value="3"/>
//       <PARAM id="band1_style" value="Transformer"/>      choices by name or by index
//       ...
//     </Parameters>
//   </EjderPreset>
//
// Parameters a file does not mention take their default value, so hand-written presets only need
// to list what they change and old presets keep loading when parameters are added.
//
// What is current (preset name, the values it had when it was loaded or saved, the A/B slots)
// lives in the "preset" child of the processor's ui tree: it is saved with the session, restored
// with it, and takes part in undo / redo. Loading a preset or switching A/B is one undo transaction.
//
// Everything here is message-thread only. The manager is a juce::ChangeBroadcaster: it sends a
// change message when the preset list, the current preset name, the modified flag or the active
// A/B slot changes.

#include "Parameters.h"

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_events/juce_events.h>

#include <vector>

class EjderAudioProcessor;

class PresetManager final : public juce::ChangeBroadcaster,
                            private juce::ValueTree::Listener
{
public:
    struct Preset
    {
        juce::String name;        // display name; unique among factory presets and among user presets
        juce::String category;    // "Master", "Bus", "Drums" ...; "User" for user presets that name none
        juce::String author;
        juce::String description; // one or two sentences for a tooltip
        bool isFactory = false;
        juce::File file;          // user presets only
    };

    explicit PresetManager (EjderAudioProcessor&);
    ~PresetManager() override;

    static const char* getFileExtension() noexcept { return ".ejderpreset"; }

    //---- The list: factory presets first (in their curated order), then user presets by name ----
    int getNumPresets();
    int getNumFactoryPresets();
    Preset getPreset (int index);

    /** Categories in order of first appearance, for a grouped menu. */
    juce::StringArray getCategories();

    /** Index of a preset by name, or -1. */
    int findPreset (const juce::String& name, bool isFactory);

    /** Reads the user preset folder again (call when the preset menu opens: files may have been
        added or removed outside the plugin). */
    void rescanUserPresets();

    //---- Loading: each is ONE undo transaction ("Load Preset" / "Initialise") --------------
    bool loadPreset (int index);
    bool loadNext();     // wraps around; from Init or an unknown preset: the first
    bool loadPrevious(); // wraps around; from Init or an unknown preset: the last
    bool loadInit();

    /** Loads any preset file (drag and drop). It becomes the current preset under its file name. */
    bool loadPresetFile (const juce::File&);

    //---- User presets ----------------------------------------------------------------------

    /** Saves the current parameters as a user preset and makes it the current preset. The name
        is made a legal file name first (see makeLegalName); an existing user preset of that name
        is overwritten. Creates the folder if needed. Returns false if the name is empty or the
        file cannot be written. Not an undo step: nothing audible changes. */
    bool saveUserPreset (const juce::String& name, const juce::String& category = {}, const juce::String& description = {});

    /** Deletes a user preset (to the Trash by default). Factory presets cannot be deleted. */
    bool deleteUserPreset (int index);

    /** Renames a user preset. Fails if the new name is empty, unchanged or already taken. */
    bool renameUserPreset (int index, const juce::String& newName);

    bool userPresetExists (const juce::String& name);

    /** Trims the name and removes what a file name cannot contain. Empty if nothing is left. */
    static juce::String makeLegalName (const juce::String& name);

    //---- The current preset ----------------------------------------------------------------

    /** "Init" until a preset has been loaded or saved. */
    juce::String getCurrentPresetName() const;
    bool isCurrentPresetFactory() const;

    /** Position of the current preset in the list, or -1 (Init, a deleted preset, or a session
        from a machine that has other user presets). */
    int getCurrentPresetIndex();

    /** True if any parameter (except bypass) differs from what the current preset contained when
        it was loaded or saved. Exact, also after undo / redo and after reloading a session. Cheap
        enough to poll; a change message is sent when it flips. */
    bool isModified() const;

    //---- A/B compare -----------------------------------------------------------------------
    // Two slots. The active one is what you hear and edit; the other one is stored. A fresh
    // instance has identical slots.

    /** 0 = A, 1 = B. */
    int getActiveSlot() const;

    /** Stores the current state in the active slot and recalls the other one (parameters except
        bypass, preset name and modified reference). One undo transaction ("Switch A/B"). */
    void switchSlot();
    void setActiveSlot (int slot);

    /** Copies the active slot over the other one. One undo transaction ("Copy A to B" / "Copy B to A"). */
    void copyActiveSlotToOther();

    //---- Housekeeping ----------------------------------------------------------------------

    /** ~/Library/Audio/Presets/Asynced Labs/Ejder. (A new manager starts there unless the environment
        variable EJDER_USER_PRESET_DIR names another folder: a hook for scripted tests of the editor,
        which then also delete for good instead of using the Trash.) */
    static juce::File getDefaultUserPresetDirectory();

    /** Where version 1.0.0 kept them, before the company was renamed. */
    static juce::File getFormerUserPresetDirectory();

    /** Copies `former` to `current` if `current` does not exist yet. The old folder stays as it is. */
    static bool adoptFormerPresets (const juce::File& former, const juce::File& current);
    juce::File getUserPresetDirectory() const { return userDirectory; }

    /** Points the manager at another folder (tests, or a user-chosen location) and rescans. */
    void setUserPresetDirectory (const juce::File& directory);

    /** If false, deleteUserPreset() deletes files for good instead of moving them to the Trash. */
    void setDeletedPresetsGoToTrash (bool shouldUseTrash) noexcept { useTrash = shouldUseTrash; }

    /** Self-test support: everything that is wrong with a preset (unknown parameter IDs, values
        that cannot be read or are out of range, an illegal band count, crossovers that are not
        ascending or closer than ejder::kMinCrossoverRatio, routings to inactive bands). Empty
        for a well-formed preset. */
    juce::StringArray getPresetProblems (int index);

    /** Called by the processor's housekeeping timer: sends a change message if isModified() flipped. */
    void checkModifiedChanged();

private:
    struct Entry
    {
        Preset info;
        juce::ValueTree parameters; // factory presets: the parsed <Parameters> tree
    };

    void ensureScanned();
    void scanFactoryPresets();
    void scanUserPresets();
    bool readEntry (const Entry&, params::Values&, juce::StringArray* problems) const;
    void apply (const params::Values&, const juce::String& name, bool isFactory, const juce::String& transactionName);
    void setCurrent (const juce::String& name, bool isFactory, juce::UndoManager*);
    juce::ValueTree node (bool createIfMissing) const;
    const params::Values& reference() const;
    void notifyHostOfStateChange();

    void valueTreePropertyChanged (juce::ValueTree&, const juce::Identifier&) override;
    void valueTreeChildAdded (juce::ValueTree&, juce::ValueTree&) override;
    void valueTreeChildRemoved (juce::ValueTree&, juce::ValueTree&, int) override;

    EjderAudioProcessor& processor;
    juce::ValueTree uiState; // keeps our listener registration alive
    std::vector<Entry> factoryPresets, userPresets;
    juce::File userDirectory;
    bool scanned = false;
    bool useTrash = true;
    bool lastModified = false;

    mutable params::Values referenceCache {};
    mutable bool referenceCacheValid = false;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (PresetManager)
};
