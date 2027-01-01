#include "PresetManager.h"

#include "PluginProcessor.h"

#include "EjderAssets.h"

#include <algorithm>
#include <optional>

namespace
{
namespace idx = params::index;

//======================================================================================
// Preset files
//======================================================================================
const char* const presetTag = "EjderPreset";
constexpr int presetVersion = 1;

namespace attributes
{
const juce::Identifier version { "version" };
const juce::Identifier name { "name" };
const juce::Identifier category { "category" };
const juce::Identifier author { "author" };
const juce::Identifier description { "description" };
const juce::Identifier pluginVersion { "pluginVersion" };
} // namespace attributes

//======================================================================================
// The "preset" node of the ui tree. Every piece of bookkeeping is a property of this one node,
// and whole parameter sets are single string properties ("id=value;..."): replacing one is a
// single undoable action, and the node itself is never swapped for another object, so actions
// already in the undo history keep working.
//======================================================================================
namespace nodeIDs
{
const juce::Identifier name { "name" };           // current preset; absent = "Init"
const juce::Identifier factory { "factory" };     // bool
const juce::Identifier reference { "reference" }; // what the preset contained when loaded / saved; absent = defaults
const juce::Identifier slot { "slot" };           // active A/B slot: 0 or 1

// the stored (inactive) A/B slot; absent until the first switch or copy = "same as the active one"
const juce::Identifier otherValues { "otherValues" };
const juce::Identifier otherName { "otherName" };
const juce::Identifier otherFactory { "otherFactory" };
const juce::Identifier otherReference { "otherReference" };
} // namespace nodeIDs

const char* const initName = "Init";
const char* const userCategory = "User";

struct ParsedPreset
{
    PresetManager::Preset info;
    juce::ValueTree parameters;
};

std::optional<ParsedPreset> parsePreset (const juce::XmlElement& xml)
{
    if (! xml.hasTagName (presetTag))
        return {};

    const auto tree = params::treeFromXml (xml);

    ParsedPreset preset;
    preset.parameters = tree.getChildWithName (params::ids::parameters);

    if (! preset.parameters.isValid())
        return {};

    preset.info.name = tree[attributes::name].toString().trim();
    preset.info.category = tree[attributes::category].toString().trim();
    preset.info.author = tree[attributes::author].toString().trim();
    preset.info.description = tree[attributes::description].toString().trim();
    return preset;
}

/** What makes a parameter set unusable as a preset even though every single value is legal. */
void findStructuralProblems (const params::Values& values, juce::StringArray& problems)
{
    const auto value = [&values] (int parameterIndex) { return (double) values[(size_t) parameterIndex]; };

    const int numBands = juce::roundToInt (value (idx::numBands));
    if (numBands < 1 || numBands > ejder::kMaxBands)
    {
        problems.add ("illegal band count " + juce::String (numBands));
        return;
    }

    for (int c = 1; c < numBands - 1; ++c)
        if (value (idx::crossover (c)) < value (idx::crossover (c - 1)) * ejder::kMinCrossoverRatio)
            problems.add ("crossover " + juce::String (c + 1) + " is not at least a third of an octave above crossover " + juce::String (c));

    for (int slot = 0; slot < ejder::kNumModSlots; ++slot)
    {
        const int source = juce::roundToInt (value (idx::mod (slot, params::ModField::source)));
        const int target = juce::roundToInt (value (idx::mod (slot, params::ModField::target)));

        if (source == (int) ejder::ModSource::None || target == ejder::target::none)
            continue;

        if (ejder::target::isBand (target) && ejder::target::bandIndexOf (target) >= numBands)
            problems.add ("modulation slot " + juce::String (slot + 1) + " targets a band that is not active");

        if (ejder::target::isCrossover (target) && target - ejder::target::firstCrossover >= numBands - 1)
            problems.add ("modulation slot " + juce::String (slot + 1) + " targets a crossover that is not active");
    }

    for (int e = 0; e < ejder::kNumEnvelopes; ++e)
    {
        const int source = juce::roundToInt (value (idx::env (e, params::EnvField::source)));

        if (source >= (int) ejder::EnvSource::Band1 && source - (int) ejder::EnvSource::Band1 >= numBands)
            problems.add ("envelope " + juce::String (e + 1) + " listens to a band that is not active");
    }
}

bool nearlyEqual (float a, float b) noexcept
{
    // values sit on decimal grids, so this is really an equality test with a little slack
    return std::abs (a - b) <= 1.0e-6f * juce::jmax (1.0f, std::abs (a), std::abs (b));
}
} // namespace

//======================================================================================
PresetManager::PresetManager (EjderAudioProcessor& p)
    : processor (p),
      uiState (p.getUiState()),
      userDirectory (getDefaultUserPresetDirectory())
{
    // Test hook: EJDER_USER_PRESET_DIR points the user presets at another folder, so that scripted
    // runs of the editor (tools/snapshot.cpp) can save, rename and delete without touching the
    // real preset folder or filling the Trash.
    if (const auto overrideFolder = juce::SystemStats::getEnvironmentVariable ("EJDER_USER_PRESET_DIR", {});
        juce::File::isAbsolutePath (overrideFolder))
    {
        userDirectory = juce::File (overrideFolder);
        useTrash = false;
    }

    uiState.addListener (this);
}

PresetManager::~PresetManager()
{
    uiState.removeListener (this);
}

namespace
{
juce::File presetDirectoryOf (const juce::String& company)
{
   #if JUCE_MAC
    return juce::File::getSpecialLocation (juce::File::userHomeDirectory)
        .getChildFile ("Library/Audio/Presets").getChildFile (company).getChildFile ("Ejder");
   #else
    // Windows: %APPDATA%, Linux: ~/.config
    return juce::File::getSpecialLocation (juce::File::userApplicationDataDirectory)
        .getChildFile (company).getChildFile ("Ejder/Presets");
   #endif
}
} // namespace

juce::File PresetManager::getDefaultUserPresetDirectory()
{
    return presetDirectoryOf ("Asynced Labs");
}

juce::File PresetManager::getFormerUserPresetDirectory()
{
    return presetDirectoryOf ("Vahap Labs"); // the company name up to version 1.0.0
}

bool PresetManager::adoptFormerPresets (const juce::File& former, const juce::File& current)
{
    if (current.exists() || ! former.isDirectory())
        return false;

    // Copy beside the target and rename, so that two instances starting together never see half a folder.
    const auto copy = current.getSiblingFile (current.getFileName() + " " + juce::Uuid().toString());

    if (former.copyDirectoryTo (copy) && ! current.exists() && copy.moveFileTo (current))
        return true;

    copy.deleteRecursively();
    return false;
}

juce::String PresetManager::makeLegalName (const juce::String& name)
{
    auto legal = juce::File::createLegalFileName (name.trim()).trim();

    while (legal.startsWithChar ('.')) // no hidden files
        legal = legal.substring (1).trim();

    return legal.substring (0, 80).trim();
}

//======================================================================================
// The list
//======================================================================================
void PresetManager::ensureScanned()
{
    if (scanned)
        return;

    scanned = true;
    scanFactoryPresets();
    scanUserPresets();
}

void PresetManager::scanFactoryPresets()
{
    factoryPresets.clear();

    // Every embedded *.ejderpreset, in file-name order: the numeric prefix of the file names is
    // the curated order of the factory bank.
    std::vector<std::pair<juce::String, Entry>> found;

    for (int i = 0; i < EjderAssets::namedResourceListSize; ++i)
    {
        const auto fileName = juce::String::fromUTF8 (EjderAssets::originalFilenames[i]);

        if (! fileName.endsWithIgnoreCase (getFileExtension()))
            continue;

        int size = 0;
        const char* data = EjderAssets::getNamedResource (EjderAssets::namedResourceList[i], size);

        if (data == nullptr || size <= 0)
            continue;

        const auto xml = juce::parseXML (juce::String::fromUTF8 (data, size));
        auto parsed = xml != nullptr ? parsePreset (*xml) : std::nullopt;

        if (! parsed)
        {
            jassertfalse; // a broken factory preset must never ship (ejder_processor_check verifies them all)
            continue;
        }

        Entry entry;
        entry.info = parsed->info;
        entry.info.isFactory = true;
        entry.parameters = parsed->parameters;

        if (entry.info.name.isEmpty())
            entry.info.name = juce::File::createFileWithoutCheckingPath (fileName).getFileNameWithoutExtension();

        found.emplace_back (fileName, std::move (entry));
    }

    std::sort (found.begin(), found.end(), [] (const auto& a, const auto& b) { return a.first.compareNatural (b.first) < 0; });

    for (auto& item : found)
        factoryPresets.push_back (std::move (item.second));
}

void PresetManager::scanUserPresets()
{
    userPresets.clear();

    if (userDirectory == getDefaultUserPresetDirectory())
        adoptFormerPresets (getFormerUserPresetDirectory(), userDirectory);

    if (! userDirectory.isDirectory())
        return;

    for (const auto& file : userDirectory.findChildFiles (juce::File::findFiles, false, juce::String ("*") + getFileExtension()))
    {
        const auto xml = juce::parseXML (file);
        const auto parsed = xml != nullptr ? parsePreset (*xml) : std::nullopt;

        if (! parsed)
            continue; // not a preset of ours

        Entry entry;
        entry.info = parsed->info;
        entry.info.isFactory = false;
        entry.info.file = file;
        entry.info.name = file.getFileNameWithoutExtension(); // the file name is the name: renaming in the Finder works

        if (entry.info.category.isEmpty())
            entry.info.category = userCategory;

        userPresets.push_back (std::move (entry));
    }

    std::sort (userPresets.begin(), userPresets.end(),
               [] (const Entry& a, const Entry& b) { return a.info.name.compareNatural (b.info.name) < 0; });
}

void PresetManager::rescanUserPresets()
{
    JUCE_ASSERT_MESSAGE_THREAD

    ensureScanned();
    scanUserPresets();
    sendChangeMessage();
}

void PresetManager::setUserPresetDirectory (const juce::File& directory)
{
    JUCE_ASSERT_MESSAGE_THREAD

    userDirectory = directory;
    rescanUserPresets();
}

int PresetManager::getNumFactoryPresets()
{
    ensureScanned();
    return (int) factoryPresets.size();
}

int PresetManager::getNumPresets()
{
    ensureScanned();
    return (int) (factoryPresets.size() + userPresets.size());
}

PresetManager::Preset PresetManager::getPreset (int index)
{
    ensureScanned();
    const int numFactory = (int) factoryPresets.size();

    if (index >= 0 && index < numFactory)
        return factoryPresets[(size_t) index].info;

    if (index >= numFactory && index < getNumPresets())
        return userPresets[(size_t) (index - numFactory)].info;

    return {};
}

juce::StringArray PresetManager::getCategories()
{
    juce::StringArray categories;

    for (int i = 0; i < getNumPresets(); ++i)
        categories.addIfNotAlreadyThere (getPreset (i).category);

    return categories;
}

int PresetManager::findPreset (const juce::String& name, bool isFactory)
{
    ensureScanned();
    const int numFactory = (int) factoryPresets.size();
    const auto& list = isFactory ? factoryPresets : userPresets;

    for (size_t i = 0; i < list.size(); ++i)
        if (list[i].info.name == name)
            return (int) i + (isFactory ? 0 : numFactory);

    return -1;
}

bool PresetManager::userPresetExists (const juce::String& name)
{
    return findPreset (makeLegalName (name), false) >= 0;
}

//======================================================================================
// Loading
//======================================================================================
bool PresetManager::readEntry (const Entry& entry, params::Values& values, juce::StringArray* problems) const
{
    auto parameters = entry.parameters;

    if (! entry.info.isFactory)
    {
        // read the file now: it may have changed since the folder was scanned
        const auto xml = juce::parseXML (entry.info.file);
        const auto parsed = xml != nullptr ? parsePreset (*xml) : std::nullopt;

        if (! parsed)
            return false;

        parameters = parsed->parameters;
    }

    values = params::defaultValues(); // whatever the preset does not mention is at its default
    params::valuesFromTree (parameters, values, problems);
    return true;
}

void PresetManager::apply (const params::Values& values, const juce::String& name, bool isFactory, const juce::String& transactionName)
{
    {
        EjderAudioProcessor::ScopedEdit edit (processor, transactionName);

        for (int i = 0; i < idx::count; ++i)
            if (params::definition (i).storedInPresets)
                edit.set (i, values[(size_t) i]);

        setCurrent (name, isFactory, &processor.getUndoManager());
    }

    notifyHostOfStateChange();
}

bool PresetManager::loadPreset (int index)
{
    JUCE_ASSERT_MESSAGE_THREAD

    ensureScanned();
    const int numFactory = (int) factoryPresets.size();

    if (index < 0 || index >= getNumPresets())
        return false;

    const auto& entry = index < numFactory ? factoryPresets[(size_t) index] : userPresets[(size_t) (index - numFactory)];

    params::Values values;
    if (! readEntry (entry, values, nullptr))
        return false;

    apply (values, entry.info.name, entry.info.isFactory, "Load Preset");
    return true;
}

bool PresetManager::loadNext()
{
    const int numPresets = getNumPresets();
    if (numPresets == 0)
        return false;

    const int current = getCurrentPresetIndex();
    return loadPreset (current < 0 ? 0 : (current + 1) % numPresets);
}

bool PresetManager::loadPrevious()
{
    const int numPresets = getNumPresets();
    if (numPresets == 0)
        return false;

    const int current = getCurrentPresetIndex();
    return loadPreset (current < 0 ? numPresets - 1 : (current + numPresets - 1) % numPresets);
}

bool PresetManager::loadInit()
{
    JUCE_ASSERT_MESSAGE_THREAD

    apply (params::defaultValues(), initName, true, "Initialise");
    return true;
}

bool PresetManager::loadPresetFile (const juce::File& file)
{
    JUCE_ASSERT_MESSAGE_THREAD

    Entry entry;
    entry.info.file = file;
    entry.info.name = file.getFileNameWithoutExtension();

    params::Values values;
    if (! file.existsAsFile() || ! readEntry (entry, values, nullptr))
        return false;

    apply (values, entry.info.name, false, "Load Preset");
    return true;
}

juce::StringArray PresetManager::getPresetProblems (int index)
{
    ensureScanned();
    juce::StringArray problems;
    const int numFactory = (int) factoryPresets.size();

    if (index < 0 || index >= getNumPresets())
    {
        problems.add ("no such preset");
        return problems;
    }

    const auto& entry = index < numFactory ? factoryPresets[(size_t) index] : userPresets[(size_t) (index - numFactory)];

    if (entry.info.name.isEmpty())
        problems.add ("no name");
    if (entry.info.category.isEmpty())
        problems.add ("no category");

    params::Values values;

    if (! readEntry (entry, values, &problems))
        problems.add ("cannot be read");
    else
        findStructuralProblems (values, problems);

    return problems;
}

//======================================================================================
// User presets
//======================================================================================
bool PresetManager::saveUserPreset (const juce::String& requestedName, const juce::String& category, const juce::String& description)
{
    JUCE_ASSERT_MESSAGE_THREAD

    const auto name = makeLegalName (requestedName);
    if (name.isEmpty())
        return false;

    if (! userDirectory.isDirectory() && userDirectory.createDirectory().failed())
        return false;

    params::Values values;
    processor.getParameterBank().capture (values);

    juce::ValueTree root (presetTag);
    root.setProperty (attributes::version, presetVersion, nullptr);
    root.setProperty (attributes::name, name, nullptr);
    root.setProperty (attributes::category, category.trim().isNotEmpty() ? category.trim() : juce::String (userCategory), nullptr);

    if (description.trim().isNotEmpty())
        root.setProperty (attributes::description, description.trim(), nullptr);

    root.setProperty (attributes::pluginVersion, EJDER_VERSION_STRING, nullptr);
    root.appendChild (params::valuesToTree (values, false), nullptr);

    const auto xml = root.createXml();
    if (xml == nullptr || ! xml->writeTo (userDirectory.getChildFile (name + getFileExtension())))
        return false;

    ensureScanned();
    scanUserPresets();

    // Saving changes nothing audible, so it is not an undo step.
    setCurrent (name, false, nullptr);
    sendChangeMessage();
    notifyHostOfStateChange();
    return true;
}

bool PresetManager::deleteUserPreset (int index)
{
    JUCE_ASSERT_MESSAGE_THREAD

    const auto preset = getPreset (index);
    if (preset.isFactory || preset.file == juce::File())
        return false;

    const bool deleted = useTrash ? preset.file.moveToTrash() : preset.file.deleteFile();
    rescanUserPresets();
    return deleted;
}

bool PresetManager::renameUserPreset (int index, const juce::String& newName)
{
    JUCE_ASSERT_MESSAGE_THREAD

    const auto preset = getPreset (index);
    const auto name = makeLegalName (newName);

    if (preset.isFactory || preset.file == juce::File() || name.isEmpty() || name == preset.name)
        return false;

    const auto newFile = preset.file.getSiblingFile (name + getFileExtension());

    // (on a case-insensitive volume "newFile exists" is also true when only the case changes)
    if ((newFile.exists() && ! name.equalsIgnoreCase (preset.name)) || ! preset.file.moveFileTo (newFile))
        return false;

    if (! isCurrentPresetFactory() && getCurrentPresetName() == preset.name)
        node (true).setProperty (nodeIDs::name, name, nullptr);

    rescanUserPresets();
    notifyHostOfStateChange();
    return true;
}

//======================================================================================
// The current preset
//======================================================================================
juce::ValueTree PresetManager::node (bool createIfMissing) const
{
    // looked up every time: restoring a session replaces the children of the ui tree
    auto ui = processor.getUiState();
    auto presetNode = ui.getChildWithName (UiIDs::preset);

    if (! presetNode.isValid() && createIfMissing)
    {
        presetNode = juce::ValueTree (UiIDs::preset);
        ui.appendChild (presetNode, nullptr);
    }

    return presetNode;
}

void PresetManager::setCurrent (const juce::String& name, bool isFactory, juce::UndoManager* undoManager)
{
    params::Values values;
    processor.getParameterBank().capture (values); // what the parameters really hold now

    auto presetNode = node (true);
    presetNode.setProperty (nodeIDs::name, name, undoManager);
    presetNode.setProperty (nodeIDs::factory, isFactory, undoManager);
    presetNode.setProperty (nodeIDs::reference, params::valuesToString (values, false), undoManager);
}

juce::String PresetManager::getCurrentPresetName() const
{
    const auto name = node (false).getProperty (nodeIDs::name).toString();
    return name.isNotEmpty() ? name : juce::String (initName);
}

bool PresetManager::isCurrentPresetFactory() const
{
    return (bool) node (false).getProperty (nodeIDs::factory, true);
}

int PresetManager::getCurrentPresetIndex()
{
    return findPreset (getCurrentPresetName(), isCurrentPresetFactory());
}

const params::Values& PresetManager::reference() const
{
    if (! referenceCacheValid)
    {
        referenceCache = params::defaultValues();
        params::valuesFromString (node (false).getProperty (nodeIDs::reference).toString(), referenceCache);
        referenceCacheValid = true;
    }

    return referenceCache;
}

bool PresetManager::isModified() const
{
    const auto& expected = reference();
    const auto& bank = processor.getParameterBank();

    for (int i = 0; i < idx::count; ++i)
        if (params::definition (i).storedInPresets && ! nearlyEqual (bank.get (i), expected[(size_t) i]))
            return true;

    return false;
}

void PresetManager::checkModifiedChanged()
{
    const bool modified = isModified();

    if (modified != lastModified)
    {
        lastModified = modified;
        sendChangeMessage();
    }
}

void PresetManager::notifyHostOfStateChange()
{
    // the preset name and the A/B slots are part of the session: tell the host there is something to save
    processor.updateHostDisplay (juce::AudioProcessor::ChangeDetails().withNonParameterStateChanged (true));
}

//======================================================================================
// A/B
//======================================================================================
int PresetManager::getActiveSlot() const
{
    return juce::jlimit (0, 1, (int) node (false).getProperty (nodeIDs::slot, 0));
}

void PresetManager::setActiveSlot (int slot)
{
    if (juce::jlimit (0, 1, slot) != getActiveSlot())
        switchSlot();
}

void PresetManager::switchSlot()
{
    JUCE_ASSERT_MESSAGE_THREAD

    {
        // (the edit comes first: opening it may finish a pending session restore, which replaces the preset node)
        EjderAudioProcessor::ScopedEdit edit (processor, "Switch A/B");
        auto* undoManager = &processor.getUndoManager();
        auto presetNode = node (true);
        const int activeSlot = getActiveSlot();

        // What is live now becomes the stored slot ...
        params::Values live;
        processor.getParameterBank().capture (live);

        const auto liveValues = params::valuesToString (live, false);
        const auto liveName = getCurrentPresetName();
        const bool liveFactory = isCurrentPresetFactory();
        const auto liveReference = presetNode.getProperty (nodeIDs::reference).toString();

        // ... and what was stored becomes live. A slot that has never been stored equals the live one.
        if (presetNode.hasProperty (nodeIDs::otherValues))
        {
            auto recalled = live; // parameters a stored slot does not know keep their value
            params::valuesFromString (presetNode.getProperty (nodeIDs::otherValues).toString(), recalled);

            for (int i = 0; i < idx::count; ++i)
                if (params::definition (i).storedInPresets)
                    edit.set (i, recalled[(size_t) i]);

            presetNode.setProperty (nodeIDs::name, presetNode.getProperty (nodeIDs::otherName).toString(), undoManager);
            presetNode.setProperty (nodeIDs::factory, (bool) presetNode.getProperty (nodeIDs::otherFactory, true), undoManager);
            presetNode.setProperty (nodeIDs::reference, presetNode.getProperty (nodeIDs::otherReference).toString(), undoManager);
        }

        presetNode.setProperty (nodeIDs::otherValues, liveValues, undoManager);
        presetNode.setProperty (nodeIDs::otherName, liveName, undoManager);
        presetNode.setProperty (nodeIDs::otherFactory, liveFactory, undoManager);
        presetNode.setProperty (nodeIDs::otherReference, liveReference, undoManager);
        presetNode.setProperty (nodeIDs::slot, 1 - activeSlot, undoManager);
    }

    notifyHostOfStateChange();
}

void PresetManager::copyActiveSlotToOther()
{
    JUCE_ASSERT_MESSAGE_THREAD

    {
        EjderAudioProcessor::ScopedEdit edit (processor, "Copy A/B");
        auto* undoManager = &processor.getUndoManager();
        auto presetNode = node (true);
        undoManager->setCurrentTransactionName (getActiveSlot() == 0 ? "Copy A to B" : "Copy B to A");

        params::Values live;
        processor.getParameterBank().capture (live);

        presetNode.setProperty (nodeIDs::otherValues, params::valuesToString (live, false), undoManager);
        presetNode.setProperty (nodeIDs::otherName, getCurrentPresetName(), undoManager);
        presetNode.setProperty (nodeIDs::otherFactory, isCurrentPresetFactory(), undoManager);
        presetNode.setProperty (nodeIDs::otherReference, presetNode.getProperty (nodeIDs::reference).toString(), undoManager);
    }

    notifyHostOfStateChange();
}

//======================================================================================
void PresetManager::valueTreePropertyChanged (juce::ValueTree& tree, const juce::Identifier&)
{
    if (tree.hasType (UiIDs::preset))
    {
        referenceCacheValid = false;
        sendChangeMessage();
    }
}

void PresetManager::valueTreeChildAdded (juce::ValueTree&, juce::ValueTree& child)
{
    if (child.hasType (UiIDs::preset))
    {
        referenceCacheValid = false;
        sendChangeMessage();
    }
}

void PresetManager::valueTreeChildRemoved (juce::ValueTree&, juce::ValueTree& child, int)
{
    if (child.hasType (UiIDs::preset))
    {
        referenceCacheValid = false;
        sendChangeMessage();
    }
}
