#pragma once

// The host-facing parameter set of Ejder.
//
// One table (params::definitions()) describes every parameter: ID, name, group, range, default,
// how its value is shown and typed, and how it converts to the units of the DSP engine. The
// juce::AudioProcessorValueTreeState layout, the text conversion in both directions, state and
// preset (de)serialisation and the per-block engine snapshot are all derived from that table, so
// they cannot drift apart.
//
// The table follows docs/ARCHITECTURE.md section 5 and the IDs of ParamIDs.h. Parameter IDs are
// permanent; new parameters may only be appended to the table.

#include "ParamIDs.h"

#include <ejder/Params.h>
#include <juce_audio_processors/juce_audio_processors.h>

#include <array>
#include <atomic>
#include <optional>
#include <vector>

namespace params
{
//======================================================================================
// Positions. Every parameter has a fixed index: its position in definitions(), which is also
// its position in the processor's parameter list. Code addresses parameters by index, never by
// string, so nothing on the audio thread or in the edit code needs a lookup.
//======================================================================================

/** The 16 parameters of a band, in host order. */
enum class BandField : int
{
    style = 0,
    drive,
    mix,
    level,
    pan,
    width,
    feedback,
    feedbackFreq,
    dynamics,
    toneBass,
    toneMid,
    toneTreble,
    tonePresence,
    enabled,
    mute,
    solo
};
inline constexpr int kNumBandFields = 16;

enum class LfoField : int { shape = 0, sync, rate, division, phase };
inline constexpr int kNumLfoFields = 5;

enum class EnvField : int { source = 0, attack, release, sensitivity };
inline constexpr int kNumEnvFields = 4;

enum class ModField : int { source = 0, target, depth };
inline constexpr int kNumModFields = 3;

namespace index
{
// group "Global"
inline constexpr int inputGain = 0;
inline constexpr int outputGain = 1;
inline constexpr int mix = 2;
inline constexpr int bypass = 3;
inline constexpr int quality = 4;
// group "Crossover"
inline constexpr int numBands = 5;
inline constexpr int firstCrossover = 6; // .. 10
inline constexpr int crossoverSlope = firstCrossover + ejder::kMaxCrossovers; // 11
inline constexpr int crossoverMode = crossoverSlope + 1;                      // 12
// groups "Band 1" .. "Band 6"
inline constexpr int firstBand = crossoverMode + 1; // 13
// groups "LFO 1" .. "LFO 4"
inline constexpr int firstLfo = firstBand + ejder::kMaxBands * kNumBandFields; // 109
// groups "Envelope 1", "Envelope 2"
inline constexpr int firstEnv = firstLfo + ejder::kNumLfos * kNumLfoFields; // 129
// group "Modulation"
inline constexpr int firstMod = firstEnv + ejder::kNumEnvelopes * kNumEnvFields; // 137
inline constexpr int count = firstMod + ejder::kNumModSlots * kNumModFields;     // 185

constexpr int crossover (int crossoverIndex) noexcept { return firstCrossover + crossoverIndex; }
constexpr int band (int bandIndex, BandField f) noexcept { return firstBand + bandIndex * kNumBandFields + (int) f; }
constexpr int lfo (int lfoIndex, LfoField f) noexcept { return firstLfo + lfoIndex * kNumLfoFields + (int) f; }
constexpr int env (int envIndex, EnvField f) noexcept { return firstEnv + envIndex * kNumEnvFields + (int) f; }
constexpr int mod (int slot, ModField f) noexcept { return firstMod + slot * kNumModFields + (int) f; }
} // namespace index

/** The band field behind a per-band modulation target (BandTarget::Drive is BandField::drive ...). */
constexpr BandField fieldOf (ejder::BandTarget t) noexcept { return (BandField) ((int) t + 1); }

//======================================================================================
// The table
//======================================================================================

/** How a parameter's value is displayed and typed (see formatValue / parseValue). */
enum class Kind
{
    percent,       // "35 %", "35.5 %"
    signedPercent, // "+35 %", "0 %", "-35 %"            (modulation depth)
    decibels,      // "+3.5 dB", "0.0 dB", "-12.0 dB"
    frequency,     // "120 Hz", "2.50 kHz"; typing "2.5k" works
    time,          // stored in ms: "0.5 ms", "12 ms", "1.5 s"
    pan,           // "L 30", "C", "R 30"
    dynamics,      // "Gate 40 %", "Off", "Comp 40 %"
    degrees,       // "90" followed by the degree sign
    integer,       // "3"
    choice,        // one of Definition::choices
    toggle         // "On" / "Off"
};

struct Definition
{
    juce::String id;    // permanent host ID (ParamIDs.h)
    juce::String name;  // what a host shows in its automation list: "B2 Drive"
    juce::String group; // parameter group name: "Band 2"
    Kind kind = Kind::percent;
    float min = 0.0f, max = 1.0f, defaultValue = 0.0f; // real-world ("plain") units; choices and toggles: the index
    bool logarithmic = false;                          // frequencies and times use an exact log mapping
    float engineScale = 1.0f;                          // plain value = engine value * engineScale (100 for percent ...)
    bool automatable = true;                           // false for the two parameters that change the latency
    bool storedInPresets = true;                       // false for "bypass" only
    juce::StringArray choices;                         // Kind::choice only

    bool isDiscrete() const noexcept { return kind == Kind::choice || kind == Kind::toggle || kind == Kind::integer; }
};

/** All parameters in host order (index::count of them). Built once; safe to call from any thread
    except the audio thread (the first call allocates). */
const std::vector<Definition>& definitions();

inline const Definition& definition (int parameterIndex) { return definitions()[(size_t) parameterIndex]; }

/** Index of a parameter ID, or -1. */
int indexOf (const juce::String& parameterID);

/** The APVTS layout: the parameters of definitions() wrapped in their groups. */
juce::AudioProcessorValueTreeState::ParameterLayout createLayout();

//======================================================================================
// Values and units
//======================================================================================

/** A complete set of parameter values in plain units, in definition order. */
using Values = std::array<float, (size_t) index::count>;

/** The default value of every parameter. */
const Values& defaultValues();

/** Makes any number a legal value of the parameter: non-finite input becomes the default, the
    result is inside the range and on the parameter's value grid (0.01 for linear parameters,
    five significant digits for logarithmic ones, whole numbers for discrete ones). Every value a
    parameter can hold is a fixed point of this function, which is what makes saved state
    round-trip bit-exactly. */
float sanitise (int parameterIndex, double plainValue) noexcept;

/** Plain (host) units -> engine units: percent to 0..1, pan -100..100 to -1..1, degrees to 0..1 ... */
inline double toEngineUnits (int parameterIndex, float plainValue) { return (double) plainValue / (double) definition (parameterIndex).engineScale; }
inline float fromEngineUnits (int parameterIndex, double engineValue) { return (float) (engineValue * (double) definition (parameterIndex).engineScale); }

//======================================================================================
// Text
//======================================================================================

/** The display text of a plain value: "2.50 kHz", "+3.5 dB", "L 30", "Gate 40 %", "1.5 s" ... */
juce::String formatValue (int parameterIndex, float plainValue);

/** Understands what formatValue() produces and what people type instead ("2.5k", "2k5", "-3,5db",
    "30L", "comp 40", "1.5s", choice names without regard to case or punctuation). Returns the plain
    value (not yet clamped to the range), or nothing if the text makes no sense for this parameter. */
std::optional<float> parseValue (int parameterIndex, const juce::String& text);

// The individual formatters, for read-outs that are not tied to a parameter.
juce::String formatPercent (double percent);
juce::String formatSignedPercent (double percent);
juce::String formatDecibels (double decibels);
juce::String formatFrequency (double hertz);
juce::String formatTime (double milliseconds);
juce::String formatPan (double pan);           // -100 .. +100
juce::String formatDynamics (double dynamics); // -100 .. +100
juce::String formatDegrees (double degrees);

//======================================================================================
// Modulation targets
//======================================================================================

/** The 81 entries of the "mod<n>_dst" choice: "None", "Global Mix", "Input Gain", "Output Gain",
    "Crossover 1" .. "Crossover 5", "Band 1 Drive" .. "Band 6 Tone Presence". The index is the
    ejder::target number. */
const juce::StringArray& modTargetNames();

/** The parameter a modulation target moves, or -1 for target::none / an invalid target. */
int parameterIndexForTarget (int target) noexcept;

/** The modulation target of a parameter, or ejder::target::none if it cannot be modulated. */
int targetForParameterIndex (int parameterIndex) noexcept;

//======================================================================================
// (De)serialisation of value sets: the "Parameters" tree used by the plugin state and by preset
// files, and the compact one-line form used for A/B slots.
//======================================================================================
namespace ids
{
inline const juce::Identifier parameters { "Parameters" };
inline const juce::Identifier param { "PARAM" };
inline const juce::Identifier id { "id" };
inline const juce::Identifier value { "value" };
} // namespace ids

/** <Parameters> <PARAM id="in_gain" value="0"/> ... </Parameters>, values in plain units written with
    the fewest digits that restore the same float. */
juce::ValueTree valuesToTree (const Values& values, bool includeBypass);

/** Overlays the values found in a "Parameters" tree onto `values` (entries the tree does not
    mention are left alone, so start from defaultValues() for a forward-compatible load). A value
    may be a number in plain units or any text parseValue() understands (a choice name, "2.5 kHz").
    Everything read is sanitised. Returns how many parameters were read; unknown IDs, unreadable
    and out-of-range values are described in `problems` if it is given. */
int valuesFromTree (const juce::ValueTree& parametersTree, Values& values, juce::StringArray* problems = nullptr);

/** "in_gain=0;out_gain=-2.5;..." (same contents as valuesToTree). */
juce::String valuesToString (const Values& values, bool includeBypass);
int valuesFromString (const juce::String& text, Values& values);

/** juce::ValueTree::fromXml() for XML from outside (sessions, preset files): text between the
    elements, which a ValueTree cannot hold, is dropped instead of tripping an assertion. */
juce::ValueTree treeFromXml (const juce::XmlElement& xml);

/** The shortest decimal text that converts back to exactly this float. */
juce::String floatToString (float value);

/** Strict number parser: the whole text must be one finite decimal number. */
std::optional<double> stringToNumber (const juce::String& text);

//======================================================================================
/** Every parameter of an APVTS resolved once, so that neither the audio thread nor the edit code
    ever needs a string lookup again. Construct it after the APVTS; it must not outlive it. */
class Bank
{
public:
    explicit Bank (juce::AudioProcessorValueTreeState&);

    juce::RangedAudioParameter& parameter (int parameterIndex) const noexcept { return *parameters[(size_t) parameterIndex]; }

    /** Current plain value. Lock-free; any thread. */
    float get (int parameterIndex) const noexcept { return raw[(size_t) parameterIndex]->load (std::memory_order_relaxed); }

    /** Current value of a choice / toggle / integer parameter, clamped to [0, numValues - 1] for choices. */
    int getIndex (int parameterIndex) const noexcept;
    bool getBool (int parameterIndex) const noexcept { return get (parameterIndex) >= 0.5f; }

    /** Reads all values. Lock-free; any thread. */
    void capture (Values& dest) const noexcept;

    /** The per-block snapshot: converts every parameter to engine units. Real-time safe: 185
        atomic loads, no allocation, no locks, no strings. */
    void fillEngineParams (ejder::EngineParams& dest) const noexcept;

private:
    std::array<juce::RangedAudioParameter*, (size_t) index::count> parameters {};
    std::array<std::atomic<float>*, (size_t) index::count> raw {};
};

} // namespace params
