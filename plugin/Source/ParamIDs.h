#pragma once

// Host parameter identifiers. These strings are saved in sessions and presets: never rename or
// reuse one. Ranges, defaults and skews are listed in docs/ARCHITECTURE.md ("Parameters").

#include <juce_core/juce_core.h>

namespace ParamIDs
{
// ---- per band: "band<1..6>_<suffix>" ---------------------------------------------------
namespace band
{
inline constexpr const char* style = "style";                // choice ejder::Style
inline constexpr const char* drive = "drive";                // percent
inline constexpr const char* mix = "mix";                    // percent
inline constexpr const char* level = "level";                // dB
inline constexpr const char* pan = "pan";                    // -100 .. 100
inline constexpr const char* width = "width";                // percent 0 .. 200
inline constexpr const char* feedback = "fb";                // percent
inline constexpr const char* feedbackFreq = "fb_freq";       // Hz
inline constexpr const char* dynamics = "dyn";               // -100 .. 100
inline constexpr const char* toneBass = "tone_bass";         // dB
inline constexpr const char* toneMid = "tone_mid";           // dB
inline constexpr const char* toneTreble = "tone_treble";     // dB
inline constexpr const char* tonePresence = "tone_presence"; // dB
inline constexpr const char* enabled = "enabled";            // bool
inline constexpr const char* mute = "mute";                  // bool
inline constexpr const char* solo = "solo";                  // bool
} // namespace band

/** bandIndex is zero-based (0 .. ejder::kMaxBands - 1). */
inline juce::String forBand (int bandIndex, const char* suffix)
{
    return "band" + juce::String (bandIndex + 1) + "_" + suffix;
}

// ---- global ---------------------------------------------------------------------------
inline constexpr const char* numBands = "num_bands";          // int 1 .. 6
inline constexpr const char* crossoverSlope = "xover_slope";  // choice ejder::CrossoverSlope
inline constexpr const char* crossoverMode = "xover_mode";    // choice ejder::CrossoverMode
inline constexpr const char* quality = "quality";             // choice ejder::Quality
inline constexpr const char* inputGain = "in_gain";           // dB
inline constexpr const char* outputGain = "out_gain";         // dB
inline constexpr const char* mix = "mix";                     // percent
inline constexpr const char* bypass = "bypass";               // bool (also the host bypass parameter)

/** Crossover frequency, index zero-based (0 .. ejder::kMaxCrossovers - 1): "xover<1..5>_freq". */
inline juce::String forCrossover (int index)
{
    return "xover" + juce::String (index + 1) + "_freq";
}

// ---- modulation -----------------------------------------------------------------------
namespace lfo
{
inline constexpr const char* shape = "shape";   // choice ejder::LfoShape
inline constexpr const char* sync = "sync";     // bool
inline constexpr const char* rate = "rate";     // Hz
inline constexpr const char* division = "div";  // choice ejder::kSyncDivisions
inline constexpr const char* phase = "phase";   // degrees 0 .. 360
} // namespace lfo

/** "lfo<1..4>_<suffix>", index zero-based. */
inline juce::String forLfo (int index, const char* suffix)
{
    return "lfo" + juce::String (index + 1) + "_" + suffix;
}

namespace env
{
inline constexpr const char* source = "source";       // choice ejder::EnvSource
inline constexpr const char* attack = "attack";       // ms
inline constexpr const char* release = "release";     // ms
inline constexpr const char* sensitivity = "sens";    // dB
} // namespace env

/** "env<1..2>_<suffix>", index zero-based. */
inline juce::String forEnv (int index, const char* suffix)
{
    return "env" + juce::String (index + 1) + "_" + suffix;
}

namespace mod
{
inline constexpr const char* source = "src";    // choice ejder::ModSource
inline constexpr const char* target = "dst";    // choice over ejder::target (81 entries)
inline constexpr const char* depth = "depth";   // -100 .. 100 percent
} // namespace mod

/** "mod<1..16>_<suffix>", index zero-based. */
inline juce::String forModSlot (int index, const char* suffix)
{
    return "mod" + juce::String (index + 1) + "_" + suffix;
}
} // namespace ParamIDs
