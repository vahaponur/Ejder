#include "Parameters.h"

#include <cmath>
#include <map>

namespace params
{
namespace
{
//======================================================================================
// Value grids
//
// A JUCE parameter stores whatever its range maps the host's normalised 0..1 float to. That float
// has 24 bits, so "3.5 dB" would come back as 3.5000010 and a saved value would not restore to
// itself. Every continuous parameter therefore snaps to a decimal grid that is far coarser than
// the resolution of the normalised float and far finer than anything audible: 0.01 for linear
// parameters, five significant digits for logarithmic ones. On such a grid
//     snap (fromNormalised (toNormalised (v))) == v      for every grid value v, bit for bit,
// which keeps the APVTS tree, the undo history, presets and host sessions exact.
//======================================================================================
enum class Grid { hundredths, fiveDigits, whole };

struct Mapping
{
    double lo = 0.0, hi = 1.0;
    double logRatio = 0.0; // ln (hi / lo) for logarithmic parameters, otherwise 0
    Grid grid = Grid::hundredths;

    float snap (double v) const noexcept
    {
        // written so that NaN falls into the first branch
        if (! (v > lo))
            return (float) lo;
        if (v >= hi)
            return (float) hi;

        double r = v;
        switch (grid)
        {
            case Grid::whole:
                r = std::round (v);
                break;

            case Grid::hundredths:
                r = std::round (v * 100.0) / 100.0;
                break;

            case Grid::fiveDigits:
            {
                // Powers of ten up to 1e22 are exact doubles, so multiplying and dividing by them
                // (never by their inexact reciprocals) gives the correctly rounded decimal.
                static constexpr double tens[] = { 1.0, 1.0e1, 1.0e2, 1.0e3, 1.0e4, 1.0e5, 1.0e6, 1.0e7, 1.0e8, 1.0e9, 1.0e10 };
                const int shift = juce::jlimit (-10, 10, 4 - (int) std::floor (std::log10 (v)));
                r = shift >= 0 ? std::round (v * tens[shift]) / tens[shift]
                               : std::round (v / tens[-shift]) * tens[-shift];
                break;
            }
        }

        return (float) juce::jlimit (lo, hi, r);
    }

    float fromNormalised (float n) const noexcept
    {
        if (! (n > 0.0f))
            return (float) lo;
        if (n >= 1.0f)
            return (float) hi;

        const double x = (double) n;
        return (float) (logRatio > 0.0 ? lo * std::exp (logRatio * x) : lo + (hi - lo) * x);
    }

    float toNormalised (float v) const noexcept
    {
        const double x = (double) v;
        if (! (x > lo))
            return 0.0f;
        if (x >= hi)
            return 1.0f;

        return (float) (logRatio > 0.0 ? std::log (x / lo) / logRatio : (x - lo) / (hi - lo));
    }
};

Mapping mappingOf (const Definition& d) noexcept
{
    Mapping m;
    m.lo = (double) d.min;
    m.hi = (double) d.max;
    m.logRatio = d.logarithmic ? std::log (m.hi / m.lo) : 0.0;
    m.grid = d.isDiscrete() ? Grid::whole : (d.logarithmic ? Grid::fiveDigits : Grid::hundredths);
    return m;
}

juce::NormalisableRange<float> rangeOf (const Definition& d)
{
    // The mapping runs in double precision: with the grid above that makes the round trip through
    // the normalised float exact (see the comment at the top of this file).
    const auto m = mappingOf (d);
    return { d.min, d.max,
             [m] (float, float, float normalised) { return m.fromNormalised (normalised); },
             [m] (float, float, float plain) { return m.toNormalised (plain); },
             [m] (float, float, float plain) { return m.snap ((double) plain); } };
}

//======================================================================================
// Number formatting (juce::String's conversions do not depend on the C locale)
//======================================================================================
double roundTo (double value, int decimals) noexcept
{
    static constexpr double scale[] = { 1.0, 10.0, 100.0, 1000.0 };
    const double s = scale[juce::jlimit (0, 3, decimals)];
    const double r = std::round (value * s) / s;
    return juce::exactlyEqual (r, 0.0) ? 0.0 : r; // never "-0.0"
}

juce::String fixed (double value, int decimals)
{
    const double r = roundTo (value, decimals);
    return decimals <= 0 ? juce::String ((juce::int64) std::llround (r)) : juce::String (r, decimals);
}

/** At most maxDecimals and at least minDecimals decimals: trailing zeros beyond the minimum are dropped. */
juce::String trimmed (double value, int maxDecimals, int minDecimals)
{
    auto text = fixed (value, maxDecimals);

    for (int d = maxDecimals; d > minDecimals && text.endsWithChar ('0'); --d)
        text = text.dropLastCharacters (1);

    return text.endsWithChar ('.') ? text.dropLastCharacters (1) : text;
}

/** Three significant digits for 0.01 .. 999 ("0.012", "0.25", "1.00", "12.5", "120"). */
juce::String threeDigits (double value)
{
    if (value < 0.9995)
        return trimmed (value, 3, 2); // slow LFO rates
    if (value < 9.995)
        return fixed (value, 2);
    if (value < 99.95)
        return fixed (value, 1);
    return fixed (value, 0);
}

const juce::String& degreeSign()
{
    static const juce::String sign (juce::CharPointer_UTF8 ("\xc2\xb0"));
    return sign;
}

//======================================================================================
// Parsing
//======================================================================================

/** The first number found in a text, plus the letters around it for unit detection. */
struct Number
{
    double value = 0.0;
    juce::String before, after; // lower-case, white space removed
};

std::optional<Number> findNumber (const juce::String& text)
{
    // hosts hand over whatever the user typed: keep the work bounded
    const auto s = text.substring (0, 64).toLowerCase().replaceCharacter ((juce::juce_wchar) 0x2212, '-').toStdString();
    const int length = (int) s.size();

    const auto isDigit = [&] (int i) { return i < length && s[(size_t) i] >= '0' && s[(size_t) i] <= '9'; };
    const auto isSeparator = [&] (int i) { return i < length && (s[(size_t) i] == '.' || s[(size_t) i] == ','); };
    const auto squeezed = [] (const std::string& part) { return juce::String (part).removeCharacters (" \t\r\n"); };

    for (int start = 0; start < length; ++start)
    {
        int i = start;
        const bool negative = s[(size_t) i] == '-';
        if (negative || s[(size_t) i] == '+')
            ++i;

        if (! (isDigit (i) || (isSeparator (i) && isDigit (i + 1))))
            continue;

        std::string digits (negative ? "-" : "");
        while (isDigit (i))
            digits += s[(size_t) i++];

        if (isSeparator (i) && isDigit (i + 1)) // a decimal point or a decimal comma
        {
            digits += '.';
            ++i;
            while (isDigit (i))
                digits += s[(size_t) i++];
        }

        Number n;
        n.value = juce::String (digits).getDoubleValue();
        n.before = squeezed (s.substr (0, (size_t) start));
        n.after = squeezed (s.substr ((size_t) i));

        if (! negative && n.before.endsWithChar ('-')) // "- 30"
            n.value = -n.value;

        if (! std::isfinite (n.value))
            return {};
        return n;
    }

    return {};
}

std::optional<double> parsePlainNumber (const juce::String& text)
{
    if (const auto n = findNumber (text))
        return n->value;
    return {};
}

std::optional<double> parseFrequency (const juce::String& text)
{
    const auto n = findNumber (text);
    if (! n)
        return {};

    if (! n->after.startsWithChar ('k'))
        return n->value;

    // "2.5k", "2.5 kHz" and the schematic notation "2k5"
    const auto fraction = n->after.substring (1).initialSectionContainingOnly ("0123456789");
    const double sign = n->value < 0.0 ? -1.0 : 1.0;
    const double extra = fraction.isEmpty() ? 0.0 : ("0." + fraction).getDoubleValue();
    return (n->value + sign * extra) * 1000.0;
}

std::optional<double> parseTime (const juce::String& text)
{
    const auto n = findNumber (text);
    if (! n)
        return {};

    if (n->after.startsWith ("ms"))
        return n->value;
    if (n->after.startsWithChar ('s'))
        return n->value * 1000.0;
    return n->value; // no unit: milliseconds
}

juce::String lettersOf (const juce::String& text)
{
    return text.substring (0, 64).toLowerCase().retainCharacters ("abcdefghijklmnopqrstuvwxyz");
}

std::optional<double> parsePan (const juce::String& text)
{
    const auto letters = lettersOf (text);
    const auto n = findNumber (text);

    if (letters.startsWithChar ('c') || letters.startsWith ("mid"))
        return 0.0;
    if (letters.startsWithChar ('l'))
        return n ? -std::abs (n->value) : -100.0;
    if (letters.startsWithChar ('r'))
        return n ? std::abs (n->value) : 100.0;
    if (n)
        return n->value;
    return {};
}

std::optional<double> parseDynamics (const juce::String& text)
{
    const auto letters = lettersOf (text);
    const auto n = findNumber (text);

    if (letters.startsWith ("off") || letters.startsWith ("none"))
        return 0.0;
    if (! n)
        return {};
    if (letters.startsWithChar ('g') || letters.startsWith ("exp"))
        return -std::abs (n->value);
    if (letters.startsWithChar ('c'))
        return std::abs (n->value);
    return n->value;
}

std::optional<double> parseToggle (const juce::String& text)
{
    const auto letters = lettersOf (text);

    if (letters == "on" || letters == "yes" || letters == "true" || letters == "enabled" || letters == "active")
        return 1.0;
    if (letters == "off" || letters == "no" || letters == "false" || letters == "disabled")
        return 0.0;
    if (const auto n = findNumber (text))
        return std::abs (n->value) >= 0.5 ? 1.0 : 0.0;
    return {};
}

/** Lower case without spaces, hyphens and brackets: "Band 1 Drive" -> "band1drive", "Eco (1x)" -> "eco1x".
    Slash, dot and ampersand stay because "1/4", "1/4." and "S&H" need them. */
juce::String squash (const juce::String& text)
{
    return text.substring (0, 64).toLowerCase().retainCharacters ("abcdefghijklmnopqrstuvwxyz0123456789/.&");
}

std::optional<double> parseChoice (const juce::StringArray& choices, const juce::String& text)
{
    const auto wanted = text.trim();
    if (wanted.isEmpty())
        return {};

    int exactMatch = choices.indexOf (wanted);
    if (exactMatch < 0)
        exactMatch = choices.indexOf (wanted, true);
    if (exactMatch >= 0)
        return (double) exactMatch;

    const auto key = squash (wanted);
    if (key.isEmpty())
        return {};

    // exact after squashing, then a unique beginning ("24" -> "24 dB/oct", "lin" -> "Linear Phase"),
    // then a unique fragment ("2x" -> "Normal (2x)")
    int prefixMatch = -1, numPrefixMatches = 0, fragmentMatch = -1, numFragmentMatches = 0;

    for (int i = 0; i < choices.size(); ++i)
    {
        const auto candidate = squash (choices[i]);

        if (candidate == key)
            return (double) i;

        if (candidate.startsWith (key))
        {
            prefixMatch = i;
            ++numPrefixMatches;
        }

        if (candidate.contains (key))
        {
            fragmentMatch = i;
            ++numFragmentMatches;
        }
    }

    if (numPrefixMatches == 1)
        return (double) prefixMatch;
    if (numFragmentMatches == 1)
        return (double) fragmentMatch;
    return {};
}

//======================================================================================
// The table
//======================================================================================
Definition number (const juce::String& id, const juce::String& name, const juce::String& group, Kind kind,
                   float lo, float hi, float defaultValue, float engineScale = 1.0f, bool logarithmic = false)
{
    Definition d;
    d.id = id;
    d.name = name;
    d.group = group;
    d.kind = kind;
    d.min = lo;
    d.max = hi;
    d.defaultValue = defaultValue;
    d.engineScale = engineScale;
    d.logarithmic = logarithmic;
    return d;
}

Definition choice (const juce::String& id, const juce::String& name, const juce::String& group,
                   const juce::StringArray& choices, int defaultIndex)
{
    auto d = number (id, name, group, Kind::choice, 0.0f, (float) (choices.size() - 1), (float) defaultIndex);
    d.choices = choices;
    return d;
}

Definition toggle (const juce::String& id, const juce::String& name, const juce::String& group, bool defaultState)
{
    return number (id, name, group, Kind::toggle, 0.0f, 1.0f, defaultState ? 1.0f : 0.0f);
}

template <size_t size>
juce::StringArray namesOf (const char* const (&names)[size])
{
    juce::StringArray result;
    for (const auto* n : names)
        result.add (n);
    return result;
}

std::vector<Definition> buildDefinitions()
{
    std::vector<Definition> defs;
    defs.reserve ((size_t) index::count);

    juce::StringArray styleNames, divisionNames;
    for (const auto& style : ejder::kStyleInfo)
        styleNames.add (style.name);
    for (const auto& division : ejder::kSyncDivisions)
        divisionNames.add (division.name);

    const auto lfoShapeNames = namesOf (ejder::kLfoShapeNames);
    const auto envSourceNames = namesOf (ejder::kEnvSourceNames);
    const auto modSourceNames = namesOf (ejder::kModSourceNames);

    //---- Global -----------------------------------------------------------------------
    {
        const juce::String group ("Global");
        defs.push_back (number (ParamIDs::inputGain, "Input Gain", group, Kind::decibels, -24.0f, 24.0f, 0.0f));
        defs.push_back (number (ParamIDs::outputGain, "Output Gain", group, Kind::decibels, -24.0f, 24.0f, 0.0f));
        defs.push_back (number (ParamIDs::mix, "Mix", group, Kind::percent, 0.0f, 100.0f, 100.0f, 100.0f));

        auto bypass = toggle (ParamIDs::bypass, "Bypass", group, false);
        bypass.storedInPresets = false; // belongs to the session, not to the sound
        defs.push_back (bypass);

        // Quality and crossover mode change the plugin's latency. Automating them would make the
        // host re-compensate in the middle of playback, so they are parameters but not automatable.
        auto quality = choice (ParamIDs::quality, "Quality", group, { "Eco (1x)", "Normal (2x)", "High (4x)", "Ultra (8x)" }, (int) ejder::Quality::x2);
        quality.automatable = false;
        defs.push_back (quality);
    }

    //---- Crossover --------------------------------------------------------------------
    {
        const juce::String group ("Crossover");
        defs.push_back (number (ParamIDs::numBands, "Bands", group, Kind::integer, 1.0f, (float) ejder::kMaxBands, 1.0f));

        static constexpr float defaultFrequencies[ejder::kMaxCrossovers] = { 120.0f, 500.0f, 2000.0f, 6000.0f, 12000.0f };
        for (int i = 0; i < ejder::kMaxCrossovers; ++i)
            defs.push_back (number (ParamIDs::forCrossover (i), "Crossover " + juce::String (i + 1), group, Kind::frequency,
                                    (float) ejder::kMinCrossoverHz, (float) ejder::kMaxCrossoverHz, defaultFrequencies[i], 1.0f, true));

        defs.push_back (choice (ParamIDs::crossoverSlope, "Crossover Slope", group,
                                { "6 dB/oct", "12 dB/oct", "24 dB/oct", "48 dB/oct" }, (int) ejder::CrossoverSlope::dB24));

        auto mode = choice (ParamIDs::crossoverMode, "Crossover Mode", group, { "Minimum Phase", "Linear Phase" }, (int) ejder::CrossoverMode::MinimumPhase);
        mode.automatable = false;
        defs.push_back (mode);
    }

    //---- Bands ------------------------------------------------------------------------
    for (int b = 0; b < ejder::kMaxBands; ++b)
    {
        const juce::String group ("Band " + juce::String (b + 1));
        const juce::String prefix ("B" + juce::String (b + 1) + " ");
        const auto id = [b] (const char* suffix) { return ParamIDs::forBand (b, suffix); };
        namespace s = ParamIDs::band;

        defs.push_back (choice (id (s::style), prefix + "Style", group, styleNames, (int) ejder::Style::WarmPentode));
        defs.push_back (number (id (s::drive), prefix + "Drive", group, Kind::percent, 0.0f, 100.0f, 0.0f, 100.0f));
        defs.push_back (number (id (s::mix), prefix + "Mix", group, Kind::percent, 0.0f, 100.0f, 100.0f, 100.0f));
        defs.push_back (number (id (s::level), prefix + "Level", group, Kind::decibels, -24.0f, 24.0f, 0.0f));
        defs.push_back (number (id (s::pan), prefix + "Pan", group, Kind::pan, -100.0f, 100.0f, 0.0f, 100.0f));
        defs.push_back (number (id (s::width), prefix + "Width", group, Kind::percent, 0.0f, 200.0f, 100.0f, 100.0f));
        defs.push_back (number (id (s::feedback), prefix + "Feedback", group, Kind::percent, 0.0f, 100.0f, 0.0f, 100.0f));
        defs.push_back (number (id (s::feedbackFreq), prefix + "Feedback Freq", group, Kind::frequency, 20.0f, 20000.0f, 250.0f, 1.0f, true));
        defs.push_back (number (id (s::dynamics), prefix + "Dynamics", group, Kind::dynamics, -100.0f, 100.0f, 0.0f, 100.0f));
        defs.push_back (number (id (s::toneBass), prefix + "Tone Bass", group, Kind::decibels, -12.0f, 12.0f, 0.0f));
        defs.push_back (number (id (s::toneMid), prefix + "Tone Mid", group, Kind::decibels, -12.0f, 12.0f, 0.0f));
        defs.push_back (number (id (s::toneTreble), prefix + "Tone Treble", group, Kind::decibels, -12.0f, 12.0f, 0.0f));
        defs.push_back (number (id (s::tonePresence), prefix + "Tone Presence", group, Kind::decibels, -12.0f, 12.0f, 0.0f));
        defs.push_back (toggle (id (s::enabled), prefix + "Enabled", group, true));
        defs.push_back (toggle (id (s::mute), prefix + "Mute", group, false));
        defs.push_back (toggle (id (s::solo), prefix + "Solo", group, false));
    }

    //---- LFOs -------------------------------------------------------------------------
    for (int i = 0; i < ejder::kNumLfos; ++i)
    {
        const juce::String group ("LFO " + juce::String (i + 1));
        const juce::String prefix (group + " ");
        const auto id = [i] (const char* suffix) { return ParamIDs::forLfo (i, suffix); };
        namespace s = ParamIDs::lfo;

        defs.push_back (choice (id (s::shape), prefix + "Shape", group, lfoShapeNames, (int) ejder::LfoShape::Sine));
        defs.push_back (toggle (id (s::sync), prefix + "Sync", group, false));
        defs.push_back (number (id (s::rate), prefix + "Rate", group, Kind::frequency, 0.01f, 40.0f, 1.0f, 1.0f, true));
        defs.push_back (choice (id (s::division), prefix + "Division", group, divisionNames, 8)); // "1/4"
        defs.push_back (number (id (s::phase), prefix + "Phase", group, Kind::degrees, 0.0f, 360.0f, 0.0f, 360.0f));
    }

    //---- Envelope followers -----------------------------------------------------------
    for (int i = 0; i < ejder::kNumEnvelopes; ++i)
    {
        const juce::String group ("Envelope " + juce::String (i + 1));
        const juce::String prefix ("Env " + juce::String (i + 1) + " ");
        const auto id = [i] (const char* suffix) { return ParamIDs::forEnv (i, suffix); };
        namespace s = ParamIDs::env;

        defs.push_back (choice (id (s::source), prefix + "Source", group, envSourceNames, (int) ejder::EnvSource::Input));
        defs.push_back (number (id (s::attack), prefix + "Attack", group, Kind::time, 0.1f, 500.0f, 10.0f, 1.0f, true));
        defs.push_back (number (id (s::release), prefix + "Release", group, Kind::time, 5.0f, 5000.0f, 200.0f, 1.0f, true));
        defs.push_back (number (id (s::sensitivity), prefix + "Sensitivity", group, Kind::decibels, -24.0f, 24.0f, 0.0f));
    }

    //---- Modulation slots -------------------------------------------------------------
    for (int i = 0; i < ejder::kNumModSlots; ++i)
    {
        const juce::String group ("Modulation");
        const juce::String prefix ("Mod " + juce::String (i + 1) + " ");
        const auto id = [i] (const char* suffix) { return ParamIDs::forModSlot (i, suffix); };
        namespace s = ParamIDs::mod;

        defs.push_back (choice (id (s::source), prefix + "Source", group, modSourceNames, (int) ejder::ModSource::None));
        defs.push_back (choice (id (s::target), prefix + "Target", group, modTargetNames(), ejder::target::none));
        defs.push_back (number (id (s::depth), prefix + "Depth", group, Kind::signedPercent, -100.0f, 100.0f, 0.0f, 100.0f));
    }

    jassert ((int) defs.size() == index::count);
    return defs;
}

//======================================================================================
// JUCE parameter objects
//======================================================================================
juce::String limited (const juce::String& text, int maximumLength)
{
    return maximumLength > 0 ? text.substring (0, maximumLength) : text;
}

std::unique_ptr<juce::RangedAudioParameter> makeParameter (int parameterIndex)
{
    const auto& d = definition (parameterIndex);
    const juce::ParameterID id { d.id, 1 };

    // What the user types into a host is parsed leniently; text that makes no sense gives the default.
    const auto textToValue = [parameterIndex] (const juce::String& text)
    {
        return parseValue (parameterIndex, text).value_or (definition (parameterIndex).defaultValue);
    };

    // One formatter for every kind of parameter, so hosts, presets and the editor show the same text.
    const auto valueToText = [parameterIndex] (float plainValue, int maximumLength)
    {
        return limited (formatValue (parameterIndex, plainValue), maximumLength);
    };

    switch (d.kind)
    {
        case Kind::choice:
            return std::make_unique<juce::AudioParameterChoice> (id, d.name, d.choices, (int) d.defaultValue,
                                                                 juce::AudioParameterChoiceAttributes()
                                                                     .withAutomatable (d.automatable)
                                                                     .withStringFromValueFunction ([valueToText] (int choiceIndex, int maximumLength) { return valueToText ((float) choiceIndex, maximumLength); })
                                                                     .withValueFromStringFunction ([textToValue] (const juce::String& text) { return juce::roundToInt (textToValue (text)); }));

        case Kind::toggle:
            return std::make_unique<juce::AudioParameterBool> (id, d.name, d.defaultValue >= 0.5f,
                                                               juce::AudioParameterBoolAttributes()
                                                                   .withAutomatable (d.automatable)
                                                                   .withStringFromValueFunction ([valueToText] (bool state, int maximumLength) { return valueToText (state ? 1.0f : 0.0f, maximumLength); })
                                                                   .withValueFromStringFunction ([textToValue] (const juce::String& text) { return textToValue (text) >= 0.5f; }));

        case Kind::integer:
            return std::make_unique<juce::AudioParameterInt> (id, d.name, (int) d.min, (int) d.max, (int) d.defaultValue,
                                                              juce::AudioParameterIntAttributes()
                                                                  .withAutomatable (d.automatable)
                                                                  .withStringFromValueFunction ([valueToText] (int value, int maximumLength) { return valueToText ((float) value, maximumLength); })
                                                                  .withValueFromStringFunction ([textToValue] (const juce::String& text) { return juce::roundToInt (textToValue (text)); }));

        case Kind::percent:
        case Kind::signedPercent:
        case Kind::decibels:
        case Kind::frequency:
        case Kind::time:
        case Kind::pan:
        case Kind::dynamics:
        case Kind::degrees:
            break;
    }

    // The unit is part of the text ("120 Hz"), so the parameter has no separate label: hosts that
    // append the label would otherwise show the unit twice.
    return std::make_unique<juce::AudioParameterFloat> (id, d.name, rangeOf (d), d.defaultValue,
                                                        juce::AudioParameterFloatAttributes()
                                                            .withAutomatable (d.automatable)
                                                            .withStringFromValueFunction (valueToText)
                                                            .withValueFromStringFunction (textToValue));
}

/** Clamped, never-undefined float -> index conversion (a float -> int cast of NaN or of a huge
    value would be undefined behaviour). */
int toIndex (float value, int maxIndex) noexcept
{
    if (! (value > 0.0f))
        return 0;
    if (value >= (float) maxIndex)
        return maxIndex;
    return (int) (value + 0.5f);
}

double clamped (double value, double lo, double hi) noexcept
{
    return value >= lo ? (value <= hi ? value : hi) : lo; // NaN gives lo
}
} // namespace

//======================================================================================
const std::vector<Definition>& definitions()
{
    static const std::vector<Definition> defs = buildDefinitions();
    return defs;
}

int indexOf (const juce::String& parameterID)
{
    static const auto lookup = []
    {
        std::map<juce::String, int> map;
        const auto& defs = definitions();
        for (int i = 0; i < (int) defs.size(); ++i)
            map[defs[(size_t) i].id] = i;
        return map;
    }();

    const auto found = lookup.find (parameterID);
    return found != lookup.end() ? found->second : -1;
}

juce::AudioProcessorValueTreeState::ParameterLayout createLayout()
{
    juce::AudioProcessorValueTreeState::ParameterLayout layout;
    std::unique_ptr<juce::AudioProcessorParameterGroup> group;

    for (int i = 0; i < index::count; ++i)
    {
        const auto& d = definition (i);

        if (group == nullptr || group->getName() != d.group)
        {
            if (group != nullptr)
                layout.add (std::move (group));

            // group IDs: "global", "crossover", "band1", "lfo1", "envelope1", "modulation"
            group = std::make_unique<juce::AudioProcessorParameterGroup> (d.group.toLowerCase().removeCharacters (" "), d.group, " | ");
        }

        group->addChild (makeParameter (i));
    }

    if (group != nullptr)
        layout.add (std::move (group));

    return layout;
}

//======================================================================================
const Values& defaultValues()
{
    static const Values values = []
    {
        Values v {};
        for (int i = 0; i < index::count; ++i)
            v[(size_t) i] = definition (i).defaultValue;
        return v;
    }();

    return values;
}

float sanitise (int parameterIndex, double plainValue) noexcept
{
    const auto& d = definition (parameterIndex);
    return std::isfinite (plainValue) ? mappingOf (d).snap (plainValue) : d.defaultValue;
}

//======================================================================================
juce::String formatPercent (double percent) { return trimmed (percent, 1, 0) + " %"; }

juce::String formatSignedPercent (double percent)
{
    return (roundTo (percent, 1) > 0.0 ? "+" : "") + trimmed (percent, 1, 0) + " %";
}

juce::String formatDecibels (double decibels)
{
    return (roundTo (decibels, 1) > 0.0 ? "+" : "") + fixed (decibels, 1) + " dB";
}

juce::String formatFrequency (double hertz)
{
    return hertz < 999.5 ? threeDigits (hertz) + " Hz" : threeDigits (hertz / 1000.0) + " kHz";
}

juce::String formatTime (double milliseconds)
{
    if (milliseconds >= 999.5)
        return trimmed (milliseconds / 1000.0, 2, 1) + " s";
    if (milliseconds < 9.995)
        return trimmed (milliseconds, 2, 1) + " ms";
    if (milliseconds < 99.95)
        return trimmed (milliseconds, 1, 0) + " ms";
    return fixed (milliseconds, 0) + " ms";
}

juce::String formatPan (double pan)
{
    const auto amount = std::llround (pan);
    if (amount == 0)
        return "C";
    return (amount < 0 ? "L " : "R ") + juce::String ((juce::int64) std::llabs (amount));
}

juce::String formatDynamics (double dynamics)
{
    const auto amount = std::llround (dynamics);
    if (amount == 0)
        return "Off";
    return (amount < 0 ? "Gate " : "Comp ") + juce::String ((juce::int64) std::llabs (amount)) + " %";
}

juce::String formatDegrees (double degrees) { return trimmed (degrees, 1, 0) + degreeSign(); }

juce::String formatValue (int parameterIndex, float plainValue)
{
    const auto& d = definition (parameterIndex);
    const double v = (double) plainValue;

    switch (d.kind)
    {
        case Kind::percent:       return formatPercent (v);
        case Kind::signedPercent: return formatSignedPercent (v);
        case Kind::decibels:      return formatDecibels (v);
        case Kind::frequency:     return formatFrequency (v);
        case Kind::time:          return formatTime (v);
        case Kind::pan:           return formatPan (v);
        case Kind::dynamics:      return formatDynamics (v);
        case Kind::degrees:       return formatDegrees (v);
        case Kind::integer:       return juce::String (toIndex (plainValue, (int) d.max));
        case Kind::choice:        return d.choices[toIndex (plainValue, d.choices.size() - 1)];
        case Kind::toggle:        return plainValue >= 0.5f ? "On" : "Off";
    }

    return {};
}

std::optional<float> parseValue (int parameterIndex, const juce::String& text)
{
    const auto& d = definition (parameterIndex);
    std::optional<double> value;

    switch (d.kind)
    {
        case Kind::percent:
        case Kind::signedPercent:
        case Kind::decibels:
        case Kind::degrees:   value = parsePlainNumber (text); break;
        case Kind::integer:   value = parsePlainNumber (text); if (value) value = std::round (*value); break;
        case Kind::frequency: value = parseFrequency (text); break;
        case Kind::time:      value = parseTime (text); break;
        case Kind::pan:       value = parsePan (text); break;
        case Kind::dynamics:  value = parseDynamics (text); break;
        case Kind::choice:    value = parseChoice (d.choices, text); break;
        case Kind::toggle:    value = parseToggle (text); break;
    }

    if (! value || ! std::isfinite (*value))
        return {};

    // keep the conversion to float defined for absurd input; the caller clamps to the real range
    return (float) juce::jlimit (-1.0e9, 1.0e9, *value);
}

//======================================================================================
const juce::StringArray& modTargetNames()
{
    static const juce::StringArray names = []
    {
        juce::StringArray n;
        n.ensureStorageAllocated (ejder::target::count);
        n.add ("None");
        n.add ("Global Mix");
        n.add ("Input Gain");
        n.add ("Output Gain");

        for (int c = 0; c < ejder::kMaxCrossovers; ++c)
            n.add ("Crossover " + juce::String (c + 1));

        for (int b = 0; b < ejder::kMaxBands; ++b)
            for (const auto* targetName : ejder::kBandTargetNames)
                n.add ("Band " + juce::String (b + 1) + " " + targetName);

        jassert (n.size() == ejder::target::count);
        return n;
    }();

    return names;
}

int parameterIndexForTarget (int target) noexcept
{
    namespace t = ejder::target;

    if (target == t::globalMix)  return index::mix;
    if (target == t::inputGain)  return index::inputGain;
    if (target == t::outputGain) return index::outputGain;
    if (t::isCrossover (target)) return index::crossover (target - t::firstCrossover);
    if (t::isBand (target))      return index::band (t::bandIndexOf (target), fieldOf (t::bandTargetOf (target)));
    return -1;
}

int targetForParameterIndex (int parameterIndex) noexcept
{
    namespace t = ejder::target;

    if (parameterIndex == index::mix)        return t::globalMix;
    if (parameterIndex == index::inputGain)  return t::inputGain;
    if (parameterIndex == index::outputGain) return t::outputGain;

    if (parameterIndex >= index::firstCrossover && parameterIndex < index::firstCrossover + ejder::kMaxCrossovers)
        return t::crossover (parameterIndex - index::firstCrossover);

    if (parameterIndex >= index::firstBand && parameterIndex < index::firstLfo)
    {
        const int bandIndex = (parameterIndex - index::firstBand) / kNumBandFields;
        const int field = (parameterIndex - index::firstBand) % kNumBandFields;

        // the twelve fields after "style" are the twelve band targets, in the same order
        if (field >= 1 && field <= ejder::kNumBandTargets)
            return t::band (bandIndex, (ejder::BandTarget) (field - 1));
    }

    return t::none;
}

//======================================================================================
juce::String floatToString (float value)
{
    if (! std::isfinite (value))
        return "0";

    if (juce::exactlyEqual (value, std::round (value)) && std::abs (value) < 1.0e9f)
        return juce::String ((juce::int64) value);

    // Parameter values sit on decimal grids, so a handful of decimals nearly always suffices.
    for (int decimals = 1; decimals <= 12; ++decimals)
    {
        const juce::String text ((double) value, decimals);

        if (juce::exactlyEqual ((float) text.getDoubleValue(), value))
            return text;
    }

    return juce::String ((double) value, 9, true); // very small numbers: scientific notation is exact with 9 digits
}

std::optional<double> stringToNumber (const juce::String& text)
{
    const auto s = text.trim().toStdString();
    if (s.empty() || s.size() > 40)
        return {};

    // [sign] digits [. digits] [e [sign] digits], with at least one digit in the mantissa
    size_t i = 0;
    const auto digits = [&]
    {
        const size_t start = i;
        while (i < s.size() && s[i] >= '0' && s[i] <= '9')
            ++i;
        return i - start;
    };

    if (s[i] == '+' || s[i] == '-')
        ++i;

    size_t mantissaDigits = digits();
    if (i < s.size() && s[i] == '.')
    {
        ++i;
        mantissaDigits += digits();
    }

    if (mantissaDigits == 0)
        return {};

    if (i < s.size() && (s[i] == 'e' || s[i] == 'E'))
    {
        ++i;
        if (i < s.size() && (s[i] == '+' || s[i] == '-'))
            ++i;
        if (digits() == 0)
            return {};
    }

    if (i != s.size())
        return {};

    const double value = juce::String (s).getDoubleValue();
    if (! std::isfinite (value))
        return {};
    return value;
}

namespace
{
void removeTextElements (juce::XmlElement& xml)
{
    xml.deleteAllTextElements();

    for (auto* child : xml.getChildIterator())
        removeTextElements (*child);
}
} // namespace

juce::ValueTree treeFromXml (const juce::XmlElement& xml)
{
    if (xml.isTextElement())
        return {};

    juce::XmlElement elementsOnly (xml);
    removeTextElements (elementsOnly);
    return juce::ValueTree::fromXml (elementsOnly);
}

juce::ValueTree valuesToTree (const Values& values, bool includeBypass)
{
    juce::ValueTree tree (ids::parameters);

    for (int i = 0; i < index::count; ++i)
    {
        const auto& d = definition (i);

        if (! includeBypass && ! d.storedInPresets)
            continue;

        juce::ValueTree child (ids::param);
        child.setProperty (ids::id, d.id, nullptr);
        child.setProperty (ids::value, floatToString (values[(size_t) i]), nullptr);
        tree.appendChild (child, nullptr);
    }

    return tree;
}

namespace
{
/** One "id = value" pair of a state, a preset or an A/B slot. */
bool readEntry (const juce::String& id, const juce::String& valueText, Values& values, juce::StringArray* problems)
{
    const int parameterIndex = indexOf (id);

    if (parameterIndex < 0)
    {
        // an ID from a newer version (or garbage): skipping it is what makes loading forward compatible
        if (problems != nullptr)
            problems->add ("unknown parameter \"" + id.substring (0, 40) + "\"");
        return false;
    }

    // A plain number is always a value in real-world units (for choices: the index). Anything else
    // is display text: a choice name such as "Smooth Tape" or "1/4", or a value with a unit.
    std::optional<double> value = stringToNumber (valueText);

    if (! value)
        if (const auto parsed = parseValue (parameterIndex, valueText))
            value = (double) *parsed;

    const auto& d = definition (parameterIndex);

    if (! value)
    {
        if (problems != nullptr)
            problems->add (d.id + ": cannot read \"" + valueText.substring (0, 40) + "\"");
        return false;
    }

    if (problems != nullptr && (*value < (double) d.min - 1.0e-6 || *value > (double) d.max + 1.0e-6))
        problems->add (d.id + ": " + juce::String (*value) + " is outside " + juce::String (d.min) + " .. " + juce::String (d.max));

    values[(size_t) parameterIndex] = sanitise (parameterIndex, *value);
    return true;
}
} // namespace

int valuesFromTree (const juce::ValueTree& parametersTree, Values& values, juce::StringArray* problems)
{
    int numRead = 0;

    for (const auto& child : parametersTree)
    {
        if (! child.hasType (ids::param) || ! child.hasProperty (ids::id) || ! child.hasProperty (ids::value))
            continue;

        if (readEntry (child[ids::id].toString(), child[ids::value].toString(), values, problems))
            ++numRead;
    }

    return numRead;
}

juce::String valuesToString (const Values& values, bool includeBypass)
{
    juce::String text;
    text.preallocateBytes (4096);

    for (int i = 0; i < index::count; ++i)
    {
        const auto& d = definition (i);

        if (! includeBypass && ! d.storedInPresets)
            continue;

        if (text.isNotEmpty())
            text << ';';

        text << d.id << '=' << floatToString (values[(size_t) i]);
    }

    return text;
}

int valuesFromString (const juce::String& text, Values& values)
{
    int numRead = 0;

    for (const auto& entry : juce::StringArray::fromTokens (text, ";", ""))
    {
        const int separator = entry.indexOfChar ('=');

        if (separator > 0 && readEntry (entry.substring (0, separator).trim(), entry.substring (separator + 1), values, nullptr))
            ++numRead;
    }

    return numRead;
}

//======================================================================================
Bank::Bank (juce::AudioProcessorValueTreeState& state)
{
    for (int i = 0; i < index::count; ++i)
    {
        const auto& id = definition (i).id;
        parameters[(size_t) i] = state.getParameter (id);
        raw[(size_t) i] = state.getRawParameterValue (id);

        // the layout is generated from the same table, so a miss can only be a programming error
        jassert (parameters[(size_t) i] != nullptr && raw[(size_t) i] != nullptr);
    }
}

int Bank::getIndex (int parameterIndex) const noexcept
{
    const auto& d = definition (parameterIndex);
    const int lowest = (int) d.min;
    return lowest + toIndex (get (parameterIndex) - d.min, (int) d.max - lowest);
}

void Bank::capture (Values& dest) const noexcept
{
    for (size_t i = 0; i < dest.size(); ++i)
        dest[i] = raw[i]->load (std::memory_order_relaxed);
}

void Bank::fillEngineParams (ejder::EngineParams& dest) const noexcept
{
    // Division, not multiplication by a reciprocal: 35 / 100 is the double nearest to 0.35 and
    // 100 / 100 is exactly 1, so "0 %" and "100 %" reach the engine as exactly 0 and 1 (the engine
    // switches its nonlinear section out of the path when drive and feedback are exactly 0).
    const auto scaled = [this] (int i, double scale, double lo, double hi) noexcept
    {
        return clamped ((double) raw[(size_t) i]->load (std::memory_order_relaxed) / scale, lo, hi);
    };
    const auto plain = [&scaled] (int i, double lo, double hi) noexcept { return scaled (i, 1.0, lo, hi); };
    const auto flag = [this] (int i) noexcept { return raw[(size_t) i]->load (std::memory_order_relaxed) >= 0.5f; };
    const auto choiceOf = [this] (int i, int numChoices) noexcept
    {
        return toIndex (raw[(size_t) i]->load (std::memory_order_relaxed), numChoices - 1);
    };

    //---- bands ------------------------------------------------------------------------
    for (int b = 0; b < ejder::kMaxBands; ++b)
    {
        auto& band = dest.bands[(size_t) b];
        const auto at = [b] (BandField f) noexcept { return index::band (b, f); };

        band.style = (ejder::Style) choiceOf (at (BandField::style), ejder::kNumStyles);
        band.drive = scaled (at (BandField::drive), 100.0, 0.0, 1.0);
        band.mix = scaled (at (BandField::mix), 100.0, 0.0, 1.0);
        band.levelDb = plain (at (BandField::level), -24.0, 24.0);
        band.pan = scaled (at (BandField::pan), 100.0, -1.0, 1.0);
        band.width = scaled (at (BandField::width), 100.0, 0.0, 2.0);
        band.feedback = scaled (at (BandField::feedback), 100.0, 0.0, 1.0);
        band.feedbackFreqHz = plain (at (BandField::feedbackFreq), 20.0, 20000.0);
        band.dynamics = scaled (at (BandField::dynamics), 100.0, -1.0, 1.0);
        band.toneBassDb = plain (at (BandField::toneBass), -12.0, 12.0);
        band.toneMidDb = plain (at (BandField::toneMid), -12.0, 12.0);
        band.toneTrebleDb = plain (at (BandField::toneTreble), -12.0, 12.0);
        band.tonePresenceDb = plain (at (BandField::tonePresence), -12.0, 12.0);
        band.enabled = flag (at (BandField::enabled));
        band.mute = flag (at (BandField::mute));
        band.solo = flag (at (BandField::solo));
    }

    //---- global -----------------------------------------------------------------------
    auto& global = dest.global;
    global.numBands = 1 + toIndex (raw[(size_t) index::numBands]->load (std::memory_order_relaxed) - 1.0f, ejder::kMaxBands - 1);

    for (int c = 0; c < ejder::kMaxCrossovers; ++c)
        global.crossoverHz[(size_t) c] = plain (index::crossover (c), ejder::kMinCrossoverHz, ejder::kMaxCrossoverHz);

    global.crossoverSlope = (ejder::CrossoverSlope) choiceOf (index::crossoverSlope, ejder::kNumCrossoverSlopes);
    global.crossoverMode = (ejder::CrossoverMode) choiceOf (index::crossoverMode, ejder::kNumCrossoverModes);
    global.quality = (ejder::Quality) choiceOf (index::quality, ejder::kNumQualities);
    global.inputGainDb = plain (index::inputGain, -24.0, 24.0);
    global.outputGainDb = plain (index::outputGain, -24.0, 24.0);
    global.mix = scaled (index::mix, 100.0, 0.0, 1.0);
    global.bypass = flag (index::bypass);

    //---- modulation -------------------------------------------------------------------
    for (int i = 0; i < ejder::kNumLfos; ++i)
    {
        auto& lfo = dest.mod.lfos[(size_t) i];
        lfo.shape = (ejder::LfoShape) choiceOf (index::lfo (i, LfoField::shape), ejder::kNumLfoShapes);
        lfo.tempoSync = flag (index::lfo (i, LfoField::sync));
        lfo.rateHz = plain (index::lfo (i, LfoField::rate), 0.01, 40.0);
        lfo.syncDivision = choiceOf (index::lfo (i, LfoField::division), ejder::kNumSyncDivisions);
        lfo.phase = scaled (index::lfo (i, LfoField::phase), 360.0, 0.0, 1.0); // degrees -> turns
    }

    for (int i = 0; i < ejder::kNumEnvelopes; ++i)
    {
        auto& env = dest.mod.envs[(size_t) i];
        env.source = (ejder::EnvSource) choiceOf (index::env (i, EnvField::source), ejder::kNumEnvSources);
        env.attackMs = plain (index::env (i, EnvField::attack), 0.1, 500.0);
        env.releaseMs = plain (index::env (i, EnvField::release), 5.0, 5000.0);
        env.sensitivityDb = plain (index::env (i, EnvField::sensitivity), -24.0, 24.0);
    }

    for (int i = 0; i < ejder::kNumModSlots; ++i)
    {
        auto& slot = dest.mod.slots[(size_t) i];
        slot.source = (ejder::ModSource) choiceOf (index::mod (i, ModField::source), ejder::kNumModSources);
        slot.target = choiceOf (index::mod (i, ModField::target), ejder::target::count);
        slot.depth = scaled (index::mod (i, ModField::depth), 100.0, -1.0, 1.0);
    }
}

} // namespace params
