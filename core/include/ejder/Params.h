#pragma once

// The data model of the multiband distortion. This header is the contract between the plugin
// layer (parameters, UI) and the DSP core: the processor fills an EngineParams snapshot once per
// block and hands it to Engine::setParams().
//
// Plain data only: trivially copyable, no allocation, comparable with ==.

#include <array>

namespace ejder
{

inline constexpr int kMaxBands = 6;
inline constexpr int kMaxCrossovers = kMaxBands - 1;

inline constexpr double kMinCrossoverHz = 30.0;
inline constexpr double kMaxCrossoverHz = 18000.0;
/** Neighbouring crossover frequencies are kept at least this ratio apart (a third of an octave). */
inline constexpr double kMinCrossoverRatio = 1.26;

//======================================================================================
// Distortion styles
//======================================================================================
enum class Style : int
{
    // Tube
    SoftTriode = 0,
    WarmPentode,
    HotStack,
    // Tape
    SmoothTape,
    HotTape,
    WornTape,
    // Iron
    Console,
    Transformer,
    OpAmp,
    // Amp
    CleanAmp,
    CrunchAmp,
    LeadAmp,
    // Clip
    SoftClip,
    HardClip,
    Diode,
    Fuzz,
    // Fold
    Foldback,
    SineFold,
    Rectify,
    // Digital
    BitCrush,
    Decimate,
    // Enhance
    Exciter,
    Warmth,
    // Broken
    Sputter,
    Shred
};
inline constexpr int kNumStyles = 25;

struct StyleInfo
{
    const char* name;      // shown in the UI and used as the host parameter's choice text: never change
    const char* category;
    const char* blurb;     // one-line description for tooltips
};

inline constexpr StyleInfo kStyleInfo[kNumStyles] = {
    { "Soft Triode",  "Tube",    "Gentle single valve stage. Mostly second harmonic: warmth and body without edge." },
    { "Warm Pentode", "Tube",    "Fuller push-pull valve character with soft compression and a rounder top." },
    { "Hot Stack",    "Tube",    "Three valve stages in a row. Thick, harmonically dense overdrive." },
    { "Smooth Tape",  "Tape",    "A well-kept tape machine: glue, soft peaks and a silky high end." },
    { "Hot Tape",     "Tape",    "Tape pushed into the red: obvious saturation, low-end bump, rounded transients." },
    { "Worn Tape",    "Tape",    "Tired cassette: dull top end and uneven, grainy saturation." },
    { "Console",      "Iron",    "Line-amp colour. Subtle third harmonic that firms up a signal." },
    { "Transformer",  "Iron",    "Iron core saturation: low frequencies distort first, highs stay clean." },
    { "Op-Amp",       "Iron",    "Clean until it hits the rails, then a hard, slew-limited edge." },
    { "Clean Amp",    "Amp",     "Bright clean amplifier at the edge of break-up." },
    { "Crunch Amp",   "Amp",     "Mid-forward crunch with a speaker-like roll-off." },
    { "Lead Amp",     "Amp",     "High gain, tight low end and long sustain." },
    { "Soft Clip",    "Clip",    "Smooth symmetric clipping. The most transparent way to shave peaks." },
    { "Hard Clip",    "Clip",    "Flat-top clipping. Loud, bright odd harmonics." },
    { "Diode",        "Clip",    "Asymmetric diode clipper in the style of an overdrive pedal." },
    { "Fuzz",         "Clip",    "Starved transistor fuzz: splatty, asymmetric and gated." },
    { "Foldback",     "Fold",    "Folds the wave back at the ceiling. Hollow, then metallic." },
    { "Sine Fold",    "Fold",    "Sine wavefolder with bell-like, FM-style overtones." },
    { "Rectify",      "Fold",    "Blends into full-wave rectification for an octave-up effect." },
    { "Bit Crush",    "Digital", "Reduces the bit depth: stepped, gritty quantisation." },
    { "Decimate",     "Digital", "Reduces the sample rate, aliasing included." },
    { "Exciter",      "Enhance", "Adds harmonics of the top of the band only: air and presence." },
    { "Warmth",       "Enhance", "Adds low-order harmonics of the bottom of the band: weight on small speakers." },
    { "Sputter",      "Broken",  "Dying battery: crossover distortion and choking decays." },
    { "Shred",        "Broken",  "Fold, clip and crush at once. For destruction." },
};

constexpr const StyleInfo& styleInfo (Style s) noexcept { return kStyleInfo[(int) s]; }

//======================================================================================
// Crossover and quality
//======================================================================================
enum class CrossoverSlope : int
{
    dB6 = 0,
    dB12,
    dB24,
    dB48
};
inline constexpr int kNumCrossoverSlopes = 4;

enum class CrossoverMode : int
{
    MinimumPhase = 0, // IIR, no latency, bands sum to an all-pass
    LinearPhase       // FIR, latency, bands sum to an exact delay
};
inline constexpr int kNumCrossoverModes = 2;

/** Oversampling of the nonlinear stages. */
enum class Quality : int
{
    x1 = 0, // "Eco"
    x2,     // "Normal"
    x4,     // "High"
    x8      // "Ultra"
};
inline constexpr int kNumQualities = 4;

constexpr int oversamplingFactor (Quality q) noexcept { return 1 << (int) q; }

//======================================================================================
// Bands
//======================================================================================
struct BandParams
{
    Style style = Style::WarmPentode;
    double drive = 0.0;             // 0 .. 1          (0 = the nonlinearity is out of the path: exactly clean)
    double mix = 1.0;               // 0 .. 1          dry / wet of this band
    double levelDb = 0.0;           // -24 .. +24
    double pan = 0.0;               // -1 .. +1        stereo balance (ignored in mono)
    double width = 1.0;             // 0 .. 2          0 = mono, 1 = unchanged (ignored in mono)
    double feedback = 0.0;          // 0 .. 1          amount of the resonant feedback path
    double feedbackFreqHz = 250.0;  // 20 .. 20000     tuning of the feedback path
    double dynamics = 0.0;          // -1 .. +1        negative: expand / gate, positive: compress
    double toneBassDb = 0.0;        // -12 .. +12
    double toneMidDb = 0.0;         // -12 .. +12
    double toneTrebleDb = 0.0;      // -12 .. +12
    double tonePresenceDb = 0.0;    // -12 .. +12
    bool enabled = true;            // false: the band passes through untouched
    bool mute = false;
    bool solo = false;

    bool operator== (const BandParams&) const = default;
};

struct GlobalParams
{
    int numBands = 1;                                             // 1 .. kMaxBands
    std::array<double, kMaxCrossovers> crossoverHz { 120.0, 500.0, 2000.0, 6000.0, 12000.0 }; // first numBands-1 are active, ascending
    CrossoverSlope crossoverSlope = CrossoverSlope::dB24;
    CrossoverMode crossoverMode = CrossoverMode::MinimumPhase;
    Quality quality = Quality::x2;
    double inputGainDb = 0.0;       // -24 .. +24   (drives all bands; the dry path is not affected)
    double outputGainDb = 0.0;      // -24 .. +24
    double mix = 1.0;               // 0 .. 1       global dry / wet
    bool bypass = false;            // latency-compensated bypass

    bool operator== (const GlobalParams&) const = default;
};

//======================================================================================
// Modulation
//======================================================================================
inline constexpr int kNumLfos = 4;
inline constexpr int kNumEnvelopes = 2;
inline constexpr int kNumModSlots = 16;

enum class LfoShape : int
{
    Sine = 0,
    Triangle,
    SawUp,
    SawDown,
    Square,
    SampleAndHold,
    SmoothRandom
};
inline constexpr int kNumLfoShapes = 7;
inline constexpr const char* kLfoShapeNames[kNumLfoShapes] = { "Sine", "Triangle", "Saw Up", "Saw Down", "Square", "S&H", "Drift" };

/** Tempo-sync divisions: length of one LFO cycle in quarter notes. */
struct SyncDivision
{
    const char* name;
    double quarterNotes;
};
inline constexpr int kNumSyncDivisions = 17;
inline constexpr SyncDivision kSyncDivisions[kNumSyncDivisions] = {
    { "8 bars", 32.0 }, { "4 bars", 16.0 }, { "2 bars", 8.0 }, { "1 bar", 4.0 },
    { "1/2.", 3.0 },    { "1/2", 2.0 },     { "1/4.", 1.5 },   { "1/2T", 4.0 / 3.0 },
    { "1/4", 1.0 },     { "1/8.", 0.75 },   { "1/4T", 2.0 / 3.0 }, { "1/8", 0.5 },
    { "1/16.", 0.375 }, { "1/8T", 1.0 / 3.0 }, { "1/16", 0.25 }, { "1/16T", 1.0 / 6.0 },
    { "1/32", 0.125 },
};

struct LfoParams
{
    LfoShape shape = LfoShape::Sine;
    bool tempoSync = false;
    double rateHz = 1.0;        // 0.01 .. 40      (used when tempoSync is false)
    int syncDivision = 8;       // index into kSyncDivisions (used when tempoSync is true)
    double phase = 0.0;         // 0 .. 1          phase offset

    bool operator== (const LfoParams&) const = default;
};

/** What an envelope follower listens to. */
enum class EnvSource : int
{
    Input = 0,
    Sidechain,
    Band1,
    Band2,
    Band3,
    Band4,
    Band5,
    Band6
};
inline constexpr int kNumEnvSources = 8;
inline constexpr const char* kEnvSourceNames[kNumEnvSources] = { "Input", "Side-chain", "Band 1", "Band 2", "Band 3", "Band 4", "Band 5", "Band 6" };

struct EnvParams
{
    EnvSource source = EnvSource::Input;
    double attackMs = 10.0;        // 0.1 .. 500
    double releaseMs = 200.0;      // 5 .. 5000
    double sensitivityDb = 0.0;    // -24 .. +24   gain in front of the detector

    bool operator== (const EnvParams&) const = default;
};

/** Modulation sources. LFOs are bipolar (-1 .. +1); envelopes are unipolar (0 .. 1). */
enum class ModSource : int
{
    None = 0,
    Lfo1,
    Lfo2,
    Lfo3,
    Lfo4,
    Env1,
    Env2
};
inline constexpr int kNumModSources = 7; // including None
inline constexpr const char* kModSourceNames[kNumModSources] = { "None", "LFO 1", "LFO 2", "LFO 3", "LFO 4", "ENV 1", "ENV 2" };

/** Per-band modulation targets, in the order they are numbered. */
enum class BandTarget : int
{
    Drive = 0,
    Mix,
    Level,
    Pan,
    Width,
    Feedback,
    FeedbackFreq,
    Dynamics,
    ToneBass,
    ToneMid,
    ToneTreble,
    TonePresence
};
inline constexpr int kNumBandTargets = 12;
inline constexpr const char* kBandTargetNames[kNumBandTargets] = {
    "Drive", "Mix", "Level", "Pan", "Width", "Feedback", "Feedback Freq", "Dynamics",
    "Tone Bass", "Tone Mid", "Tone Treble", "Tone Presence"
};

/** Modulation target numbering (the host parameter "mod<n>_dst" is a choice over these):
      0                      none
      1, 2, 3                global mix, input gain, output gain
      4 .. 8                 crossover 1 .. 5 frequency
      9 + band*12 + t        band (0..5) target t (BandTarget)                                  */
namespace target
{
inline constexpr int none = 0;
inline constexpr int globalMix = 1;
inline constexpr int inputGain = 2;
inline constexpr int outputGain = 3;
inline constexpr int firstCrossover = 4;
inline constexpr int firstBand = firstCrossover + kMaxCrossovers; // 9
inline constexpr int count = firstBand + kMaxBands * kNumBandTargets; // 81

constexpr int crossover (int index) noexcept { return firstCrossover + index; }
constexpr int band (int bandIndex, BandTarget t) noexcept { return firstBand + bandIndex * kNumBandTargets + (int) t; }
constexpr bool isBand (int t) noexcept { return t >= firstBand && t < count; }
constexpr int bandIndexOf (int t) noexcept { return (t - firstBand) / kNumBandTargets; }
constexpr BandTarget bandTargetOf (int t) noexcept { return (BandTarget) ((t - firstBand) % kNumBandTargets); }
constexpr bool isCrossover (int t) noexcept { return t >= firstCrossover && t < firstBand; }

/** Natural range of a target. Modulation works in the normalised 0..1 domain of this range
    (logarithmic for frequencies): modulated = clamp (normalised (base) + sum (depth * source)). */
struct Range
{
    double min, max;
    bool logarithmic;
};

constexpr Range rangeOf (int t) noexcept
{
    if (t == globalMix) return { 0.0, 1.0, false };
    if (t == inputGain || t == outputGain) return { -24.0, 24.0, false };
    if (isCrossover (t)) return { kMinCrossoverHz, kMaxCrossoverHz, true };
    if (isBand (t))
    {
        switch (bandTargetOf (t))
        {
            case BandTarget::Drive:        return { 0.0, 1.0, false };
            case BandTarget::Mix:          return { 0.0, 1.0, false };
            case BandTarget::Level:        return { -24.0, 24.0, false };
            case BandTarget::Pan:          return { -1.0, 1.0, false };
            case BandTarget::Width:        return { 0.0, 2.0, false };
            case BandTarget::Feedback:     return { 0.0, 1.0, false };
            case BandTarget::FeedbackFreq: return { 20.0, 20000.0, true };
            case BandTarget::Dynamics:     return { -1.0, 1.0, false };
            case BandTarget::ToneBass:
            case BandTarget::ToneMid:
            case BandTarget::ToneTreble:
            case BandTarget::TonePresence: return { -12.0, 12.0, false };
        }
    }
    return { 0.0, 1.0, false };
}
} // namespace target

struct ModSlot
{
    ModSource source = ModSource::None;
    int target = target::none;   // see namespace target
    double depth = 0.0;          // -1 .. +1, in units of the target's full normalised range

    constexpr bool isActive() const noexcept { return source != ModSource::None && target != target::none && depth != 0.0; }
    bool operator== (const ModSlot&) const = default;
};

struct ModParams
{
    std::array<LfoParams, kNumLfos> lfos {};
    std::array<EnvParams, kNumEnvelopes> envs {};
    std::array<ModSlot, kNumModSlots> slots {};

    bool operator== (const ModParams&) const = default;
};

//======================================================================================
struct EngineParams
{
    std::array<BandParams, kMaxBands> bands {};
    GlobalParams global {};
    ModParams mod {};

    bool operator== (const EngineParams&) const = default;
};

/** Host transport, for tempo-synced LFOs. While playing, synced LFOs lock to ppqPosition so a
    loop always sounds the same; while stopped they free-run at the tempo. */
struct Transport
{
    double bpm = 120.0;
    double ppqPosition = 0.0;
    bool playing = false;
};

} // namespace ejder
