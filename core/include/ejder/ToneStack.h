#pragma once

// Per-band tone controls: four gentle filters (bass shelf, mid bell, treble bell, presence shelf,
// each -12 .. +12 dB) whose frequencies follow the band they belong to. The stage sits at the
// base sample rate, after the band's nonlinear section.
//
// WHERE THE FOUR FILTERS SIT
//   A distorted band is wider than the band that went in: the nonlinearity adds harmonics above
//   the upper edge. The controls are therefore spread over the "tone span" of the band, which is
//   the band itself plus about an octave and a half of harmonics:
//
//       top      = min (20 kHz, 0.45 * sampleRate)
//       spanHigh = min (3 * highHz, top / 2)                    a shelf needs an octave above its
//                                                               corner to reach its plateau
//       spanLow  = max (20 Hz, min (lowHz, spanHigh / 8))       at least three octaves, so that
//       spanHigh = max (spanHigh, min (top / 2, 8 * spanLow))   four broad filters stay distinct
//
//   and inside the span the filters sit at fixed positions on a logarithmic frequency axis:
//
//       bass     low shelf    corner at 1/4 of the span     Q 0.707
//       mid      bell         centre at 1/2 of the span     Q 0.7
//       treble   bell         centre at 3/4 of the span     Q 0.7
//       presence high shelf   corner at the top of the span Q 0.707
//
//   For a band of up to about three octaves this puts bass and mid on the band's own content and
//   treble and presence on its upper edge and on the harmonics above it. A band near the top of
//   the spectrum has no room above, so its span is extended downwards instead: bass and mid then
//   shape the intermodulation products that distortion creates below a high band. Examples at
//   44.1 kHz and above, bass / mid / treble / presence in Hz (at 44.1 kHz itself "top / 2" is
//   9922 instead of 10000):
//
//       20 .. 20000   (one band)      95 /  447 /  2115 / 10000     a classic four-knob voicing
//       20 .. 120                     41 /   85 /   175 /   360
//       120 .. 500                   226 /  424 /   798 /  1500
//       500 .. 2000                  931 / 1732 /  3224 /  6000
//       2000 .. 6000                2102 / 3536 /  5946 / 10000     (and every band above it)
//
// FILTER DESIGN
//   The prototypes are the analog "cookbook" shelves and bell (A = 10^(dB/40), p = s / w0):
//       bell        (p^2 + (A/Q) p + 1) / (p^2 + p/(A Q) + 1)
//       low shelf   A (p^2 + (sqrt(A)/Q) p + A) / (A p^2 + (sqrt(A)/Q) p + 1)
//       high shelf  A (A p^2 + (sqrt(A)/Q) p + 1) / (p^2 + (sqrt(A)/Q) p + A)
//   so a bell reaches exactly the knob value at its centre, a shelf reaches it on its plateau and
//   half of it (in dB) at its corner, and a cut is the exact inverse of the same boost.
//   They are NOT discretised with the bilinear transform, whose frequency warping squeezes
//   everything above about a quarter of the sample rate (a +12 dB shelf at 10 kHz would be
//   more than 2 dB off at 44.1 kHz, and the tone would change with the sample rate). Instead the
//   poles are mapped with z = exp (s T) and the numerator is solved so that the magnitude equals
//   the analog one at three frequencies: 0 Hz, the centre / corner, and 18 kHz (0.41 * sampleRate
//   below 44 kHz). The result follows the analog curve over the audible range to within 0.25 dB
//   at 44.1 / 48 kHz and 0.02 dB from 88.2 kHz up (the measured numbers are printed by
//   core/tests/band/test_band_tonestack.cpp).
//
// SMOOTHING
//   Gains and frequencies ramp linearly (dB, log Hz) over 20 ms. The filters are redesigned at
//   control rate, driven by a sample counter, and their coefficients are interpolated per sample
//   in between, so parameter changes are free of clicks and of zipper noise, and the output does
//   not depend on how the stream is cut into blocks.
//
// NEUTRALITY
//   A filter whose gain has settled at 0 dB is removed from the path once its state has rung
//   out; with all four removed isFlat() is true and process() does not touch the audio at all.
//
// Threading: everything except the static functions belongs to one thread (the audio thread
// while audio runs). The UI should draw curves with responseFor() or with an instance of its own.

#include "ejder/Basics.h"

#include <array>
#include <complex>
#include <vector>

namespace ejder
{

class ToneStack
{
public:
    enum Filter : int
    {
        Bass = 0,
        Mid,
        Treble,
        Presence
    };
    static constexpr int kNumFilters = 4;
    static constexpr double kMaxGainDb = 12.0;
    static constexpr double kShelfQ = 0.70710678118654752;
    static constexpr double kBellQ = 0.7;

    /** Centre / corner frequencies of the four filters, indexed by Filter. */
    using Frequencies = std::array<double, kNumFilters>;

    /** The frequency mapping described at the top of this file. Pure and thread-safe. */
    static Frequencies frequenciesFor (double sampleRate, double lowHz, double highHz) noexcept;

    /** Coefficients of one filter (analog-matched design, see above). gainDb is clamped to
        +/-12; exactly 0 gives the identity. freqHz is limited to 0.56 times the upper anchor
        frequency of the design (10.08 kHz from 44.1 kHz up), which covers everything
        frequenciesFor() returns. Pure and thread-safe. */
    static BiquadCoeffs designFilter (Filter which, double sampleRate, double freqHz, double gainDb) noexcept;

    /** Complex response of a whole tone stack with the given settings at freqHz. Pure and
        thread-safe: this is the function for a UI thread. */
    static std::complex<double> responseFor (double sampleRate, double lowHz, double highHz,
                                             double bassDb, double midDb, double trebleDb, double presenceDb,
                                             double freqHz) noexcept;

    //----------------------------------------------------------------------------------
    /** Allocates. numChannels is 1 or 2. Keeps the current settings and calls reset(). */
    void prepare (double sampleRate, int numChannels);

    /** Clears the filter states and jumps to the target settings (no ramp in progress). */
    void reset() noexcept;

    /** The band's frequency range in Hz (the lowest band starts at 20, the highest ends at
        20000). The filter frequencies glide to their new places. */
    void setBandRange (double lowHz, double highHz) noexcept;

    /** Gains in dB, each clamped to -12 .. +12 (a non-finite value counts as 0). */
    void setGains (double bassDb, double midDb, double trebleDb, double presenceDb) noexcept;

    /** In place; any block size; uses min (numChannels, prepared channels) channels. */
    void process (float* const* io, int numChannels, int numSamples) noexcept;

    /** True when all four gains are 0 and everything has settled: process() is then a bit-exact
        pass-through (it returns without reading the audio). */
    bool isFlat() const noexcept { return flat; }

    /** Response of the TARGET settings (where the smoothing is heading) at freqHz, at the
        prepared sample rate. Not safe against concurrent setters: see the threading note. */
    std::complex<double> response (double freqHz) const noexcept;

    /** Target frequencies of the four filters. */
    Frequencies getFrequencies() const noexcept;

private:
    struct Section
    {
        // Smoothed parameters; they advance once per control tick.
        double gainDb = 0.0, gainTarget = 0.0, gainStep = 0.0;
        double logHz = 0.0, logHzTarget = 0.0, logHzStep = 0.0;
        int gainTicksLeft = 0, freqTicksLeft = 0;

        // Coefficients in use, their per-sample increment while a ramp runs, and where it ends.
        BiquadCoeffs coeffs, perSample, rampEnd;
        bool ramping = false;

        double state[2][2] = { { 0.0, 0.0 }, { 0.0, 0.0 } }; // [channel][z1, z2]
        bool inPath = false;                                // false: bit-exact bypass
    };

    void controlTick() noexcept;
    void wake() noexcept;

    std::array<Section, kNumFilters> sections;
    std::array<std::vector<double>, 2> scratch;

    double sampleRate = 48000.0;
    double bandLowHz = 20.0, bandHighHz = 20000.0;
    int channels = 2;
    int tickInterval = 16;    // samples between control ticks
    int rampTicks = 60;       // length of a parameter ramp, in ticks
    int samplesToTick = 0;
    bool flat = true;

    mutable std::array<BiquadCoeffs, kNumFilters> targetCoeffs;
    mutable bool targetCoeffsValid = false;
};

} // namespace ejder
