#pragma once

// The main display: spectrum before and after on a 20 Hz .. 20 kHz logarithmic axis, the band
// regions with their heat glow, crossover lines, band chips and level handles.
//
// One component draws and hit-tests everything (chips, lines and handles are not child
// components): the picture is a function of one Snapshot of lock-free values plus the two
// spectrum paths, and it is repainted exactly when one of those changes.
//
// Interaction
//   crossover line   drag (Shift = fine; the processor keeps neighbours apart), double-click =
//                    remove, right-click = menu (remove, type frequency, modulation); a
//                    modulation source can be dropped on it
//   band region      click = select, double-click = split at that frequency, right-click = menu
//   chip             click = style menu; S / M / power = solo, mute, bypass
//   level handle     drag vertically (Shift = fine), double-click = 0 dB, right-click = menu

#include "Context.h"

#include <ejder/Analyzer.h>
#include <ejder/Crossover.h>

namespace ui
{
class Display final : public juce::Component, public ModTargetProvider, private Animated
{
public:
    explicit Display (Context&);
    ~Display() override;

    void paint (juce::Graphics&) override;
    void resized() override;

    void mouseEnter (const juce::MouseEvent& e) override { mouseMove (e); }
    void mouseMove (const juce::MouseEvent&) override;
    void mouseExit (const juce::MouseEvent&) override;
    void mouseDown (const juce::MouseEvent&) override;
    void mouseDrag (const juce::MouseEvent&) override;
    void mouseUp (const juce::MouseEvent&) override;
    void mouseDoubleClick (const juce::MouseEvent&) override;

    int modTargetAt (juce::Point<int>) const override;

private:
    enum class Part { none, region, line, handle, chip, solo, mute, power };

    struct Hit
    {
        Part part = Part::none;
        int index = -1; // band, or crossover for Part::line
        bool operator== (const Hit&) const = default;
    };

    /** Everything the picture depends on, apart from the spectra. */
    struct Snapshot
    {
        int numBands = 0, selected = 0;
        std::array<float, ejder::kMaxCrossovers> crossover {}, crossoverLive {}, modLow {}, modHigh {};
        std::array<int, ejder::kMaxCrossovers> modSource {}; // first source routed to the crossover (0 = none)
        std::array<int, ejder::kMaxBands> style {};
        std::array<float, ejder::kMaxBands> level {}, heat {};
        std::array<bool, ejder::kMaxBands> enabled {}, mute {}, solo {};
        int dragSource = 0, dragTarget = 0, highlightedSource = 0;
        int slope = 0, mode = 0; // crossover slope and mode (choice indices)
        int sampleRate = 0; // Hz (whole numbers: the structs are compared with ==)
        bool operator== (const Snapshot&) const = default;
    };

    /** What the band response curves depend on. */
    struct ResponseKey
    {
        int numBands = 0, slope = 0, mode = 0;
        int sampleRate = 0; // Hz (whole numbers: the structs are compared with ==)
        std::array<float, ejder::kMaxCrossovers> crossover {};
        std::array<float, ejder::kMaxBands> level {};

        bool operator== (const ResponseKey&) const = default;
    };

    struct Chip
    {
        juce::Rectangle<float> box, badge, name, solo, mute, power; // name / buttons are empty when they do not fit
    };

    void tick (double) override;
    Snapshot capture() const;
    bool rebuildSpectra(); // true if the curves on screen changed
    void rebuildResponses();
    void renderStaticLayer (float scale);

    juce::Rectangle<float> plot() const;
    float xOf (double hz) const;
    double hzAt (float x) const;
    float spectrumTop() const;
    float spectrumY (float dB) const;
    float levelY (float dB) const;
    float levelTravel() const;
    juce::Range<float> bandSpan (int band) const;
    Chip chipFor (int band) const;
    juce::Rectangle<float> flagFor (int crossover) const;
    Hit partAt (juce::Point<float>) const;
    void setHover (Hit, juce::Point<int> position);
    void showContextMenu (Hit, juce::Point<int> position);
    bool spectrumEnabled() const;

    Context& ctx;
    Snapshot shown;
    Hit hover, press;
    bool dragging = false;
    float dragValue = 0.0f; // x of the dragged line, or level in dB of the dragged handle
    juce::Point<float> lastDragPosition;

    ejder::SpectrumAnalyzer preAnalyzer, postAnalyzer;
    double analyzerRate = 0.0;
    bool spectrumOn = false, spectraStale = true, pathsInvalid = true;
    std::vector<double> frequencies;
    std::vector<float> preDb, postDb, scratchDb; // what the paths show, per plotted frequency
    juce::Path prePath, postPath; // closed along the bottom of the plot

    // The true magnitude response of every band (ejder::Crossover::bandMagnitude) on the scale of
    // the level handles: flat at the band's level, falling away with the real slope at its edges.
    std::array<juce::Path, ejder::kMaxBands> responsePaths;
    ResponseKey responseKey;
    bool responsesInvalid = true;

    juce::Image staticLayer; // background, grid and axis labels at the display's pixel scale
    float staticScale = 0.0f;
};
} // namespace ui
