#pragma once

// The header bar: logo, preset bar (previous / name with menu / next / save), undo and redo,
// A/B compare with copy, crossover slope and mode, quality, the live latency read-out and the
// global bypass.

#include "Widgets.h"

class PresetManager;

namespace ui
{
/** The current preset's name; a dot marks unsaved edits. Click opens the preset menu. */
class PresetBox final : public Widget
{
public:
    explicit PresetBox (Context&);

    std::function<void()> onClick;
    void set (const juce::String& presetName, bool isModified);

    void paint (juce::Graphics&) override;
    void mouseDown (const juce::MouseEvent&) override;
    void mouseUp (const juce::MouseEvent&) override;

private:
    juce::String name;
    bool modified = false;
};

//======================================================================================
class Header final : public juce::Component, private Animated
{
public:
    explicit Header (Context&);
    ~Header() override;

    /** "Save as" was chosen: the editor shows its save panel. */
    std::function<void()> onSaveAs;

    void paint (juce::Graphics&) override;
    void resized() override;
    void mouseMove (const juce::MouseEvent&) override;
    void mouseExit (const juce::MouseEvent&) override;

private:
    void tick (double) override;
    void showPresetMenu();

    Context& ctx;
    PresetManager& presets;

    Button previous, next, save, undo, redo, slotA, slotB, copy;
    PresetBox presetBox;
    ChoiceButton slope, mode, quality;
    ParamToggle bypass;

    juce::Rectangle<int> logoArea, latencyArea;
    std::vector<int> dividers;
    juce::String shownLatency;
    int shownSlot = -1;
};
} // namespace ui
