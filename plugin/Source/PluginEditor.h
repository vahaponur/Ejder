#pragma once

// The Ejder editor: header, display, band strips, master column and modulation dock, plus the
// overlays (menu, tooltip, text entry, save panel) that the components reach through ui::Context.
//
// The editor owns the one animation timer (60 Hz). Everything time-dependent hangs off
// ui::Context::tick(); nothing repaints unless what it shows has changed (see ui/Context.h).
// Size, selected band and open panels live in the processor's "ui" state tree, so they come back
// with the session and when the editor is reopened.

#include "PluginProcessor.h"
#include "ui/Display.h"
#include "ui/Header.h"
#include "ui/ModDock.h"
#include "ui/Overlays.h"
#include "ui/Strips.h"

class EjderAudioProcessorEditor final : public juce::AudioProcessorEditor,
                                        private juce::Timer,
                                        private juce::ValueTree::Listener
{
public:
    explicit EjderAudioProcessorEditor (EjderAudioProcessor&);
    ~EjderAudioProcessorEditor() override;

    void paint (juce::Graphics&) override;
    void paintOverChildren (juce::Graphics&) override;
    void resized() override;
    bool keyPressed (const juce::KeyPress&) override;

private:
    void timerCallback() override;
    void valueTreePropertyChanged (juce::ValueTree&, const juce::Identifier&) override;

    void applyStoredSize();
    void openSavePanel();
    void syncStrips();
    void layoutStrips();
    void updateTooltip();
    void modDragMoved (juce::Point<int> positionInEditor, bool dropped);
    juce::Rectangle<int> modDragBounds() const;

    /** JUCE draws two things in this editor itself: the resize corner and the caret of text fields. */
    struct Look final : juce::LookAndFeel_V4
    {
        void drawCornerResizer (juce::Graphics&, int w, int h, bool isMouseOver, bool isMouseDragging) override;
    };

    EjderAudioProcessor& ejder;
    Look look;
    ui::Context ctx;

    ui::Header header;
    ui::Display display;
    ui::MasterColumn master;
    ui::ModDock dock;
    std::vector<std::unique_ptr<ui::BandStrip>> strips;
    juce::Rectangle<int> stripArea;

    ui::MenuOverlay menu;
    ui::TextEntry textEntry;
    ui::TooltipBubble tooltip;
    ui::SavePresetPanel savePanel;
    juce::Component::SafePointer<juce::Component> tooltipOwner;
    juce::String tooltipText;

    double lastTickSeconds = 0.0;
    bool storingSize = false;

    // EJDER_UI_STATS=1 in the environment: once a second, print how many repaints the animation
    // clock asked for (0 when the picture is at rest).
    bool statsEnabled = false;
    double statsSeconds = 0.0;
    int statsRepaints = 0;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR (EjderAudioProcessorEditor)
};
