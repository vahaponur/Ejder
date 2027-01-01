#pragma once

// Things that float above the editor's contents, all of them components inside the editor rather
// than windows of their own: the menu, the tooltip bubble, the one-line text field for typed
// values, and the "save preset" panel.

#include "Widgets.h"

namespace ui
{
//======================================================================================
/** A menu drawn over the whole editor (it covers it, so a click anywhere else dismisses it).
    Items flow into columns; headers can start a new column; if any item has a blurb the menu
    gets a footer that describes the item under the mouse. Keys: up / down / return / escape. */
class MenuOverlay final : public juce::Component
{
public:
    MenuOverlay();

    void open (const Menu&, juce::Rectangle<int> anchorInParent, std::function<void (int)> onChoice);
    void close();

    void paint (juce::Graphics&) override;
    void mouseEnter (const juce::MouseEvent& e) override { mouseMove (e); }
    void mouseMove (const juce::MouseEvent&) override;
    void mouseDrag (const juce::MouseEvent& e) override { mouseMove (e); }
    void mouseUp (const juce::MouseEvent&) override;
    bool keyPressed (const juce::KeyPress&) override;

private:
    void choose (int itemIndex);
    int itemAt (juce::Point<int>) const;
    void setHoverItem (int itemIndex);

    Menu menu;
    std::vector<juce::Rectangle<int>> rows; // one per menu item, in this component's coordinates
    std::vector<int> columnEdges;           // x of the hairlines between columns
    juce::Rectangle<int> box, footer;
    int hoverItem = -1;
    std::function<void (int)> callback;
};

//======================================================================================
/** The tooltip: a small bubble under (or above) what it describes. */
class TooltipBubble final : public juce::Component
{
public:
    TooltipBubble();

    void show (const juce::String& text, juce::Rectangle<int> anchorInParent);
    void paint (juce::Graphics&) override;

private:
    juce::TextLayout layout;
};

//======================================================================================
/** A one-line text field that appears over a control's value. Return commits, Escape or a click
    elsewhere cancels. */
class TextEntry final : public juce::Component
{
public:
    TextEntry();
    ~TextEntry() override;

    void open (juce::Rectangle<int> anchorInParent, const juce::String& text, std::function<void (const juce::String&)> onCommit);
    void close();
    void resized() override;

private:
    juce::TextEditor editor;
    std::function<void (const juce::String&)> commit;
};

//======================================================================================
/** "Save preset as": a name field over a dimmed editor. */
class SavePresetPanel final : public juce::Component
{
public:
    explicit SavePresetPanel (Context&);

    /** exists: tells the panel whether a name is taken (it then warns that saving replaces it). */
    void open (const juce::String& suggestedName, std::function<bool (const juce::String&)> exists, std::function<void (const juce::String&)> onSave);
    void close();

    void paint (juce::Graphics&) override;
    void resized() override;
    void mouseDown (const juce::MouseEvent&) override;
    bool keyPressed (const juce::KeyPress&) override;

private:
    void save();
    juce::Rectangle<int> box() const;

    juce::TextEditor name;
    Button cancelButton, saveButton;
    std::function<bool (const juce::String&)> nameExists;
    std::function<void (const juce::String&)> commit;
};

/** The look shared by the two text fields above. */
void styleTextEditor (juce::TextEditor&, float fontHeight, juce::Justification);
} // namespace ui
