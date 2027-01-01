#pragma once

// The modulation dock at the bottom of the editor: a bar that is always there, and under it
// either six source tiles (LFO 1-4, ENV 1-2) or the matrix of the 16 routing slots.
//
// A tile shows what its source is doing (a scope that scrolls right to left, about two seconds
// wide), carries the source's controls, and is where routings start: drag the tile's title onto
// any knob or crossover line. Resting the mouse on a tile or on a matrix row lights up what that
// source drives. Whether the dock is open and which view it shows is stored in the processor's
// ui tree.

#include "Widgets.h"

namespace ui
{
//======================================================================================
class SourceTile final : public Widget, private Animated
{
public:
    SourceTile (Context&, ejder::ModSource);
    ~SourceTile() override;

    ejder::ModSource getSource() const noexcept { return source; }

    void paint (juce::Graphics&) override;
    void resized() override;
    void mouseMove (const juce::MouseEvent&) override;
    void mouseDown (const juce::MouseEvent&) override;
    void mouseDrag (const juce::MouseEvent&) override;
    void mouseUp (const juce::MouseEvent&) override;

private:
    void tick (double) override;
    bool isLfo() const noexcept { return (int) source <= ejder::kNumLfos; }
    juce::Rectangle<int> titleArea() const;
    juce::Rectangle<float> handleArea() const;

    static constexpr int historyLength = 128;

    ejder::ModSource source;
    std::array<float, historyLength> history {};
    int historyHead = 0, unchangedTicks = 0, shownRoutes = -1;
    bool shownSync = false, draggingHandle = false;
    juce::Rectangle<int> scopeArea;

    std::unique_ptr<ChoiceButton> shape, division, envSource;
    std::unique_ptr<ParamToggle> sync;
    std::unique_ptr<Knob> rate, phase, attack, release, sensitivity;
};

//======================================================================================
/** One of the 16 routing slots in the matrix view: source, target, depth, remove. Source and
    target are cells that open a menu; an empty slot offers "add routing" (source, then target). */
class SlotRow final : public Widget, private Animated
{
public:
    SlotRow (Context&, int slotIndex);
    ~SlotRow() override;

    /** The source of the slot if the mouse rests on this row, otherwise None. */
    ejder::ModSource hoveredSource() const noexcept;

    void paint (juce::Graphics&) override;
    void resized() override;
    void mouseEnter (const juce::MouseEvent& e) override { mouseMove (e); }
    void mouseMove (const juce::MouseEvent&) override;
    void mouseExit (const juce::MouseEvent&) override;
    void mouseDown (const juce::MouseEvent&) override;
    void mouseUp (const juce::MouseEvent&) override;

private:
    enum class Cell { none, source, target };

    void tick (double) override;
    bool isUsed() const noexcept { return shown.source != ejder::ModSource::None && shown.target != ejder::target::none; }
    juce::Rectangle<int> sourceCell() const;
    juce::Rectangle<int> targetCell() const;
    Cell cellAt (juce::Point<int>) const;
    void showSourceMenu();
    void showTargetMenu (ejder::ModSource sourceOfNewRouting);

    int slot;
    ejder::ModSlot shown;
    bool known = false;
    Cell hoverCell = Cell::none, pressCell = Cell::none;
    BarSlider depth;
    Button remove;
};

//======================================================================================
class ModDock final : public juce::Component, private Animated
{
public:
    explicit ModDock (Context&);
    ~ModDock() override;

    static constexpr int barHeight = 28, contentHeight = 116;

    /** Height the dock wants: the bar alone, or bar + content when open. */
    int preferredHeight() const noexcept { return open ? barHeight + contentHeight : barHeight; }

    /** Called when preferredHeight() changed. */
    std::function<void()> onHeightChanged;

    void paint (juce::Graphics&) override;
    void resized() override;

private:
    void tick (double) override;
    void applyState();

    Context& ctx;
    bool open = false, matrix = false;
    int shownUsed = -1;

    Button toggle, sourcesTab, matrixTab;
    std::vector<std::unique_ptr<SourceTile>> tiles;
    std::vector<std::unique_ptr<SlotRow>> rows;
};
} // namespace ui
