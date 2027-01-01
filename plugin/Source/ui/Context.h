#pragma once

// ui::Context: what every component of the editor shares.
//
//   - parameter access in plain units, with undo-friendly gestures;
//   - ONE animation clock: the editor's 60 Hz juce::Timer calls tick(), which calls every
//     registered ui::Animated. Components never listen to parameters; they poll lock-free values
//     in tick() and repaint only when what they show has changed. An editor at rest (silence, no
//     modulation, no mouse) therefore makes no repaint calls at all; repaint() counts them so
//     that this can be measured (see PluginEditor.cpp, EJDER_UI_STATS);
//   - hover state. Exactly one component is "hovered" at a time; the tooltip follows it;
//   - a snapshot of the 16 modulation slots, the source being dragged or highlighted;
//   - services implemented by the editor as overlays inside its own bounds: menus and text entry.
//     (Overlays instead of pop-up windows: they are styled like the rest, cannot end up behind a
//     host window, and work when the editor is rendered off-screen.)
//
// Message thread only.

#include "../PluginProcessor.h"
#include "Theme.h"

#include <functional>
#include <vector>

namespace ui
{
/** Something that changes over time. tick() runs at the editor's frame rate. */
struct Animated
{
    virtual ~Animated() = default;
    virtual void tick (double elapsedSeconds) = 0;
};

/** A component that modulation can be routed to by dropping a source handle on it. */
struct ModTargetProvider
{
    virtual ~ModTargetProvider() = default;

    /** The ejder::target under a point in the component's coordinates, or ejder::target::none. */
    virtual int modTargetAt (juce::Point<int> localPoint) const = 0;
};

//======================================================================================
struct MenuItem
{
    enum class Type { item, header, separator };

    Type type = Type::item;
    int id = 0;
    juce::String text, detail, blurb; // detail: right-aligned; blurb: shown in the menu's footer while hovered
    bool ticked = false, enabled = true;
    bool startsColumn = false;        // headers only: begin a new column here
    juce::Colour swatch;              // transparent: none
};

struct Menu
{
    std::vector<MenuItem> items;

    Menu& header (const juce::String& title, bool startsColumn = false);
    Menu& item (int id, const juce::String& text, bool ticked = false, const juce::String& detail = {},
                const juce::String& blurb = {}, juce::Colour swatch = {}, bool enabled = true);
    Menu& separator();
};

//======================================================================================
class Context
{
public:
    explicit Context (EjderAudioProcessor&);

    EjderAudioProcessor& processor;
    const params::Bank& bank;

    //---- Parameters (index: params::index, values in plain units) --------------------
    float value (int parameterIndex) const noexcept { return bank.get (parameterIndex); }
    bool flag (int parameterIndex) const noexcept { return bank.getBool (parameterIndex); }
    float normalised (int parameterIndex) const;
    float fromNormalised (int parameterIndex, float proportion) const;
    juce::String valueText (int parameterIndex) const { return params::formatValue (parameterIndex, value (parameterIndex)); }

    /** A drag: one undo transaction and one host gesture from begin to end. */
    void beginGesture (int parameterIndex);
    void setInGesture (int parameterIndex, float plainValue);
    void endGesture (int parameterIndex);

    /** A single change (click, typed value, wheel step): one named undo transaction. */
    void setValue (int parameterIndex, float plainValue, const juce::String& undoName);

    //---- Animation -------------------------------------------------------------------
    void add (Animated&);
    void remove (Animated&);
    void tick (double elapsedSeconds);

    /** component.repaint(), counted. Everything that repaints because of time goes through here. */
    void repaint (juce::Component& component)
    {
        ++repaintCount;
        component.repaint();
    }

    int repaintCount = 0;

    //---- Hover and tooltips ----------------------------------------------------------
    /** Makes a component the hovered one (the previous one is repainted and loses the state).
        The tip appears after a short rest; anchorInComponent (empty: the whole component) is what
        the tip bubble points at. Calling it again for the same component updates tip and anchor. */
    void setHovered (juce::Component* component, const juce::String& tip, juce::Rectangle<int> anchorInComponent = {});
    void clearHovered (juce::Component* component);
    bool isHovered (const juce::Component* component) const noexcept { return hovered.getComponent() == component && component != nullptr; }

    /** Hides the tip until the hovered component changes (mouse pressed, menu opened). */
    void suppressTip() noexcept { tipSuppressed = true; }

    juce::Component* hoveredComponent() const noexcept { return hovered.getComponent(); }
    const juce::String& hoverTip() const noexcept { return tip; }
    juce::Rectangle<int> hoverAnchor() const noexcept { return tipAnchor; }
    double hoverSeconds() const noexcept { return tipSuppressed ? 0.0 : hoverTime; }

    //---- Band selection (stored in the processor's ui tree) ---------------------------
    int selectedBand() const noexcept { return juce::jlimit (0, juce::jmax (0, processor.getNumBands() - 1), selected); }
    void selectBand (int bandIndex);

    //---- Modulation --------------------------------------------------------------------
    /** The 16 slots as of this frame; the generation changes whenever any of them changed. */
    const std::array<ejder::ModSlot, ejder::kNumModSlots>& slots() const noexcept { return modSlots; }
    unsigned slotsGeneration() const noexcept { return modGeneration; }

    /** The slot Alt-drag edits on a control: the most recently created routing to the target,
        otherwise the last slot that points at it; -1 if the target is not modulated. */
    int editableSlotFor (int target) const noexcept;

    /** Routes a source to a target with a depth that suits the target; returns the slot or -1. */
    int addModulation (ejder::ModSource, int target);
    static double defaultDepth (ejder::ModSource, int target) noexcept;

    /** The source whose tile the mouse rests on: everything it drives lights up. */
    ejder::ModSource highlightedSource = ejder::ModSource::None;

    /** A source handle being dragged (None: no drag), where it started and is (editor coordinates) and the
        target under it. Written by the dock and the editor, read by every modulatable control. */
    ejder::ModSource dragSource = ejder::ModSource::None;
    juce::Point<int> dragOrigin, dragPosition;
    int dragTarget = ejder::target::none;

    //---- Services provided by the editor ---------------------------------------------
    /** Opens a menu next to areaInAnchor; onChoice receives the id of the chosen item. */
    std::function<void (const Menu&, juce::Component& anchor, juce::Rectangle<int> areaInAnchor, std::function<void (int)> onChoice)> showMenu;

    /** Opens a one-line text field over areaInAnchor; onCommit receives the text on Return. */
    std::function<void (juce::Component& anchor, juce::Rectangle<int> areaInAnchor, const juce::String& text,
                        std::function<void (const juce::String&)> onCommit)> editText;

    /** Called while a source handle is dragged (editor coordinates) and when it is dropped. */
    std::function<void (juce::Point<int> positionInEditor, bool dropped)> modDragMoved;

    //---- Menus shared by several components -------------------------------------------
    /** The 25 styles grouped by category; choosing one sets the band's style. */
    void showStyleMenu (int bandIndex, juce::Component& anchor, juce::Rectangle<int> areaInAnchor);

    /** The context menu of a parameter control: type value, reset, and (for modulatable
        parameters) add / edit depth / remove for each modulation source. */
    void showControlMenu (int parameterIndex, juce::Component& anchor, juce::Rectangle<int> areaInAnchor);

    /** The modulation part of a context menu for any target (item ids from 10 up), and what to do
        with the chosen id: returns false if the id is not one of these items. */
    void addModulationItems (Menu&, int target) const;
    bool handleModulationItem (int id, int target, juce::Component* anchor, juce::Rectangle<int> areaInAnchor);

    /** Text entry for a parameter value ("2.5k", "-3 dB", "comp 40" ...). */
    void typeValue (int parameterIndex, juce::Component& anchor, juce::Rectangle<int> areaInAnchor);

    /** Text entry for the depth of a modulation slot, in percent. */
    void typeDepth (int slot, juce::Component& anchor, juce::Rectangle<int> areaInAnchor);

private:
    std::vector<Animated*> animated;
    bool ticking = false, animatedNeedsCompacting = false;

    juce::Component::SafePointer<juce::Component> hovered;
    juce::String tip;
    juce::Rectangle<int> tipAnchor;
    double hoverTime = 0.0;
    bool tipSuppressed = false;

    std::array<ejder::ModSlot, ejder::kNumModSlots> modSlots {};
    unsigned modGeneration = 1;
    int recentSlot = -1;
    int selected = 0;
};
} // namespace ui
