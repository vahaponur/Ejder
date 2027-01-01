#pragma once

// The reusable controls of the editor: buttons, choice boxes, THE knob, a horizontal bar slider
// and meters. All of them are drawn with juce::Graphics, poll their data in tick() and repaint
// only when it changed (see Context.h).

#include "Context.h"

namespace ui
{
//======================================================================================
/** Base of every control: a tooltip, the shared hover state and a "dimmed" look for controls
    whose band is bypassed (they stay fully operable). */
class Widget : public juce::Component
{
public:
    explicit Widget (Context&);
    ~Widget() override;

    void setTip (const juce::String& newTip) { tip = newTip; }
    void setDimmed (bool shouldBeDimmed);

    void mouseEnter (const juce::MouseEvent&) override;
    void mouseExit (const juce::MouseEvent&) override;

protected:
    bool isHovered() const noexcept { return ctx.isHovered (this); }

    Context& ctx;
    juce::String tip;
    bool dimmed = false;
    bool pressed = false;
};

//======================================================================================
enum class Icon { none, previous, next, caret, save, undo, redo, copy, power, close };

void drawIcon (juce::Graphics&, Icon, juce::Rectangle<float> box, juce::Colour);

/** A push or toggle button with text, an icon or both. */
class Button : public Widget
{
public:
    Button (Context&, const juce::String& text, Icon = Icon::none);

    std::function<void()> onClick;

    void setText (const juce::String&);
    void setIcon (Icon);
    void setToggled (bool);
    bool isToggled() const noexcept { return toggled; }

    /** Colour of the toggled state (default: the brand accent). */
    void setOnColour (juce::Colour c) { onColour = c; }

    /** Outlined buttons always show their box; flat ones (the default) only when hovered or on. */
    void setOutlined (bool b) { outlined = b; }

    void paint (juce::Graphics&) override;
    void mouseDown (const juce::MouseEvent&) override;
    void mouseUp (const juce::MouseEvent&) override;

private:
    juce::String text;
    Icon icon;
    juce::Colour onColour { colour::accent };
    bool toggled = false, outlined = false;
};

/** A toggle bound to a bool parameter. With `inverted` it is lit while the parameter is off
    (a power button for "bypass"). */
class ParamToggle final : public Button, private Animated
{
public:
    ParamToggle (Context&, int parameterIndex, const juce::String& text, Icon, const juce::String& undoName, bool inverted = false);
    ~ParamToggle() override;

private:
    void tick (double) override;

    int parameter;
    bool inverted;
};

/** Shows the current value of a choice parameter and opens a menu of all choices. */
class ChoiceButton final : public Widget, private Animated
{
public:
    ChoiceButton (Context&, int parameterIndex);
    ~ChoiceButton() override;

    /** Replaces the parameter's own choice names in the box (the menu keeps the full names). */
    std::function<juce::String (int)> shortName;

    void paint (juce::Graphics&) override;
    void mouseDown (const juce::MouseEvent&) override;
    void mouseUp (const juce::MouseEvent&) override;

private:
    void tick (double) override;

    int parameter, shown = -1;
};

//======================================================================================
/** Everything a continuous parameter control does, whatever it looks like:
      drag (Shift = fine), double-click = default, wheel, click the value text to type,
      right-click = context menu with the modulation entries, Alt-drag = depth of the newest
      routing; modulation ranges, a live dot at the modulated value, and the highlight states
      while a source is hovered or being dragged over the editor. */
class ParamControl : public Widget, public Animated, public ModTargetProvider
{
public:
    ParamControl (Context&, int parameterIndex, const juce::String& label);
    ~ParamControl() override;

    void setAccent (juce::Colour c) { accent = c; }
    int getParameterIndex() const noexcept { return parameter; }

    int modTargetAt (juce::Point<int>) const override { return target; }
    void tick (double) override;

    void mouseDown (const juce::MouseEvent&) override;
    void mouseDrag (const juce::MouseEvent&) override;
    void mouseUp (const juce::MouseEvent&) override;
    void mouseDoubleClick (const juce::MouseEvent&) override;
    void mouseWheelMove (const juce::MouseEvent&, const juce::MouseWheelDetails&) override;

protected:
    struct Route
    {
        ejder::ModSource source;
        float depth; // fraction of the full range; LFOs swing both ways, envelopes one way
    };

    virtual bool dragsHorizontally() const { return false; }
    virtual float pixelsForFullRange() const { return 180.0f; }
    virtual juce::Rectangle<int> textArea() const = 0; // where the value is shown and can be typed

    bool isActive() const noexcept { return isHovered() || pressed; }

    /** The value as text; while Alt-dragging a depth, that depth. */
    juce::String valueText() const { return ctx.valueText (pressed && gestureParameter >= 0 ? gestureParameter : parameter); }
    float defaultNorm() const;

    /** Lowest and highest position (0 .. 1) a route can move the control to. */
    juce::Range<float> routeRange (const Route&) const noexcept;

    int parameter, target;
    juce::String label;
    juce::Colour accent { colour::accent };

    float shownValue = 0.0f, shownNorm = 0.0f, liveNorm = 0.0f;
    std::vector<Route> routes;
    bool highlighted = false, dropCandidate = false, dropHot = false;
    int gestureParameter = -1; // what the current press edits: the parameter or, with Alt, a depth

private:
    unsigned seenGeneration = 0;
    bool dragging = false;
    float dragNorm = 0.0f;
    juce::Point<float> lastDragPosition;
    juce::uint32 lastWheelTime = 0;
};

//======================================================================================
/** The knob. One design at any size: the dial takes the top of the bounds, label and value sit
    below it. If there is no room for two lines of text the label gives way to the value while the
    knob is hovered or dragged. */
class Knob final : public ParamControl
{
public:
    enum class Kind { standard, bipolar, heat };

    Knob (Context&, int parameterIndex, const juce::String& label, Kind = Kind::standard);

    /** Heat knobs (drive): 0 .. 1, how hard the stage is working right now. Makes the arc glow. */
    std::function<float()> heatSource;

    /** Largest dial diameter in pixels (the dial otherwise fills the bounds). */
    void setMaxDial (float diameter) { maxDial = diameter; }

    void paint (juce::Graphics&) override;
    void tick (double) override;

private:
    juce::Rectangle<int> textArea() const override;

    struct Layout
    {
        juce::Rectangle<float> dial, labelLine, valueLine; // valueLine is empty in one-line mode
    };
    Layout layout() const;

    Kind kind;
    float maxDial = 44.0f, shownHeat = 0.0f;
};

//======================================================================================
/** A horizontal bar with a centre detent for bipolar parameters (dynamics, modulation depth).
    With captions it shows them at the two ends above the bar; the value takes their place while
    the bar is hovered or away from its default. */
class BarSlider final : public ParamControl
{
public:
    BarSlider (Context&, int parameterIndex, const juce::String& label, const juce::String& leftCaption = {}, const juce::String& rightCaption = {});

    /** Shows the value above the bar at all times, also at the default (matrix depth bars). */
    void setShowsValueAlways (bool b) { showsValueAlways = b; }

    void paint (juce::Graphics&) override;

private:
    bool dragsHorizontally() const override { return true; }
    float pixelsForFullRange() const override { return (float) juce::jmax (40, getWidth()); }
    juce::Rectangle<int> textArea() const override;
    juce::Rectangle<float> track() const;

    bool hasTextLine() const noexcept { return showsValueAlways || label.isNotEmpty() || leftCaption.isNotEmpty(); }

    juce::String leftCaption, rightCaption;
    bool showsValueAlways = false;
};

//======================================================================================
/** A level or gain-reduction bar. It reads dB values from a function and repaints when the
    quarter-dB it shows changes, so a silent input costs nothing. */
class Meter final : public juce::Component, private Animated
{
public:
    enum class Kind { level, reduction };

    Meter (Context&, Kind, bool vertical);
    ~Meter() override;

    std::function<float()> read;     // dB (reduction: negative values)
    std::function<float()> readHold; // optional, level meters: peak hold in dB

    void setColour (juce::Colour c) { barColour = c; }
    void paint (juce::Graphics&) override;

    static constexpr float minDb = -60.0f, maxDb = 6.0f, maxReductionDb = 18.0f;

private:
    void tick (double) override;

    Context& ctx;
    Kind kind;
    bool vertical;
    juce::Colour barColour { colour::textDim };
    float shown = -100.0f, shownHold = -100.0f;
};
} // namespace ui
