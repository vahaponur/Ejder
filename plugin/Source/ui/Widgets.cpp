#include "Widgets.h"

namespace ui
{
namespace
{
const juce::Colour trackColour { 0xff3a2f27 };
const juce::Colour wellColour { 0xff14100e };

/** "+12.0 dB" -> "+12.0", "2.50 kHz" -> "2.50k": what fits under a small knob. */
juce::String withoutUnit (const juce::String& valueText)
{
    return valueText.replace (" kHz", "k").replace (" Hz", "").replace (" dB", "").replace (" %", "").replace (" ms", "ms").replace (" s", "s");
}

/** A dashed circle: the "you can drop a modulation source here" ring. */
void dashedRing (juce::Graphics& g, juce::Rectangle<float> bounds, float radius)
{
    juce::Path ring, dashed;
    ring.addRoundedRectangle (bounds, radius);
    const float dashes[] = { 3.0f, 3.0f };
    juce::PathStrokeType (1.0f).createDashedStroke (dashed, ring, dashes, 2);
    g.fillPath (dashed);
}
} // namespace

//======================================================================================
Widget::Widget (Context& c) : ctx (c) {}

Widget::~Widget()
{
    ctx.clearHovered (this);
}

void Widget::setDimmed (bool shouldBeDimmed)
{
    if (std::exchange (dimmed, shouldBeDimmed) != shouldBeDimmed)
        repaint();
}

void Widget::mouseEnter (const juce::MouseEvent&)
{
    ctx.setHovered (this, tip);
}

void Widget::mouseExit (const juce::MouseEvent&)
{
    ctx.clearHovered (this);
}

//======================================================================================
void drawIcon (juce::Graphics& g, Icon icon, juce::Rectangle<float> box, juce::Colour c)
{
    // Icons are polylines in a unit square, stroked 1.5 px with round joints: crisp at any size.
    juce::Path p;
    const auto line = [&p] (std::initializer_list<juce::Point<float>> points)
    {
        bool first = true;
        for (const auto& pt : points)
        {
            if (std::exchange (first, false))
                p.startNewSubPath (pt);
            else
                p.lineTo (pt);
        }
    };

    if (icon == Icon::previous)
        line ({ { 0.62f, 0.2f }, { 0.34f, 0.5f }, { 0.62f, 0.8f } });
    else if (icon == Icon::next)
        line ({ { 0.38f, 0.2f }, { 0.66f, 0.5f }, { 0.38f, 0.8f } });
    else if (icon == Icon::caret)
        line ({ { 0.24f, 0.38f }, { 0.5f, 0.64f }, { 0.76f, 0.38f } });
    else if (icon == Icon::save)
    {
        line ({ { 0.5f, 0.12f }, { 0.5f, 0.62f } });
        line ({ { 0.3f, 0.42f }, { 0.5f, 0.62f }, { 0.7f, 0.42f } });
        line ({ { 0.16f, 0.64f }, { 0.16f, 0.86f }, { 0.84f, 0.86f }, { 0.84f, 0.64f } });
    }
    else if (icon == Icon::undo || icon == Icon::redo)
    {
        p.startNewSubPath (0.74f, 0.82f);
        p.cubicTo (0.98f, 0.5f, 0.7f, 0.3f, 0.2f, 0.4f);
        line ({ { 0.42f, 0.2f }, { 0.2f, 0.4f }, { 0.4f, 0.6f } });

        if (icon == Icon::redo)
            p.applyTransform (juce::AffineTransform::scale (-1.0f, 1.0f).translated (1.0f, 0.0f));
    }
    else if (icon == Icon::copy)
    {
        line ({ { 0.14f, 0.5f }, { 0.86f, 0.5f } });
        line ({ { 0.6f, 0.26f }, { 0.86f, 0.5f }, { 0.6f, 0.74f } });
    }
    else if (icon == Icon::power)
    {
        p.addCentredArc (0.5f, 0.55f, 0.33f, 0.33f, 0.0f, 0.62f, juce::MathConstants<float>::twoPi - 0.62f, true);
        line ({ { 0.5f, 0.12f }, { 0.5f, 0.5f } });
    }
    else if (icon == Icon::close)
    {
        line ({ { 0.24f, 0.24f }, { 0.76f, 0.76f } });
        line ({ { 0.76f, 0.24f }, { 0.24f, 0.76f } });
    }

    p.applyTransform (juce::AffineTransform::scale (box.getWidth(), box.getHeight()).translated (box.getX(), box.getY()));
    g.setColour (c);
    g.strokePath (p, juce::PathStrokeType (1.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
}

//======================================================================================
Button::Button (Context& c, const juce::String& t, Icon i) : Widget (c), text (t), icon (i) {}

void Button::setText (const juce::String& t)
{
    if (text != t)
    {
        text = t;
        repaint();
    }
}

void Button::setIcon (Icon i)
{
    if (std::exchange (icon, i) != i)
        repaint();
}

void Button::setToggled (bool b)
{
    if (std::exchange (toggled, b) != b)
        ctx.repaint (*this);
}

void Button::paint (juce::Graphics& g)
{
    const auto r = getLocalBounds().toFloat();
    const bool enabled = isEnabled();
    const bool hover = isHovered() && enabled;
    const float radius = 4.0f;

    if (dimmed)
        g.beginTransparencyLayer (0.45f);

    if (toggled)
    {
        g.setColour (onColour.withAlpha (pressed ? 0.3f : (hover ? 0.24f : 0.16f)));
        g.fillRoundedRectangle (r, radius);
        g.setColour (onColour.withAlpha (0.5f));
        g.drawRoundedRectangle (r.reduced (0.5f), radius, 1.0f);
    }
    else if (outlined || hover || pressed)
    {
        panel (g, r, radius, pressed ? colour::surface : (hover ? colour::surfaceHover : colour::surfaceRaised),
               outlined ? colour::hairline : colour::hairline.withAlpha (0.0f));
    }

    const auto fg = ! enabled ? colour::textFaint : (toggled ? onColour.brighter (0.15f) : (hover ? colour::text : colour::textDim));
    const float iconSize = juce::jmin (12.0f, r.getHeight() - 4.0f);
    const auto f = r.getHeight() < 18.0f ? font (9.5f, Weight::demi) : font (11.5f, Weight::medium);

    if (text.isEmpty())
    {
        drawIcon (g, icon, r.withSizeKeepingCentre (iconSize, iconSize), fg);
    }
    else if (icon == Icon::none)
    {
        ui::text (g, text, r.reduced (2.0f, 0.0f), f, fg);
    }
    else
    {
        const float w = iconSize + 4.0f + textWidth (f, text);
        auto content = r.withSizeKeepingCentre (juce::jmin (w, r.getWidth() - 4.0f), r.getHeight());
        drawIcon (g, icon, content.removeFromLeft (iconSize).withSizeKeepingCentre (iconSize, iconSize), fg);
        ui::text (g, text, content.withTrimmedLeft (4.0f), f, fg, juce::Justification::centredLeft);
    }

    if (dimmed)
        g.endTransparencyLayer();
}

void Button::mouseDown (const juce::MouseEvent&)
{
    ctx.suppressTip();

    if (isEnabled())
    {
        pressed = true;
        repaint();
    }
}

void Button::mouseUp (const juce::MouseEvent& e)
{
    const bool fire = pressed && isEnabled() && getLocalBounds().contains (e.getPosition());
    pressed = false;
    repaint();

    if (fire && onClick != nullptr)
        onClick(); // may do anything, including deleting this button: nothing after it
}

//======================================================================================
ParamToggle::ParamToggle (Context& c, int parameterIndex, const juce::String& t, Icon i, const juce::String& undoName, bool isInverted)
    : Button (c, t, i), parameter (parameterIndex), inverted (isInverted)
{
    onClick = [this, undoName] { ctx.setValue (parameter, ctx.flag (parameter) ? 0.0f : 1.0f, undoName); };
    ctx.add (*this);
    tick (0.0);
}

ParamToggle::~ParamToggle()
{
    ctx.remove (*this);
}

void ParamToggle::tick (double)
{
    setToggled (ctx.flag (parameter) != inverted);
}

//======================================================================================
ChoiceButton::ChoiceButton (Context& c, int parameterIndex) : Widget (c), parameter (parameterIndex)
{
    ctx.add (*this);
    tick (0.0);
}

ChoiceButton::~ChoiceButton()
{
    ctx.remove (*this);
}

void ChoiceButton::tick (double)
{
    if (const int v = ctx.bank.getIndex (parameter); std::exchange (shown, v) != v)
        ctx.repaint (*this);
}

void ChoiceButton::paint (juce::Graphics& g)
{
    auto r = getLocalBounds().toFloat();
    const bool hover = isHovered();

    if (dimmed)
        g.beginTransparencyLayer (0.45f);

    panel (g, r, 4.0f, pressed ? colour::surface : (hover ? colour::surfaceHover : colour::surfaceRaised), colour::hairline);

    const auto& choices = params::definition (parameter).choices;
    const auto name = shortName != nullptr ? shortName (shown) : choices[juce::jlimit (0, juce::jmax (0, choices.size() - 1), shown)];
    const float caret = 9.0f;
    const float inset = r.getWidth() < 64.0f ? 5.0f : 8.0f;

    drawIcon (g, Icon::caret, r.removeFromRight (caret + inset).withTrimmedRight (inset - 1.0f).withSizeKeepingCentre (caret, caret),
              hover ? colour::text : colour::textDim);
    text (g, name, r.withTrimmedLeft (inset), font (11.5f, Weight::medium), hover ? colour::text : colour::text.withAlpha (0.86f),
          juce::Justification::centredLeft);

    if (dimmed)
        g.endTransparencyLayer();
}

void ChoiceButton::mouseDown (const juce::MouseEvent&)
{
    ctx.suppressTip();
    pressed = true;
    repaint();
}

void ChoiceButton::mouseUp (const juce::MouseEvent& e)
{
    const bool open = pressed && getLocalBounds().contains (e.getPosition());
    pressed = false;
    repaint();

    if (! open)
        return;

    const auto& def = params::definition (parameter);
    Menu menu;
    menu.header (def.name);

    for (int i = 0; i < def.choices.size(); ++i)
        menu.item (100 + i, def.choices[i], i == shown);

    ctx.showMenu (menu, *this, getLocalBounds(), [&c = ctx, p = parameter] (int id) { c.setValue (p, (float) (id - 100), "Change " + params::definition (p).name); });
}

//======================================================================================
ParamControl::ParamControl (Context& c, int parameterIndex, const juce::String& l)
    : Widget (c), parameter (parameterIndex), target (params::targetForParameterIndex (parameterIndex)), label (l)
{
    ctx.add (*this);
    tick (0.0);
}

ParamControl::~ParamControl()
{
    // A control can disappear in the middle of a drag (its band is removed by the host or by undo,
    // the editor is closed): the host must still get the end of the gesture it was told about.
    if (dragging)
        ctx.endGesture (gestureParameter);

    ctx.remove (*this);
}

float ParamControl::defaultNorm() const
{
    return ctx.bank.parameter (parameter).convertTo0to1 (params::definition (parameter).defaultValue);
}

juce::Range<float> ParamControl::routeRange (const Route& route) const noexcept
{
    const bool envelope = route.source == ejder::ModSource::Env1 || route.source == ejder::ModSource::Env2;
    const float a = envelope ? shownNorm : shownNorm - std::abs (route.depth);
    const float b = envelope ? shownNorm + route.depth : shownNorm + std::abs (route.depth);
    return { juce::jlimit (0.0f, 1.0f, juce::jmin (a, b)), juce::jlimit (0.0f, 1.0f, juce::jmax (a, b)) };
}

void ParamControl::tick (double)
{
    bool dirty = false;

    if (const float v = ctx.value (parameter); ! juce::exactlyEqual (v, shownValue) || seenGeneration == 0)
    {
        shownValue = v;
        shownNorm = ctx.normalised (parameter);
        dirty = true;
    }

    float live = shownNorm;

    if (target != ejder::target::none)
    {
        if (seenGeneration != ctx.slotsGeneration())
        {
            routes.clear();
            for (const auto& slot : ctx.slots())
                if (slot.target == target && slot.source != ejder::ModSource::None)
                    routes.push_back ({ slot.source, (float) slot.depth });

            dirty = true;
        }

        if (! routes.empty())
        {
            // The engine reports the modulated value in its own units; bring it back to 0 .. 1.
            const auto& def = params::definition (parameter);
            const float plain = params::fromEngineUnits (parameter, (double) ctx.processor.getModulatedValue (target));
            live = ctx.bank.parameter (parameter).convertTo0to1 (juce::jlimit (def.min, def.max, plain));
        }

        const auto hasRouteFrom = [this] (ejder::ModSource s)
        {
            return std::any_of (routes.begin(), routes.end(), [s] (const Route& r) { return r.source == s; });
        };

        const bool nowHighlighted = ctx.highlightedSource != ejder::ModSource::None && hasRouteFrom (ctx.highlightedSource);
        const bool nowCandidate = ctx.dragSource != ejder::ModSource::None;
        const bool nowHot = nowCandidate && ctx.dragTarget == target;

        dirty = dirty || nowHighlighted != highlighted || nowCandidate != dropCandidate || nowHot != dropHot;
        highlighted = nowHighlighted;
        dropCandidate = nowCandidate;
        dropHot = nowHot;
    }

    seenGeneration = ctx.slotsGeneration();

    if (std::abs (live - liveNorm) > 0.002f)
    {
        liveNorm = live;
        dirty = true;
    }

    if (dirty)
        ctx.repaint (*this);
}

void ParamControl::mouseDown (const juce::MouseEvent& e)
{
    ctx.suppressTip();

    if (e.mods.isPopupMenu())
    {
        ctx.showControlMenu (parameter, *this, getLocalBounds());
        return;
    }

    pressed = true;
    dragging = false;
    gestureParameter = parameter;

    // Alt-drag on a modulated control edits the depth of its newest routing instead of the value.
    if (e.mods.isAltDown() && target != ejder::target::none)
        if (const int slot = ctx.editableSlotFor (target); slot >= 0)
            gestureParameter = params::index::mod (slot, params::ModField::depth);

    dragNorm = ctx.normalised (gestureParameter);
    lastDragPosition = e.position;
    repaint();
}

void ParamControl::mouseDrag (const juce::MouseEvent& e)
{
    if (! pressed)
        return;

    if (! dragging)
    {
        if (e.getDistanceFromDragStart() < 2)
            return;

        dragging = true; // the undo transaction and the host gesture start with the first real movement
        ctx.beginGesture (gestureParameter);
    }

    // Incremental, so that pressing or releasing Shift mid-drag changes the gearing without a jump.
    // dragNorm is kept unrounded: the parameter snaps to its grid, the drag must not.
    const float pixels = dragsHorizontally() ? e.position.x - lastDragPosition.x : lastDragPosition.y - e.position.y;
    lastDragPosition = e.position;
    dragNorm = juce::jlimit (0.0f, 1.0f, dragNorm + pixels / pixelsForFullRange() * (e.mods.isShiftDown() ? 0.1f : 1.0f));
    ctx.setInGesture (gestureParameter, ctx.fromNormalised (gestureParameter, dragNorm));
}

void ParamControl::mouseUp (const juce::MouseEvent& e)
{
    const bool wasClick = pressed && ! dragging;

    if (dragging)
        ctx.endGesture (gestureParameter);

    pressed = dragging = false;
    repaint();

    if (wasClick && ! e.mods.isPopupMenu() && e.getNumberOfClicks() < 2 && textArea().contains (e.getPosition()))
        ctx.typeValue (parameter, *this, textArea());
}

void ParamControl::mouseDoubleClick (const juce::MouseEvent& e)
{
    if (textArea().contains (e.getPosition()))
        return;

    // The second press of the double-click is still down. It must not turn into a drag: that drag
    // would start from the value the control had before the reset and jump straight back to it.
    if (dragging)
        ctx.endGesture (gestureParameter);

    pressed = dragging = false;
    ctx.setValue (parameter, params::definition (parameter).defaultValue, "Reset " + params::definition (parameter).name);
    repaint();
}

void ParamControl::mouseWheelMove (const juce::MouseEvent& e, const juce::MouseWheelDetails& wheel)
{
    // Not during a drag (one gesture per parameter at a time), and not from the momentum of a
    // trackpad flick, which would keep turning the control after the fingers have left.
    if (juce::approximatelyEqual (wheel.deltaY, 0.0f) || dragging || wheel.isInertial)
        return;

    // A burst of wheel events is one undo step: only a pause starts a new transaction.
    const auto now = juce::Time::getMillisecondCounter();
    if (now - lastWheelTime > 600)
        ctx.beginGesture (parameter);
    else
        ctx.bank.parameter (parameter).beginChangeGesture();

    lastWheelTime = now;
    const float step = wheel.deltaY * (e.mods.isShiftDown() ? 0.05f : 0.25f); // one notch (0.1) = 2.5 % of the range
    ctx.setInGesture (parameter, ctx.fromNormalised (parameter, ctx.normalised (parameter) + step));
    ctx.endGesture (parameter);
}

//======================================================================================
Knob::Knob (Context& c, int parameterIndex, const juce::String& l, Kind k) : ParamControl (c, parameterIndex, l), kind (k) {}

Knob::Layout Knob::layout() const
{
    const auto b = getLocalBounds().toFloat();
    const float labelH = 12.0f, valueH = maxDial >= 56.0f ? 17.0f : 12.0f, gap = 2.0f;
    const bool twoLines = b.getWidth() >= 40.0f && b.getHeight() >= 28.0f + gap + labelH + valueH; // only if a 28 px dial still fits
    const float textH = twoLines ? labelH + valueH : labelH;
    const float d = std::floor (juce::jmax (12.0f, juce::jmin (maxDial, b.getWidth(), b.getHeight() - textH - gap)));
    const float top = std::floor (b.getY() + (b.getHeight() - (d + gap + textH)) * 0.5f);

    Layout l;
    l.dial = { std::floor (b.getCentreX() - d * 0.5f), top, d, d };
    l.labelLine = { b.getX(), top + d + gap, b.getWidth(), labelH };

    if (twoLines)
        l.valueLine = { b.getX(), l.labelLine.getBottom(), b.getWidth(), valueH };

    return l;
}

juce::Rectangle<int> Knob::textArea() const
{
    const auto l = layout();
    return l.labelLine.getUnion (l.valueLine.isEmpty() ? l.labelLine : l.valueLine).toNearestInt();
}

void Knob::tick (double elapsed)
{
    if (heatSource != nullptr)
        if (const float h = std::round (juce::jlimit (0.0f, 1.0f, heatSource()) * 64.0f) / 64.0f; ! juce::exactlyEqual (h, shownHeat))
        {
            shownHeat = h;
            ctx.repaint (*this);
        }

    ParamControl::tick (elapsed);
}

void Knob::paint (juce::Graphics& g)
{
    const auto l = layout();
    const bool active = isActive();

    if (dimmed)
        g.beginTransparencyLayer (0.38f);

    // Geometry, from the outside in: a 2.5 px ring that belongs to modulation, the value arc, a
    // gap, the body. The arc sweeps 270 degrees and leaves the bottom open.
    const auto c = l.dial.getCentre();
    const float outer = l.dial.getWidth() * 0.5f;
    const float thickness = outer >= 28.0f ? 3.5f : (outer >= 17.0f ? 2.5f : 2.0f);
    const float arcRadius = outer - 2.5f - thickness * 0.5f;
    const float bodyRadius = arcRadius - thickness * 0.5f - 2.0f;
    const float sweep = 2.356f;
    const auto angle = [sweep] (float n) { return -sweep + 2.0f * sweep * n; };

    g.setColour (trackColour);
    arc (g, c, arcRadius, -sweep, sweep, thickness);

    if (kind == Kind::heat)
    {
        if (shownHeat > 0.02f) // the stage is working: the arc glows
        {
            g.setColour (heat (shownHeat).withAlpha (0.2f * shownHeat));
            arc (g, c, arcRadius, -sweep, angle (shownNorm), thickness + 6.0f);
        }

        // The arc runs through the heat ramp along its length: more drive reaches hotter colours.
        const int segments = 24;
        for (int i = 0; i < segments && (float) i / (float) segments < shownNorm; ++i)
        {
            const float t0 = (float) i / (float) segments, t1 = juce::jmin (shownNorm, (float) (i + 1) / (float) segments);
            g.setColour (heat (t0));
            arc (g, c, arcRadius, angle (t0), angle (t1), thickness);
        }
    }
    else
    {
        g.setColour (active ? accent.brighter (0.2f) : accent);
        arc (g, c, arcRadius, angle (kind == Kind::bipolar ? defaultNorm() : 0.0f), angle (shownNorm), thickness);

        if (kind == Kind::bipolar) // a notch marks the centre
        {
            g.setColour (colour::textDim);
            g.fillEllipse (juce::Rectangle<float> (2.0f, 2.0f).withCentre (onCircle (c, arcRadius, angle (defaultNorm()))));
        }
    }

    // Body: a soft shadow, a top-lit face, a rim, and the pointer.
    g.setColour (juce::Colours::black.withAlpha (0.35f));
    g.fillEllipse (juce::Rectangle<float> (2.0f * bodyRadius + 2.0f, 2.0f * bodyRadius + 2.0f).withCentre (c.translated (0.0f, 1.5f)));

    const auto body = juce::Rectangle<float> (2.0f * bodyRadius, 2.0f * bodyRadius).withCentre (c);
    const auto lift = active ? 0.07f : 0.0f;
    g.setGradientFill ({ juce::Colour (0xff342b26).brighter (lift), 0.0f, body.getY(), juce::Colour (0xff1d1816).brighter (lift), 0.0f, body.getBottom(), false });
    g.fillEllipse (body);

    if (kind == Kind::heat && shownHeat > 0.02f)
    {
        g.setColour (heat (shownHeat).withAlpha (0.16f * shownHeat));
        g.fillEllipse (body);
    }

    if (dropHot)
    {
        g.setColour (sourceColour (ctx.dragSource).withAlpha (0.3f));
        g.fillEllipse (body);
    }

    g.setColour (juce::Colour (0xff4a3d35).withAlpha (active ? 1.0f : 0.8f));
    g.drawEllipse (body.reduced (0.5f), 1.0f);

    const float a = angle (shownNorm);
    g.setColour (colour::text);
    g.drawLine ({ onCircle (c, bodyRadius * 0.4f, a), onCircle (c, bodyRadius - 2.0f, a) }, juce::jmax (1.5f, outer / 11.0f));

    // Modulation: each routing's range on the outer ring in the source's tint, and a live dot on
    // the value arc where the engine has the parameter right now.
    for (const auto& route : routes)
    {
        const auto range = routeRange (route);
        g.setColour (sourceColour (route.source).withAlpha (highlighted && route.source != ctx.highlightedSource ? 0.4f : 1.0f));
        arc (g, c, outer - 0.75f, angle (range.getStart()), angle (range.getEnd()), 1.5f);
    }

    if (! routes.empty())
    {
        const auto dot = juce::Rectangle<float> (thickness + 2.0f, thickness + 2.0f).withCentre (onCircle (c, arcRadius, angle (liveNorm)));
        g.setColour (colour::backgroundBottom);
        g.fillEllipse (dot.expanded (1.0f));
        g.setColour (sourceColour (routes.front().source));
        g.fillEllipse (dot);
    }

    if (highlighted)
    {
        g.setColour (sourceColour (ctx.highlightedSource).withAlpha (0.35f));
        g.drawEllipse (l.dial.reduced (0.75f), 1.0f);
    }
    else if (dropCandidate)
    {
        g.setColour (sourceColour (ctx.dragSource).withAlpha (dropHot ? 1.0f : 0.45f));
        dashedRing (g, l.dial.reduced (0.5f), outer);
    }

    // Text
    const auto value = valueText();

    if (l.valueLine.isEmpty())
    {
        if (active)
            text (g, withoutUnit (value), l.labelLine.expanded (2.0f, 0.0f), valueFont (10.5f), colour::text);
        else
            text (g, label, l.labelLine, labelFont (9.0f), colour::textDim);
    }
    else
    {
        const bool large = maxDial >= 56.0f;
        text (g, label, l.labelLine, labelFont (large ? 10.0f : 9.0f), colour::textDim);
        text (g, l.valueLine.getWidth() < 52.0f ? withoutUnit (value) : value, l.valueLine,
              large ? font (14.0f, Weight::demi) : valueFont (11.0f), active ? colour::text : colour::text.withAlpha (0.86f));
    }

    if (dimmed)
        g.endTransparencyLayer();
}

//======================================================================================
BarSlider::BarSlider (Context& c, int parameterIndex, const juce::String& l, const juce::String& left, const juce::String& right)
    : ParamControl (c, parameterIndex, l), leftCaption (left), rightCaption (right)
{
}

juce::Rectangle<float> BarSlider::track() const
{
    const auto b = getLocalBounds().toFloat();
    const bool hasText = hasTextLine();
    const float y = hasText ? b.getBottom() - 10.0f : std::floor (b.getCentreY() - 2.0f);
    return { b.getX() + 3.0f, y, b.getWidth() - 6.0f, 4.0f };
}

juce::Rectangle<int> BarSlider::textArea() const
{
    return hasTextLine() ? getLocalBounds().withTrimmedBottom (16) : juce::Rectangle<int>();
}

void BarSlider::paint (juce::Graphics& g)
{
    const auto tr = track();
    const bool active = isActive();
    const auto xOf = [&tr] (float n) { return tr.getX() + tr.getWidth() * n; };
    const float centre = defaultNorm();

    if (dimmed)
        g.beginTransparencyLayer (0.38f);

    g.setColour (trackColour);
    g.fillRoundedRectangle (tr, 2.0f);
    g.setColour (active ? accent.brighter (0.2f) : accent);
    g.fillRoundedRectangle (tr.withX (juce::jmin (xOf (centre), xOf (shownNorm))).withWidth (std::abs (xOf (shownNorm) - xOf (centre))), 2.0f);
    g.setColour (colour::textDim);
    g.fillRect (std::round (xOf (centre)), tr.getY() - 2.0f, 1.0f, tr.getHeight() + 4.0f);
    g.setColour (colour::text);
    g.fillRoundedRectangle (juce::Rectangle<float> (3.0f, 12.0f).withCentre ({ xOf (shownNorm), tr.getCentreY() }), 1.5f);

    for (const auto& route : routes)
    {
        const auto range = routeRange (route);
        g.setColour (sourceColour (route.source));
        g.fillRect (xOf (range.getStart()), tr.getY() - 4.5f, juce::jmax (2.0f, xOf (range.getEnd()) - xOf (range.getStart())), 1.5f);
    }

    if (! routes.empty())
    {
        g.setColour (sourceColour (routes.front().source));
        g.fillEllipse (juce::Rectangle<float> (5.0f, 5.0f).withCentre ({ xOf (liveNorm), tr.getCentreY() }));
    }

    if (highlighted || dropCandidate)
    {
        g.setColour (sourceColour (highlighted ? ctx.highlightedSource : ctx.dragSource).withAlpha (dropHot ? 1.0f : 0.45f));
        dashedRing (g, getLocalBounds().toFloat().reduced (0.5f), 4.0f);
    }

    if (const auto area = textArea().toFloat(); ! area.isEmpty())
    {
        const bool atDefault = std::abs (shownNorm - centre) < 1.0e-4f;

        if (active || ! atDefault || showsValueAlways)
        {
            text (g, valueText(), area, valueFont (area.getWidth() < 80.0f ? 10.0f : 11.0f), colour::text);
        }
        else
        {
            const auto f = labelFont (8.5f);
            text (g, leftCaption, area.withTrimmedLeft (2.0f), f, colour::textFaint.brighter (0.25f), juce::Justification::centredLeft);
            text (g, rightCaption, area.withTrimmedRight (2.0f), f, colour::textFaint.brighter (0.25f), juce::Justification::centredRight);

            if (area.getWidth() >= textWidth (f, leftCaption + rightCaption) + textWidth (labelFont (9.0f), label) + 24.0f)
                text (g, label, area, labelFont (9.0f), colour::textDim);
        }
    }

    if (dimmed)
        g.endTransparencyLayer();
}

//======================================================================================
Meter::Meter (Context& c, Kind k, bool isVertical) : ctx (c), kind (k), vertical (isVertical)
{
    setInterceptsMouseClicks (false, false);
    ctx.add (*this);
}

Meter::~Meter()
{
    ctx.remove (*this);
}

void Meter::tick (double)
{
    const auto quantise = [] (float dB) { return std::round (juce::jlimit (minDb, maxDb, dB) * 4.0f) * 0.25f; };
    const float v = read != nullptr ? quantise (read()) : minDb;
    const float h = readHold != nullptr ? quantise (readHold()) : minDb;

    if (! juce::exactlyEqual (v, shown) || ! juce::exactlyEqual (h, shownHold))
    {
        shown = v;
        shownHold = h;
        ctx.repaint (*this);
    }
}

void Meter::paint (juce::Graphics& g)
{
    const auto b = getLocalBounds().toFloat();
    g.setColour (wellColour);
    g.fillRoundedRectangle (b, 1.5f);

    // Slices a fraction off the "full" end of the bar: bottom-up / left-to-right for levels,
    // top-down / right-to-left for gain reduction.
    const auto slice = [&] (float from, float to, bool fromFarEnd)
    {
        if (vertical)
            return fromFarEnd ? b.withY (b.getY() + b.getHeight() * from).withHeight (b.getHeight() * (to - from))
                              : b.withY (b.getBottom() - b.getHeight() * to).withHeight (b.getHeight() * (to - from));

        return fromFarEnd ? b.withX (b.getRight() - b.getWidth() * to).withWidth (b.getWidth() * (to - from))
                          : b.withX (b.getX() + b.getWidth() * from).withWidth (b.getWidth() * (to - from));
    };

    if (kind == Kind::reduction)
    {
        g.setColour (barColour);
        g.fillRoundedRectangle (slice (0.0f, juce::jlimit (0.0f, 1.0f, -shown / maxReductionDb), true), 1.5f);
        return;
    }

    const auto position = [] (float dB) { return juce::jlimit (0.0f, 1.0f, (dB - minDb) / (maxDb - minDb)); };
    const float level = position (shown), zero = position (0.0f);

    g.setColour (barColour);
    g.fillRoundedRectangle (slice (0.0f, juce::jmin (level, zero), false), 1.5f);

    if (level > zero) // over full scale: the top of the bar turns red
    {
        g.setColour (colour::heatLow);
        g.fillRect (slice (zero, level, false));
    }

    if (readHold != nullptr && shownHold > minDb)
    {
        const float hold = position (shownHold);
        g.setColour (shownHold > 0.0f ? colour::heatLow : colour::text.withAlpha (0.8f));
        g.fillRect (slice (juce::jmax (0.0f, hold - (vertical ? 1.0f / b.getHeight() : 1.0f / b.getWidth())), hold, false));
    }
}
} // namespace ui
