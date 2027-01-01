#include "ModDock.h"

namespace ui
{
namespace
{
namespace idx = params::index;

const juce::Colour wellColour { 0xff120e0d };

juce::String sourceName (ejder::ModSource s) { return ejder::kModSourceNames[(int) s]; }

/** "Band 1 Tone Presence" -> "B1 Tone Presence": what fits a matrix cell. */
juce::String shortTargetName (int target)
{
    return params::modTargetNames()[target].replace ("Band ", "B").replace ("Crossover ", "Xover ");
}

/** "Band 3 Tone Presence" -> "B3 Presence", "Band 1 Feedback Freq" -> "B1 Fb Freq": for the narrowest cells. */
juce::String shortestTargetName (int target)
{
    return shortTargetName (target).replace ("Tone ", "").replace ("Feedback Freq", "Fb Freq").replace ("Global ", "").replace (" Gain", "");
}

/** Position in the editor of a point in one of its descendants (the editor may itself sit
    inside a host's wrapper component, so the top-level component is not it). */
juce::Point<int> inEditor (juce::Component& c, juce::Point<int> local)
{
    if (auto* editor = c.findParentComponentOfClass<juce::AudioProcessorEditor>())
        return editor->getLocalPoint (&c, local);

    return local;
}
} // namespace

//======================================================================================
SourceTile::SourceTile (Context& c, ejder::ModSource s) : Widget (c), source (s)
{
    const int n = (int) s - 1;
    const auto name = sourceName (s);

    if (isLfo())
    {
        shape = std::make_unique<ChoiceButton> (c, idx::lfo (n, params::LfoField::shape));
        shape->shortName = [] (int i)
        {
            static const char* const names[ejder::kNumLfoShapes] = { "Sine", "Tri", "Saw", "Ramp", "Sqr", "S&H", "Drift" };
            return juce::String (names[juce::jlimit (0, ejder::kNumLfoShapes - 1, i)]);
        };
        shape->setTip (name + " waveform.");
        division = std::make_unique<ChoiceButton> (c, idx::lfo (n, params::LfoField::division));
        division->setTip (name + " cycle length in note values, locked to the host tempo.");
        sync = std::make_unique<ParamToggle> (c, idx::lfo (n, params::LfoField::sync), "SYNC", Icon::none, "LFO Sync");
        sync->setTip ("Lock " + name + " to the host tempo.");
        rate = std::make_unique<Knob> (c, idx::lfo (n, params::LfoField::rate), "RATE");
        rate->setTip (name + " rate.");
        phase = std::make_unique<Knob> (c, idx::lfo (n, params::LfoField::phase), "PHASE");
        phase->setTip (name + " phase offset.");
    }
    else
    {
        const int e = n - ejder::kNumLfos;
        envSource = std::make_unique<ChoiceButton> (c, idx::env (e, params::EnvField::source));
        envSource->shortName = [] (int i)
        {
            return i == 1 ? juce::String ("Side") : juce::String (ejder::kEnvSourceNames[juce::jlimit (0, ejder::kNumEnvSources - 1, i)]);
        };
        envSource->setTip ("What " + name + " listens to: the plugin input, the side-chain input or one band.");
        attack = std::make_unique<Knob> (c, idx::env (e, params::EnvField::attack), "ATK");
        attack->setTip (name + " attack time.");
        release = std::make_unique<Knob> (c, idx::env (e, params::EnvField::release), "REL");
        release->setTip (name + " release time.");
        sensitivity = std::make_unique<Knob> (c, idx::env (e, params::EnvField::sensitivity), "SENS", Knob::Kind::bipolar);
        sensitivity->setTip (name + " sensitivity: gain in front of the detector.");
    }

    const auto tint = sourceColour (source);
    for (auto* k : { rate.get(), phase.get(), attack.get(), release.get(), sensitivity.get() })
        if (k != nullptr)
        {
            k->setAccent (tint);
            addAndMakeVisible (*k);
        }

    for (auto* w : std::initializer_list<juce::Component*> { shape.get(), division.get(), envSource.get(), sync.get() })
        if (w != nullptr)
            addAndMakeVisible (*w);

    if (sync != nullptr)
        sync->setOnColour (tint);

    setTip ("Drag the title onto any knob or crossover line to modulate it with " + name + ". Rest the mouse here to see what " + name + " drives.");
    ctx.add (*this);
    tick (0.0);
}

SourceTile::~SourceTile()
{
    ctx.remove (*this);
}

juce::Rectangle<int> SourceTile::titleArea() const
{
    return getLocalBounds().reduced (6).removeFromTop (20);
}

juce::Rectangle<float> SourceTile::handleArea() const
{
    return titleArea().removeFromLeft (14).toFloat().withSizeKeepingCentre (12.0f, 12.0f);
}

void SourceTile::tick (double)
{
    int routes = 0;
    for (const auto& slot : ctx.slots())
        routes += slot.source == source && slot.target != ejder::target::none ? 1 : 0;

    const bool synced = sync != nullptr && ctx.flag (idx::lfo ((int) source - 1, params::LfoField::sync));

    if (routes != shownRoutes || synced != shownSync)
    {
        shownRoutes = routes;
        shownSync = synced;
        resized(); // the rate knob and the division box share a place
        ctx.repaint (*this);
    }

    if (! isVisible())
        return;

    // The scope scrolls for as long as the value moves; once a whole screen of it is flat
    // (engine stopped, envelope at rest) it stops asking for repaints.
    const float v = ctx.processor.getModSourceValue (source);
    const float previous = history[(size_t) ((historyHead + historyLength - 1) % historyLength)];
    history[(size_t) historyHead] = v;
    historyHead = (historyHead + 1) % historyLength;
    unchangedTicks = std::abs (v - previous) < 1.0e-4f ? juce::jmin (historyLength, unchangedTicks + 1) : 0;

    if (unchangedTicks < historyLength)
    {
        ++ctx.repaintCount;
        repaint (scopeArea);
    }
}

void SourceTile::resized()
{
    auto inner = getLocalBounds().reduced (6);
    auto title = inner.removeFromTop (20);

    if (sync != nullptr)
        sync->setBounds (title.removeFromRight (38).withSizeKeepingCentre (38, 16));

    inner.removeFromTop (2);
    auto controls = inner.removeFromBottom (40);
    inner.removeFromBottom (4);
    scopeArea = inner;

    // A choice box on the left, knobs on the right; the boxes line up with the dials and get
    // their caption on the knobs' label line (drawn in paint()).
    const auto box = [] (juce::Rectangle<int> cell) { return cell.reduced (1, 0).withHeight (20).translated (0, 3); };
    const int w = controls.getWidth();

    if (isLfo())
    {
        shape->setBounds (box (controls.removeFromLeft (w * 33 / 100)));
        auto middle = controls.removeFromLeft (w * 37 / 100);
        division->setBounds (box (middle));
        rate->setBounds (middle);
        division->setVisible (shownSync);
        rate->setVisible (! shownSync);
        phase->setBounds (controls);
    }
    else
    {
        envSource->setBounds (box (controls.removeFromLeft (w * 40 / 100)));
        const int knobW = controls.getWidth() / 3;
        attack->setBounds (controls.removeFromLeft (knobW));
        release->setBounds (controls.removeFromLeft (knobW));
        sensitivity->setBounds (controls);
    }
}

void SourceTile::paint (juce::Graphics& g)
{
    const auto tint = sourceColour (source);
    const bool lit = isHovered() || draggingHandle;
    panel (g, getLocalBounds().toFloat(), 5.0f, colour::surface, lit ? tint.withAlpha (0.55f) : colour::hairline);

    // Title: the handle (a plug in the source's tint), the name, the number of routings.
    auto title = titleArea().toFloat();
    const auto handle = handleArea();
    g.setColour (tint.withAlpha (lit ? 1.0f : 0.9f));
    g.fillEllipse (handle);
    g.setColour (colour::surface);
    g.fillEllipse (handle.reduced (3.5f));
    title.removeFromLeft (20.0f);

    const auto nameFont = font (11.5f, Weight::demi);
    const auto name = sourceName (source);
    text (g, name, title, nameFont, colour::text, juce::Justification::centredLeft);

    if (shownRoutes > 0)
        text (g, juce::String (shownRoutes) + (shownRoutes == 1 ? " routing" : " routings"),
              title.withTrimmedLeft (textWidth (nameFont, name) + 8.0f).withTrimmedRight (sync != nullptr ? 42.0f : 0.0f), font (10.0f), colour::textDim,
              juce::Justification::centredLeft);

    // Scope
    const auto scope = scopeArea.toFloat();
    g.setColour (wellColour);
    g.fillRoundedRectangle (scope, 3.0f);

    const auto plot = scope.reduced (3.0f);
    const bool bipolar = isLfo();
    const float zero = bipolar ? plot.getCentreY() : plot.getBottom();
    const auto yOf = [&] (float v) { return bipolar ? zero - v * plot.getHeight() * 0.5f : zero - v * plot.getHeight(); };

    g.setColour (colour::hairline);
    g.fillRect (plot.getX(), std::round (zero), plot.getWidth(), 1.0f);

    juce::Path trace;
    for (int i = 0; i < historyLength; ++i)
    {
        const float v = juce::jlimit (-1.0f, 1.0f, history[(size_t) ((historyHead + i) % historyLength)]);
        const juce::Point<float> p (plot.getX() + plot.getWidth() * (float) i / (float) (historyLength - 1), yOf (v));

        if (i == 0)
            trace.startNewSubPath (p);
        else
            trace.lineTo (p);
    }

    g.setColour (tint);
    g.strokePath (trace, juce::PathStrokeType (1.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
    trace.lineTo (plot.getRight(), zero);
    trace.lineTo (plot.getX(), zero);
    trace.closeSubPath();
    g.setColour (tint.withAlpha (0.12f));
    g.fillPath (trace);

    const float newest = juce::jlimit (-1.0f, 1.0f, history[(size_t) ((historyHead + historyLength - 1) % historyLength)]);
    g.setColour (colour::text);
    g.fillEllipse (juce::Rectangle<float> (4.0f, 4.0f).withCentre ({ plot.getRight() - 1.0f, yOf (newest) }));

    // Captions of the choice boxes, on the label line of the knobs beside them.
    const auto caption = [&] (const ChoiceButton* b, const char* label)
    {
        if (b != nullptr && b->isVisible())
            text (g, label, b->getBounds().toFloat().withY ((float) b->getBottom() + 5.0f).withHeight (12.0f), labelFont (9.0f), colour::textDim);
    };
    caption (shape.get(), "SHAPE");
    caption (division.get(), "LENGTH");
    caption (envSource.get(), "SOURCE");
}

void SourceTile::mouseMove (const juce::MouseEvent& e)
{
    setMouseCursor (titleArea().contains (e.getPosition()) ? juce::MouseCursor::DraggingHandCursor : juce::MouseCursor::NormalCursor);
}

void SourceTile::mouseDown (const juce::MouseEvent& e)
{
    ctx.suppressTip();

    if (! titleArea().contains (e.getPosition()) || e.mods.isPopupMenu())
        return;

    draggingHandle = true;
    ctx.dragSource = source;
    ctx.dragOrigin = ctx.dragPosition = inEditor (*this, handleArea().getCentre().roundToInt());
    ctx.modDragMoved (inEditor (*this, e.getPosition()), false);
    repaint();
}

void SourceTile::mouseDrag (const juce::MouseEvent& e)
{
    if (draggingHandle)
        ctx.modDragMoved (inEditor (*this, e.getPosition()), false);
}

void SourceTile::mouseUp (const juce::MouseEvent& e)
{
    if (std::exchange (draggingHandle, false))
    {
        ctx.modDragMoved (inEditor (*this, e.getPosition()), true);
        repaint();
    }
}

//======================================================================================
SlotRow::SlotRow (Context& c, int slotIndex)
    : Widget (c), slot (slotIndex), depth (c, idx::mod (slotIndex, params::ModField::depth), {}), remove (c, {}, Icon::close)
{
    depth.setShowsValueAlways (true);
    depth.setTip ("Modulation depth, as a share of the control's whole range. Negative depths invert the source. "
                  "Drag the bar (double-click for 0) or click the number to type it.");
    remove.setTip ("Remove this routing.");
    remove.onClick = [this] { ctx.processor.removeModulation (slot); };
    addChildComponent (depth);
    addChildComponent (remove);
    ctx.add (*this);
    tick (0.0);
}

SlotRow::~SlotRow()
{
    ctx.remove (*this);
}

ejder::ModSource SlotRow::hoveredSource() const noexcept
{
    const auto* h = ctx.hoveredComponent();
    return h != nullptr && (h == this || isParentOf (h)) && isUsed() ? shown.source : ejder::ModSource::None;
}

void SlotRow::tick (double)
{
    const auto& now = ctx.slots()[(size_t) slot];

    if (known && now.source == shown.source && now.target == shown.target && juce::exactlyEqual (now.depth, shown.depth))
        return;

    known = true;
    shown = now;
    depth.setVisible (isUsed());
    remove.setVisible (isUsed());
    depth.setAccent (sourceColour (shown.source));
    ctx.repaint (*this);
}

juce::Rectangle<int> SlotRow::sourceCell() const
{
    return getLocalBounds().withTrimmedLeft (20).withWidth (54).reduced (0, 3);
}

juce::Rectangle<int> SlotRow::targetCell() const
{
    const int left = sourceCell().getRight() + 2;
    return getLocalBounds().withLeft (left).withRight (juce::jmax (left, depth.getX() - 6)).reduced (0, 3);
}

SlotRow::Cell SlotRow::cellAt (juce::Point<int> p) const
{
    if (! isUsed()) // an empty slot is one big "add routing" button
        return getLocalBounds().contains (p) ? Cell::source : Cell::none;

    return sourceCell().contains (p) ? Cell::source : (targetCell().contains (p) ? Cell::target : Cell::none);
}

void SlotRow::resized()
{
    // The depth bar carries its value above the track, so the row needs no separate number.
    auto b = getLocalBounds();
    remove.setBounds (b.removeFromRight (20).withSizeKeepingCentre (18, 18));
    b.removeFromRight (2);
    depth.setBounds (b.removeFromRight (juce::jlimit (56, 96, getWidth() / 4)));
}

void SlotRow::paint (juce::Graphics& g)
{
    auto b = getLocalBounds().toFloat();
    const bool used = isUsed(), hover = isHovered();

    if (hover && used)
    {
        g.setColour (colour::surfaceHover.withAlpha (0.55f));
        g.fillRoundedRectangle (b, 4.0f);
    }

    text (g, juce::String (slot + 1).paddedLeft ('0', 2), b.removeFromLeft (20.0f), font (9.5f, Weight::medium), colour::textFaint.brighter (0.2f));

    if (! used)
    {
        if (hover)
        {
            text (g, "+  Add routing", b.withTrimmedLeft (4.0f), font (11.0f, Weight::medium), pressCell != Cell::none ? colour::text : colour::textDim,
                  juce::Justification::centredLeft);
        }
        else
        {
            g.setColour (colour::hairline);
            g.fillRect (b.getX() + 4.0f, std::round (b.getCentreY()), 14.0f, 1.0f);
        }

        return;
    }

    const auto cellBackground = [&] (Cell cell, juce::Rectangle<int> area)
    {
        if (hover && (hoverCell == cell || pressCell == cell))
            panel (g, area.toFloat(), 3.0f, pressCell == cell ? colour::surface : colour::surfaceHover.brighter (0.06f), colour::hairlineBright);
    };

    const auto source = sourceCell(), target = targetCell();
    cellBackground (Cell::source, source);
    cellBackground (Cell::target, target);

    g.setColour (sourceColour (shown.source));
    g.fillEllipse (juce::Rectangle<float> (6.0f, 6.0f).withCentre ({ (float) source.getX() + 8.0f, (float) source.getCentreY() }));
    text (g, sourceName (shown.source), source.toFloat().withTrimmedLeft (15.0f), font (11.0f, Weight::medium), colour::text, juce::Justification::centredLeft);

    // The full name where it fits, otherwise the shortest form that still says what it is.
    const auto targetFont = font (11.0f);
    const auto room = target.toFloat().reduced (5.0f, 0.0f);
    const auto full = shortTargetName (shown.target);
    text (g, textWidth (targetFont, full) <= room.getWidth() ? full : shortestTargetName (shown.target), room, targetFont,
          colour::text.withAlpha (hoverCell == Cell::target && hover ? 1.0f : 0.84f), juce::Justification::centredLeft);
}

void SlotRow::mouseMove (const juce::MouseEvent& e)
{
    const auto cell = cellAt (e.getPosition());

    if (std::exchange (hoverCell, cell) != cell)
        repaint();

    setMouseCursor (cell != Cell::none ? juce::MouseCursor::PointingHandCursor : juce::MouseCursor::NormalCursor);

    const juce::String number (slot + 1);

    if (! isUsed())
        ctx.setHovered (this, "Slot " + number + " is free. Click to route a modulation source to a control.");
    else if (cell == Cell::source)
        ctx.setHovered (this, "Source of slot " + number + ". Click to choose another one.", sourceCell());
    else if (cell == Cell::target)
        ctx.setHovered (this, "Target of slot " + number + ": " + params::modTargetNames()[shown.target] + ". Click to choose another one.", targetCell());
    else
        ctx.setHovered (this, "Slot " + number + ": " + sourceName (shown.source) + " moves " + params::modTargetNames()[shown.target] + ".");
}

void SlotRow::mouseExit (const juce::MouseEvent& e)
{
    hoverCell = Cell::none;
    Widget::mouseExit (e);
    repaint();
}

void SlotRow::mouseDown (const juce::MouseEvent& e)
{
    ctx.suppressTip();
    pressCell = e.mods.isPopupMenu() ? Cell::none : cellAt (e.getPosition());
    repaint();
}

void SlotRow::mouseUp (const juce::MouseEvent& e)
{
    const auto cell = std::exchange (pressCell, Cell::none);
    repaint();

    if (cell == Cell::none || cellAt (e.getPosition()) != cell)
        return;

    if (cell == Cell::source)
        showSourceMenu();
    else
        showTargetMenu (ejder::ModSource::None);
}

void SlotRow::showSourceMenu()
{
    const bool used = isUsed();
    Menu menu;
    menu.header (used ? "Source of slot " + juce::String (slot + 1) : juce::String ("Route which source?"));

    for (int s = 1; s < ejder::kNumModSources; ++s)
        menu.item (s, sourceName ((ejder::ModSource) s), used && (int) shown.source == s, {}, {}, sourceColour ((ejder::ModSource) s));

    ctx.showMenu (menu, *this, used ? sourceCell() : getLocalBounds(), [this] (int id)
    {
        if (id < 1 || id >= ejder::kNumModSources)
            return;

        if (isUsed())
            ctx.setValue (idx::mod (slot, params::ModField::source), (float) id, "Change Modulation Source");
        else
            showTargetMenu ((ejder::ModSource) id); // a new routing: now ask where it goes
    });
}

void SlotRow::showTargetMenu (ejder::ModSource sourceOfNewRouting)
{
    // What exists right now: the globals, the active crossovers, and one column per active band.
    const int numBands = ctx.processor.getNumBands();
    const int current = sourceOfNewRouting == ejder::ModSource::None ? shown.target : ejder::target::none;
    static constexpr int firstId = 100;
    Menu menu;
    menu.header ("Global");
    menu.item (firstId + ejder::target::globalMix, "Mix", current == ejder::target::globalMix);
    menu.item (firstId + ejder::target::inputGain, "Input Gain", current == ejder::target::inputGain);
    menu.item (firstId + ejder::target::outputGain, "Output Gain", current == ejder::target::outputGain);

    if (numBands > 1)
        menu.header ("Crossovers");

    for (int k = 0; k < numBands - 1; ++k)
        menu.item (firstId + ejder::target::crossover (k), "Crossover " + juce::String (k + 1), current == ejder::target::crossover (k));

    for (int b = 0; b < numBands; ++b)
    {
        menu.header ("Band " + juce::String (b + 1), true);

        for (int t = 0; t < ejder::kNumBandTargets; ++t)
        {
            const int target = ejder::target::band (b, (ejder::BandTarget) t);
            menu.item (firstId + target, ejder::kBandTargetNames[t], current == target, {}, {}, bandColour (b));
        }
    }

    ctx.showMenu (menu, *this, isUsed() ? targetCell() : getLocalBounds(), [this, sourceOfNewRouting] (int id)
    {
        const int target = id - firstId;

        if (target <= ejder::target::none || target >= ejder::target::count)
            return;

        if (sourceOfNewRouting == ejder::ModSource::None)
        {
            ctx.setValue (idx::mod (slot, params::ModField::target), (float) target, "Change Modulation Target");
            return;
        }

        // Source, target and a depth that suits the target, as one undo step, into THIS slot.
        EjderAudioProcessor::ScopedEdit edit (ctx.processor, "Add Modulation");
        edit.set (idx::mod (slot, params::ModField::source), (float) (int) sourceOfNewRouting);
        edit.set (idx::mod (slot, params::ModField::target), (float) target);
        edit.set (idx::mod (slot, params::ModField::depth), (float) (Context::defaultDepth (sourceOfNewRouting, target) * 100.0));
    });
}

//======================================================================================
ModDock::ModDock (Context& c)
    : ctx (c), toggle (c, "MODULATION", Icon::next), sourcesTab (c, "SOURCES"), matrixTab (c, "MATRIX")
{
    const auto setFlag = [this] (const juce::Identifier& property, bool value)
    {
        ctx.processor.getUiState().setProperty (property, value, nullptr);
    };

    toggle.setTip ("Show or hide the modulation sources.");
    toggle.onClick = [this, setFlag] { setFlag (UiIDs::modDockOpen, ! open); };
    sourcesTab.setTip ("The six modulation sources: four LFOs and two envelope followers.");
    sourcesTab.onClick = [setFlag]
    {
        setFlag (UiIDs::modMatrixOpen, false);
        setFlag (UiIDs::modDockOpen, true);
    };
    matrixTab.setTip ("All 16 routing slots: source, target, depth.");
    matrixTab.onClick = [setFlag]
    {
        setFlag (UiIDs::modMatrixOpen, true);
        setFlag (UiIDs::modDockOpen, true);
    };

    for (auto* b : { &toggle, &sourcesTab, &matrixTab })
        addAndMakeVisible (*b);

    for (int s = 1; s < ejder::kNumModSources; ++s)
        addChildComponent (*tiles.emplace_back (std::make_unique<SourceTile> (c, (ejder::ModSource) s)));

    for (int i = 0; i < ejder::kNumModSlots; ++i)
        addChildComponent (*rows.emplace_back (std::make_unique<SlotRow> (c, i)));

    ctx.add (*this);
    const auto ui = ctx.processor.getUiState();
    open = (bool) ui.getProperty (UiIDs::modDockOpen, false);
    matrix = (bool) ui.getProperty (UiIDs::modMatrixOpen, false);
    applyState();
}

ModDock::~ModDock()
{
    ctx.remove (*this);
}

void ModDock::applyState()
{
    toggle.setIcon (open ? Icon::caret : Icon::next);
    sourcesTab.setToggled (open && ! matrix);
    matrixTab.setToggled (open && matrix);

    for (auto& t : tiles)
        t->setVisible (open && ! matrix);

    for (auto& r : rows)
        r->setVisible (open && matrix);

    resized();
}

void ModDock::tick (double)
{
    // The ui tree is the state (it may also change under us when a session is restored).
    const auto ui = ctx.processor.getUiState();
    const bool nowOpen = (bool) ui.getProperty (UiIDs::modDockOpen, false);
    const bool nowMatrix = (bool) ui.getProperty (UiIDs::modMatrixOpen, false);

    if (nowOpen != open || nowMatrix != matrix)
    {
        const bool heightChanged = nowOpen != open;
        open = nowOpen;
        matrix = nowMatrix;
        applyState();

        if (heightChanged && onHeightChanged != nullptr)
            onHeightChanged();
    }

    // Whatever the mouse rests on in here decides which source's routings light up.
    auto highlighted = ejder::ModSource::None;

    if (open)
    {
        const auto* h = ctx.hoveredComponent();

        for (const auto& t : tiles)
            if (h != nullptr && t->isVisible() && (h == t.get() || t->isParentOf (h)))
                highlighted = t->getSource();

        for (const auto& r : rows)
            if (r->isVisible() && r->hoveredSource() != ejder::ModSource::None)
                highlighted = r->hoveredSource();
    }

    ctx.highlightedSource = highlighted;

    int used = 0;
    for (const auto& slot : ctx.slots())
        used += slot.source != ejder::ModSource::None && slot.target != ejder::target::none ? 1 : 0;

    if (std::exchange (shownUsed, used) != used)
        ctx.repaint (*this);
}

void ModDock::resized()
{
    auto b = getLocalBounds();
    auto bar = b.removeFromTop (barHeight).reduced (8, 4);
    bar.removeFromRight (12); // when the dock is closed the editor's resize corner sits here
    toggle.setBounds (bar.removeFromLeft (118));
    matrixTab.setBounds (bar.removeFromRight (64));
    bar.removeFromRight (4);
    sourcesTab.setBounds (bar.removeFromRight (72));

    auto content = b.reduced (8, 0).withTrimmedBottom (8);

    if (content.getHeight() <= 0)
        return;

    const int numTiles = (int) tiles.size(), gap = 6;
    for (int i = 0; i < numTiles; ++i)
    {
        const int x1 = content.getX() + (content.getWidth() + gap) * i / numTiles;
        const int x2 = content.getX() + (content.getWidth() + gap) * (i + 1) / numTiles - gap;
        tiles[(size_t) i]->setBounds (x1, content.getY(), x2 - x1, content.getHeight());
    }

    // The matrix: four columns of four slots, read top to bottom.
    const int columns = 4, perColumn = ejder::kNumModSlots / columns, columnGap = 16;
    const int rowHeight = content.getHeight() / perColumn;
    for (int i = 0; i < ejder::kNumModSlots; ++i)
    {
        const int column = i / perColumn;
        const int x1 = content.getX() + (content.getWidth() + columnGap) * column / columns;
        const int x2 = content.getX() + (content.getWidth() + columnGap) * (column + 1) / columns - columnGap;
        rows[(size_t) i]->setBounds (x1, content.getY() + (i % perColumn) * rowHeight, x2 - x1, rowHeight - 1);
    }
}

void ModDock::paint (juce::Graphics& g)
{
    g.setColour (colour::hairline);
    hline (g, 0, getWidth(), 0);

    const auto info = juce::String (shownUsed) + " of " + juce::String (ejder::kNumModSlots) + " routings in use";
    text (g, info, juce::Rectangle<float> ((float) toggle.getRight() + 12.0f, 0.0f, 200.0f, (float) barHeight), font (10.5f),
          shownUsed > 0 ? colour::textDim : colour::textFaint.brighter (0.2f), juce::Justification::centredLeft);

    if (open && matrix) // hairlines between the four columns of the matrix
    {
        g.setColour (colour::hairline);
        for (int column = 1; column < 4; ++column)
            vline (g, rows[(size_t) (column * 4)]->getX() - 8, barHeight + 2, getHeight() - 10);
    }
}
} // namespace ui
