#include "PluginEditor.h"

#include "PresetManager.h"

#include <cstdio>

namespace
{
constexpr int defaultWidth = 1180, defaultHeight = 740;
constexpr int minimumWidth = 960, minimumHeight = 620;
constexpr int maximumWidth = 2880, maximumHeight = 1800;
constexpr int headerHeight = 44, margin = 8, masterWidth = 84, stripGap = 6;
constexpr int minDisplayHeight = 132, minStripHeight = 276, maxStripHeight = 348;
} // namespace

EjderAudioProcessorEditor::EjderAudioProcessorEditor (EjderAudioProcessor& p)
    : AudioProcessorEditor (&p), ejder (p), ctx (p), header (ctx), display (ctx), master (ctx), dock (ctx), savePanel (ctx)
{
    setOpaque (true);
    setWantsKeyboardFocus (true);
    setLookAndFeel (&look);

    ctx.showMenu = [this] (const ui::Menu& m, juce::Component& anchor, juce::Rectangle<int> area, std::function<void (int)> onChoice)
    {
        ctx.suppressTip();
        textEntry.close();
        menu.open (m, getLocalArea (&anchor, area), std::move (onChoice));
    };

    ctx.editText = [this] (juce::Component& anchor, juce::Rectangle<int> area, const juce::String& text, std::function<void (const juce::String&)> onCommit)
    {
        ctx.suppressTip();
        menu.close();
        textEntry.open (getLocalArea (&anchor, area), text, std::move (onCommit));
    };

    ctx.modDragMoved = [this] (juce::Point<int> position, bool dropped) { modDragMoved (position, dropped); };

    header.onSaveAs = [this] { openSavePanel(); };
    dock.onHeightChanged = [this] { resized(); };

    addAndMakeVisible (header);
    addAndMakeVisible (display);
    addAndMakeVisible (master);
    addAndMakeVisible (dock);
    addChildComponent (menu);
    addChildComponent (textEntry);
    addChildComponent (savePanel);
    addChildComponent (tooltip);
    syncStrips();

    applyStoredSize(); // before the limits: setting those resizes an editor that has no size yet, and resized() stores it
    setResizable (true, true);
    setResizeLimits (minimumWidth, minimumHeight, maximumWidth, maximumHeight);

    ejder.getUiState().addListener (this);
    statsEnabled = juce::SystemStats::getEnvironmentVariable ("EJDER_UI_STATS", {}).isNotEmpty();
    lastTickSeconds = juce::Time::getMillisecondCounterHiRes() * 0.001;
    startTimerHz (60);
}

EjderAudioProcessorEditor::~EjderAudioProcessorEditor()
{
    stopTimer();
    ejder.getUiState().removeListener (this);
    setLookAndFeel (nullptr);
}

void EjderAudioProcessorEditor::Look::drawCornerResizer (juce::Graphics& g, int w, int h, bool isMouseOver, bool isMouseDragging)
{
    // Three short diagonal strokes in the corner, quiet until the mouse finds them.
    g.setColour (isMouseOver || isMouseDragging ? ui::colour::textDim : ui::colour::hairlineBright);

    for (const float inset : { 4.0f, 7.5f, 11.0f })
        g.drawLine ((float) w - inset, (float) h - 2.5f, (float) w - 2.5f, (float) h - inset, 1.0f);
}

//======================================================================================
void EjderAudioProcessorEditor::applyStoredSize()
{
    // The ui tree comes out of a saved session: never trust what it holds.
    const auto ui = ejder.getUiState();
    const int w = juce::jlimit (minimumWidth, maximumWidth, (int) ui.getProperty (UiIDs::editorWidth, defaultWidth));
    const int h = juce::jlimit (minimumHeight, maximumHeight, (int) ui.getProperty (UiIDs::editorHeight, defaultHeight));

    if (w != getWidth() || h != getHeight())
        setSize (w, h);
}

void EjderAudioProcessorEditor::valueTreePropertyChanged (juce::ValueTree&, const juce::Identifier& property)
{
    // A session was restored while the editor is open.
    if (! storingSize && (property == UiIDs::editorWidth || property == UiIDs::editorHeight))
        applyStoredSize();
}

void EjderAudioProcessorEditor::resized()
{
    auto ui = ejder.getUiState();

    if ((int) ui.getProperty (UiIDs::editorWidth, 0) != getWidth() || (int) ui.getProperty (UiIDs::editorHeight, 0) != getHeight())
    {
        const juce::ScopedValueSetter<bool> writing (storingSize, true); // our own listener must not answer half a size
        ui.setProperty (UiIDs::editorWidth, getWidth(), nullptr);        // (nullptr: view state is not undoable)
        ui.setProperty (UiIDs::editorHeight, getHeight(), nullptr);
    }

    menu.close();
    textEntry.close();
    tooltip.setVisible (false);

    if (savePanel.isVisible())
        savePanel.setBounds (getLocalBounds());

    auto b = getLocalBounds();
    header.setBounds (b.removeFromTop (headerHeight));
    dock.setBounds (b.removeFromBottom (dock.preferredHeight()));
    b = b.reduced (margin);
    master.setBounds (b.removeFromRight (masterWidth));
    b.removeFromRight (margin);

    // The display takes a little under half of the height (44 %); the strips get the rest within what
    // their layout needs (minStripHeight) and can use (maxStripHeight).
    const int content = b.getHeight() - margin;
    const int stripHeight = juce::jlimit (minStripHeight, maxStripHeight, content - juce::jmax (minDisplayHeight, content * 44 / 100));
    display.setBounds (b.removeFromTop (content - stripHeight));
    b.removeFromTop (margin);
    stripArea = b;
    layoutStrips();
}

void EjderAudioProcessorEditor::openSavePanel()
{
    auto& presets = ejder.getPresetManager();
    menu.close();
    textEntry.close();
    ctx.suppressTip();

    savePanel.open (presets.getCurrentPresetName(),
                    [&presets] (const juce::String& name) { return presets.userPresetExists (PresetManager::makeLegalName (name)); },
                    [&presets] (const juce::String& name) { presets.saveUserPreset (name); });
}

void EjderAudioProcessorEditor::syncStrips()
{
    // Strips are bound to band numbers, not to band identities: after a split or a merge the
    // existing ones simply show their new parameters, and only the count has to follow.
    const auto n = (size_t) ejder.getNumBands();

    if (strips.size() == n)
        return;

    while (strips.size() > n)
        strips.pop_back();

    while (strips.size() < n)
    {
        strips.push_back (std::make_unique<ui::BandStrip> (ctx, (int) strips.size()));
        addAndMakeVisible (*strips.back(), 0); // behind the overlays
    }

    layoutStrips();
}

void EjderAudioProcessorEditor::layoutStrips()
{
    const int n = (int) strips.size();

    for (int i = 0; i < n; ++i)
    {
        const int x1 = stripArea.getX() + (stripArea.getWidth() + stripGap) * i / n;
        const int x2 = stripArea.getX() + (stripArea.getWidth() + stripGap) * (i + 1) / n - stripGap;
        strips[(size_t) i]->setBounds (x1, stripArea.getY(), x2 - x1, stripArea.getHeight());
    }
}

//======================================================================================
void EjderAudioProcessorEditor::timerCallback()
{
    const double now = juce::Time::getMillisecondCounterHiRes() * 0.001;
    const double elapsed = juce::jlimit (0.0, 0.25, now - lastTickSeconds);
    lastTickSeconds = now;

    syncStrips();
    ctx.tick (elapsed);
    updateTooltip();

    if (statsEnabled)
    {
        statsSeconds += elapsed;

        if (statsSeconds >= 1.0)
        {
            const int band = ctx.selectedBand();
            const auto meters = ejder.getBandMeters (band);
            std::fprintf (stderr, "ejder-ui: %d repaint requests in %.2f s | band %d: in %.1f dB, out %.1f dB, dynamics %.2f dB, heat %.3f | drive %.3f | in %.1f / out %.1f dBFS\n",
                          ctx.repaintCount - statsRepaints, statsSeconds, band + 1, (double) meters.inputDb, (double) meters.outputDb,
                          (double) meters.dynamicsGainDb, (double) meters.heat,
                          (double) ejder.getModulatedValue (ejder::target::band (band, ejder::BandTarget::Drive)),
                          (double) juce::jmax (ejder.getInputLevelDb (0), ejder.getInputLevelDb (1)),
                          (double) juce::jmax (ejder.getOutputLevelDb (0), ejder.getOutputLevelDb (1)));
            statsRepaints = ctx.repaintCount;
            statsSeconds = 0.0;
        }
    }
}

void EjderAudioProcessorEditor::updateTooltip()
{
    auto* owner = ctx.hoveredComponent();
    const bool due = owner != nullptr && ctx.hoverTip().isNotEmpty() && ctx.hoverSeconds() > 0.55
                     && ! menu.isVisible() && ! savePanel.isVisible() && ctx.dragSource == ejder::ModSource::None;

    if (! due)
    {
        if (tooltip.isVisible())
            tooltip.setVisible (false);

        tooltipOwner = nullptr;
    }
    else if (tooltipOwner != owner || tooltipText != ctx.hoverTip())
    {
        tooltipOwner = owner;
        tooltipText = ctx.hoverTip();
        tooltip.show (tooltipText, getLocalArea (owner, ctx.hoverAnchor().isEmpty() ? owner->getLocalBounds() : ctx.hoverAnchor()));
    }
}

//======================================================================================
juce::Rectangle<int> EjderAudioProcessorEditor::modDragBounds() const
{
    return juce::Rectangle<int> (ctx.dragOrigin, ctx.dragPosition).expanded (12);
}

void EjderAudioProcessorEditor::modDragMoved (juce::Point<int> position, bool dropped)
{
    // What is under the handle? The nearest ancestor that accepts modulation decides.
    int target = ejder::target::none;

    for (auto* c = getComponentAt (position); c != nullptr && c != this; c = c->getParentComponent())
        if (auto* provider = dynamic_cast<ui::ModTargetProvider*> (c))
        {
            target = provider->modTargetAt (c->getLocalPoint (this, position));
            break;
        }

    repaint (modDragBounds()); // the rubber band, where it was ...

    if (dropped)
    {
        if (target != ejder::target::none && ctx.dragSource != ejder::ModSource::None)
            ctx.addModulation (ctx.dragSource, target);

        ctx.dragSource = ejder::ModSource::None;
        ctx.dragTarget = ejder::target::none;
    }
    else
    {
        ctx.dragPosition = position;
        ctx.dragTarget = target;
        repaint (modDragBounds()); // ... and where it is now
    }
}

bool EjderAudioProcessorEditor::keyPressed (const juce::KeyPress& key)
{
    if (key == juce::KeyPress ('z', juce::ModifierKeys::commandModifier, 0))
        return ejder.undo() || true;

    if (key == juce::KeyPress ('z', juce::ModifierKeys::commandModifier | juce::ModifierKeys::shiftModifier, 0))
        return ejder.redo() || true;

    return false;
}

//======================================================================================
void EjderAudioProcessorEditor::paint (juce::Graphics& g)
{
    g.setGradientFill ({ ui::colour::backgroundTop, 0.0f, 0.0f, ui::colour::backgroundBottom, 0.0f, (float) getHeight(), false });
    g.fillAll();
}

void EjderAudioProcessorEditor::paintOverChildren (juce::Graphics& g)
{
    if (ctx.dragSource == ejder::ModSource::None)
        return;

    // A source handle on its way to a control: a line from the handle and a ring at the mouse
    // that closes when it is over something it can modulate.
    const auto tint = ui::sourceColour (ctx.dragSource);
    const auto from = ctx.dragOrigin.toFloat(), to = ctx.dragPosition.toFloat();
    g.setColour (tint.withAlpha (0.7f));
    g.drawLine ({ from, to }, 1.5f);
    g.setColour (ui::colour::backgroundBottom);
    g.fillEllipse (juce::Rectangle<float> (14.0f, 14.0f).withCentre (to));
    g.setColour (tint);
    g.drawEllipse (juce::Rectangle<float> (12.0f, 12.0f).withCentre (to), 1.5f);

    if (ctx.dragTarget != ejder::target::none)
        g.fillEllipse (juce::Rectangle<float> (6.0f, 6.0f).withCentre (to));
}
