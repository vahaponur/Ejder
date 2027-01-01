#include "Header.h"

#include "../PresetManager.h"

namespace ui
{
PresetBox::PresetBox (Context& c) : Widget (c)
{
    setTip ("The current preset. Click for factory and user presets. A dot means the settings have changed since it was loaded or saved.");
}

void PresetBox::set (const juce::String& presetName, bool isModified)
{
    if (name != presetName || modified != isModified)
    {
        name = presetName;
        modified = isModified;
        ctx.repaint (*this);
    }
}

void PresetBox::paint (juce::Graphics& g)
{
    auto r = getLocalBounds().toFloat();
    const bool hover = isHovered();
    panel (g, r, 4.0f, pressed ? colour::surface : (hover ? colour::surfaceHover : colour::surfaceRaised), colour::hairline);

    drawIcon (g, Icon::caret, r.removeFromRight (24.0f).withSizeKeepingCentre (9.0f, 9.0f), hover ? colour::text : colour::textDim);
    r = r.withTrimmedLeft (10.0f);

    const auto f = font (12.5f, Weight::medium);
    const float nameW = juce::jmin (textWidth (f, name) + 1.0f, r.getWidth() - (modified ? 12.0f : 0.0f));
    text (g, name, r.withWidth (nameW), f, colour::text, juce::Justification::centredLeft);

    if (modified)
    {
        g.setColour (colour::accent);
        g.fillEllipse (juce::Rectangle<float> (5.0f, 5.0f).withCentre ({ r.getX() + nameW + 7.0f, r.getCentreY() }));
    }
}

void PresetBox::mouseDown (const juce::MouseEvent&)
{
    ctx.suppressTip();
    pressed = true;
    repaint();
}

void PresetBox::mouseUp (const juce::MouseEvent& e)
{
    const bool fire = std::exchange (pressed, false) && getLocalBounds().contains (e.getPosition());
    repaint();

    if (fire && onClick != nullptr)
        onClick();
}

//======================================================================================
Header::Header (Context& c)
    : ctx (c), presets (c.processor.getPresetManager()),
      previous (c, {}, Icon::previous), next (c, {}, Icon::next), save (c, {}, Icon::save),
      undo (c, {}, Icon::undo), redo (c, {}, Icon::redo),
      slotA (c, "A"), slotB (c, "B"), copy (c, {}, Icon::copy),
      presetBox (c),
      slope (c, params::index::crossoverSlope), mode (c, params::index::crossoverMode), quality (c, params::index::quality),
      bypass (c, params::index::bypass, {}, Icon::power, "Bypass", true)
{
    previous.setTip ("Previous preset.");
    previous.onClick = [this] { presets.loadPrevious(); };
    next.setTip ("Next preset.");
    next.onClick = [this] { presets.loadNext(); };
    save.setTip ("Save the current settings as a user preset.");
    save.onClick = [this] { if (onSaveAs != nullptr) onSaveAs(); };
    presetBox.onClick = [this] { showPresetMenu(); };

   #if JUCE_MAC
    const juce::String undoKey = "Cmd+Z";
   #else
    const juce::String undoKey = "Ctrl+Z";
   #endif
    undo.setTip ("Undo (" + undoKey + ").");
    undo.onClick = [this] { ctx.processor.undo(); };
    redo.setTip ("Redo (Shift+" + undoKey + ").");
    redo.onClick = [this] { ctx.processor.redo(); };

    slotA.setTip ("Compare slot A. The lit slot is the one you hear and edit.");
    slotA.onClick = [this] { presets.setActiveSlot (0); };
    slotB.setTip ("Compare slot B. The lit slot is the one you hear and edit.");
    slotB.onClick = [this] { presets.setActiveSlot (1); };
    copy.onClick = [this] { presets.copyActiveSlotToOther(); };

    slope.setTip ("Crossover slope: how steeply neighbouring bands are separated.");
    mode.setTip ("Crossover mode. Minimum phase adds no latency; linear phase keeps the phase of the bands aligned at the cost of latency.");
    quality.setTip ("Oversampling of the distortion stages. Higher settings alias less and cost more CPU.");
    bypass.setTip ("Bypass the whole plugin. The latency stays compensated, so nothing jumps.");

    for (auto* b : { &previous, &next, &save, &undo, &redo, &copy })
        b->setOutlined (false);

    for (auto* b : { &slotA, &slotB })
        b->setOutlined (true);

    for (auto* child : std::initializer_list<juce::Component*> { &previous, &presetBox, &next, &save, &undo, &redo, &slotA, &slotB, &copy, &slope, &mode, &quality, &bypass })
        addAndMakeVisible (*child);

    ctx.add (*this);
    tick (0.0);
}

Header::~Header()
{
    ctx.remove (*this);
    ctx.clearHovered (this);
}

void Header::tick (double)
{
    presetBox.set (presets.getCurrentPresetName(), presets.isModified());
    // Dimmed, not disabled: the newest knob move reaches the undo history a moment after it was
    // made (the processor files it when undo() is called), and a click must not be lost meanwhile.
    undo.setDimmed (! ctx.processor.canUndo());
    redo.setDimmed (! ctx.processor.canRedo());

    if (const int slot = presets.getActiveSlot(); std::exchange (shownSlot, slot) != slot)
    {
        slotA.setToggled (slot == 0);
        slotB.setToggled (slot == 1);
        copy.setTip (slot == 0 ? "Copy A to B." : "Copy B to A.");
    }

    const double ms = ctx.processor.getLatencyMs();
    if (const auto latency = ms < 0.05 ? juce::String ("0 ms") : juce::String (ms, 1) + " ms"; latency != shownLatency)
    {
        shownLatency = latency;
        ++ctx.repaintCount;
        repaint (latencyArea);
    }
}

void Header::showPresetMenu()
{
    enum { initId = 1, saveId, renameId, deleteId, firstPresetId = 100 };

    presets.rescanUserPresets(); // files may have come and gone outside the plugin
    const int current = presets.getCurrentPresetIndex(), n = presets.getNumPresets();
    const auto currentName = presets.getCurrentPresetName();

    Menu menu;
    menu.header ("Preset");
    menu.item (initId, "Init", current < 0 && currentName == "Init", {}, "Every parameter at its default: one clean band.");
    menu.item (saveId, "Save as...", false, {}, "Saves the current settings as a user preset.");

    if (current >= 0 && ! presets.getPreset (current).isFactory)
    {
        menu.item (renameId, "Rename \"" + currentName + "\"...", false, {}, "Gives this user preset another name.");
        menu.item (deleteId, "Delete \"" + currentName + "\"", false, {}, "Moves this user preset to the Trash.");
    }

    // Categories flow into columns of about a dozen rows; a category is never split.
    int rowsInColumn = 4;
    for (const auto& category : presets.getCategories())
    {
        std::vector<int> members;
        for (int i = 0; i < n; ++i)
            if (presets.getPreset (i).category == category)
                members.push_back (i);

        const bool startsColumn = rowsInColumn + 1 + (int) members.size() > 12;
        rowsInColumn = (startsColumn ? 0 : rowsInColumn) + 1 + (int) members.size();
        menu.header (category, startsColumn);

        for (const int i : members)
        {
            const auto preset = presets.getPreset (i);
            menu.item (firstPresetId + i, preset.name, i == current, preset.isFactory ? juce::String() : juce::String ("user"), preset.description);
        }
    }

    ctx.showMenu (menu, presetBox, presetBox.getLocalBounds(), [this, current] (int id)
    {
        if (id == initId)
            presets.loadInit();
        else if (id == saveId && onSaveAs != nullptr)
            onSaveAs();
        else if (id == renameId)
            ctx.editText (presetBox, presetBox.getLocalBounds(), presets.getCurrentPresetName(), [this] (const juce::String& typed)
            {
                // (looked up again: the list may have changed while the field was open)
                if (const int index = presets.getCurrentPresetIndex(); index >= 0)
                    presets.renameUserPreset (index, typed);
            });
        else if (id == deleteId)
            presets.deleteUserPreset (current);
        else if (id >= firstPresetId)
            presets.loadPreset (id - firstPresetId);
    });
}

void Header::resized()
{
    auto b = getLocalBounds().reduced (8, 10); // controls are 24 px tall
    dividers.clear();
    const auto divider = [&] (int x) { dividers.push_back (x); };

    logoArea = b.removeFromLeft (100);
    b.removeFromLeft (8);

    bypass.setBounds (b.removeFromRight (28));
    b.removeFromRight (8);
    latencyArea = b.removeFromRight (56).expanded (0, 6);
    divider (b.getRight() - 4);
    b.removeFromRight (8);
    quality.setBounds (b.removeFromRight (100));
    b.removeFromRight (6);
    mode.setBounds (b.removeFromRight (114));
    b.removeFromRight (6);
    slope.setBounds (b.removeFromRight (88));
    b.removeFromRight (12);

    const int afterName = 2 + 24 + 4 + 26 + 13 + 52 + 13 + 76;
    previous.setBounds (b.removeFromLeft (24));
    b.removeFromLeft (2);
    presetBox.setBounds (b.removeFromLeft (juce::jlimit (120, 300, b.getWidth() - afterName)));
    b.removeFromLeft (2);
    next.setBounds (b.removeFromLeft (24));
    b.removeFromLeft (4);
    save.setBounds (b.removeFromLeft (26));
    divider (b.getX() + 6);
    b.removeFromLeft (13);
    undo.setBounds (b.removeFromLeft (26));
    redo.setBounds (b.removeFromLeft (26));
    divider (b.getX() + 6);
    b.removeFromLeft (13);
    slotA.setBounds (b.removeFromLeft (24));
    b.removeFromLeft (2);
    slotB.setBounds (b.removeFromLeft (24));
    copy.setBounds (b.removeFromLeft (26));
}

void Header::mouseMove (const juce::MouseEvent& e)
{
    if (latencyArea.contains (e.getPosition()))
        ctx.setHovered (this, "Latency the plugin reports to the host (" + juce::String (ctx.processor.getLatencySamples())
                                  + " samples). It depends on the crossover mode, the quality and the sample rate.", latencyArea);
    else
        ctx.clearHovered (this);
}

void Header::mouseExit (const juce::MouseEvent&)
{
    ctx.clearHovered (this);
}

void Header::paint (juce::Graphics& g)
{
    const auto b = getLocalBounds();
    g.setGradientFill ({ juce::Colour (0xff1a1513), 0.0f, 0.0f, juce::Colour (0xff141110), 0.0f, (float) b.getHeight(), false });
    g.fillAll();
    g.setColour (colour::hairline);
    hline (g, 0, b.getWidth(), b.getHeight() - 1);

    for (const int x : dividers)
        vline (g, x, 13, b.getHeight() - 13);

    // The mark: an ember, hot at its core. Then the name.
    auto logo = logoArea.toFloat();
    const auto ember = logo.removeFromLeft (18.0f).withSizeKeepingCentre (10.0f, 10.0f).translated (2.0f, 0.0f);
    g.setColour (colour::accent.withAlpha (0.16f));
    g.fillEllipse (ember.expanded (4.0f));
    juce::Path diamond;
    diamond.addRoundedRectangle (ember, 2.0f);
    diamond.applyTransform (juce::AffineTransform::rotation (juce::MathConstants<float>::pi * 0.25f, ember.getCentreX(), ember.getCentreY()));
    g.setGradientFill ({ colour::heatHigh, ember.getCentreX(), ember.getY() - 2.0f, colour::heatLow, ember.getCentreX(), ember.getBottom() + 2.0f, false });
    g.fillPath (diamond);
    text (g, "EJDER", logo.withTrimmedLeft (8.0f), font (17.0f, Weight::demi, 0.2f), colour::text, juce::Justification::centredLeft);

    const auto latency = latencyArea.toFloat();
    text (g, "LATENCY", latency.withHeight (13.0f).translated (0.0f, 4.0f), labelFont (8.5f), colour::textFaint.brighter (0.25f), juce::Justification::centredRight);
    text (g, shownLatency, latency.withTrimmedTop (16.0f).withHeight (14.0f), valueFont (11.5f), colour::text.withAlpha (0.9f), juce::Justification::centredRight);
}
} // namespace ui
