#include "Overlays.h"

namespace ui
{
namespace
{
constexpr int menuPad = 6, itemHeight = 24, headerHeight = 26, separatorHeight = 9, footerHeight = 46;

juce::Font itemFont() { return font (12.5f); }
juce::Font detailFont() { return font (11.5f); }
juce::Font headerFont() { return labelFont (9.5f); }

void dropShadow (juce::Graphics& g, juce::Rectangle<int> box)
{
    juce::DropShadow (juce::Colours::black.withAlpha (0.55f), 18, { 0, 6 }).drawForRectangle (g, box);
}
} // namespace

void styleTextEditor (juce::TextEditor& editor, float fontHeight, juce::Justification justification)
{
    editor.setFont (font (fontHeight, Weight::medium));
    editor.setJustification (justification);
    editor.setColour (juce::TextEditor::backgroundColourId, juce::Colour (0xff0f0c0b));
    editor.setColour (juce::TextEditor::textColourId, colour::text);
    editor.setColour (juce::TextEditor::highlightColourId, colour::accent.withAlpha (0.4f));
    editor.setColour (juce::TextEditor::highlightedTextColourId, colour::text);
    editor.setColour (juce::TextEditor::outlineColourId, colour::accent.withAlpha (0.7f));
    editor.setColour (juce::TextEditor::focusedOutlineColourId, colour::accent);
    editor.setColour (juce::CaretComponent::caretColourId, colour::accent);
    editor.setSelectAllWhenFocused (true);
}

//======================================================================================
MenuOverlay::MenuOverlay()
{
    setWantsKeyboardFocus (true);
}

void MenuOverlay::open (const Menu& m, juce::Rectangle<int> anchor, std::function<void (int)> onChoice)
{
    menu = m;
    callback = std::move (onChoice);
    hoverItem = -1;
    setBounds (getParentComponent()->getLocalBounds());

    // All columns share the width of the widest entry.
    float widest = 132.0f;
    bool hasBlurbs = false;

    for (const auto& item : menu.items)
    {
        hasBlurbs = hasBlurbs || item.blurb.isNotEmpty();

        if (item.type == MenuItem::Type::item)
            widest = juce::jmax (widest, 42.0f + textWidth (itemFont(), item.text)
                                             + (item.detail.isNotEmpty() ? 20.0f + textWidth (detailFont(), item.detail) : 0.0f));
        else if (item.type == MenuItem::Type::header)
            widest = juce::jmax (widest, 28.0f + textWidth (headerFont(), item.text.toUpperCase()));
    }

    const int columnWidth = (int) std::ceil (widest);
    const int footerH = hasBlurbs ? footerHeight : 0;
    const int maxColumnHeight = getHeight() - 16 - 2 * menuPad - footerH;

    rows.assign (menu.items.size(), {});
    int column = 0, y = 0, tallest = 0;

    for (size_t i = 0; i < menu.items.size(); ++i)
    {
        const auto& item = menu.items[i];
        const int h = item.type == MenuItem::Type::item ? itemHeight : (item.type == MenuItem::Type::header ? headerHeight : separatorHeight);

        if (y > 0 && (y + h > maxColumnHeight || (item.type == MenuItem::Type::header && item.startsColumn)))
        {
            ++column;
            y = 0;
        }

        rows[i] = { column * columnWidth, y, columnWidth, h };
        y += h;
        tallest = juce::jmax (tallest, y);
    }

    // Below the anchor if there is room, otherwise above; always inside the editor.
    const int w = (column + 1) * columnWidth + 2 * menuPad, h = tallest + 2 * menuPad + footerH;
    int top = anchor.getBottom() + 4;
    if (top + h > getHeight() - 8)
        top = anchor.getY() - 4 - h;

    box = { juce::jlimit (8, juce::jmax (8, getWidth() - 8 - w), anchor.getX()), juce::jlimit (8, juce::jmax (8, getHeight() - 8 - h), top), w, h };
    footer = hasBlurbs ? box.withTop (box.getBottom() - footerH) : juce::Rectangle<int>();

    for (auto& row : rows)
        row.translate (box.getX() + menuPad, box.getY() + menuPad);

    columnEdges.clear();
    for (int c = 1; c <= column; ++c)
        columnEdges.push_back (box.getX() + menuPad + c * columnWidth);

    setVisible (true);
    toFront (true);
    repaint();
}

void MenuOverlay::close()
{
    callback = nullptr;
    setVisible (false);
}

int MenuOverlay::itemAt (juce::Point<int> p) const
{
    for (size_t i = 0; i < rows.size(); ++i)
        if (rows[i].contains (p) && menu.items[i].type == MenuItem::Type::item && menu.items[i].enabled)
            return (int) i;

    return -1;
}

void MenuOverlay::setHoverItem (int itemIndex)
{
    if (std::exchange (hoverItem, itemIndex) != itemIndex)
        repaint();
}

void MenuOverlay::mouseMove (const juce::MouseEvent& e)
{
    // Disabled items cannot be chosen but can still explain themselves in the footer.
    int item = itemAt (e.getPosition());

    if (item < 0)
        for (size_t i = 0; i < rows.size(); ++i)
            if (rows[i].contains (e.getPosition()) && menu.items[i].blurb.isNotEmpty())
                item = (int) i;

    setHoverItem (item);
}

void MenuOverlay::mouseUp (const juce::MouseEvent& e)
{
    if (const int item = itemAt (e.getPosition()); item >= 0)
        choose (item);
    else if (! box.contains (e.getPosition()))
        close();
}

void MenuOverlay::choose (int itemIndex)
{
    const int id = menu.items[(size_t) itemIndex].id;
    const auto chosen = std::move (callback);
    close();

    if (chosen != nullptr)
        chosen (id);
}

bool MenuOverlay::keyPressed (const juce::KeyPress& key)
{
    if (key == juce::KeyPress::escapeKey)
    {
        close();
        return true;
    }

    if (key == juce::KeyPress::returnKey && hoverItem >= 0 && menu.items[(size_t) hoverItem].enabled)
    {
        choose (hoverItem);
        return true;
    }

    if (key == juce::KeyPress::upKey || key == juce::KeyPress::downKey)
    {
        const int n = (int) menu.items.size(), step = key == juce::KeyPress::downKey ? 1 : -1;

        // (from "nothing chosen" the up key starts at the last entry, the down key at the first)
        for (int i = 1, at = hoverItem < 0 && step < 0 ? 0 : hoverItem; i <= n; ++i)
        {
            at = (at + step + n) % n;

            if (menu.items[(size_t) at].type == MenuItem::Type::item && menu.items[(size_t) at].enabled)
            {
                setHoverItem (at);
                break;
            }
        }

        return true;
    }

    return false;
}

void MenuOverlay::paint (juce::Graphics& g)
{
    g.fillAll (juce::Colours::black.withAlpha (0.22f)); // the editor steps back while a menu is open
    dropShadow (g, box);
    panel (g, box.toFloat(), 6.0f, colour::surfaceRaised, colour::hairlineBright);

    g.setColour (colour::hairline);
    for (const int x : columnEdges)
        vline (g, x, box.getY() + menuPad + 2, (footer.isEmpty() ? box.getBottom() : footer.getY()) - menuPad - 2);

    for (size_t i = 0; i < rows.size(); ++i)
    {
        const auto& item = menu.items[i];
        const auto row = rows[i].toFloat();

        if (item.type == MenuItem::Type::separator)
        {
            g.setColour (colour::hairline);
            hline (g, rows[i].getX() + 8, rows[i].getRight() - 8, rows[i].getCentreY());
        }
        else if (item.type == MenuItem::Type::header)
        {
            text (g, item.text.toUpperCase(), row.withTrimmedLeft (12.0f).withTrimmedBottom (5.0f).withTrimmedRight (8.0f), headerFont(),
                  colour::textDim.withAlpha (0.8f), juce::Justification::bottomLeft);
        }
        else
        {
            const bool hover = (int) i == hoverItem && item.enabled;

            if (hover)
            {
                g.setColour (colour::surfaceHover.brighter (0.06f));
                g.fillRoundedRectangle (row.reduced (2.0f, 1.0f), 4.0f);
            }

            // The left margin holds the tick or, for items that belong to a modulation source, its tint.
            const auto mark = juce::Rectangle<float> (8.0f, 8.0f).withCentre ({ row.getX() + 15.0f, row.getCentreY() });
            const auto fg = ! item.enabled ? colour::textFaint : (item.ticked ? colour::accent.brighter (0.2f) : colour::text.withAlpha (hover ? 1.0f : 0.9f));

            if (! item.swatch.isTransparent())
            {
                g.setColour (item.swatch.withAlpha (item.enabled ? 1.0f : 0.4f));
                g.fillEllipse (mark.reduced (item.ticked ? 0.0f : 1.0f));
            }
            else if (item.ticked)
            {
                juce::Path tick;
                tick.startNewSubPath (mark.getX(), mark.getY() + 4.5f);
                tick.lineTo (mark.getX() + 3.0f, mark.getBottom() - 0.5f);
                tick.lineTo (mark.getRight(), mark.getY() + 0.5f);
                g.setColour (colour::accent);
                g.strokePath (tick, juce::PathStrokeType (1.6f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
            }

            auto textArea = row.withTrimmedLeft (28.0f).withTrimmedRight (12.0f);

            if (item.detail.isNotEmpty())
                text (g, item.detail, textArea.removeFromRight (textWidth (detailFont(), item.detail) + 2.0f), detailFont(), colour::textDim,
                      juce::Justification::centredRight);

            text (g, item.text, textArea, itemFont(), fg, juce::Justification::centredLeft);
        }
    }

    if (! footer.isEmpty())
    {
        g.setColour (colour::hairline);
        hline (g, box.getX() + 1, box.getRight() - 1, footer.getY());

        const bool described = hoverItem >= 0 && menu.items[(size_t) hoverItem].blurb.isNotEmpty();
        g.setColour (described ? colour::textDim.brighter (0.2f) : colour::textFaint);
        g.setFont (font (11.5f));
        g.drawFittedText (described ? menu.items[(size_t) hoverItem].blurb : juce::String ("Point at an entry to read what it does."),
                          footer.reduced (14, 6), juce::Justification::centredLeft, 2, 0.9f);
    }
}

//======================================================================================
TooltipBubble::TooltipBubble()
{
    setInterceptsMouseClicks (false, false);
}

void TooltipBubble::show (const juce::String& tipText, juce::Rectangle<int> anchor)
{
    juce::AttributedString s;
    s.setLineSpacing (2.0f);
    s.append (tipText, font (11.5f), colour::text.withAlpha (0.92f));
    layout.createLayout (s, 250.0f);

    const auto parent = getParentComponent()->getLocalBounds().reduced (6);
    const int w = (int) std::ceil (layout.getWidth()) + 18, h = (int) std::ceil (layout.getHeight()) + 12;
    int y = anchor.getBottom() + 6;
    if (y + h > parent.getBottom())
        y = anchor.getY() - 6 - h;

    setBounds (juce::jlimit (parent.getX(), juce::jmax (parent.getX(), parent.getRight() - w), anchor.getCentreX() - w / 2),
               juce::jlimit (parent.getY(), juce::jmax (parent.getY(), parent.getBottom() - h), y), w, h);
    setVisible (true);
    toFront (false);
    repaint();
}

void TooltipBubble::paint (juce::Graphics& g)
{
    panel (g, getLocalBounds().toFloat(), 5.0f, juce::Colour (0xff2a221e), colour::hairlineBright);
    layout.draw (g, getLocalBounds().toFloat().reduced (9.0f, 6.0f));
}

//======================================================================================
TextEntry::TextEntry()
{
    styleTextEditor (editor, 12.0f, juce::Justification::centred);
    addAndMakeVisible (editor);

    editor.onReturnKey = [this]
    {
        const auto done = std::move (commit);
        const auto typed = editor.getText();
        close();

        if (done != nullptr)
            done (typed);
    };
    editor.onEscapeKey = [this] { close(); };
    editor.onFocusLost = [this] { close(); };
}

TextEntry::~TextEntry()
{
    // A text field that still has the focus gives it away while it is being destroyed, which would
    // call back into a half-destroyed TextEntry.
    editor.onFocusLost = nullptr;
}

void TextEntry::open (juce::Rectangle<int> anchor, const juce::String& initialText, std::function<void (const juce::String&)> onCommit)
{
    const auto parent = getParentComponent()->getLocalBounds().reduced (4);
    setBounds (anchor.withSizeKeepingCentre (juce::jmax (76, anchor.getWidth()), 22).constrainedWithin (parent));
    commit = std::move (onCommit);
    editor.setText (initialText, false);
    setVisible (true);
    toFront (false);
    editor.selectAll();

    if (editor.isShowing()) // (an editor that is rendered off-screen has no focus to give)
        editor.grabKeyboardFocus();
}

void TextEntry::close()
{
    commit = nullptr;

    if (isVisible())
        setVisible (false);
}

void TextEntry::resized()
{
    editor.setBounds (getLocalBounds());
}

//======================================================================================
SavePresetPanel::SavePresetPanel (Context& c) : cancelButton (c, "Cancel"), saveButton (c, "Save")
{
    setWantsKeyboardFocus (true);
    styleTextEditor (name, 13.5f, juce::Justification::centredLeft);
    name.setIndents (8, 6);
    name.onTextChange = [this] { repaint(); };
    name.onReturnKey = [this] { save(); };
    name.onEscapeKey = [this] { close(); };

    cancelButton.setOutlined (true);
    cancelButton.onClick = [this] { close(); };
    saveButton.setToggled (true); // the primary action wears the accent
    saveButton.onClick = [this] { save(); };

    addAndMakeVisible (name);
    addAndMakeVisible (cancelButton);
    addAndMakeVisible (saveButton);
}

juce::Rectangle<int> SavePresetPanel::box() const
{
    return getLocalBounds().withSizeKeepingCentre (348, 156);
}

void SavePresetPanel::open (const juce::String& suggestedName, std::function<bool (const juce::String&)> exists, std::function<void (const juce::String&)> onSave)
{
    nameExists = std::move (exists);
    commit = std::move (onSave);
    setBounds (getParentComponent()->getLocalBounds());
    name.setText (suggestedName, false);
    setVisible (true);
    toFront (false);
    name.selectAll();

    if (name.isShowing())
        name.grabKeyboardFocus();
}

void SavePresetPanel::close()
{
    commit = nullptr;
    setVisible (false);
}

void SavePresetPanel::save()
{
    const auto typed = name.getText().trim();

    if (typed.isEmpty())
        return;

    const auto done = std::move (commit);
    close();

    if (done != nullptr)
        done (typed);
}

void SavePresetPanel::resized()
{
    auto b = box().reduced (16);
    b.removeFromTop (28);
    name.setBounds (b.removeFromTop (30));
    auto buttons = b.removeFromBottom (28);
    saveButton.setBounds (buttons.removeFromRight (84));
    buttons.removeFromRight (8);
    cancelButton.setBounds (buttons.removeFromRight (84));
}

void SavePresetPanel::mouseDown (const juce::MouseEvent& e)
{
    if (! box().contains (e.getPosition()))
        close();
}

bool SavePresetPanel::keyPressed (const juce::KeyPress& key)
{
    if (key == juce::KeyPress::escapeKey)
        close();

    return true; // nothing reaches the editor underneath while the panel is up
}

void SavePresetPanel::paint (juce::Graphics& g)
{
    g.fillAll (juce::Colours::black.withAlpha (0.5f));
    dropShadow (g, box());
    panel (g, box().toFloat(), 8.0f, colour::surfaceRaised, colour::hairlineBright);

    const auto inner = box().reduced (16).toFloat();
    text (g, "Save preset", inner.withHeight (20.0f), font (14.5f, Weight::demi), colour::text, juce::Justification::centredLeft);

    const auto typed = name.getText().trim();
    const bool replaces = typed.isNotEmpty() && nameExists != nullptr && nameExists (typed);
    text (g, replaces ? "Replaces your preset of the same name." : "Saved with your user presets.",
          inner.withTrimmedTop (64.0f).withHeight (18.0f), font (11.5f), replaces ? colour::heatHigh : colour::textDim, juce::Justification::centredLeft);
}
} // namespace ui
