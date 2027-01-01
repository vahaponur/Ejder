#include "Context.h"

namespace ui
{
namespace idx = params::index;

Menu& Menu::header (const juce::String& title, bool startsColumn)
{
    MenuItem m;
    m.type = MenuItem::Type::header;
    m.text = title;
    m.startsColumn = startsColumn;
    items.push_back (std::move (m));
    return *this;
}

Menu& Menu::item (int id, const juce::String& text, bool ticked, const juce::String& detail, const juce::String& blurb,
                  juce::Colour swatch, bool enabled)
{
    MenuItem m;
    m.id = id;
    m.text = text;
    m.ticked = ticked;
    m.detail = detail;
    m.blurb = blurb;
    m.swatch = swatch;
    m.enabled = enabled;
    items.push_back (std::move (m));
    return *this;
}

Menu& Menu::separator()
{
    MenuItem m;
    m.type = MenuItem::Type::separator;
    items.push_back (std::move (m));
    return *this;
}

//======================================================================================
Context::Context (EjderAudioProcessor& p) : processor (p), bank (p.getParameterBank())
{
    tick (0.0); // so that slots and selection are valid before the first frame
}

float Context::normalised (int parameterIndex) const
{
    return bank.parameter (parameterIndex).convertTo0to1 (bank.get (parameterIndex));
}

float Context::fromNormalised (int parameterIndex, float proportion) const
{
    const float plain = bank.parameter (parameterIndex).convertFrom0to1 (juce::jlimit (0.0f, 1.0f, proportion));
    return params::sanitise (parameterIndex, (double) plain);
}

void Context::beginGesture (int parameterIndex)
{
    processor.getUndoManager().beginNewTransaction (params::definition (parameterIndex).name);
    bank.parameter (parameterIndex).beginChangeGesture();
}

void Context::setInGesture (int parameterIndex, float plainValue)
{
    auto& p = bank.parameter (parameterIndex);
    const float target = p.convertTo0to1 (params::sanitise (parameterIndex, (double) plainValue));

    if (! juce::exactlyEqual (target, p.getValue()))
        p.setValueNotifyingHost (target);
}

void Context::endGesture (int parameterIndex)
{
    bank.parameter (parameterIndex).endChangeGesture();
}

void Context::setValue (int parameterIndex, float plainValue, const juce::String& undoName)
{
    EjderAudioProcessor::ScopedEdit edit (processor, undoName);
    edit.set (parameterIndex, plainValue);
}

//======================================================================================
void Context::add (Animated& a)
{
    animated.push_back (&a);
}

void Context::remove (Animated& a)
{
    // tick() may be the caller (a band strip disappears while the frame is being processed):
    // leave a hole and close it when the frame is over, so the loop's indices stay valid.
    for (auto& entry : animated)
        if (entry == &a)
            entry = nullptr;

    if (ticking)
        animatedNeedsCompacting = true;
    else
        std::erase (animated, nullptr);
}

void Context::tick (double elapsedSeconds)
{
    selected = (int) processor.getUiState().getProperty (UiIDs::selectedBand, 0);
    hoverTime += elapsedSeconds;

    bool slotsChanged = false;
    for (int i = 0; i < ejder::kNumModSlots; ++i)
    {
        const auto slot = processor.getModulationSlot (i);
        auto& known = modSlots[(size_t) i];
        slotsChanged = slotsChanged || slot.source != known.source || slot.target != known.target || ! juce::exactlyEqual (slot.depth, known.depth);
        known = slot;
    }

    if (slotsChanged)
        ++modGeneration;

    ticking = true;
    for (size_t i = 0; i < animated.size(); ++i) // by index: components may register while we run
        if (auto* a = animated[i])
            a->tick (elapsedSeconds);
    ticking = false;

    if (std::exchange (animatedNeedsCompacting, false))
        std::erase (animated, nullptr);
}

//======================================================================================
void Context::setHovered (juce::Component* component, const juce::String& newTip, juce::Rectangle<int> anchorInComponent)
{
    if (hovered.getComponent() != component)
    {
        if (auto* previous = hovered.getComponent())
            previous->repaint();

        hovered = component;
        hoverTime = 0.0;
        tipSuppressed = false;

        if (component != nullptr)
            component->repaint();
    }
    else if (newTip != tip)
    {
        hoverTime = 0.0;
        tipSuppressed = false;
    }

    tip = newTip;
    tipAnchor = anchorInComponent;
}

void Context::clearHovered (juce::Component* component)
{
    if (hovered.getComponent() == component)
        setHovered (nullptr, {});
}

void Context::selectBand (int bandIndex)
{
    selected = juce::jlimit (0, ejder::kMaxBands - 1, bandIndex);
    processor.getUiState().setProperty (UiIDs::selectedBand, selected, nullptr);
}

//======================================================================================
int Context::editableSlotFor (int target) const noexcept
{
    const auto pointsAt = [&] (int slot)
    {
        return modSlots[(size_t) slot].target == target && modSlots[(size_t) slot].source != ejder::ModSource::None;
    };

    if (recentSlot >= 0 && pointsAt (recentSlot))
        return recentSlot;

    for (int i = ejder::kNumModSlots; --i >= 0;)
        if (pointsAt (i))
            return i;

    return -1;
}

double Context::defaultDepth (ejder::ModSource source, int target) noexcept
{
    // Depths are fractions of the target's whole range. A quarter of the range is an obvious but
    // musical start for most controls; a crossover's range is nine octaves, so it gets about one
    // octave; pan is centred, so half the range reaches the edges with a bipolar LFO.
    const bool envelope = source == ejder::ModSource::Env1 || source == ejder::ModSource::Env2;

    if (ejder::target::isCrossover (target))
        return envelope ? 0.15 : 0.1;

    if (ejder::target::isBand (target) && ejder::target::bandTargetOf (target) == ejder::BandTarget::Pan)
        return 0.5;

    return envelope ? 0.35 : 0.25;
}

int Context::addModulation (ejder::ModSource source, int target)
{
    const int slot = processor.addModulation (source, target, defaultDepth (source, target));

    if (slot >= 0)
        recentSlot = slot;

    return slot;
}

//======================================================================================
void Context::showStyleMenu (int bandIndex, juce::Component& anchor, juce::Rectangle<int> areaInAnchor)
{
    const int parameter = idx::band (bandIndex, params::BandField::style);
    const int current = bank.getIndex (parameter);

    // Nine categories in three columns of three.
    Menu menu;
    juce::String category;
    int numCategories = 0;

    for (int i = 0; i < ejder::kNumStyles; ++i)
    {
        const auto& info = ejder::kStyleInfo[i];

        if (category != info.category)
        {
            category = info.category;
            menu.header (category, numCategories > 0 && numCategories % 3 == 0);
            ++numCategories;
        }

        menu.item (100 + i, info.name, i == current, {}, info.blurb);
    }

    showMenu (menu, anchor, areaInAnchor, [this, parameter] (int id) { setValue (parameter, (float) (id - 100), "Change Style"); });
}

namespace
{
enum { removeAllId = 10, addId = 20, depthId = 30, removeId = 40 }; // + the source number
}

void Context::addModulationItems (Menu& menu, int target) const
{
    menu.header ("Modulation");
    const bool hasRoom = processor.getNumFreeModulationSlots() > 0;
    int numRouted = 0;

    for (int s = 1; s < ejder::kNumModSources; ++s)
    {
        const auto source = (ejder::ModSource) s;
        const juce::String name (ejder::kModSourceNames[s]);
        const int slot = processor.findModulationSlot (source, target);

        if (slot >= 0)
        {
            ++numRouted;
            menu.item (depthId + s, name + " depth...", true, params::formatSignedPercent (modSlots[(size_t) slot].depth * 100.0),
                       "Type a new modulation depth. Alt-drag the control to change it by hand.", sourceColour (source));
            menu.item (removeId + s, "Remove " + name, false, {}, {}, sourceColour (source));
        }
        else
        {
            menu.item (addId + s, "Add " + name, false, {},
                       hasRoom ? "Routes this source to the control. You can also drag a source handle from the modulation dock."
                               : "All 16 modulation slots are in use.",
                       sourceColour (source), hasRoom);
        }
    }

    if (numRouted > 1)
        menu.item (removeAllId, "Remove all modulation");
}

bool Context::handleModulationItem (int id, int target, juce::Component* anchor, juce::Rectangle<int> areaInAnchor)
{
    if (id == removeAllId)
        processor.clearModulationsOfTarget (target);
    else if (id > removeId)
        processor.removeModulation (processor.findModulationSlot ((ejder::ModSource) (id - removeId), target));
    else if (id > depthId && anchor != nullptr)
        typeDepth (processor.findModulationSlot ((ejder::ModSource) (id - depthId), target), *anchor, areaInAnchor);
    else if (id > addId)
        addModulation ((ejder::ModSource) (id - addId), target);
    else
        return false;

    return true;
}

void Context::showControlMenu (int parameterIndex, juce::Component& anchor, juce::Rectangle<int> areaInAnchor)
{
    enum { typeId = 1, resetId };

    const auto& def = params::definition (parameterIndex);
    const int target = params::targetForParameterIndex (parameterIndex);

    Menu menu;
    menu.header (def.name);

    if (! def.isDiscrete())
        menu.item (typeId, "Type value...", false, valueText (parameterIndex));

    menu.item (resetId, "Reset to default", false, params::formatValue (parameterIndex, def.defaultValue));

    if (target != ejder::target::none)
        addModulationItems (menu, target);

    juce::Component::SafePointer<juce::Component> safeAnchor (&anchor);

    showMenu (menu, anchor, areaInAnchor, [this, parameterIndex, target, safeAnchor, areaInAnchor] (int id)
    {
        if (id == typeId && safeAnchor != nullptr)
            typeValue (parameterIndex, *safeAnchor, areaInAnchor);
        else if (id == resetId)
            setValue (parameterIndex, params::definition (parameterIndex).defaultValue, "Reset " + params::definition (parameterIndex).name);
        else
            handleModulationItem (id, target, safeAnchor.getComponent(), areaInAnchor);
    });
}

void Context::typeValue (int parameterIndex, juce::Component& anchor, juce::Rectangle<int> areaInAnchor)
{
    editText (anchor, areaInAnchor, valueText (parameterIndex), [this, parameterIndex] (const juce::String& typed)
    {
        if (const auto v = params::parseValue (parameterIndex, typed))
            setValue (parameterIndex, *v, "Edit " + params::definition (parameterIndex).name);
    });
}

void Context::typeDepth (int slot, juce::Component& anchor, juce::Rectangle<int> areaInAnchor)
{
    if (slot >= 0)
        typeValue (idx::mod (slot, params::ModField::depth), anchor, areaInAnchor);
}
} // namespace ui
