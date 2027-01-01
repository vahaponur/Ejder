#include "Display.h"

#include "Widgets.h"

namespace ui
{
namespace
{
namespace idx = params::index;
using params::BandField;

constexpr double minHz = 20.0, maxHz = 20000.0;
constexpr float spectrumFloorDb = -90.0f;   // the spectrum scale runs from 0 dB down to this
constexpr float axisHeight = 18.0f, chipTop = 6.0f, chipHeight = 22.0f;
constexpr float lineGrab = 4.0f, handleGrab = 6.0f;
constexpr float levelRangeDb = 24.0f;

const juce::Colour ink { 0xff14100e }; // text on a band-coloured badge

juce::String bandName (int band) { return "Band " + juce::String (band + 1); }
} // namespace

Display::Display (Context& c) : ctx (c)
{
    setOpaque (false);
    shown = capture();
    ctx.add (*this);
}

Display::~Display()
{
    // The editor can be closed in the middle of a drag: finish the gesture the host was told about.
    if (dragging && press.part == Part::line)
        ctx.processor.endCrossoverDrag (press.index);
    else if (dragging && press.part == Part::handle)
        ctx.endGesture (idx::band (press.index, BandField::level));

    ctx.remove (*this);
    ctx.clearHovered (this);
    ctx.processor.setAnalyzerActive (false);
}

//======================================================================================
// Geometry
//======================================================================================
juce::Rectangle<float> Display::plot() const
{
    return getLocalBounds().toFloat().reduced (1.0f).withTrimmedBottom (axisHeight);
}

float Display::xOf (double hz) const
{
    const auto p = plot();
    return p.getX() + p.getWidth() * (float) (std::log (juce::jlimit (minHz, maxHz, hz) / minHz) / std::log (maxHz / minHz));
}

double Display::hzAt (float x) const
{
    const auto p = plot();
    return minHz * std::pow (maxHz / minHz, (double) juce::jlimit (0.0f, 1.0f, (x - p.getX()) / juce::jmax (1.0f, p.getWidth())));
}

float Display::spectrumTop() const
{
    return plot().getY() + chipTop + chipHeight + 6.0f;
}

float Display::spectrumY (float dB) const
{
    const float top = spectrumTop(), bottom = plot().getBottom();
    return top + (bottom - top) * juce::jlimit (0.0f, 1.05f, dB / spectrumFloorDb);
}

float Display::levelTravel() const
{
    return juce::jmax (8.0f, (plot().getBottom() - spectrumTop()) * 0.5f - 12.0f);
}

float Display::levelY (float dB) const
{
    // 0 dB sits in the middle of the space under the chips, so the handles of a fresh instance
    // form one line across the display.
    return (spectrumTop() + plot().getBottom()) * 0.5f - levelTravel() * juce::jlimit (-1.0f, 1.0f, dB / levelRangeDb);
}

juce::Range<float> Display::bandSpan (int band) const
{
    const auto p = plot();
    const float left = band <= 0 ? p.getX() : xOf ((double) shown.crossover[(size_t) (band - 1)]);
    const float right = band >= shown.numBands - 1 ? p.getRight() : xOf ((double) shown.crossover[(size_t) band]);
    return { left, juce::jmax (left, right) };
}

Display::Chip Display::chipFor (int band) const
{
    // Three sizes, by the width of the region: badge + style name + buttons, badge + buttons, or
    // the badge alone (a third of an octave, the narrowest band there can be, still fits one).
    const auto span = bandSpan (band);
    const float available = span.getLength() - 8.0f;
    Chip c;

    if (available < 12.0f)
        return c;

    const float badgeW = juce::jmin (20.0f, available), buttonsW = 3.0f * 16.0f + 4.0f;
    const bool hasButtons = available >= badgeW + buttonsW;
    const bool hasName = available >= badgeW + 48.0f + buttonsW;
    const float nameW = hasName ? juce::jmin (textWidth (font (11.5f, Weight::medium), ejder::kStyleInfo[shown.style[(size_t) band]].name) + 28.0f,
                                              available - badgeW - buttonsW)
                                : 0.0f;

    c.box = { span.getStart() + 4.0f, plot().getY() + chipTop, badgeW + nameW + (hasButtons ? buttonsW : 0.0f), chipHeight };
    auto r = c.box;
    c.badge = r.removeFromLeft (badgeW);

    if (hasButtons)
    {
        auto buttons = r.removeFromRight (buttonsW).withTrimmedRight (4.0f).reduced (0.0f, 3.0f);
        c.solo = buttons.removeFromLeft (16.0f);
        c.mute = buttons.removeFromLeft (16.0f);
        c.power = buttons;
    }

    if (hasName)
        c.name = r;

    return c;
}

juce::Rectangle<float> Display::flagFor (int crossover) const
{
    const auto p = plot();
    const float w = textWidth (font (10.0f, Weight::medium), params::formatFrequency ((double) shown.crossover[(size_t) crossover])) + 12.0f;
    const float x = juce::jlimit (p.getX() + 2.0f, juce::jmax (p.getX() + 2.0f, p.getRight() - w - 2.0f),
                                  xOf ((double) shown.crossover[(size_t) crossover]) - w * 0.5f);
    return { std::round (x), p.getBottom() - 22.0f, std::ceil (w), 16.0f };
}

Display::Hit Display::partAt (juce::Point<float> p) const
{
    const auto area = plot();

    if (! area.contains (p))
        return {};

    for (int k = 0; k < shown.numBands - 1; ++k)
        if (std::abs (p.x - xOf ((double) shown.crossover[(size_t) k])) <= lineGrab)
            return { Part::line, k };

    int band = 0;
    while (band < shown.numBands - 1 && p.x >= bandSpan (band).getEnd())
        ++band;

    const auto chip = chipFor (band);

    if (chip.solo.contains (p))  return { Part::solo, band };
    if (chip.mute.contains (p))  return { Part::mute, band };
    if (chip.power.contains (p)) return { Part::power, band };
    if (chip.box.contains (p))   return { Part::chip, band };

    if (p.y > chip.box.getBottom() + 2.0f && std::abs (p.y - levelY (shown.level[(size_t) band])) <= handleGrab)
        return { Part::handle, band };

    return { Part::region, band };
}

int Display::modTargetAt (juce::Point<int> p) const
{
    const auto hit = partAt (p.toFloat());
    return hit.part == Part::line ? ejder::target::crossover (hit.index) : ejder::target::none;
}

//======================================================================================
// Data
//======================================================================================
bool Display::spectrumEnabled() const
{
    return (bool) ctx.processor.getUiState().getProperty (UiIDs::analyzerOn, true);
}

Display::Snapshot Display::capture() const
{
    auto& proc = ctx.processor;
    Snapshot s;
    s.numBands = proc.getNumBands();
    s.selected = ctx.selectedBand();
    s.dragSource = (int) ctx.dragSource;
    s.dragTarget = ejder::target::isCrossover (ctx.dragTarget) ? ctx.dragTarget : 0;
    s.highlightedSource = (int) ctx.highlightedSource;
    s.slope = ctx.bank.getIndex (idx::crossoverSlope);
    s.mode = ctx.bank.getIndex (idx::crossoverMode);
    s.sampleRate = juce::roundToInt (proc.getCurrentSampleRate());

    for (int k = 0; k < ejder::kMaxCrossovers; ++k)
    {
        const auto i = (size_t) k;
        s.crossover[i] = s.crossoverLive[i] = (float) proc.getCrossoverFrequency (k);

        if (k >= s.numBands - 1)
            continue;

        for (const auto& slot : ctx.slots())
        {
            if (slot.target != ejder::target::crossover (k) || slot.source == ejder::ModSource::None)
                continue;

            // The first routing gives the line its tint and its range; modulation works on the
            // logarithmic position between the crossover limits (ejder::target::rangeOf).
            const double span = std::log (ejder::kMaxCrossoverHz / ejder::kMinCrossoverHz);
            const double n = std::log ((double) s.crossover[i] / ejder::kMinCrossoverHz) / span;
            const bool envelope = slot.source == ejder::ModSource::Env1 || slot.source == ejder::ModSource::Env2;
            const double a = envelope ? n : n - std::abs (slot.depth), b = envelope ? n + slot.depth : n + std::abs (slot.depth);
            const auto toHz = [span] (double position) { return (float) (ejder::kMinCrossoverHz * std::exp (span * juce::jlimit (0.0, 1.0, position))); };

            s.modSource[i] = (int) slot.source;
            s.modLow[i] = toHz (juce::jmin (a, b));
            s.modHigh[i] = toHz (juce::jmax (a, b));
            s.crossoverLive[i] = proc.getModulatedValue (ejder::target::crossover (k));
            break;
        }
    }

    for (int b = 0; b < ejder::kMaxBands; ++b)
    {
        const auto i = (size_t) b;
        s.style[i] = ctx.bank.getIndex (idx::band (b, BandField::style));
        s.level[i] = ctx.value (idx::band (b, BandField::level));
        s.enabled[i] = ctx.flag (idx::band (b, BandField::enabled));
        s.mute[i] = ctx.flag (idx::band (b, BandField::mute));
        s.solo[i] = ctx.flag (idx::band (b, BandField::solo));
        s.heat[i] = b < s.numBands ? std::round (juce::jlimit (0.0f, 1.0f, proc.getBandMeters (b).heat) * 32.0f) / 32.0f : 0.0f;
    }

    return s;
}

void Display::tick (double elapsedSeconds)
{
    bool dirty = false;

    if (const bool on = spectrumEnabled(); on != spectrumOn)
    {
        spectrumOn = on;
        ctx.processor.setAnalyzerActive (on);
        preAnalyzer.reset();
        postAnalyzer.reset();
        spectraStale = pathsInvalid = dirty = true;
    }

    if (spectrumOn)
    {
        if (const double rate = ctx.processor.getCurrentSampleRate(); ! juce::exactlyEqual (rate, analyzerRate))
        {
            analyzerRate = rate;
            preAnalyzer.prepare (rate);
            postAnalyzer.prepare (rate);
        }

        const bool preChanged = preAnalyzer.update (ctx.processor.getAnalyzerInputFifo(), elapsedSeconds);
        const bool postChanged = postAnalyzer.update (ctx.processor.getAnalyzerOutputFifo(), elapsedSeconds);
        spectraStale = spectraStale || preChanged || postChanged;
    }

    if (std::exchange (spectraStale, false))
        dirty = rebuildSpectra() || dirty;

    if (const auto now = capture(); ! (now == shown))
    {
        shown = now;
        dirty = true;
    }

    ResponseKey key;
    key.numBands = shown.numBands;
    key.slope = shown.slope;
    key.mode = shown.mode;
    key.sampleRate = shown.sampleRate;
    key.crossover = shown.crossover;
    key.level = shown.level;

    for (size_t k = (size_t) juce::jmax (0, key.numBands - 1); k < key.crossover.size(); ++k)
        key.crossover[k] = 0.0f; // inactive crossovers do not shape anything

    for (size_t b = (size_t) key.numBands; b < key.level.size(); ++b)
        key.level[b] = 0.0f;

    if (std::exchange (responsesInvalid, false) || ! (key == responseKey))
    {
        responseKey = key;
        rebuildResponses();
        dirty = true;
    }

    if (dirty)
        ctx.repaint (*this);
}

bool Display::rebuildSpectra()
{
    if (! spectrumOn || frequencies.empty() || analyzerRate <= 0.0)
    {
        const bool hadPicture = ! prePath.isEmpty();
        prePath.clear();
        postPath.clear();
        return hadPicture;
    }

    // The analyzer reports "changed" for as long as anything in it moves, including its peak-hold
    // trace, which is not drawn here and takes many seconds to fall to the floor. What counts is
    // whether the curves on screen move: compare what would be drawn with what was drawn.
    const int n = (int) frequencies.size();
    const auto refresh = [&] (const ejder::SpectrumAnalyzer& analyzer, std::vector<float>& drawn)
    {
        analyzer.getSpectrumDb (frequencies.data(), n, scratchDb.data());
        bool changed = false;

        for (size_t i = 0; i < (size_t) n; ++i)
        {
            scratchDb[i] = juce::jmax (scratchDb[i], spectrumFloorDb - 6.0f); // below the plot: all the same
            changed = changed || std::abs (scratchDb[i] - drawn[i]) > 0.02f;
        }

        if (changed)
            drawn.swap (scratchDb);

        return changed;
    };

    const bool preChanged = refresh (preAnalyzer, preDb);
    const bool postChanged = refresh (postAnalyzer, postDb);

    if (! preChanged && ! postChanged && ! std::exchange (pathsInvalid, false))
        return false;

    pathsInvalid = false;

    // One point every two pixels (the analyzer's curve is band-limited, see Analyzer.h). The
    // paths are closed below and beside the plot, where the clip region hides the closing edges.
    const auto p = plot();
    const auto build = [&] (juce::Path& path, const std::vector<float>& dB)
    {
        path.clear();
        path.preallocateSpace (3 * n + 12);
        path.startNewSubPath (p.getX() - 2.0f, p.getBottom() + 4.0f);

        for (int i = 0; i < n; ++i)
            path.lineTo (p.getX() + 2.0f * (float) i, spectrumY (dB[(size_t) i]));

        path.lineTo (p.getRight() + 2.0f, p.getBottom() + 4.0f);
        path.closeSubPath();
    };

    build (prePath, preDb);
    build (postPath, postDb);
    return true;
}

void Display::rebuildResponses()
{
    for (auto& path : responsePaths)
        path.clear();

    const auto p = plot();

    if (p.getWidth() < 8.0f || responseKey.numBands < 1 || responseKey.sampleRate <= 0)
        return;

    ejder::Crossover::Settings settings;
    settings.numBands = responseKey.numBands;
    settings.slope = (ejder::CrossoverSlope) responseKey.slope;
    settings.mode = (ejder::CrossoverMode) responseKey.mode;

    for (size_t k = 0; k < settings.crossoverHz.size(); ++k)
        settings.crossoverHz[k] = (double) shown.crossover[k];

    // One point every two pixels; the scale is that of the level handles (levelRangeDb over the
    // handle's travel), so a band that is turned down sinks as a whole.
    const float pixelsPerDb = levelTravel() / levelRangeDb, floorY = p.getBottom() + 6.0f;
    const int numPoints = (int) (p.getWidth() / 2.0f) + 1;

    for (int b = 0; b < responseKey.numBands; ++b)
    {
        auto& path = responsePaths[(size_t) b];
        path.preallocateSpace (3 * numPoints + 6);
        const float y0 = std::round (levelY (responseKey.level[(size_t) b])) + 0.5f; // (+ 0.5: a crisp 1 px line where it is flat)

        for (int i = 0; i <= numPoints; ++i)
        {
            const float x = juce::jmin (p.getRight(), p.getX() + 2.0f * (float) i);
            const double magnitude = ejder::Crossover::bandMagnitude (settings, b, hzAt (x), (double) responseKey.sampleRate);
            const float down = magnitude > 1.0e-7 ? (float) (-20.0 * std::log10 (magnitude)) : 140.0f;
            const float y = juce::jmin (floorY, y0 + down * pixelsPerDb); // (below the plot the clip region hides it)

            if (i == 0)
                path.startNewSubPath (x, y);
            else
                path.lineTo (x, y);
        }
    }
}

void Display::resized()
{
    const auto p = plot();
    const int n = juce::jmax (2, (int) (p.getWidth() / 2.0f) + 2);
    frequencies.resize ((size_t) n);
    preDb.assign ((size_t) n, ejder::kAnalyzerFloorDb);
    postDb.assign ((size_t) n, ejder::kAnalyzerFloorDb);
    scratchDb.assign ((size_t) n, ejder::kAnalyzerFloorDb);
    pathsInvalid = true;

    for (int i = 0; i < n; ++i)
        frequencies[(size_t) i] = hzAt (p.getX() + 2.0f * (float) i);

    staticLayer = {};
    spectraStale = true;
    rebuildResponses(); // at once: the next paint may come before the next tick
}

//======================================================================================
// Painting
//======================================================================================
void Display::renderStaticLayer (float scale)
{
    staticScale = scale;
    staticLayer = juce::Image (juce::Image::ARGB, juce::jmax (1, juce::roundToInt ((float) getWidth() * scale)),
                               juce::jmax (1, juce::roundToInt ((float) getHeight() * scale)), true);
    juce::Graphics g (staticLayer);
    g.addTransform (juce::AffineTransform::scale (scale));

    const auto b = getLocalBounds().toFloat();
    const auto p = plot().toNearestInt();
    g.setGradientFill ({ juce::Colour (0xff17120f), 0.0f, b.getY(), juce::Colour (0xff0f0c0b), 0.0f, b.getBottom(), false });
    g.fillRoundedRectangle (b, 6.0f);

    for (double decade = 10.0; decade < maxHz; decade *= 10.0)
        for (int m = 1; m <= 9; ++m)
            if (const double f = decade * m; f > minHz && f < maxHz)
            {
                g.setColour (colour::hairline.withAlpha (m == 1 ? 0.9f : 0.4f));
                vline (g, juce::roundToInt (xOf (f)), p.getY(), p.getBottom());
            }

    g.setColour (colour::hairline.withAlpha (0.4f));
    for (float dB = -18.0f; dB > spectrumFloorDb; dB -= 18.0f)
        hline (g, p.getX(), p.getRight(), juce::roundToInt (spectrumY (dB)));

    g.setColour (colour::hairline);
    hline (g, p.getX(), p.getRight(), p.getBottom());

    for (const double f : { 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0, 10000.0 })
        text (g, f < 1000.0 ? juce::String ((int) f) : juce::String ((int) (f / 1000.0)) + "k",
              { xOf (f) - 20.0f, (float) p.getBottom() + 2.0f, 40.0f, axisHeight - 4.0f }, font (9.5f, Weight::medium), colour::textFaint.brighter (0.2f));

    g.setColour (colour::hairline);
    g.drawRoundedRectangle (b.reduced (0.5f), 6.0f, 1.0f);
}

void Display::paint (juce::Graphics& g)
{
    const float scale = g.getInternalContext().getPhysicalPixelScaleFactor();

    if (staticLayer.isNull() || std::abs (scale - staticScale) > 1.0e-3f)
        renderStaticLayer (scale);

    g.drawImage (staticLayer, getLocalBounds().toFloat());

    const auto p = plot();
    const int n = shown.numBands;
    const bool anySolo = std::any_of (shown.solo.begin(), shown.solo.begin() + n, [] (bool s) { return s; });
    const auto audible = [&] (int b) { return shown.enabled[(size_t) b] && ! shown.mute[(size_t) b] && (! anySolo || shown.solo[(size_t) b]); };
    const auto isHot = [this] (Part part, int index) { return (hover.part == part && hover.index == index) || (press.part == part && press.index == index); };
    const auto regionOf = [&] (int b)
    {
        const auto span = bandSpan (b);
        return juce::Rectangle<int>::leftTopRightBottom (juce::roundToInt (span.getStart()), juce::roundToInt (p.getY()),
                                                         juce::roundToInt (span.getEnd()), juce::roundToInt (p.getBottom()));
    };

    g.saveState();
    g.reduceClipRegion (p.toNearestInt());

    //---- Band regions: identity tint, heat rising from the bottom ----------------------
    for (int b = 0; b < n; ++b)
    {
        const auto r = regionOf (b).toFloat();
        const auto c = bandColour (b);
        const float presence = audible (b) ? 1.0f : 0.4f;
        const bool pointedAt = hover.index == b && hover.part != Part::line && hover.part != Part::none;

        g.setColour (c.withAlpha (((b == shown.selected ? 0.085f : 0.04f) + (pointedAt ? 0.02f : 0.0f)) * presence));
        g.fillRect (r);

        if (const float h = shown.heat[(size_t) b]; h > 0.01f && audible (b))
        {
            const float top = r.getBottom() - r.getHeight() * (0.3f + 0.5f * h);
            g.setGradientFill ({ heat (h).withAlpha (0.06f + 0.4f * h), 0.0f, r.getBottom(), heat (h).withAlpha (0.0f), 0.0f, top, false });
            g.fillRect (r.withTop (top));
        }

        g.setColour (c.withAlpha ((b == shown.selected ? 1.0f : 0.4f) * presence));
        g.fillRect (r.withTop (r.getBottom() - 2.0f).withTrimmedLeft (b > 0 ? 1.0f : 0.0f));
    }

    //---- Spectra: before (dim), after (bright, in the colour of the band it falls into) -
    if (! prePath.isEmpty())
    {
        g.setColour (colour::textFaint.withAlpha (0.2f));
        g.fillPath (prePath);
        g.setColour (colour::textDim.withAlpha (0.4f));
        g.strokePath (prePath, juce::PathStrokeType (1.0f));

        for (int b = 0; b < n; ++b)
        {
            const auto c = audible (b) ? bandColour (b) : colour::textFaint;
            g.saveState();
            g.reduceClipRegion (regionOf (b));
            g.setGradientFill ({ c.withAlpha (0.26f), 0.0f, spectrumTop(), c.withAlpha (0.03f), 0.0f, p.getBottom(), false });
            g.fillPath (postPath);
            g.setColour (c.withAlpha (audible (b) ? 0.95f : 0.6f));
            g.strokePath (postPath, juce::PathStrokeType (1.5f, juce::PathStrokeType::curved));
            g.restoreState();
        }
    }

    //---- Level handles ------------------------------------------------------------------
    for (int b = 0; b < n; ++b)
    {
        const auto span = bandSpan (b);
        const float x1 = span.getStart() + 6.0f, x2 = span.getEnd() - 6.0f;
        const bool hot = isHot (Part::handle, b);
        const float y = std::round (levelY (shown.level[(size_t) b]));
        const auto c = bandColour (b);
        g.setColour (c.withAlpha (hot ? 1.0f : (audible (b) ? (b == shown.selected ? 0.8f : 0.55f) : 0.25f)));
        g.strokePath (responsePaths[(size_t) b], juce::PathStrokeType (1.0f));

        if (x2 - x1 < 8.0f) // too narrow for a grip
            continue;

        const auto grip = juce::Rectangle<float> (juce::jmin (22.0f, x2 - x1), hot ? 8.0f : 6.0f).withCentre ({ (x1 + x2) * 0.5f, y + 0.5f });
        g.setColour (colour::backgroundBottom);
        g.fillRoundedRectangle (grip.expanded (1.5f), 4.5f);
        g.setColour (hot ? c.brighter (0.3f) : c.withMultipliedAlpha (audible (b) ? 1.0f : 0.5f));
        g.fillRoundedRectangle (grip, 3.0f);

        if (hot)
        {
            const auto label = params::formatDecibels ((double) shown.level[(size_t) b]);
            auto box = juce::Rectangle<float> (textWidth (valueFont (10.5f), label) + 10.0f, 15.0f).withCentre ({ grip.getCentreX(), y - 14.0f });
            box = box.constrainedWithin (p.reduced (2.0f));
            panel (g, box, 3.0f, colour::surfaceRaised, colour::hairlineBright);
            text (g, label, box, valueFont (10.5f), colour::text);
        }
    }

    //---- Crossover lines ------------------------------------------------------------------
    for (int k = 0; k < n - 1; ++k)
    {
        const auto i = (size_t) k;
        const float x = std::round (xOf ((double) shown.crossover[i]));
        const bool hot = isHot (Part::line, k);
        const auto source = (ejder::ModSource) shown.modSource[i];
        const bool lit = shown.modSource[i] != 0 && shown.highlightedSource == shown.modSource[i];

        if (shown.modSource[i] != 0) // modulated: its range along the bottom and a dotted line where it is right now
        {
            const auto tint = sourceColour (source);
            g.setColour (tint);
            const float lo = xOf ((double) shown.modLow[i]), hi = xOf ((double) shown.modHigh[i]);
            g.fillRect (lo, p.getBottom() - 5.0f, juce::jmax (2.0f, hi - lo), 1.5f);

            g.setColour (tint.withAlpha (0.75f));
            const float live = std::round (xOf ((double) shown.crossoverLive[i]));
            for (float y = p.getY(); y < p.getBottom(); y += 6.0f)
                g.fillRect (live, y, 1.0f, 3.0f);
        }

        g.setColour (hot ? colour::text : (lit ? sourceColour (source) : juce::Colour (0xff7a6658)));
        g.fillRect (x - (hot ? 0.5f : 0.0f), p.getY(), hot ? 2.0f : 1.0f, p.getHeight());

        if (shown.dragSource != 0) // a source handle is in the air: the line offers itself as a target
        {
            const bool target = shown.dragTarget == ejder::target::crossover (k);
            g.setColour (sourceColour ((ejder::ModSource) shown.dragSource).withAlpha (target ? 1.0f : 0.4f));
            g.fillRect (x - 3.0f, p.getY(), 1.0f, p.getHeight());
            g.fillRect (x + 3.0f, p.getY(), 1.0f, p.getHeight());
        }
    }

    // Frequency flags. Where two would collide the later one is left out; the line under the
    // mouse always shows its flag, on top.
    const auto drawFlag = [&] (int k, bool hot)
    {
        const auto flag = flagFor (k);
        panel (g, flag, 3.0f, hot ? colour::surfaceHover : colour::surfaceRaised, hot ? colour::textDim : colour::hairlineBright);
        text (g, params::formatFrequency ((double) shown.crossover[(size_t) k]), flag, font (10.0f, Weight::medium), hot ? colour::text : colour::textDim);
    };

    float lastRight = -1.0e6f;
    for (int k = 0; k < n - 1; ++k)
        if (const auto flag = flagFor (k); ! isHot (Part::line, k) && flag.getX() >= lastRight + 2.0f)
        {
            drawFlag (k, false);
            lastRight = flag.getRight();
        }

    for (int k = 0; k < n - 1; ++k)
        if (isHot (Part::line, k))
            drawFlag (k, true);

    //---- Chips --------------------------------------------------------------------------
    for (int b = 0; b < n; ++b)
    {
        const auto chip = chipFor (b);

        if (chip.box.isEmpty())
            continue;

        const auto i = (size_t) b;
        const auto c = bandColour (b);
        const bool chipHot = isHot (Part::chip, b);
        panel (g, chip.box, 4.0f, (chipHot ? colour::surfaceHover : colour::surfaceRaised).withAlpha (0.95f),
               b == shown.selected ? c.withAlpha (0.75f) : colour::hairlineBright);

        juce::Path badge;
        const bool alone = chip.box.getWidth() <= chip.badge.getWidth() + 0.5f;
        badge.addRoundedRectangle (chip.badge.getX(), chip.badge.getY(), chip.badge.getWidth(), chip.badge.getHeight(), 4.0f, 4.0f, true, alone, true, alone);
        g.setColour (shown.enabled[i] ? c : c.withMultipliedSaturation (0.35f).withMultipliedBrightness (0.6f));
        g.fillPath (badge);
        text (g, juce::String (b + 1), chip.badge, font (11.5f, Weight::demi), ink);

        if (! chip.name.isEmpty())
        {
            auto name = chip.name.withTrimmedLeft (8.0f);
            drawIcon (g, Icon::caret, name.removeFromRight (14.0f).withSizeKeepingCentre (8.0f, 8.0f), chipHot ? colour::text : colour::textDim);
            text (g, ejder::kStyleInfo[shown.style[i]].name, name, font (11.5f, Weight::medium), colour::text.withAlpha (chipHot ? 1.0f : 0.9f),
                  juce::Justification::centredLeft);
        }

        if (! chip.solo.isEmpty())
        {
            const auto letter = [&] (juce::Rectangle<float> r, const char* s, bool on, bool hot, juce::Colour onColour)
            {
                if (on)
                {
                    g.setColour (onColour);
                    g.fillRoundedRectangle (r.reduced (1.0f), 3.0f);
                }
                else if (hot)
                {
                    g.setColour (colour::surfaceHover.brighter (0.08f));
                    g.fillRoundedRectangle (r.reduced (1.0f), 3.0f);
                }

                text (g, s, r, font (9.5f, Weight::demi), on ? ink : (hot ? colour::text : colour::textDim));
            };

            letter (chip.solo, "S", shown.solo[i], isHot (Part::solo, b), colour::heatHigh);
            letter (chip.mute, "M", shown.mute[i], isHot (Part::mute, b), colour::heatLow.brighter (0.2f));
            drawIcon (g, Icon::power, chip.power.withSizeKeepingCentre (11.0f, 11.0f),
                      shown.enabled[i] ? (isHot (Part::power, b) ? c.brighter (0.3f) : c) : (isHot (Part::power, b) ? colour::textDim : colour::textFaint));
        }
    }

    g.restoreState();
}

//======================================================================================
// Mouse
//======================================================================================
void Display::setHover (Hit hit, juce::Point<int> position)
{
    if (hover != hit)
    {
        hover = hit;
        repaint();

        setMouseCursor (hit.part == Part::line ? juce::MouseCursor::LeftRightResizeCursor
                        : hit.part == Part::handle ? juce::MouseCursor::UpDownResizeCursor
                        : (hit.part == Part::none || hit.part == Part::region) ? juce::MouseCursor::NormalCursor
                        : juce::MouseCursor::PointingHandCursor);
    }

    // The tooltip describes the part under the mouse and points at it.
    juce::String tip;
    juce::Rectangle<int> anchor (position.x - 10, position.y - 10, 20, 26);
    const int b = hit.index;

    if (hit.part == Part::line)
    {
        tip = "Crossover " + juce::String (b + 1) + ". Drag to move it (Shift for fine steps), double-click to remove it, right-click for more.";
        anchor = flagFor (b).toNearestInt();
    }
    else if (hit.part == Part::handle)
        tip = bandName (b) + " level. Drag up or down (Shift for fine steps), double-click for 0 dB.";
    else if (hit.part == Part::chip)
    {
        const auto& info = ejder::kStyleInfo[shown.style[(size_t) b]];
        tip = juce::String (info.name) + " (" + info.category + "). " + info.blurb + " Click to choose another style.";
        anchor = chipFor (b).box.toNearestInt();
    }
    else if (hit.part == Part::solo)
        tip = "Solo " + bandName (b).toLowerCase() + ".";
    else if (hit.part == Part::mute)
        tip = "Mute " + bandName (b).toLowerCase() + ".";
    else if (hit.part == Part::power)
        tip = "Bypass " + bandName (b).toLowerCase() + ": it passes through unprocessed.";
    else if (hit.part == Part::region)
        tip = bandName (b) + ". Click to select it, double-click to split it at this frequency.";

    if (hit.part == Part::solo || hit.part == Part::mute || hit.part == Part::power)
        anchor = chipFor (b).box.toNearestInt();

    ctx.setHovered (this, tip, anchor);
}

void Display::mouseMove (const juce::MouseEvent& e)
{
    setHover (partAt (e.position), e.getPosition());
}

void Display::mouseExit (const juce::MouseEvent&)
{
    hover = {};
    ctx.clearHovered (this);
    repaint();
}

void Display::mouseDown (const juce::MouseEvent& e)
{
    ctx.suppressTip();
    press = partAt (e.position);
    dragging = false;
    lastDragPosition = e.position;
    const int b = press.index;

    if (press.part != Part::line && press.part != Part::none)
        ctx.selectBand (b);

    if (e.mods.isPopupMenu())
    {
        showContextMenu (std::exchange (press, {}), e.getPosition());
    }
    else if (press.part == Part::chip)
    {
        press = {};
        ctx.showStyleMenu (b, *this, chipFor (b).box.toNearestInt());
    }
    else if (press.part == Part::solo)
        ctx.setValue (idx::band (b, BandField::solo), shown.solo[(size_t) b] ? 0.0f : 1.0f, "Solo Band");
    else if (press.part == Part::mute)
        ctx.setValue (idx::band (b, BandField::mute), shown.mute[(size_t) b] ? 0.0f : 1.0f, "Mute Band");
    else if (press.part == Part::power)
        ctx.setValue (idx::band (b, BandField::enabled), shown.enabled[(size_t) b] ? 0.0f : 1.0f, "Bypass Band");
    else if (press.part == Part::line)
        dragValue = xOf ((double) shown.crossover[(size_t) b]);
    else if (press.part == Part::handle)
        dragValue = shown.level[(size_t) b];

    repaint();
}

void Display::mouseDrag (const juce::MouseEvent& e)
{
    if (press.part != Part::line && press.part != Part::handle)
        return;

    const bool firstMove = ! dragging;

    if (firstMove && e.getDistanceFromDragStart() < 2)
        return;

    // Incremental, so that Shift can be pressed and released during the drag without a jump.
    const float gear = e.mods.isShiftDown() ? 0.1f : 1.0f;
    const auto delta = (e.position - lastDragPosition) * gear;
    lastDragPosition = e.position;
    dragging = true;

    if (press.part == Part::line)
    {
        if (firstMove)
            ctx.processor.beginCrossoverDrag (press.index);

        // The processor stops the line a third of an octave before its neighbours; the drag
        // position follows what it allowed, so the line picks up again as soon as the mouse turns.
        dragValue += delta.x;
        dragValue = xOf (ctx.processor.dragCrossover (press.index, hzAt (dragValue)));
    }
    else
    {
        const int parameter = idx::band (press.index, BandField::level);

        if (firstMove)
            ctx.beginGesture (parameter);

        dragValue = juce::jlimit (-levelRangeDb, levelRangeDb, dragValue - delta.y * levelRangeDb / levelTravel());
        ctx.setInGesture (parameter, dragValue);
    }
}

void Display::mouseUp (const juce::MouseEvent&)
{
    if (dragging && press.part == Part::line)
        ctx.processor.endCrossoverDrag (press.index);
    else if (dragging && press.part == Part::handle)
        ctx.endGesture (idx::band (press.index, BandField::level));

    dragging = false;
    press = {};
    repaint();
}

void Display::mouseDoubleClick (const juce::MouseEvent& e)
{
    const auto hit = partAt (e.position);

    // The second press of the double-click is still down and must not become a drag: after
    // "remove crossover" the index belongs to the next line, and a level handle would jump back
    // to where it was before the reset.
    if (dragging)
        mouseUp (e);

    press = {};

    if (hit.part == Part::line)
        ctx.processor.removeCrossover (hit.index);
    else if (hit.part == Part::handle)
        ctx.setValue (idx::band (hit.index, BandField::level), 0.0f, "Reset Level");
    else if (hit.part == Part::region)
        ctx.processor.splitBand (hit.index, hzAt (e.position.x));
}

void Display::showContextMenu (Hit hit, juce::Point<int> position)
{
    const juce::Rectangle<int> at (position.x, position.y, 1, 1);

    if (hit.part == Part::handle)
    {
        ctx.showControlMenu (idx::band (hit.index, BandField::level), *this, at);
    }
    else if (hit.part == Part::line)
    {
        const int k = hit.index, target = ejder::target::crossover (k);
        Menu menu;
        menu.header ("Crossover " + juce::String (k + 1));
        menu.item (1, "Remove crossover");
        menu.item (2, "Type frequency...", false, params::formatFrequency ((double) shown.crossover[(size_t) k]));
        ctx.addModulationItems (menu, target);

        ctx.showMenu (menu, *this, at, [this, k, target] (int id)
        {
            const auto flag = flagFor (k).toNearestInt();

            if (id == 1)
                ctx.processor.removeCrossover (k);
            else if (id == 2)
                ctx.editText (*this, flag, params::formatFrequency (ctx.processor.getCrossoverFrequency (k)), [this, k] (const juce::String& typed)
                {
                    if (const auto hz = params::parseValue (idx::crossover (k), typed))
                        ctx.processor.setCrossoverFrequency (k, (double) *hz); // keeps its distance from the neighbours
                });
            else
                ctx.handleModulationItem (id, target, this, flag);
        });
    }
    else if (hit.part != Part::none)
    {
        const int b = hit.index;
        const double hz = hzAt ((float) position.x);
        Menu menu;
        menu.header (bandName (b));
        menu.item (1, "Split band here", false, params::formatFrequency (hz), {}, {}, ctx.processor.canSplitBand (b, hz));
        menu.item (2, "Reset band");
        menu.separator();
        menu.item (3, "Show spectrum", spectrumEnabled());

        ctx.showMenu (menu, *this, at, [this, b, hz] (int id)
        {
            if (id == 1)
                ctx.processor.splitBand (b, hz);
            else if (id == 2)
                ctx.processor.resetBand (b);
            else if (id == 3)
                ctx.processor.getUiState().setProperty (UiIDs::analyzerOn, ! spectrumEnabled(), nullptr);
        });
    }
}
} // namespace ui
