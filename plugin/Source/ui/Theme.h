#pragma once

// "Ember and iron": the visual vocabulary of the Ejder editor (docs/ARCHITECTURE.md section 6).
//
// Everything the components share lives here: the palette, the type scale, the 4 px spacing grid
// and a handful of drawing helpers. Rules the components follow:
//   - Heat (the red -> orange -> amber ramp, glow) is reserved for things that show drive.
//   - Bands carry their identity colour from the display into the strips, warm (low) to cool (high).
//   - Modulation sources have tints of their own, chosen away from the band hues.
//   - Hairlines are 1 px rectangles on integer coordinates, so they stay crisp at any scale.

#include <ejder/Params.h>
#include <juce_gui_basics/juce_gui_basics.h>

namespace ui
{
namespace colour
{
inline const juce::Colour backgroundTop { 0xff110e0d };
inline const juce::Colour backgroundBottom { 0xff0c0a09 };
inline const juce::Colour surface { 0xff1a1614 };
inline const juce::Colour surfaceRaised { 0xff221c19 };
inline const juce::Colour surfaceHover { 0xff2c2420 };
inline const juce::Colour hairline { 0xff33291f };
inline const juce::Colour hairlineBright { 0xff4a3c30 };
inline const juce::Colour text { 0xfff2eae2 };
inline const juce::Colour textDim { 0xffa3948a };
inline const juce::Colour textFaint { 0xff5e524a };
inline const juce::Colour accent { 0xffff7a2f };
inline const juce::Colour heatLow { 0xffe0372b };
inline const juce::Colour heatHigh { 0xffffb23e };
} // namespace colour

/** Spacing grid: every gap and inset is a multiple of this. */
inline constexpr int grid = 4;

/** Identity colour of a band, low to high: warm to cool. */
inline juce::Colour bandColour (int band) noexcept
{
    static const juce::uint32 c[ejder::kMaxBands] = { 0xffff5a3c, 0xffff9f1c, 0xfff2d03b, 0xff58c4a7, 0xff4ca8f0, 0xffa77bf3 };
    return juce::Colour (c[juce::jlimit (0, ejder::kMaxBands - 1, band)]);
}

/** Tint of a modulation source (LFO 1-4: rose, lime, ice, orchid; ENV 1-2: bone, periwinkle). */
inline juce::Colour sourceColour (ejder::ModSource source) noexcept
{
    static const juce::uint32 c[ejder::kNumModSources] = { 0xff5e524a, 0xffff7fb6, 0xffa6e35a, 0xff5fe0e6, 0xffd58cff, 0xffede3d3, 0xff9fb4ff };
    return juce::Colour (c[juce::jlimit (0, ejder::kNumModSources - 1, (int) source)]);
}

/** The heat ramp: 0 = deep red, 0.5 = brand orange, 1 = amber. */
inline juce::Colour heat (float amount) noexcept
{
    const float t = juce::jlimit (0.0f, 1.0f, amount);
    return t < 0.5f ? colour::heatLow.interpolatedWith (colour::accent, t * 2.0f)
                    : colour::accent.interpolatedWith (colour::heatHigh, t * 2.0f - 1.0f);
}

//======================================================================================
// Type: Avenir Next in three weights (elsewhere than on macOS: the system's interface font). Sizes are JUCE font heights in pixels.
//======================================================================================
enum class Weight { regular, medium, demi };

inline juce::Font font (float height, Weight weight = Weight::regular, float tracking = 0.0f)
{
   #if JUCE_MAC
    const char* const style = weight == Weight::demi ? "Demi Bold" : (weight == Weight::medium ? "Medium" : "Regular");
    const juce::FontOptions options ("Avenir Next", style, height);
   #elif JUCE_WINDOWS
    const juce::FontOptions options ("Segoe UI", weight == Weight::demi ? "Semibold" : "Regular", height);
   #else
    const juce::FontOptions options (juce::Font::getDefaultSansSerifFontName(), weight == Weight::demi ? "Bold" : "Regular", 0.9f * height);
   #endif
    return juce::Font (options).withExtraKerningFactor (tracking);
}

/** Small capitals used for control labels and section titles. */
inline juce::Font labelFont (float height = 10.0f) { return font (height, Weight::medium, 0.09f); }
inline juce::Font valueFont (float height = 11.5f) { return font (height, Weight::medium); }

inline float textWidth (const juce::Font& f, const juce::String& text)
{
    return juce::GlyphArrangement::getStringWidth (f, text);
}

//======================================================================================
// Drawing helpers
//======================================================================================
inline void hline (juce::Graphics& g, int x1, int x2, int y) { g.fillRect (x1, y, x2 - x1, 1); }
inline void vline (juce::Graphics& g, int x, int y1, int y2) { g.fillRect (x, y1, 1, y2 - y1); }

/** A filled, hairline-bordered rounded panel. The border is drawn half a pixel inside the bounds so
    that it covers exactly one pixel row / column. */
inline void panel (juce::Graphics& g, juce::Rectangle<float> r, float radius, juce::Colour fill, juce::Colour border)
{
    g.setColour (fill);
    g.fillRoundedRectangle (r, radius);
    g.setColour (border);
    g.drawRoundedRectangle (r.reduced (0.5f), radius, 1.0f);
}

/** Text that never clips: it is squeezed a little and then ellipsised if the box is too narrow. */
inline void text (juce::Graphics& g, const juce::String& s, juce::Rectangle<float> r, const juce::Font& f, juce::Colour c,
                  juce::Justification j = juce::Justification::centred)
{
    g.setColour (c);
    g.setFont (f);
    g.drawText (s, r, j, true);
}

/** An arc of a circle as a stroked path. Angles are JUCE's: radians clockwise from 12 o'clock. */
inline void arc (juce::Graphics& g, juce::Point<float> centre, float radius, float from, float to, float thickness, bool roundCaps = true)
{
    if (std::abs (to - from) < 1.0e-4f)
        return;

    juce::Path p;
    p.addCentredArc (centre.x, centre.y, radius, radius, 0.0f, from, to, true);
    g.strokePath (p, juce::PathStrokeType (thickness, juce::PathStrokeType::curved,
                                           roundCaps ? juce::PathStrokeType::rounded : juce::PathStrokeType::butt));
}

inline juce::Point<float> onCircle (juce::Point<float> centre, float radius, float angle) noexcept
{
    return { centre.x + radius * std::sin (angle), centre.y - radius * std::cos (angle) };
}
} // namespace ui
