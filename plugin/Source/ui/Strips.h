#pragma once

// The band strips under the display (one card per active band) and the master column.
//
// A strip lays itself out for the width it gets:
//   narrow   (six bands at the minimum window size is the design case, about 140 px per card)
//            head / drive knob + transfer curve + meters / three rows of four small controls
//   wide     (one or two bands) the drive block moves to the left and the small controls spread
//            out beside it, in three groups of 2 x 2 if there is room
// Knobs show label and value where a cell is big enough and swap the label for the value while
// hovered where it is not (see Knob), so text never clips.

#include "Widgets.h"

namespace ui
{
//======================================================================================
/** The style's static transfer curve at the current (modulated) drive, with a dot that rides
    the curve at the band's input level. */
class CurveView final : public Widget, private Animated
{
public:
    CurveView (Context&, int bandIndex);
    ~CurveView() override;

    void paint (juce::Graphics&) override;
    void resized() override;

private:
    void tick (double) override;
    void rebuild();

    int band, shownStyle = -1;
    float shownDrive = -1.0f, shownInput = -1.0f;
    juce::Path curve;
};

//======================================================================================
/** Head of a strip: band number, style name and category. Click opens the style menu. */
class StyleSelector final : public Widget, private Animated
{
public:
    StyleSelector (Context&, int bandIndex);
    ~StyleSelector() override;

    void paint (juce::Graphics&) override;
    void mouseDown (const juce::MouseEvent&) override;
    void mouseUp (const juce::MouseEvent&) override;

private:
    void tick (double) override;

    int band, shownStyle = -1;
};

//======================================================================================
class BandStrip final : public juce::Component, private Animated
{
public:
    BandStrip (Context&, int bandIndex);
    ~BandStrip() override;

    void paint (juce::Graphics&) override;
    void resized() override;
    void mouseDown (const juce::MouseEvent&) override;

private:
    void tick (double) override;

    Context& ctx;
    int band;
    bool shownSelected = false, shownEnabled = true;
    std::vector<int> dividers; // x of the vertical hairlines of the wide layout

    StyleSelector style;
    ParamToggle solo, mute, power;
    Knob drive;
    CurveView curve;
    Meter inputMeter, outputMeter, reductionMeter;
    Knob mix, level, feedback, feedbackFreq, bass, mid, treble, presence, pan, width;
    BarSlider dynamics;
};

//======================================================================================
/** Right-hand column: input and output meters with peak hold and read-outs, INPUT, OUTPUT, MIX. */
class MasterColumn final : public Widget, private Animated
{
public:
    explicit MasterColumn (Context&);
    ~MasterColumn() override;

    void paint (juce::Graphics&) override;
    void resized() override;
    void mouseDown (const juce::MouseEvent&) override;

private:
    void tick (double) override;

    Meter inLeft, inRight, outLeft, outRight;
    Knob input, output, mix;
    juce::Rectangle<int> meterArea, inPair, outPair;
    float shownInPeak = -100.0f, shownOutPeak = -100.0f;
};
} // namespace ui
