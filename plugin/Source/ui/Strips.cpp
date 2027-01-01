#include "Strips.h"

// The core's headers are written for the core's warning set; JUCE's adds -Wfloat-equal.
JUCE_BEGIN_IGNORE_WARNINGS_GCC_LIKE ("-Wfloat-equal")
#include <ejder/Styles.h>
JUCE_END_IGNORE_WARNINGS_GCC_LIKE

namespace ui
{
namespace
{
namespace idx = params::index;
using params::BandField;

const juce::Colour wellColour { 0xff120e0d };

/** The style's static curve. At drive 0 the engine takes the nonlinearity out of the path
    (ejder::BandParams::drive), so the honest picture of that setting is the straight line. */
float curveValue (int style, float drive, float x)
{
    return drive <= 0.0f ? x : ejder::StyleProcessor::transfer ((ejder::Style) style, drive, x);
}

juce::String peakText (float dB)
{
    return dB <= -99.5f ? juce::String ("-inf") : juce::String (dB, 1);
}
} // namespace

//======================================================================================
CurveView::CurveView (Context& c, int bandIndex) : Widget (c), band (bandIndex)
{
    setTip ("Transfer curve of the style at the current drive: input left to right, output bottom to top. "
            "The dot rides the curve at the band's input level.");
    ctx.add (*this);
}

CurveView::~CurveView()
{
    ctx.remove (*this);
}

void CurveView::tick (double)
{
    const int style = ctx.bank.getIndex (idx::band (band, BandField::style));
    const int driveTarget = ejder::target::band (band, ejder::BandTarget::Drive);

    // The engine's live value only while something modulates the drive: an engine that is not
    // being run (transport stopped in some hosts) would otherwise freeze the picture.
    float drive = ctx.value (idx::band (band, BandField::drive)) * 0.01f;
    for (const auto& slot : ctx.slots())
        if (slot.target == driveTarget && slot.source != ejder::ModSource::None)
        {
            drive = ctx.processor.getModulatedValue (driveTarget);
            break;
        }

    drive = std::round (juce::jlimit (0.0f, 1.0f, drive) * 200.0f) / 200.0f;
    const float inputDb = ctx.processor.getBandMeters (band).inputDb;
    const float input = std::round (juce::jlimit (0.0f, 1.0f, juce::Decibels::decibelsToGain (inputDb, -90.0f)) * 128.0f) / 128.0f;

    const bool curveChanged = style != shownStyle || ! juce::exactlyEqual (drive, shownDrive);

    if (curveChanged || ! juce::exactlyEqual (input, shownInput))
    {
        shownStyle = style;
        shownDrive = drive;
        shownInput = input;

        if (curveChanged)
            rebuild();

        ctx.repaint (*this);
    }
}

void CurveView::rebuild()
{
    curve.clear();
    const auto r = getLocalBounds().toFloat().reduced (5.0f);

    if (r.isEmpty() || shownStyle < 0)
        return;

    const int points = 64;
    for (int i = 0; i <= points; ++i)
    {
        const float x = -1.0f + 2.0f * (float) i / (float) points;
        const float y = curveValue (shownStyle, shownDrive, x);
        const juce::Point<float> p (r.getCentreX() + x * r.getWidth() * 0.5f, r.getCentreY() - y * r.getHeight() * 0.5f);

        if (i == 0)
            curve.startNewSubPath (p);
        else
            curve.lineTo (p);
    }
}

void CurveView::resized()
{
    rebuild();
}

void CurveView::paint (juce::Graphics& g)
{
    const auto b = getLocalBounds().toFloat();
    const auto r = b.reduced (5.0f);
    const auto c = bandColour (band);

    if (dimmed)
        g.beginTransparencyLayer (0.38f);

    panel (g, b, 4.0f, wellColour, isHovered() ? colour::hairlineBright : colour::hairline);

    g.setColour (colour::hairline.withAlpha (0.8f));
    hline (g, juce::roundToInt (r.getX()), juce::roundToInt (r.getRight()), juce::roundToInt (r.getCentreY()));
    vline (g, juce::roundToInt (r.getCentreX()), juce::roundToInt (r.getY()), juce::roundToInt (r.getBottom()));
    g.setColour (colour::hairline.withAlpha (0.55f));
    g.drawLine ({ r.getBottomLeft(), r.getTopRight() }, 1.0f); // unity: what a clean band does

    g.setColour (c.withAlpha (0.22f));
    g.strokePath (curve, juce::PathStrokeType (4.0f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
    g.setColour (c);
    g.strokePath (curve, juce::PathStrokeType (1.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

    if (shownInput > 0.004f && shownStyle >= 0)
    {
        const float y = curveValue (shownStyle, shownDrive, shownInput);
        const juce::Point<float> p (r.getCentreX() + shownInput * r.getWidth() * 0.5f, r.getCentreY() - y * r.getHeight() * 0.5f);
        g.setColour (c.withAlpha (0.35f));
        g.fillEllipse (juce::Rectangle<float> (9.0f, 9.0f).withCentre (p));
        g.setColour (colour::text);
        g.fillEllipse (juce::Rectangle<float> (4.0f, 4.0f).withCentre (p));
    }

    if (dimmed)
        g.endTransparencyLayer();
}

//======================================================================================
StyleSelector::StyleSelector (Context& c, int bandIndex) : Widget (c), band (bandIndex)
{
    ctx.add (*this);
    tick (0.0);
}

StyleSelector::~StyleSelector()
{
    ctx.remove (*this);
}

void StyleSelector::tick (double)
{
    if (const int s = ctx.bank.getIndex (idx::band (band, BandField::style)); std::exchange (shownStyle, s) != s)
    {
        const auto& info = ejder::kStyleInfo[s];
        setTip (juce::String (info.name) + ". " + info.blurb + " Click to choose another style.");
        ctx.repaint (*this);
    }
}

void StyleSelector::paint (juce::Graphics& g)
{
    // Two lines: number badge + style name + caret, then the category under the name (the
    // strip puts its solo / mute / bypass buttons at the right of that second line).
    auto b = getLocalBounds().toFloat();
    const auto& info = ejder::kStyleInfo[juce::jmax (0, shownStyle)];
    const bool hover = isHovered();
    auto top = b.removeFromTop (22.0f);

    if (dimmed)
        g.beginTransparencyLayer (0.45f);

    const auto badge = top.removeFromLeft (20.0f).withSizeKeepingCentre (20.0f, 20.0f);
    g.setColour (bandColour (band));
    g.fillRoundedRectangle (badge, 4.0f);
    text (g, juce::String (band + 1), badge, font (12.0f, Weight::demi), juce::Colour (0xff14100e));

    top.removeFromLeft (7.0f);
    const auto nameFont = font (13.0f, Weight::demi);
    const float nameW = juce::jmin (textWidth (nameFont, info.name) + 1.0f, top.getWidth() - 14.0f);
    text (g, info.name, top.withWidth (nameW), nameFont, hover ? colour::text : colour::text.withAlpha (0.92f), juce::Justification::centredLeft);
    drawIcon (g, Icon::caret, juce::Rectangle<float> (9.0f, 9.0f).withCentre ({ top.getX() + nameW + 9.0f, top.getCentreY() + 1.0f }),
              hover ? colour::text : colour::textDim);

    text (g, juce::String (info.category).toUpperCase(), b.withTrimmedLeft (27.0f).withTrimmedTop (2.0f).withHeight (14.0f), labelFont (9.0f),
          colour::textDim, juce::Justification::centredLeft);

    if (dimmed)
        g.endTransparencyLayer();
}

void StyleSelector::mouseDown (const juce::MouseEvent&)
{
    ctx.suppressTip();
    ctx.selectBand (band);
    pressed = true;
}

void StyleSelector::mouseUp (const juce::MouseEvent& e)
{
    if (std::exchange (pressed, false) && getLocalBounds().contains (e.getPosition()))
        ctx.showStyleMenu (band, *this, getLocalBounds().withHeight (22));
}

//======================================================================================
BandStrip::BandStrip (Context& c, int b)
    : ctx (c), band (b),
      style (c, b),
      solo (c, idx::band (b, BandField::solo), "S", Icon::none, "Solo Band"),
      mute (c, idx::band (b, BandField::mute), "M", Icon::none, "Mute Band"),
      power (c, idx::band (b, BandField::enabled), {}, Icon::power, "Bypass Band"),
      drive (c, idx::band (b, BandField::drive), "DRIVE", Knob::Kind::heat),
      curve (c, b),
      inputMeter (c, Meter::Kind::level, true), outputMeter (c, Meter::Kind::level, true), reductionMeter (c, Meter::Kind::reduction, false),
      mix (c, idx::band (b, BandField::mix), "MIX"),
      level (c, idx::band (b, BandField::level), "LEVEL", Knob::Kind::bipolar),
      feedback (c, idx::band (b, BandField::feedback), "FDBK"),
      feedbackFreq (c, idx::band (b, BandField::feedbackFreq), "FREQ"),
      bass (c, idx::band (b, BandField::toneBass), "BASS", Knob::Kind::bipolar),
      mid (c, idx::band (b, BandField::toneMid), "MID", Knob::Kind::bipolar),
      treble (c, idx::band (b, BandField::toneTreble), "TREB", Knob::Kind::bipolar),
      presence (c, idx::band (b, BandField::tonePresence), "PRES", Knob::Kind::bipolar),
      pan (c, idx::band (b, BandField::pan), "PAN", Knob::Kind::bipolar),
      width (c, idx::band (b, BandField::width), "WIDTH"),
      dynamics (c, idx::band (b, BandField::dynamics), "DYNAMICS", "GATE", "COMP")
{
    const auto tint = bandColour (band);
    const juce::String hint = " Drag (Shift = fine), double-click to reset, click the value to type, right-click to modulate.";

    drive.setMaxDial (96.0f);
    drive.heatSource = [this] { return ctx.processor.getBandMeters (band).heat; };
    drive.setTip ("Drive: how hard this band hits the distortion. The arc glows with the heat of the stage." + hint);
    mix.setTip ("Mix: dry / wet balance of this band.");
    level.setTip ("Level: output level of this band.");
    feedback.setTip ("Feedback: amount of the resonant path that feeds the distorted signal back into the stage.");
    feedbackFreq.setTip ("Feedback frequency: where the feedback path resonates.");
    bass.setTip ("Bass: low shelf of the tone stack after the distortion.");
    mid.setTip ("Mid: mid band of the tone stack after the distortion.");
    treble.setTip ("Treble: high shelf of the tone stack after the distortion.");
    presence.setTip ("Presence: upper-mid lift or cut after the distortion.");
    pan.setTip ("Pan: stereo position of this band.");
    width.setTip ("Width: stereo width of this band. 0 % is mono, 100 % unchanged.");
    dynamics.setTip ("Dynamics: left of centre gates and expands, right of centre compresses. The thin bar underneath shows the gain change.");
    solo.setTip ("Solo this band.");
    mute.setTip ("Mute this band.");
    power.setTip ("Bypass this band: it passes through unprocessed.");

    solo.setOnColour (colour::heatHigh);
    mute.setOnColour (colour::heatLow.brighter (0.2f));
    power.setOnColour (tint);

    inputMeter.read = [this] { return ctx.processor.getBandMeters (band).inputDb; };
    outputMeter.read = [this] { return ctx.processor.getBandMeters (band).outputDb; };
    reductionMeter.read = [this] { return ctx.processor.getBandMeters (band).dynamicsGainDb; };
    inputMeter.setColour (colour::textFaint.brighter (0.3f));
    outputMeter.setColour (tint);
    reductionMeter.setColour (colour::heatHigh);

    for (auto* k : { &mix, &level, &feedback, &feedbackFreq, &bass, &mid, &treble, &presence, &pan, &width })
    {
        k->setAccent (tint);
        addAndMakeVisible (*k);
    }

    dynamics.setAccent (tint);

    for (auto* child : std::initializer_list<juce::Component*> { &style, &solo, &mute, &power, &drive, &curve, &inputMeter, &outputMeter, &dynamics, &reductionMeter })
        addAndMakeVisible (*child);

    ctx.add (*this);
    tick (0.0);
}

BandStrip::~BandStrip()
{
    ctx.remove (*this);
}

void BandStrip::tick (double)
{
    const bool selected = ctx.selectedBand() == band;
    const bool enabled = ctx.flag (idx::band (band, BandField::enabled));

    if (selected == shownSelected && enabled == shownEnabled)
        return;

    shownSelected = selected;
    shownEnabled = enabled;

    for (auto* w : std::initializer_list<Widget*> { &style, &drive, &curve, &mix, &level, &feedback, &feedbackFreq, &bass, &mid, &treble, &presence, &pan, &width, &dynamics })
        w->setDimmed (! enabled);

    ctx.repaint (*this);
}

void BandStrip::mouseDown (const juce::MouseEvent&)
{
    ctx.selectBand (band);
}

void BandStrip::paint (juce::Graphics& g)
{
    const auto b = getLocalBounds().toFloat();
    const auto tint = bandColour (band);
    panel (g, b, 6.0f, colour::surface, shownSelected ? tint.withAlpha (0.55f) : colour::hairline);

    g.setColour (tint.withAlpha (shownEnabled ? (shownSelected ? 1.0f : 0.65f) : 0.25f));
    g.fillRect (b.getX() + 7.0f, b.getY() + 1.0f, b.getWidth() - 14.0f, 2.0f);

    g.setColour (colour::hairline);
    for (const int x : dividers)
        vline (g, x, 14, getHeight() - 12);
}

void BandStrip::resized()
{
    auto inner = getLocalBounds().reduced (8);
    inner.removeFromTop (2); // the identity bar
    dividers.clear();

    const bool wide = inner.getWidth() >= 420;
    // Wide cards: the knob grid reads as groups up to about 150 px per column; whatever a very wide
    // card has beyond that goes to the drive block, which grows into the centre-piece of the card.
    const int widestGrid = 6 * 150 + 17;
    auto left = wide ? inner.removeFromLeft (juce::jlimit (230, 560, juce::jmax (inner.getWidth() * 38 / 100, inner.getWidth() - widestGrid))) : inner;
    drive.setMaxDial (wide && left.getWidth() >= 380 ? 120.0f : 96.0f);

    auto head = left.removeFromTop (42);
    style.setBounds (head);
    auto buttons = head.removeFromBottom (18).removeFromRight (3 * 20);
    solo.setBounds (buttons.removeFromLeft (20).reduced (1, 0));
    mute.setBounds (buttons.removeFromLeft (20).reduced (1, 0));
    power.setBounds (buttons.reduced (1, 0));
    left.removeFromTop (6);

    const auto placeDrive = [this] (juce::Rectangle<int> r)
    {
        // Knob, curve and meters are one group: where the space is wider than the curve can use
        // (its box is at most 8:5), the group sits in the middle instead of drifting apart.
        const int driveWidth = juce::jlimit (52, 132, (r.getWidth() - 16) * 46 / 100);
        const int room = r.getWidth() - driveWidth - 6 - 6 - 10;
        const int curveWidth = juce::jmin (room, r.getHeight() * 8 / 5), curveHeight = juce::jmin (r.getHeight(), room * 5 / 4);
        r = r.withSizeKeepingCentre (driveWidth + 6 + curveWidth + 6 + 10, r.getHeight());

        auto meters = r.removeFromRight (10);
        inputMeter.setBounds (meters.removeFromLeft (4));
        outputMeter.setBounds (meters.removeFromRight (4));
        r.removeFromRight (6);
        drive.setBounds (r.removeFromLeft (driveWidth));
        r.removeFromLeft (6);
        curve.setBounds (r.withSizeKeepingCentre (curveWidth, curveHeight));
    };

    // The ten small knobs and the dynamics bar (two cells wide) on a grid, row by row.
    const auto placeGrid = [this] (juce::Rectangle<int> area, int columns, std::array<Knob*, 10> order, int maxCellHeight, float maxDial)
    {
        const int numRows = 12 / columns;
        const int cellH = juce::jmin (maxCellHeight, area.getHeight() / numRows);
        area = area.withSizeKeepingCentre (area.getWidth(), cellH * numRows);
        const auto cell = [&] (int i, int span)
        {
            const int col = i % columns, row = i / columns;
            const int x1 = area.getX() + area.getWidth() * col / columns, x2 = area.getX() + area.getWidth() * (col + span) / columns;
            return juce::Rectangle<int> (x1, area.getY() + row * cellH, x2 - x1, cellH);
        };

        for (int i = 0; i < 10; ++i)
        {
            order[(size_t) i]->setMaxDial (maxDial);
            order[(size_t) i]->setBounds (cell (i, 1).reduced (1, 0));
        }

        const auto dyn = cell (10, 2).reduced (3, 0);
        const auto block = dyn.withSizeKeepingCentre (dyn.getWidth(), juce::jmin (dyn.getHeight(), 36));
        dynamics.setBounds (block.withTrimmedBottom (6));
        reductionMeter.setBounds (block.getX() + 3, block.getBottom() - 5, block.getWidth() - 6, 3);
    };

    if (! wide)
    {
        const int gap = 6;
        // The drive block is served first (96 px keeps the drive knob the biggest thing on the
        // card); the three rows share what is left, between "dial + label" and "dial + label + value".
        const int rowH = juce::jlimit (38, 58, (left.getHeight() - gap - 96) / 3);
        placeGrid (left.removeFromBottom (3 * rowH), 4, { &mix, &level, &feedback, &feedbackFreq, &bass, &mid, &treble, &presence, &pan, &width }, rowH, 44.0f);
        left.removeFromBottom (gap);
        placeDrive (left.withSizeKeepingCentre (left.getWidth(), juce::jmin (left.getHeight(), 132)));
        return;
    }

    placeDrive (left.withSizeKeepingCentre (left.getWidth(), juce::jmin (left.getHeight(), left.getWidth() >= 380 ? 220 : 200)));
    inner.removeFromLeft (8);
    dividers.push_back (inner.getX());
    inner.removeFromLeft (9);

    if (inner.getWidth() >= 464) // three groups of 2 x 2: level + feedback, tone, stereo + dynamics
    {
        placeGrid (inner, 6, { &mix, &level, &bass, &mid, &pan, &width, &feedback, &feedbackFreq, &treble, &presence }, 124, 52.0f);
        dividers.push_back (inner.getX() + inner.getWidth() / 3);
        dividers.push_back (inner.getX() + inner.getWidth() * 2 / 3);
    }
    else
    {
        placeGrid (inner, 4, { &mix, &level, &feedback, &feedbackFreq, &bass, &mid, &treble, &presence, &pan, &width }, 84, 44.0f);
    }
}

//======================================================================================
MasterColumn::MasterColumn (Context& c)
    : Widget (c),
      inLeft (c, Meter::Kind::level, true), inRight (c, Meter::Kind::level, true),
      outLeft (c, Meter::Kind::level, true), outRight (c, Meter::Kind::level, true),
      input (c, idx::inputGain, "INPUT", Knob::Kind::bipolar),
      output (c, idx::outputGain, "OUTPUT", Knob::Kind::bipolar),
      mix (c, idx::mix, "MIX")
{
    setTip ("Input and output level with peak hold. Click the meters to reset the peak readings.");
    input.setTip ("Input gain: drives all bands harder or softer. The dry signal is not affected.");
    output.setTip ("Output gain after the bands have been summed.");
    mix.setTip ("Global mix between the dry input and the processed signal.");

    auto& proc = ctx.processor;
    inLeft.read = [&proc] { return proc.getInputLevelDb (0); };
    inRight.read = [&proc] { return proc.getInputLevelDb (1); };
    outLeft.read = [&proc] { return proc.getOutputLevelDb (0); };
    outRight.read = [&proc] { return proc.getOutputLevelDb (1); };
    inLeft.readHold = [&proc] { return proc.getInputPeakHoldDb (0); };
    inRight.readHold = [&proc] { return proc.getInputPeakHoldDb (1); };
    outLeft.readHold = [&proc] { return proc.getOutputPeakHoldDb (0); };
    outRight.readHold = [&proc] { return proc.getOutputPeakHoldDb (1); };

    for (auto* m : { &inLeft, &inRight })
        m->setColour (colour::textDim);
    for (auto* m : { &outLeft, &outRight })
        m->setColour (colour::accent);

    for (auto* child : std::initializer_list<juce::Component*> { &inLeft, &inRight, &outLeft, &outRight, &input, &output, &mix })
        addAndMakeVisible (*child);

    ctx.add (*this);
}

MasterColumn::~MasterColumn()
{
    ctx.remove (*this);
}

void MasterColumn::tick (double)
{
    auto& proc = ctx.processor;
    const auto tenth = [] (float dB) { return std::round (dB * 10.0f) * 0.1f; };
    const float in = tenth (juce::jmax (proc.getInputPeakHoldDb (0), proc.getInputPeakHoldDb (1)));
    const float out = tenth (juce::jmax (proc.getOutputPeakHoldDb (0), proc.getOutputPeakHoldDb (1)));

    if (! juce::exactlyEqual (in, shownInPeak) || ! juce::exactlyEqual (out, shownOutPeak))
    {
        shownInPeak = in;
        shownOutPeak = out;
        ctx.repaint (*this);
    }
}

void MasterColumn::mouseDown (const juce::MouseEvent& e)
{
    ctx.suppressTip();

    if (meterArea.contains (e.getPosition()))
        ctx.processor.resetPeakHolds();
}

void MasterColumn::resized()
{
    auto inner = getLocalBounds().reduced (8);
    const int knobH = juce::jlimit (60, 84, inner.getHeight() / 7);

    for (auto* k : { &mix, &output, &input })
    {
        k->setBounds (inner.removeFromBottom (knobH));
        inner.removeFromBottom (4);
    }

    inner.removeFromBottom (4);
    meterArea = inner;

    // Two stereo pairs with the dB scale between them; labels above, peak read-outs below.
    auto bars = inner.withTrimmedTop (16).withTrimmedBottom (18).withSizeKeepingCentre (52, inner.getHeight() - 34);
    inPair = bars.removeFromLeft (14);
    outPair = bars.removeFromRight (14);
    inLeft.setBounds (inPair.withWidth (6));
    inRight.setBounds (inPair.withTrimmedLeft (8));
    outLeft.setBounds (outPair.withWidth (6));
    outRight.setBounds (outPair.withTrimmedLeft (8));
}

void MasterColumn::paint (juce::Graphics& g)
{
    panel (g, getLocalBounds().toFloat(), 6.0f, colour::surface, colour::hairline);

    const auto in = inPair.toFloat(), out = outPair.toFloat();
    text (g, "IN", in.withY ((float) meterArea.getY()).withHeight (12.0f).expanded (8.0f, 0.0f), labelFont (9.0f), colour::textDim);
    text (g, "OUT", out.withY ((float) meterArea.getY()).withHeight (12.0f).expanded (8.0f, 0.0f), labelFont (9.0f), colour::textDim);

    for (const float dB : { 0.0f, -12.0f, -24.0f, -36.0f, -48.0f })
    {
        const float y = in.getBottom() - in.getHeight() * (dB - Meter::minDb) / (Meter::maxDb - Meter::minDb);
        text (g, juce::String ((int) -dB), { in.getRight(), y - 6.0f, out.getX() - in.getRight(), 12.0f }, font (8.5f, Weight::medium), colour::textFaint.brighter (0.15f));
    }

    const auto readout = [&] (juce::Rectangle<float> pair, float peak)
    {
        text (g, peakText (peak), pair.withY ((float) meterArea.getBottom() - 14.0f).withHeight (14.0f).expanded (10.0f, 0.0f), valueFont (10.0f),
              peak > 0.0f ? colour::heatLow.brighter (0.3f) : colour::text.withAlpha (0.86f));
    };
    readout (in, shownInPeak);
    readout (out, shownOutPeak);

    g.setColour (colour::hairline);
    hline (g, 8, getWidth() - 8, meterArea.getBottom() + 3);
}
} // namespace ui
