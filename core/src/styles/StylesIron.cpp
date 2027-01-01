// Iron styles: Console, Transformer, Op-Amp.

#include "ejder/Styles.h"

namespace ejder::styles
{

namespace
{
//======================================================================================
// Console: a line amplifier that is almost linear.
//
// The curve is the cubic u - u^3 / (3 K^2) up to |u| = K and flat beyond. Below K it produces
// third harmonic and nothing else: HD3 = (A/K)^2 / 12 / (1 - (A/K)^2 / 4) for a sine of amplitude A,
// which is 0.2 % at a sixth of K, 1 % at a third and still only 4 % at two thirds. A -12 dBFS tone
// stays in that region for the first half of the knob; the second half runs it into the ceiling.
//======================================================================================
constexpr DriveGain kConsoleDrive { 0.0f, 25.0f };
constexpr float kConsoleKnee = 1.5f; // K: where the cubic reaches its ceiling of 2 K / 3 = 1

float consoleCurve (float u) noexcept
{
    const float v = std::min (std::max (u * (1.0f / kConsoleKnee), -1.0f), 1.0f);
    return kConsoleKnee * (v - v * v * v * (1.0f / 3.0f));
}

void consoleBlock (const float* in, float* out, int numSamples) noexcept
{
    for (int i = 0; i < numSamples; ++i)
        out[i] = consoleCurve (in[i]);
}

//======================================================================================
// Transformer: what saturates in an iron core is the flux, the time integral of the voltage, so
// for the same level a low note drives the core far harder than a high one.
//
//   flux   = F (drive * x)       F (s) = (1 + s/w2) / (1 + s/w1): unity below f1 = 40 Hz, falling
//                                6 dB/oct up to f2 = 3 kHz (a leaky integrator)
//   flux'  = core curve (flux)
//   y      = F^-1 (flux')        the exact inverse (a leaky differentiator)
//
// The small-signal response is exactly flat. A 100 Hz tone reaches the core 8.6 dB below a 40 Hz
// one, a 1 kHz tone 28 dB below: the low end distorts first and the highs stay clean. When the
// lows do saturate the core, everything riding on them is ducked for that moment, as it is in a
// real transformer whose inductance collapses. The electronics around the iron clip much later
// and softly (kElectronicsCeiling).
//======================================================================================
constexpr DriveGain kTransformerDrive { 0.0f, 28.0f };
constexpr double kFluxCornerHz = 40.0;
constexpr double kFluxFlatHz = 3000.0;
constexpr float kElectronicsCeiling = 24.0f;

/** The core's magnetisation curve: the mean of the soft and the firm algebraic sigmoid,
    w / sqrt (1 + w^2) and w / (1 + w^4)^(1/4). It starts as w - w^3 / 4 (third harmonic, like tanh)
    and saturates a little more firmly than tanh does. */
template <typename Float>
Float coreCurve (Float w) noexcept
{
    const Float w2 = w * w;
    const Float soft = std::sqrt (Float (1) + w2);
    const Float firm = std::sqrt (std::sqrt (Float (1) + w2 * w2));
    return Float (0.5) * (w / soft + w / firm);
}

float electronics (float y) noexcept
{
    return kElectronicsCeiling * softSigmoid (y * (1.0f / kElectronicsCeiling));
}

class TransformerKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        toFlux = firstOrderShelf (rates.processing, kFluxFlatHz, kFluxCornerHz);
        fromFlux = inverseOf (toFlux);
    }

    void reset() noexcept override
    {
        for (auto& c : channels)
            c = {};
    }

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const gain = chunk.control[0];
        float* const driven = chunk.scratch[0];
        float* const fluxIn = chunk.scratch[1];
        float* const fluxOut = chunk.scratch[2];
        kTransformerDrive.fill (chunk, gain);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], driven, n);
            float* const out = chunk.io[ch];

            // Flux filter, core and inverse filter in one double-precision pass. The inverse filter
            // lifts the top by up to 37 dB; in single precision the rounding noise of a flux that is
            // dominated by the lows would come back that much louder among the highs.
            Channel state = channels[ch];
            const double fb0 = toFlux.b0, fb1 = toFlux.b1, fa1 = toFlux.a1;
            const double ib0 = fromFlux.b0, ib1 = fromFlux.b1, ia1 = fromFlux.a1;
            for (int i = 0; i < n; ++i)
            {
                const double x = (double) driven[i];
                const double flux = fb0 * x + fb1 * state.input - fa1 * state.flux;
                state.input = x;
                state.flux = flux;

                const double shaped = coreCurve (flux);
                const double y = ib0 * shaped + ib1 * state.shaped - ia1 * state.output;
                state.shaped = shaped;
                state.output = y;

                fluxIn[i] = (float) flux;
                fluxOut[i] = (float) shaped;
                out[i] = electronics ((float) y);
            }
            channels[ch] = { tidy (state.input), tidy (state.flux), tidy (state.shaped), tidy (state.output) };
            chunk.meter (fluxIn, fluxOut);
        }
    }

private:
    struct Channel
    {
        double input = 0.0, flux = 0.0, shaped = 0.0, output = 0.0; // the two first-order filters' memories
    };

    BiquadCoeffs toFlux, fromFlux;
    Channel channels[kMaxChannels];
};

//======================================================================================
// Op-Amp: with its feedback loop closed an op-amp is linear to within its open-loop gain, then the
// output simply runs out of supply. So: exactly clean up to just below the rails, a small knee,
// flat rails that are not quite symmetric (the output stage swings closer to one supply than the
// other, which adds even harmonics once it clips), and behind that a slew-rate limit. The limit is
// too fast to touch a signal that stays inside the rails (a rail-to-rail sine is intact up to
// 4 kHz, quieter ones far beyond), but the edges of a slammed, clipped wave ask for many times
// that rate and are cut down to straight ramps. The edge stays hard, yet the highest harmonics of
// an ideal clipper are missing, and the more so the higher the note.
//
// Along the knob: the gain starts at +10 dB and the knee is wide at the bottom (KneeLaw), so a
// -12 dBFS tone begins to round off below a tenth of the travel and meets the rails at a third.
// The gain then rises slowly at first: a slammed 1 kHz tone ends as a trapezoid whose distortion
// cannot grow any further (36 %), and that state belongs to the top of the knob, not to its
// last third (as first voiced: 29 % from 0.66 on, with a limit of 2.5 kHz).
//======================================================================================
constexpr DriveGain kOpAmpDrive { 10.0f, 30.0f, -6.0f };
constexpr float kOpAmpRailHigh = 1.0f, kOpAmpRailLow = -0.9f;
constexpr KneeLaw kOpAmpKnee { 0.35f, 0.05f, 0.6f };
constexpr double kOpAmpSlewPerSecond = kTwoPi * 4000.0; // rails per second: the steepest slope of a rail-to-rail sine at 4 kHz
float opAmpClip (float u, float knee) noexcept
{
    return kneeClip (u, kOpAmpRailLow, kOpAmpRailHigh, knee);
}

class OpAmpKernel final : public Kernel
{
public:
    void prepare (const Rates& rates, const BandRange&) noexcept override
    {
        maxStep = (float) (kOpAmpSlewPerSecond / rates.processing);
        dc = dcBlocker (rates.processing);
    }

    void reset() noexcept override
    {
        for (auto& c : channels)
            c = {};
    }

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const gain = chunk.control[0];
        float* const driven = chunk.scratch[0];
        float* const shaped = chunk.scratch[1];
        float* const knee = chunk.control[1];
        kOpAmpDrive.fill (chunk, gain);
        kOpAmpKnee.fill (chunk, knee);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            auto& state = channels[ch];
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], driven, n);

            for (int i = 0; i < n; ++i)
                shaped[i] = opAmpClip (driven[i], knee[i]);

            float y = state.output;
            for (int i = 0; i < n; ++i)
            {
                y += std::min (std::max (shaped[i] - y, -maxStep), maxStep);
                shaped[i] = y;
            }
            state.output = std::abs (y) > 1.0e-15f ? y : 0.0f;

            chunk.meter (driven, shaped);
            runFilter (dc, state.dc, shaped, chunk.io[ch], n);
        }
    }

private:
    struct Channel
    {
        float output = 0.0f;
        FilterMemory dc;
    };

    float maxStep = 1.0f;
    BiquadCoeffs dc;
    Channel channels[kMaxChannels];
};
} // namespace

//======================================================================================
std::unique_ptr<Kernel> makeIronKernel (Style style)
{
    switch (style)
    {
        case Style::Console:     return makeMemorylessKernel (kConsoleDrive, consoleBlock);
        case Style::Transformer: return std::make_unique<TransformerKernel>();
        default:                 return std::make_unique<OpAmpKernel>();
    }
}

float transferIron (Style style, float drive, float x) noexcept
{
    switch (style)
    {
        case Style::Console:     return consoleCurve (kConsoleDrive.at (drive) * x);
        case Style::Transformer: return electronics (coreCurve (kTransformerDrive.at (drive) * x)); // as the core treats the lowest notes
        default:                 return opAmpClip (kOpAmpDrive.at (drive) * x, kOpAmpKnee.at (drive));
    }
}

} // namespace ejder::styles
