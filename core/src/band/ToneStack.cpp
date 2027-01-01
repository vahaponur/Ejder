#include "ejder/ToneStack.h"

#include <Accelerate/Accelerate.h>

namespace ejder
{

namespace
{
constexpr double kRampSeconds = 0.02;

// Frequency mapping (see ToneStack.h): how far above the band's upper edge the controls reach,
// and the smallest span the four filters are spread over.
constexpr double kHarmonicReach = 3.0;
constexpr double kMinSpanRatio = 8.0;

// A section that has returned to 0 dB still carries the tail of its last transient in its two
// state variables. It leaves the path when that tail is below this level (-120 dBFS), which is
// well above the rounding noise that keeps circulating in the recursion and far below anything
// audible, so dropping it is neither a click nor a block-size dependent event.
constexpr double kStateFlushLevel = 1.0e-6;
constexpr double kSilence = 1.0e-30;

/** Clamp that also maps NaN to the lower bound. */
double clampFinite (double v, double lo, double hi) noexcept
{
    return v >= lo ? (v <= hi ? v : hi) : lo;
}

double sanitiseGain (double db) noexcept
{
    return std::isfinite (db) ? clampTo (db, -ToneStack::kMaxGainDb, ToneStack::kMaxGainDb) : 0.0;
}

/** Analog prototype (n2 p^2 + n1 p + n0) / (d2 p^2 + d1 p + d0) in the normalised variable
    p = s / w0. Only boosts are designed; a cut is the inverse of the boost. */
struct Prototype
{
    double n2, n1, n0, d2, d1, d0;

    double magnitudeSquared (double x) const noexcept // x = w / w0
    {
        const double x2 = x * x;
        const double nr = n0 - n2 * x2, ni = n1 * x, dr = d0 - d2 * x2, di = d1 * x;
        return (nr * nr + ni * ni) / (dr * dr + di * di);
    }
};

Prototype prototypeFor (ToneStack::Filter which, double boostDb) noexcept
{
    const double a = std::pow (10.0, boostDb / 40.0);
    if (which == ToneStack::Mid || which == ToneStack::Treble)
        return { 1.0, a / ToneStack::kBellQ, 1.0, 1.0, 1.0 / (a * ToneStack::kBellQ), 1.0 };

    const double k = std::sqrt (a) / ToneStack::kShelfQ;
    if (which == ToneStack::Bass)
        return { a, a * k, a * a, a, k, 1.0 };
    return { a * a, a * k, a, 1.0, k, a };
}

// The pole mapping below assumes a complex pole pair, which holds for every gain as long as the
// Q values stay above 0.5 (bell: A Q > 0.5 with A >= 1; shelves: 1 / Q^2 < 4).
static_assert (ToneStack::kBellQ > 0.5 && ToneStack::kShelfQ > 0.5);

template <int NumChannels>
void runBiquad (BiquadCoeffs& coeffs, const BiquadCoeffs* perSample, double* const* data, int numSamples,
                double (*state)[2]) noexcept
{
    BiquadCoeffs c = coeffs;
    double z1[NumChannels], z2[NumChannels];
    for (int ch = 0; ch < NumChannels; ++ch)
    {
        z1[ch] = state[ch][0];
        z2[ch] = state[ch][1];
    }

    // Transposed direct form II. Both channels advance in the same iteration: their recursions
    // are independent, so the processor overlaps them and the pair costs little more than one.
    if (perSample == nullptr)
    {
        for (int i = 0; i < numSamples; ++i)
            for (int ch = 0; ch < NumChannels; ++ch)
            {
                const double x = data[ch][i];
                const double y = c.b0 * x + z1[ch];
                z1[ch] = c.b1 * x - c.a1 * y + z2[ch];
                z2[ch] = c.b2 * x - c.a2 * y;
                data[ch][i] = y;
            }
    }
    else
    {
        const BiquadCoeffs d = *perSample;
        for (int i = 0; i < numSamples; ++i)
        {
            c.b0 += d.b0;
            c.b1 += d.b1;
            c.b2 += d.b2;
            c.a1 += d.a1;
            c.a2 += d.a2;
            for (int ch = 0; ch < NumChannels; ++ch)
            {
                const double x = data[ch][i];
                const double y = c.b0 * x + z1[ch];
                z1[ch] = c.b1 * x - c.a1 * y + z2[ch];
                z2[ch] = c.b2 * x - c.a2 * y;
                data[ch][i] = y;
            }
        }
        coeffs = c;
    }

    for (int ch = 0; ch < NumChannels; ++ch)
    {
        // A non-finite sample must not stay in the recursion for ever.
        const bool ok = std::isfinite (z1[ch]) && std::isfinite (z2[ch]);
        state[ch][0] = ok ? z1[ch] : 0.0;
        state[ch][1] = ok ? z2[ch] : 0.0;
    }
}
} // namespace

//======================================================================================
ToneStack::Frequencies ToneStack::frequenciesFor (double sampleRate, double lowHz, double highHz) noexcept
{
    const double top = std::min (20000.0, 0.45 * sampleRate);
    const double lo = clampFinite (lowHz, 20.0, top);
    const double hi = clampFinite (highHz, lo, top);

    double spanHigh = std::min (kHarmonicReach * hi, 0.5 * top);
    const double spanLow = std::max (20.0, std::min (lo, spanHigh / kMinSpanRatio));
    spanHigh = std::max (spanHigh, std::min (0.5 * top, kMinSpanRatio * spanLow));

    const double logLow = std::log (spanLow), logSpan = std::log (spanHigh / spanLow);
    return { std::exp (logLow + 0.25 * logSpan), std::exp (logLow + 0.5 * logSpan),
             std::exp (logLow + 0.75 * logSpan), spanHigh };
}

BiquadCoeffs ToneStack::designFilter (Filter which, double sampleRate, double freqHz, double gainDb) noexcept
{
    gainDb = sanitiseGain (gainDb);
    if (gainDb == 0.0)
        return {};

    // The numerator is anchored at 0 Hz, at the filter's own frequency and at highHz (see below).
    // The filter has to stay clearly below that upper anchor for the fit to exist, which the
    // frequency mapping guarantees (it never asks for more than about 10 kHz).
    const double highHz = std::min (18000.0, 0.41 * sampleRate);
    const double w0 = kTwoPi * clampFinite (freqHz, 1.0, 0.56 * highHz) / sampleRate; // rad / sample
    const Prototype p = prototypeFor (which, std::abs (gainDb));

    // Poles: z = exp (s T), which keeps their frequency and damping at any sample rate.
    const double sigma = 0.5 * p.d1 / p.d2 * w0;
    const double theta = 0.5 * std::sqrt (4.0 * p.d0 * p.d2 - p.d1 * p.d1) / p.d2 * w0;
    const double r = std::exp (-sigma);
    const double a1 = -2.0 * r * std::cos (theta), a2 = r * r;

    // |A (e^jw)|^2 of the denominator, from the distances to the two poles. Written with
    // 1 - r = -expm1 (-sigma) and half-angle sines so that nothing cancels when the filter sits
    // five decades below the sample rate.
    const double oneMinusR = -std::expm1 (-sigma);
    auto denominatorPower = [&] (double w) noexcept
    {
        const double s1 = std::sin (0.5 * (w - theta)), s2 = std::sin (0.5 * (w + theta));
        return (oneMinusR * oneMinusR + 4.0 * r * s1 * s1) * (oneMinusR * oneMinusR + 4.0 * r * s2 * s2);
    };

    // Numerator: with phi1 = sin^2 (w/2), phi0 = 1 - phi1, phi2 = 4 phi0 phi1 the power response
    // of b0 + b1 z^-1 + b2 z^-2 is  B0 phi0 + B1 phi1 + B2 phi2,  where
    //     B0 = (b0 + b1 + b2)^2,   B1 = (b0 - b1 + b2)^2,   B2 = -4 b0 b2.
    // Three magnitude conditions are therefore linear in B0, B1, B2: at 0 Hz (which is B0
    // itself), at the centre / corner w0, and at an upper frequency wHigh. The obvious choice
    // for the third point is Nyquist, but nobody listens there: anchoring the curve at 18 kHz
    // instead puts the accuracy where it is heard (at 96 kHz the worst error up to 20 kHz drops
    // from 0.26 dB to below 0.01 dB, at 44.1 kHz from 0.5 dB to 0.2 dB).
    const double wHigh = kTwoPi * highHz / sampleRate;
    auto basis = [] (double w, double& phi0, double& phi1, double& phi2) noexcept
    {
        phi1 = std::sin (0.5 * w) * std::sin (0.5 * w);
        phi0 = 1.0 - phi1;
        phi2 = 4.0 * phi0 * phi1;
    };
    double m0, m1, m2, h0, h1, h2;
    basis (w0, m0, m1, m2);
    basis (wHigh, h0, h1, h2);

    const double bigB0 = denominatorPower (0.0) * p.magnitudeSquared (0.0);
    const double rhsMid = denominatorPower (w0) * p.magnitudeSquared (1.0) - bigB0 * m0;
    const double rhsHigh = denominatorPower (wHigh) * p.magnitudeSquared (wHigh / w0) - bigB0 * h0;
    const double det = m1 * h2 - m2 * h1;
    const double bigB1 = std::max (0.0, (rhsMid * h2 - m2 * rhsHigh) / det);
    const double bigB2 = (m1 * rhsHigh - rhsMid * h1) / det;

    const double rootB0 = std::sqrt (bigB0), rootB1 = std::sqrt (bigB1);
    const double sum02 = 0.5 * (rootB0 + rootB1); // b0 + b2
    const double b0 = 0.5 * (sum02 + std::sqrt (std::max (0.0, sum02 * sum02 + bigB2)));
    const double b1 = 0.5 * (rootB0 - rootB1);
    const double b2 = sum02 - b0;

    if (! (std::isfinite (b0) && std::isfinite (b1) && std::isfinite (b2) && b0 > 0.0))
        return {};

    if (gainDb < 0.0)
    {
        // The numerator is minimum phase (b0 > |b2|, b0 + b2 > |b1|), so the inverse is stable.
        const double inv = 1.0 / b0;
        return { inv, a1 * inv, a2 * inv, b1 * inv, b2 * inv };
    }
    return { b0, b1, b2, a1, a2 };
}

std::complex<double> ToneStack::responseFor (double sampleRate, double lowHz, double highHz,
                                             double bassDb, double midDb, double trebleDb, double presenceDb,
                                             double freqHz) noexcept
{
    const Frequencies f = frequenciesFor (sampleRate, lowHz, highHz);
    const double gains[kNumFilters] = { bassDb, midDb, trebleDb, presenceDb };
    const double w = kTwoPi * clampFinite (freqHz, 0.0, 0.5 * sampleRate) / sampleRate;

    std::complex<double> h { 1.0, 0.0 };
    for (int i = 0; i < kNumFilters; ++i)
        h *= designFilter ((Filter) i, sampleRate, f[(size_t) i], gains[i]).response (w);
    return h;
}

//======================================================================================
void ToneStack::prepare (double newSampleRate, int numChannels)
{
    sampleRate = newSampleRate > 1000.0 ? newSampleRate : 48000.0;
    channels = clampTo (numChannels, 1, 2);

    // About a third of a millisecond between redesigns at any rate; the coefficients are
    // interpolated in between. (With twice the interval the residue of a full-range gain jump
    // at the control rate is 12 dB higher: -94 dB instead of -106 dB below the signal.)
    tickInterval = 16 * std::max (1, (int) std::lround (sampleRate / 48000.0));
    rampTicks = std::max (1, (int) std::lround (kRampSeconds * sampleRate / tickInterval));

    for (auto& s : scratch)
        s.assign ((size_t) tickInterval, 0.0);

    const Frequencies f = frequenciesFor (sampleRate, bandLowHz, bandHighHz);
    for (int i = 0; i < kNumFilters; ++i)
        sections[(size_t) i].logHzTarget = std::log (f[(size_t) i]);

    targetCoeffsValid = false;
    reset();
}

void ToneStack::reset() noexcept
{
    flat = true;
    for (int i = 0; i < kNumFilters; ++i)
    {
        Section& s = sections[(size_t) i];
        s.gainDb = s.gainTarget;
        s.logHz = s.logHzTarget;
        s.gainTicksLeft = s.freqTicksLeft = 0;
        s.coeffs = designFilter ((Filter) i, sampleRate, std::exp (s.logHz), s.gainDb);
        s.ramping = false;
        s.state[0][0] = s.state[0][1] = s.state[1][0] = s.state[1][1] = 0.0;
        s.inPath = s.gainDb != 0.0;
        flat = flat && ! s.inPath;
    }
    samplesToTick = flat ? 0 : tickInterval;
}

void ToneStack::wake() noexcept
{
    if (flat)
    {
        flat = false;
        samplesToTick = 0; // the first sample that is processed starts the ramp
    }
}

void ToneStack::setBandRange (double lowHz, double highHz) noexcept
{
    if (lowHz == bandLowHz && highHz == bandHighHz)
        return;
    bandLowHz = lowHz;
    bandHighHz = highHz;
    targetCoeffsValid = false;

    const Frequencies f = frequenciesFor (sampleRate, lowHz, highHz);
    for (int i = 0; i < kNumFilters; ++i)
    {
        Section& s = sections[(size_t) i];
        s.logHzTarget = std::log (f[(size_t) i]);
        if (s.inPath)
        {
            s.freqTicksLeft = rampTicks;
            s.logHzStep = (s.logHzTarget - s.logHz) / rampTicks;
        }
        else
        {
            // Out of the path a filter is the identity at any frequency: nothing to glide.
            s.logHz = s.logHzTarget;
            s.freqTicksLeft = 0;
        }
    }
}

void ToneStack::setGains (double bassDb, double midDb, double trebleDb, double presenceDb) noexcept
{
    const double gains[kNumFilters] = { sanitiseGain (bassDb), sanitiseGain (midDb), sanitiseGain (trebleDb),
                                        sanitiseGain (presenceDb) };
    for (int i = 0; i < kNumFilters; ++i)
    {
        Section& s = sections[(size_t) i];
        if (gains[i] == s.gainTarget)
            continue;
        s.gainTarget = gains[i];
        s.gainTicksLeft = rampTicks;
        s.gainStep = (s.gainTarget - s.gainDb) / rampTicks;
        s.inPath = true;
        targetCoeffsValid = false;
        wake();
    }
}

void ToneStack::controlTick() noexcept
{
    bool anyInPath = false;
    for (int i = 0; i < kNumFilters; ++i)
    {
        Section& s = sections[(size_t) i];
        if (! s.inPath)
            continue;

        if (s.ramping)
            s.coeffs = s.rampEnd; // the interpolation has arrived; drop its rounding error

        // after a long silence: exact zeros instead of a crawl through the denormal range
        for (int ch = 0; ch < channels; ++ch)
            if (std::abs (s.state[ch][0]) < kSilence && std::abs (s.state[ch][1]) < kSilence)
                s.state[ch][0] = s.state[ch][1] = 0.0;

        const bool moving = s.gainTicksLeft > 0 || s.freqTicksLeft > 0;
        if (s.gainTicksLeft > 0)
            s.gainDb = --s.gainTicksLeft == 0 ? s.gainTarget : s.gainDb + s.gainStep;
        if (s.freqTicksLeft > 0)
            s.logHz = --s.freqTicksLeft == 0 ? s.logHzTarget : s.logHz + s.logHzStep;

        s.ramping = moving;
        if (moving)
        {
            s.rampEnd = designFilter ((Filter) i, sampleRate, std::exp (s.logHz), s.gainDb);
            const double scale = 1.0 / tickInterval;
            s.perSample = { (s.rampEnd.b0 - s.coeffs.b0) * scale, (s.rampEnd.b1 - s.coeffs.b1) * scale,
                            (s.rampEnd.b2 - s.coeffs.b2) * scale, (s.rampEnd.a1 - s.coeffs.a1) * scale,
                            (s.rampEnd.a2 - s.coeffs.a2) * scale };
        }
        else if (s.gainDb == 0.0)
        {
            double tail = 0.0;
            for (int ch = 0; ch < channels; ++ch)
                tail = std::max ({ tail, std::abs (s.state[ch][0]), std::abs (s.state[ch][1]) });
            if (tail < kStateFlushLevel)
            {
                s.state[0][0] = s.state[0][1] = s.state[1][0] = s.state[1][1] = 0.0;
                s.inPath = false;
            }
        }
        anyInPath = anyInPath || s.inPath;
    }
    flat = ! anyInPath;
}

void ToneStack::process (float* const* io, int numChannels, int numSamples) noexcept
{
    const int numCh = std::min (numChannels, channels);
    if (numCh < 1)
        return;

    double* const data[2] = { scratch[0].data(), scratch[1].data() };
    int done = 0;
    while (done < numSamples && ! flat)
    {
        if (samplesToTick == 0)
        {
            controlTick();
            if (flat)
                break;
            samplesToTick = tickInterval;
        }

        const int n = std::min (numSamples - done, samplesToTick);
        for (int ch = 0; ch < numCh; ++ch)
            vDSP_vspdp (io[ch] + done, 1, data[ch], 1, (vDSP_Length) n);

        for (Section& s : sections)
        {
            if (! s.inPath)
                continue;
            const BiquadCoeffs* perSample = s.ramping ? &s.perSample : nullptr;
            if (numCh == 2)
                runBiquad<2> (s.coeffs, perSample, data, n, s.state);
            else
                runBiquad<1> (s.coeffs, perSample, data, n, s.state);
        }

        for (int ch = 0; ch < numCh; ++ch)
            vDSP_vdpsp (data[ch], 1, io[ch] + done, 1, (vDSP_Length) n);

        samplesToTick -= n;
        done += n;
    }
}

std::complex<double> ToneStack::response (double freqHz) const noexcept
{
    if (! targetCoeffsValid)
    {
        for (int i = 0; i < kNumFilters; ++i)
            targetCoeffs[(size_t) i] = designFilter ((Filter) i, sampleRate, std::exp (sections[(size_t) i].logHzTarget),
                                                     sections[(size_t) i].gainTarget);
        targetCoeffsValid = true;
    }

    const double w = kTwoPi * clampFinite (freqHz, 0.0, 0.5 * sampleRate) / sampleRate;
    std::complex<double> h { 1.0, 0.0 };
    for (const BiquadCoeffs& c : targetCoeffs)
        h *= c.response (w);
    return h;
}

ToneStack::Frequencies ToneStack::getFrequencies() const noexcept
{
    Frequencies f;
    for (int i = 0; i < kNumFilters; ++i)
        f[(size_t) i] = std::exp (sections[(size_t) i].logHzTarget);
    return f;
}

} // namespace ejder
