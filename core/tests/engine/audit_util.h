#pragma once
// Shared helpers of the engine audit (test_engine_audit_*.cpp, bench_engine_audit_*.cpp): coherent
// test tones, band-limited pink noise, a one-band engine render and an exact line spectrum.
// Independent of the helpers the engine's own tests use, except for the block renderer.

#include "test_engine_util.h"
#include "ejder/FFT.h"

#include <complex>
#include <cstdlib>
#include <string>

namespace audit
{
using namespace et;

inline constexpr int kFftOrder = 16;
inline constexpr int kFftSize = 1 << kFftOrder;
inline constexpr int kSettle = 32768; // rendered and thrown away in front of every analysis window

/** The odd FFT bin nearest to a frequency. An odd bin shares no factor with the transform
    length, so the harmonics of a tone on it and their aliases never land on each other. */
inline int oddBin (double freqHz, double rate)
{
    const int bin = (int) std::lround (freqHz * kFftSize / rate);
    return std::max (1, bin | 1);
}

/** kSettle + kFftSize samples of a sine that is periodic in the analysis window. */
inline std::vector<float> coherentSine (int bin, double amplitude)
{
    std::vector<float> x ((size_t) (kSettle + kFftSize));
    for (size_t i = 0; i < x.size(); ++i)
        x[i] = (float) (amplitude * std::sin (kTwoPi * (double) bin * (double) i / kFftSize));
    return x;
}

/** kSettle + kFftSize samples of pink noise, 20 Hz .. 20 kHz, periodic in kFftSize, given RMS. */
inline std::vector<float> pinkNoise (double rate, double rmsDbfs, std::uint64_t seed)
{
    FFTd fft (kFftOrder);
    std::vector<std::complex<double>> bins ((size_t) fft.numBins());
    Random random (seed);
    for (int k = 1; k < fft.numBins() - 1; ++k)
    {
        const double f = k * rate / kFftSize, phase = kTwoPi * random.next();
        if (f >= 20.0 && f <= 20000.0)
            bins[(size_t) k] = std::polar (1.0 / std::sqrt (f), phase);
    }
    std::vector<double> period ((size_t) kFftSize);
    fft.inverse (bins.data(), period.data());
    double sum = 0.0;
    for (double v : period)
        sum += v * v;
    const double scale = dbToGain (rmsDbfs) / std::sqrt (sum / kFftSize);
    std::vector<float> x ((size_t) (kSettle + kFftSize));
    for (size_t i = 0; i < x.size(); ++i)
        x[i] = (float) (scale * period[i % (size_t) kFftSize]);
    return x;
}

inline bool isAnalog (Style s)
{
    const std::string c = styleInfo (s).category;
    return c == "Tube" || c == "Tape" || c == "Iron" || c == "Amp" || c == "Clip" || c == "Enhance";
}

inline EngineParams oneBand (Style style, double drive, Quality quality)
{
    EngineParams p;
    p.global.quality = quality;
    p.bands[0].style = style;
    p.bands[0].drive = drive;
    return p;
}

/** Runs a mono signal through a fresh engine and returns the last kFftSize samples, shifted by
    the engine's latency so that they line up with the last kFftSize samples of the input. */
inline std::vector<float> renderParams (const EngineParams& p, double rate, const std::vector<float>& in)
{
    Engine engine;
    engine.prepare (rate, 512, 1);
    engine.setParams (p);
    const int latency = engine.getLatencySamples();
    Buffer b (1, in);
    for (int i = 0; i < latency; ++i) // the input is periodic: continue it
        b[0].push_back (in[in.size() - (size_t) kFftSize + (size_t) i]);
    render (engine, b);
    return std::vector<float> (b[0].end() - kFftSize, b[0].end());
}

inline std::vector<float> renderStyle (Style style, double drive, Quality quality, double rate, const std::vector<float>& in)
{
    return renderParams (oneBand (style, drive, quality), rate, in);
}

inline double rmsDb (const std::vector<float>& x)
{
    return gainToDb (rms (x, 0, (int) x.size()), -300.0);
}

/** RMS in dB after the K-weighting of ITU-R BS.1770 (shelf + high-pass), designed for the rate
    from the analogue prototype by the bilinear transform: closer to loudness than plain RMS. */
inline double kWeightedDb (const std::vector<float>& x, double rate)
{
    const BiquadCoeffs shelf = BiquadCoeffs::highShelf (rate, 1681.97, 0.7072, 4.0);
    const BiquadCoeffs highpass = BiquadCoeffs::highpass (rate, 38.14, 0.5003);
    double sum = 0.0;
    BiquadState a, b;
    for (int pass = 0; pass < 2; ++pass) // the signal is periodic: the first pass settles the filters
    {
        sum = 0.0;
        for (float v : x)
        {
            const double y = b.process (highpass, a.process (shelf, (double) v));
            sum += y * y;
        }
    }
    return gainToDb (std::sqrt (sum / (double) x.size()), -300.0);
}

/** Line spectrum of kFftSize samples that contain a tone on `bin` and whatever a device made of it. */
struct Spectrum
{
    double fundamentalDb = -300.0;      // dBFS (peak of the sine)
    double dcDb = -300.0;               // dBFS
    double thdDb = -300.0;              // harmonics below Nyquist, relative to the fundamental
    double thdPlusNoiseDb = -300.0;     // everything but the fundamental and DC
    double worstNonHarmonicDb = -300.0; // strongest single line that is no harmonic, relative to the fundamental
    int worstNonHarmonicBin = 0;
    std::vector<double> magnitude;      // per bin, as the peak amplitude of a sine

    /** lastBin: lines above it are not searched for the strongest non-harmonic (0: search all). */
    Spectrum (const std::vector<float>& x, int bin, int lastBin = 0)
    {
        FFTd fft (kFftOrder);
        std::vector<double> time (x.begin(), x.end());
        std::vector<std::complex<double>> bins ((size_t) fft.numBins());
        fft.forward (time.data(), bins.data());
        magnitude.resize (bins.size());
        for (size_t k = 0; k < bins.size(); ++k)
            magnitude[k] = std::abs (bins[k]) * 2.0 / kFftSize;
        magnitude[0] *= 0.5;

        const double fundamental = std::max (magnitude[(size_t) bin], 1.0e-15);
        double harmonics = 0.0, rest = 0.0, worst = 0.0;
        for (int k = 1; k < fft.numBins(); ++k)
        {
            if (k == bin)
                continue;
            const double power = magnitude[(size_t) k] * magnitude[(size_t) k];
            rest += power;
            if (k % bin == 0)
                harmonics += power;
            else if (magnitude[(size_t) k] > worst && (lastBin <= 0 || k <= lastBin))
            {
                worst = magnitude[(size_t) k];
                worstNonHarmonicBin = k;
            }
        }
        fundamentalDb = gainToDb (fundamental, -300.0);
        dcDb = gainToDb (magnitude[0], -300.0);
        thdDb = gainToDb (std::sqrt (harmonics) / fundamental, -300.0);
        thdPlusNoiseDb = gainToDb (std::sqrt (rest) / fundamental, -300.0);
        worstNonHarmonicDb = gainToDb (worst / fundamental, -300.0);
    }
};
} // namespace audit
