// Independent audit measurements through the whole Engine: the feedback path (bounded, tuned),
// the crossover as the engine uses it (flat sum, hostile settings, modulation) and the band
// dynamics (static curves, meter). Prints tables; decides nothing.
//
//   bench_engine_audit_loop [fbbound|peaks|fbtune|xover|xmod|dyn|all] [sampleRate]

#include "audit_util.h"
#include "ejder/BandDynamics.h"

using namespace audit;

namespace
{
std::vector<float> runMono (const EngineParams& p, double rate, std::vector<float> x, bool offline = false)
{
    Engine engine;
    engine.prepare (rate, 512, 1);
    engine.setNonRealtime (offline);
    engine.setParams (p);
    Buffer b (1, std::move (x));
    render (engine, b);
    return b[0];
}

//======================================================================================
void feedbackBounds (double rate)
{
    std::printf ("\nFEEDBACK AT 100 %%  %.0f Hz, 250 Hz tuning. 0.5 s of white noise at -12 dBFS RMS, then 1.5 s of silence.\n"
                 "Per quality: peak of the whole output in dBFS / RMS of the last 0.25 s in dBFS (the howl that is left).\n", rate);
    std::printf ("%-13s %5s | %15s %15s %15s %15s\n", "style", "drive", "1x", "2x", "4x", "8x");
    const int burst = (int) (0.5 * rate), total = (int) (2.0 * rate);
    std::vector<float> in ((size_t) total, 0.0f);
    Random random (3);
    for (int i = 0; i < burst; ++i)
        in[(size_t) i] = (float) (0.435 * random.range (-1.0, 1.0)); // uniform: RMS = amplitude / sqrt (3)
    double worstPeak = 0.0;
    for (int s = 0; s < kNumStyles; ++s)
        for (double drive : { 0.0, 0.7 })
        {
            std::printf ("%-13s %5.1f |", kStyleInfo[s].name, drive);
            for (int q = 0; q < kNumQualities; ++q)
            {
                EngineParams p = oneBand ((Style) s, drive, (Quality) q);
                p.bands[0].feedback = 1.0;
                const auto out = runMono (p, rate, in);
                double peakValue = 0.0;
                bool finite = true;
                for (float v : out)
                {
                    finite = finite && std::isfinite (v);
                    peakValue = std::max (peakValue, (double) std::abs (v));
                }
                worstPeak = std::max (worstPeak, peakValue);
                std::printf (" %6.1f /%6.1f%s|", gainToDb (peakValue, -300.0), gainToDb (rms (out, total - (int) (0.25 * rate), total), -300.0),
                             finite ? " " : "!");
            }
            std::printf ("\n");
        }
    std::printf ("highest peak: %.2f dBFS\n", gainToDb (worstPeak));
}

/** Frequency of the strongest spectral line of x between lo and hi (Hann window, parabolic fit). */
double strongestLine (const std::vector<float>& x, double rate, double lo, double hi)
{
    FFTd fft (kFftOrder);
    std::vector<double> time ((size_t) kFftSize);
    for (int i = 0; i < kFftSize; ++i)
        time[(size_t) i] = x[(size_t) i] * (0.5 - 0.5 * std::cos (kTwoPi * i / kFftSize));
    std::vector<std::complex<double>> bins ((size_t) fft.numBins());
    fft.forward (time.data(), bins.data());
    int best = 1;
    double bestMagnitude = 0.0;
    for (int k = std::max (1, (int) (lo * kFftSize / rate)); k < std::min (fft.numBins() - 1, (int) (hi * kFftSize / rate)); ++k)
        if (std::abs (bins[(size_t) k]) > bestMagnitude)
        {
            bestMagnitude = std::abs (bins[(size_t) k]);
            best = k;
        }
    const double a = std::log (std::abs (bins[(size_t) (best - 1)]) + 1.0e-300), b = std::log (bestMagnitude + 1.0e-300),
                 c = std::log (std::abs (bins[(size_t) (best + 1)]) + 1.0e-300);
    const double offset = 0.5 * (a - c) / (a - 2.0 * b + c);
    return (best + offset) * rate / kFftSize;
}

void feedbackTuning (double rate)
{
    std::printf ("\nFEEDBACK TUNING  %.0f Hz, feedback 80 %%, impulse of 0.01. Resonance found (strongest line within +/-30 %% of the\n"
                 "dial) as its deviation from feedbackFreqHz in cents, per quality 1x / 2x / 4x / 8x.\n", rate);
    const double dial[] = { 60.0, 250.0, 1000.0, 4000.0, 10000.0 };
    std::printf ("%-13s %5s |", "style", "drive");
    for (double f : dial)
        std::printf (" %27.0f Hz |", f);
    std::printf ("\n");
    const Style list[] = { Style::SoftClip, Style::WarmPentode, Style::HotStack, Style::HotTape, Style::Transformer, Style::OpAmp,
                           Style::CrunchAmp, Style::Diode, Style::Fuzz, Style::SineFold, Style::Decimate, Style::Exciter, Style::Sputter };
    std::vector<float> impulse ((size_t) kFftSize + 4096, 0.0f);
    impulse[64] = 0.01f;
    for (Style style : list)
        for (double drive : { 0.0, 0.5 })
        {
            std::printf ("%-13s %5.1f |", styleInfo (style).name, drive);
            for (double f : dial)
            {
                for (int q = 0; q < kNumQualities; ++q)
                {
                    EngineParams p = oneBand (style, drive, (Quality) q);
                    p.bands[0].feedback = 0.8;
                    p.bands[0].feedbackFreqHz = f;
                    const auto out = runMono (p, rate, impulse);
                    const double found = strongestLine (out, rate, 0.7 * f, 1.3 * f);
                    std::printf (" %6.0f", 1200.0 * std::log2 (found / f));
                }
                std::printf ("    |");
            }
            std::printf ("\n");
        }
}

// Highest base-rate sample per style for white noise and for a 1 kHz square wave of a given peak
// level, over drive 0.3 / 0.7 / 1 and all four qualities (the down-sampler overshoots on
// clipped waves, so the style's own ceiling of +11.1 dBFS does not hold behind it).
void peakTable (double rate)
{
    std::printf ("\nBASE-RATE PEAKS  %.0f Hz. Highest output sample in dBFS over drive 0.3 / 0.7 / 1.0 and 1x..8x, per input peak level.\n", rate);
    std::printf ("%-13s | %8s %8s %8s %8s\n", "style", "0 dBFS", "+6", "+12", "+24");
    const int n = (int) (0.5 * rate);
    double worst[4] = { 0.0, 0.0, 0.0, 0.0 };
    for (int s = 0; s < kNumStyles; ++s)
    {
        std::printf ("%-13s |", kStyleInfo[s].name);
        int column = 0;
        for (double levelDb : { 0.0, 6.0, 12.0, 24.0 })
        {
            double top = 0.0;
            for (int kind = 0; kind < 2; ++kind)
            {
                std::vector<float> in ((size_t) n);
                Random random (5);
                for (int i = 0; i < n; ++i)
                    in[(size_t) i] = (float) (dbToGain (levelDb) * (kind == 0 ? random.range (-1.0, 1.0) : ((i / 24) % 2 == 0 ? 1.0 : -1.0)));
                for (double drive : { 0.3, 0.7, 1.0 })
                    for (int q = 0; q < kNumQualities; ++q)
                    {
                        Buffer b (1, runMono (oneBand ((Style) s, drive, (Quality) q), rate, in));
                        top = std::max (top, peak (b));
                    }
            }
            worst[column] = std::max (worst[column], top);
            ++column;
            std::printf (" %8.2f", gainToDb (top));
        }
        std::printf ("\n");
    }
    std::printf ("%-13s | %8.2f %8.2f %8.2f %8.2f\n", "highest", gainToDb (worst[0]), gainToDb (worst[1]), gainToDb (worst[2]), gainToDb (worst[3]));
}

//======================================================================================
struct SumError
{
    double flatnessDb = 0.0;  // largest | 20 log |H| | from 20 Hz to 0.45 rate
    double residualDb = -400.0; // linear phase: largest deviation from the delayed impulse
};

SumError crossoverSum (double rate, int numBands, CrossoverSlope slope, CrossoverMode mode, const std::array<double, kMaxCrossovers>& hz)
{
    EngineParams p = paramsWithBands (numBands, mode, Quality::x1);
    p.global.crossoverSlope = slope;
    p.global.crossoverHz = hz;
    const int latency = Engine::latencyFor (mode, Quality::x1, rate);
    std::vector<float> impulse ((size_t) (kFftSize + latency), 0.0f);
    impulse[0] = 1.0f;
    const auto out = runMono (p, rate, impulse, true);

    SumError e;
    FFTd fft (kFftOrder);
    std::vector<double> time (out.begin() + latency, out.begin() + latency + kFftSize);
    std::vector<std::complex<double>> bins ((size_t) fft.numBins());
    fft.forward (time.data(), bins.data());
    for (int k = (int) (20.0 * kFftSize / rate) + 1; k < (int) (0.45 * kFftSize); ++k)
        e.flatnessDb = std::max (e.flatnessDb, std::abs (gainToDb (std::abs (bins[(size_t) k]), -300.0)));
    double worst = 0.0;
    for (size_t i = 0; i < out.size(); ++i)
        worst = std::max (worst, (double) std::abs (out[i] - (i == (size_t) latency ? 1.0f : 0.0f)));
    e.residualDb = gainToDb (worst, -400.0);
    return e;
}

void crossoverTable()
{
    struct Layout
    {
        const char* name;
        std::array<double, kMaxCrossovers> hz;
    };
    const Layout layouts[] = {
        { "default", { 120.0, 500.0, 2000.0, 6000.0, 12000.0 } },
        { "all at 30 Hz", { 30.0, 30.0, 30.0, 30.0, 30.0 } },
        { "all at 18 kHz", { 18000.0, 18000.0, 18000.0, 18000.0, 18000.0 } },
        { "1 Hz apart", { 1000.0, 1001.0, 1002.0, 1003.0, 1004.0 } },
        { "descending", { 12000.0, 6000.0, 2000.0, 500.0, 120.0 } },
        { "out of range", { 1.0, 5.0, 25000.0, 1.0e9, -3.0 } },
    };
    std::printf ("\nCROSSOVER SUM through the engine (neutral bands, 1x). Worst case over 2..6 bands and the four slopes.\n"
                 "minimum phase: flatness of the sum, dB.   linear phase: flatness, dB / largest deviation from the delayed impulse, dB.\n");
    std::printf ("%-14s %8s | %12s | %22s\n", "layout", "rate", "min. phase", "linear phase");
    for (const auto& layout : layouts)
        for (double rate : { 44100.0, 48000.0, 96000.0 })
        {
            double flatMin = 0.0, flatLin = 0.0, residual = -400.0;
            for (int n = 2; n <= kMaxBands; ++n)
                for (int s = 0; s < kNumCrossoverSlopes; ++s)
                {
                    flatMin = std::max (flatMin, crossoverSum (rate, n, (CrossoverSlope) s, CrossoverMode::MinimumPhase, layout.hz).flatnessDb);
                    const SumError linear = crossoverSum (rate, n, (CrossoverSlope) s, CrossoverMode::LinearPhase, layout.hz);
                    flatLin = std::max (flatLin, linear.flatnessDb);
                    residual = std::max (residual, linear.residualDb);
                }
            std::printf ("%-14s %8.0f | %12.5f | %10.5f / %8.1f\n", layout.name, rate, flatMin, flatLin, residual);
        }
}

// A band at -12 dB makes the crossover audible in the sum; an LFO then sweeps the crossover under a
// steady tone. Smooth movement gives side bands close to the tone only; steps at the control rate
// (zipper noise) would show up as lines far away from it.
void crossoverModulation (double rate)
{
    std::printf ("\nCROSSOVER MODULATION  %.0f Hz, 3 bands, band 1 at -12 dB, LFO (sine) on crossover 1 (120 Hz), depth 0.25, tone at -6 dBFS.\n"
                 "Strongest line more than 1.5 kHz away from the tone, relative to the tone, dB.\n", rate);
    std::printf ("%-8s %6s %7s | %10s %10s %10s %10s\n", "mode", "tone", "LFO Hz", "6 dB/oct", "12", "24", "48");
    for (CrossoverMode mode : { CrossoverMode::MinimumPhase, CrossoverMode::LinearPhase })
        for (double tone : { 150.0, 400.0 })
            for (double lfoHz : { 0.0, 1.0, 8.0, 40.0 })
            {
                std::printf ("%-8s %6.0f %7.1f |", modeName (mode), tone, lfoHz);
                for (int s = 0; s < kNumCrossoverSlopes; ++s)
                {
                    EngineParams p = paramsWithBands (3, mode, Quality::x1);
                    p.global.crossoverSlope = (CrossoverSlope) s;
                    p.bands[0].levelDb = -12.0;
                    p.mod.lfos[0].rateHz = std::max (0.01, lfoHz);
                    p.mod.slots[0] = { ModSource::Lfo1, target::crossover (0), lfoHz > 0.0 ? 0.25 : 0.0 };
                    const int bin = oddBin (tone, rate);
                    const auto out = runMono (p, rate, coherentSine (bin, 0.5));
                    const std::vector<float> tail (out.end() - kFftSize, out.end());
                    // Hann window against the leakage of the (not window-periodic) modulation side bands.
                    FFTd fft (kFftOrder);
                    std::vector<double> time ((size_t) kFftSize);
                    for (int i = 0; i < kFftSize; ++i)
                        time[(size_t) i] = tail[(size_t) i] * (0.5 - 0.5 * std::cos (kTwoPi * i / kFftSize));
                    std::vector<std::complex<double>> bins ((size_t) fft.numBins());
                    fft.forward (time.data(), bins.data());
                    double worst = 0.0;
                    for (int k = bin + (int) (1500.0 * kFftSize / rate); k < fft.numBins(); ++k)
                        worst = std::max (worst, std::abs (bins[(size_t) k]));
                    std::printf (" %10.1f", gainToDb (worst / std::abs (bins[(size_t) bin]), -300.0));
                }
                std::printf ("\n");
            }
}

//======================================================================================
void dynamicsTable (double rate)
{
    std::printf ("\nBAND DYNAMICS  %.0f Hz, band 200 Hz..2 kHz, 630 Hz sine, 3 s. Measured gain in dB (output level / input level over the\n"
                 "last 0.5 s); the three marks: m = differs from getGainDb() by more than 0.1 dB, s = from staticGainDb() by more\n"
                 "than 0.5 dB, N = the output level falls while the input rises.\n", rate);
    const double amounts[] = { -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0 };
    std::printf ("%8s |", "level");
    for (double a : amounts)
        std::printf (" %10.2f", a);
    std::printf ("\n");
    const int n = (int) (3.0 * rate), tail = (int) (0.5 * rate);
    double previousOut[7];
    for (double& v : previousOut)
        v = -1000.0;
    for (double levelDb = -72.0; levelDb <= 0.01; levelDb += 6.0)
    {
        std::printf ("%8.0f |", levelDb);
        int column = 0;
        for (double amount : amounts)
        {
            BandDynamics dynamics;
            dynamics.prepare (rate, 1);
            dynamics.setBandRange (200.0, 2000.0);
            dynamics.setAmount (amount);
            dynamics.reset();
            std::vector<float> x ((size_t) n);
            for (int i = 0; i < n; ++i)
                x[(size_t) i] = (float) (dbToGain (levelDb) * std::sin (kTwoPi * 630.0 * i / rate));
            const double inRms = rms (x, n - tail, n);
            for (int pos = 0; pos < n; pos += 256)
            {
                float* io[1] = { x.data() + pos };
                dynamics.process (io, 1, std::min (256, n - pos));
            }
            const double gain = gainToDb (rms (x, n - tail, n) / inRms, -300.0);
            const bool meterOff = std::abs (gain - (double) dynamics.getGainDb()) > 0.1;
            const bool staticOff = std::abs (gain - BandDynamics::staticGainDb (amount, levelDb)) > 0.5;
            const bool falling = levelDb + gain < previousOut[column] - 0.01;
            previousOut[column++] = levelDb + gain;
            std::printf (" %7.2f%c%c%c", gain, meterOff ? 'm' : ' ', staticOff ? 's' : ' ', falling ? 'N' : ' ');
        }
        std::printf ("\n");
    }
}
} // namespace

int main (int argc, char** argv)
{
    const std::string what = argc > 1 ? argv[1] : "all";
    const double rate = argc > 2 ? std::atof (argv[2]) : 48000.0;
    const bool all = what == "all";

    if (all || what == "fbbound")
        feedbackBounds (rate);
    if (all || what == "peaks")
        peakTable (rate);
    if (all || what == "fbtune")
        feedbackTuning (rate);
    if (all || what == "xover")
        crossoverTable();
    if (all || what == "xmod")
        crossoverModulation (rate);
    if (all || what == "dyn")
        dynamicsTable (rate);
    return 0;
}
