// Building blocks shared by the style kernels: drive mapping, filters, envelope followers and the
// valve / push-pull shapers that the Tube, Amp and Enhance categories have in common.

#include "ejder/Styles.h"

#include <Accelerate/Accelerate.h>

namespace ejder::styles
{

namespace
{
constexpr double kLnPerDb = 0.11512925464970228; // ln (10) / 20
}

//======================================================================================
void Chunk::meter (const float* linear, const float* shaped) noexcept
{
    float deviation = 0.0f, reference = 0.0f;
    vDSP_distancesq (linear, 1, shaped, 1, &deviation, (vDSP_Length) numSamples);
    vDSP_svesq (linear, 1, &reference, (vDSP_Length) numSamples);
    deviationEnergy += (double) deviation;
    referenceEnergy += (double) reference;
}

void Chunk::meterAs (const float* signal, double deviationPerSignal) noexcept
{
    float energy = 0.0f;
    vDSP_svesq (signal, 1, &energy, (vDSP_Length) numSamples);
    deviationEnergy += deviationPerSignal * (double) energy;
    referenceEnergy += (double) energy;
}

//======================================================================================
void DriveGain::fill (const Chunk& chunk, float* out) const noexcept
{
    const int n = chunk.numSamples;

    if (chunk.driveIsConstant)
    {
        const float gain = at (chunk.drive[0]);
        vDSP_vfill (&gain, out, 1, (vDSP_Length) n);
        return;
    }

    // gain = exp (ln10/20 * dB (drive)), evaluated for every sample: a moving drive must give the same
    // gain trajectory however the host chops the stream into blocks.
    const double bend = 4.0 * kLnPerDb * (double) bendDb;
    const double slope = kLnPerDb * (double) (dbAt1 - dbAt0) + bend, offset = kLnPerDb * (double) dbAt0;
    double* const wide = chunk.wide;
    for (int i = 0; i < n; ++i)
        wide[i] = offset + (slope - bend * chunk.drive[i]) * chunk.drive[i];
    vvexp (wide, wide, &n);
    for (int i = 0; i < n; ++i)
        out[i] = (float) wide[i];
}

void KneeLaw::fill (const Chunk& chunk, float* out) const noexcept
{
    const int n = chunk.numSamples;

    if (chunk.driveIsConstant)
    {
        const float knee = at (chunk.drive[0]);
        vDSP_vfill (&knee, out, 1, (vDSP_Length) n);
        return;
    }

    for (int i = 0; i < n; ++i)
        out[i] = at (chunk.drive[i]);
}

void fillLinear (const Chunk& chunk, float at0, float at1, float* out) noexcept
{
    const int n = chunk.numSamples;
    const double span = (double) at1 - (double) at0;
    for (int i = 0; i < n; ++i)
        out[i] = (float) ((double) at0 + span * chunk.drive[i]);
}

void applyDrive (const float* in, const float* gain, const float* feedback, float* out, int numSamples) noexcept
{
    if (feedback != nullptr)
    {
        for (int i = 0; i < numSamples; ++i)
            out[i] = in[i] * gain[i] + feedback[i];
    }
    else
    {
        for (int i = 0; i < numSamples; ++i)
            out[i] = in[i] * gain[i];
    }
}

//======================================================================================
namespace
{
class MemorylessKernel final : public Kernel
{
public:
    MemorylessKernel (const DriveGain& driveToUse, ShapeBlock shapeToUse) : drive (driveToUse), shape (shapeToUse) {}

    void prepare (const Rates&, const BandRange&) noexcept override {}
    void reset() noexcept override {}

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const gain = chunk.control[0];
        float* const driven = chunk.scratch[0];
        drive.fill (chunk, gain);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], driven, n);
            shape (driven, chunk.io[ch], n);
            chunk.meter (driven, chunk.io[ch]);
        }
    }

private:
    const DriveGain drive;
    const ShapeBlock shape;
};
} // namespace

std::unique_ptr<Kernel> makeMemorylessKernel (const DriveGain& drive, ShapeBlock shape)
{
    return std::make_unique<MemorylessKernel> (drive, shape);
}

namespace
{
class KneeKernel final : public Kernel
{
public:
    KneeKernel (const DriveGain& driveToUse, const KneeLaw& kneeToUse, KneeShapeBlock shapeToUse)
        : drive (driveToUse), knee (kneeToUse), shape (shapeToUse) {}

    void prepare (const Rates&, const BandRange&) noexcept override {}
    void reset() noexcept override {}

    void process (Chunk& chunk) noexcept override
    {
        const int n = chunk.numSamples;
        float* const gain = chunk.control[0];
        float* const width = chunk.control[1];
        float* const driven = chunk.scratch[0];
        drive.fill (chunk, gain);
        knee.fill (chunk, width);

        for (int ch = 0; ch < chunk.numChannels; ++ch)
        {
            applyDrive (chunk.io[ch], gain, chunk.feedback[ch], driven, n);
            shape (driven, width, chunk.io[ch], n);
            chunk.meter (driven, chunk.io[ch]);
        }
    }

private:
    const DriveGain drive;
    const KneeLaw knee;
    const KneeShapeBlock shape;
};
} // namespace

std::unique_ptr<Kernel> makeMemorylessKernel (const DriveGain& drive, const KneeLaw& knee, KneeShapeBlock shape)
{
    return std::make_unique<KneeKernel> (drive, knee, shape);
}

//======================================================================================
void runFilter (const BiquadCoeffs& c, FilterMemory& m, const float* in, float* out, int numSamples) noexcept
{
    // Direct form I: the only loop-carried dependency is one multiply-add through y1, so a block
    // costs about a nanosecond per sample even though the arithmetic is double precision.
    double x1 = m.x1, x2 = m.x2, y1 = m.y1, y2 = m.y2;
    const double b0 = c.b0, b1 = c.b1, b2 = c.b2, a1 = c.a1, a2 = c.a2;

    for (int i = 0; i < numSamples; ++i)
    {
        const double x = (double) in[i];
        const double y = (b0 * x + b1 * x1 + b2 * x2 - a2 * y2) - a1 * y1;
        x2 = x1;
        x1 = x;
        y2 = y1;
        y1 = y;
        out[i] = (float) y;
    }

    m.x1 = tidy (x1);
    m.x2 = tidy (x2);
    m.y1 = tidy (y1);
    m.y2 = tidy (y2);
}

BiquadCoeffs firstOrderShelf (double sampleRate, double zeroHz, double poleHz) noexcept
{
    // Each corner is pre-warped on its own, which puts both exactly where they belong:
    // digital zero at (1 - Kz) / (1 + Kz), pole at (1 - Kp) / (1 + Kp), K = tan (pi f / fs).
    const double kz = std::tan (kPi * belowNyquist (sampleRate, zeroHz) / sampleRate);
    const double kp = std::tan (kPi * belowNyquist (sampleRate, poleHz) / sampleRate);
    const double zero = (1.0 - kz) / (1.0 + kz), pole = (1.0 - kp) / (1.0 + kp);
    const double gain = (1.0 - pole) / (1.0 - zero); // unity at DC
    return { gain, -gain * zero, 0.0, -pole, 0.0 };
}

BiquadCoeffs inverseOf (const BiquadCoeffs& c) noexcept
{
    const double inv = 1.0 / c.b0;
    return { inv, c.a1 * inv, c.a2 * inv, c.b1 * inv, c.b2 * inv };
}

BiquadCoeffs scaledBy (const BiquadCoeffs& c, double gain) noexcept
{
    return { c.b0 * gain, c.b1 * gain, c.b2 * gain, c.a1, c.a2 };
}

double belowNyquist (double sampleRate, double freqHz) noexcept
{
    return std::min (freqHz, 0.45 * sampleRate);
}

BiquadCoeffs dcBlocker (double sampleRate, double cornerHz) noexcept
{
    return BiquadCoeffs::onePoleHighpass (sampleRate, cornerHz);
}

//======================================================================================
void Follower::set (double sampleRate, double attackSeconds, double releaseSeconds) noexcept
{
    attack = 1.0 - std::exp (-1.0 / (sampleRate * attackSeconds));
    release = 1.0 - std::exp (-1.0 / (sampleRate * releaseSeconds));
}

void Follower::run (double& state, const float* in, float* env, int numSamples) const noexcept
{
    double e = state;
    for (int i = 0; i < numSamples; ++i)
    {
        const double x = std::abs ((double) in[i]);
        e += (x > e ? attack : release) * (x - e);
        env[i] = (float) e;
    }
    state = tidy (e);
}

//======================================================================================
void valveStageBlock (const float* in, const float* bias, float restBias, float* out, int numSamples) noexcept
{
    const float norm = 1.0f / valveSlope (restBias);

    for (int i = 0; i < numSamples; ++i)
        out[i] = valveDifference (in[i], bias[i], std::sqrt (1.0f + bias[i] * bias[i])) * norm;
}

void valveStageBlock (const float* in, float bias, float* out, int numSamples) noexcept
{
    const float norm = 1.0f / valveSlope (bias), biasRoot = std::sqrt (1.0f + bias * bias);

    for (int i = 0; i < numSamples; ++i)
        out[i] = valveDifference (in[i], bias, biasRoot) * norm;
}

//======================================================================================
namespace
{
/** P from T = tanh (v), see Styles.h. */
inline float pushPullFrom (float t, float a, float b, float c) noexcept
{
    return t * (a - b * t) / (a + c * t * t);
}
} // namespace

float PushPull::operator() (float v) const noexcept
{
    const float coshBias = std::cosh (2.0f * bias);
    return pushPullFrom (std::tanh (v), 1.0f + coshBias, mismatch * std::sinh (2.0f * bias), 1.0f - coshBias);
}

void PushPull::run (const float* in, float* out, int numSamples) const noexcept
{
    const float coshBias = std::cosh (2.0f * bias);
    const float a = 1.0f + coshBias, b = mismatch * std::sinh (2.0f * bias), c = 1.0f - coshBias;
    vvtanhf (out, in, &numSamples);
    for (int i = 0; i < numSamples; ++i)
        out[i] = pushPullFrom (out[i], a, b, c);
}

//======================================================================================
void tanhBlock (const float* in, float* out, int numSamples) noexcept
{
    vvtanhf (out, in, &numSamples);
}

void softSigmoidBlock (const float* in, float* out, int numSamples) noexcept
{
    for (int i = 0; i < numSamples; ++i)
        out[i] = softSigmoid (in[i]);
}

} // namespace ejder::styles
