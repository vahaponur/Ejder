#include "tfw.h"

#include "ejder/Basics.h"

using namespace ejder;

TEST_CASE ("dB helpers")
{
    CHECK_NEAR (dbToGain (0.0), 1.0, 1e-15);
    CHECK_NEAR (dbToGain (20.0), 10.0, 1e-12);
    CHECK_NEAR (gainToDb (0.5), -6.0205999, 1e-6);
    CHECK_NEAR (gainToDb (0.0), -200.0, 1e-12);
}

TEST_CASE ("cookbook biquads hit their defining points")
{
    const double sr = 48000.0, f = 1000.0, w0 = kTwoPi * f / sr;

    auto lp = BiquadCoeffs::lowpass (sr, f, 0.7071067811865476);
    CHECK_NEAR (std::abs (lp.response (0.0)), 1.0, 1e-12);
    CHECK_NEAR (gainToDb (std::abs (lp.response (w0))), -3.0103, 1e-3);
    CHECK_NEAR (std::abs (lp.response (kPi)), 0.0, 1e-12);

    auto hp = BiquadCoeffs::highpass (sr, f, 0.7071067811865476);
    CHECK_NEAR (std::abs (hp.response (kPi)), 1.0, 1e-12);
    CHECK_NEAR (std::abs (hp.response (0.0)), 0.0, 1e-12);

    auto bp = BiquadCoeffs::bandpass (sr, f, 2.0);
    CHECK_NEAR (std::abs (bp.response (w0)), 1.0, 1e-12);

    auto nt = BiquadCoeffs::notch (sr, f, 2.0);
    CHECK_NEAR (std::abs (nt.response (w0)), 0.0, 1e-12);

    auto ap = BiquadCoeffs::allpass (sr, f, 0.7);
    for (double w : { 0.01, 0.1, 1.0, 3.0 })
        CHECK_NEAR (std::abs (ap.response (w)), 1.0, 1e-12);

    auto pk = BiquadCoeffs::peak (sr, f, 1.0, 6.0);
    CHECK_NEAR (gainToDb (std::abs (pk.response (w0))), 6.0, 1e-9);
    CHECK_NEAR (std::abs (pk.response (0.0)), 1.0, 1e-12);

    auto ls = BiquadCoeffs::lowShelf (sr, f, 0.7071067811865476, 6.0);
    CHECK_NEAR (gainToDb (std::abs (ls.response (0.0))), 6.0, 1e-9);
    CHECK_NEAR (gainToDb (std::abs (ls.response (kPi))), 0.0, 1e-9);

    auto hs = BiquadCoeffs::highShelf (sr, f, 0.7071067811865476, -4.0);
    CHECK_NEAR (gainToDb (std::abs (hs.response (kPi))), -4.0, 1e-9);
    CHECK_NEAR (gainToDb (std::abs (hs.response (0.0))), 0.0, 1e-9);

    auto lp1 = BiquadCoeffs::onePoleLowpass (sr, f);
    CHECK_NEAR (gainToDb (std::abs (lp1.response (w0))), -3.0103, 1e-3);
    auto hp1 = BiquadCoeffs::onePoleHighpass (sr, f);
    CHECK_NEAR (gainToDb (std::abs (hp1.response (w0))), -3.0103, 1e-3);
    auto ap1 = BiquadCoeffs::firstOrderAllpass (sr, f);
    CHECK_NEAR (std::abs (ap1.response (0.3)), 1.0, 1e-12);
    CHECK_NEAR (std::abs (std::arg (ap1.response (w0))), kPi * 0.5, 1e-9);

    // one-pole low + high sum to unity (first-order crossover)
    for (double w : { 0.01, 0.2, 1.5, 3.0 })
        CHECK_NEAR (std::abs (lp1.response (w) + hp1.response (w)), 1.0, 1e-12);
}

TEST_CASE ("biquad state reproduces its frequency response")
{
    const double sr = 48000.0;
    const auto c = BiquadCoeffs::peak (sr, 2000.0, 3.0, -9.0);
    BiquadState s;
    const double w = kTwoPi * 2000.0 / sr;
    double peakOut = 0.0;
    for (int i = 0; i < 48000; ++i)
    {
        const double y = s.process (c, std::sin (w * i));
        if (i > 40000)
            peakOut = std::max (peakOut, std::abs (y));
    }
    CHECK_NEAR (gainToDb (peakOut), -9.0, 0.01);
}

TEST_CASE ("smoothers and delay line")
{
    LinearSmoother ls;
    ls.setCurrentAndTarget (0.0);
    ls.reset (1000.0, 0.01); // 10 samples
    ls.setTarget (1.0);
    double v = 0.0;
    for (int i = 0; i < 10; ++i)
        v = ls.next();
    CHECK_NEAR (v, 1.0, 1e-12);
    CHECK (! ls.isSmoothing());
    ls.setTarget (0.0);
    CHECK_NEAR (ls.skip (5), 0.5, 1e-12);
    CHECK_NEAR (ls.skip (50), 0.0, 1e-12);

    OnePoleSmoother ops;
    ops.reset (48000.0, 0.01);
    ops.setCurrent (0.0);
    for (int i = 0; i < 480; ++i)
        v = ops.process (1.0);
    CHECK_NEAR (v, 1.0 - std::exp (-1.0), 1e-3);

    DelayLine<float> d;
    d.prepare (100);
    d.setDelay (37);
    for (int i = 0; i < 200; ++i)
    {
        const float y = d.process ((float) i);
        CHECK_NEAR (y, i >= 37 ? (float) (i - 37) : 0.0f, 0.0);
    }
    d.setDelay (0);
    CHECK_NEAR (d.process (5.0f), 5.0f, 0.0);
}

TFW_MAIN()
