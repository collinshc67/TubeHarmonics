#pragma once

#include <algorithm>
#include <cmath>

namespace tubeharmonics::dsp {

/**
 * Double-precision Transposed Direct Form II biquad filter.
 * Used for optional vacuum-tube amplifier EQ voicing (transformer warmth low-shelf,
 * sub-sonic rumble high-pass, and smooth Miller-capacitance treble roll-off).
 */
class BiquadFilter {
public:
    void reset() noexcept {
        z1_ = 0.0;
        z2_ = 0.0;
    }

    void setIdentity() noexcept {
        b0_ = 1.0;
        b1_ = 0.0;
        b2_ = 0.0;
        a1_ = 0.0;
        a2_ = 0.0;
    }

    void setLowPass(double sampleRate, double cutoffHz, double q = 0.7071067811865476) noexcept {
        if (sampleRate <= 0.0) {
            setIdentity();
            return;
        }
        const double freq = std::clamp(cutoffHz, 5.0, sampleRate * 0.45);
        const double w0 = 2.0 * kPi * freq / sampleRate;
        const double cosW0 = std::cos(w0);
        const double sinW0 = std::sin(w0);
        const double alpha = sinW0 / (2.0 * std::max(0.1, q));

        const double b0 = (1.0 - cosW0) * 0.5;
        const double b1 = 1.0 - cosW0;
        const double b2 = (1.0 - cosW0) * 0.5;
        const double a0 = 1.0 + alpha;
        const double a1 = -2.0 * cosW0;
        const double a2 = 1.0 - alpha;

        setNormalized(b0, b1, b2, a0, a1, a2);
    }

    void setHighPass(double sampleRate, double cutoffHz, double q = 0.7071067811865476) noexcept {
        if (sampleRate <= 0.0) {
            setIdentity();
            return;
        }
        const double freq = std::clamp(cutoffHz, 5.0, sampleRate * 0.45);
        const double w0 = 2.0 * kPi * freq / sampleRate;
        const double cosW0 = std::cos(w0);
        const double sinW0 = std::sin(w0);
        const double alpha = sinW0 / (2.0 * std::max(0.1, q));

        const double b0 = (1.0 + cosW0) * 0.5;
        const double b1 = -(1.0 + cosW0);
        const double b2 = (1.0 + cosW0) * 0.5;
        const double a0 = 1.0 + alpha;
        const double a1 = -2.0 * cosW0;
        const double a2 = 1.0 - alpha;

        setNormalized(b0, b1, b2, a0, a1, a2);
    }

    void setLowShelf(double sampleRate, double freqHz, double gainDb, double slope = 0.75) noexcept {
        if (sampleRate <= 0.0 || std::abs(gainDb) < 1e-4) {
            setIdentity();
            return;
        }
        const double freq = std::clamp(freqHz, 10.0, sampleRate * 0.45);
        const double a = std::pow(10.0, gainDb / 40.0);
        const double w0 = 2.0 * kPi * freq / sampleRate;
        const double cosW0 = std::cos(w0);
        const double sinW0 = std::sin(w0);
        const double alpha = sinW0 * 0.5 * std::sqrt((a + 1.0 / a) * (1.0 / std::clamp(slope, 0.2, 2.0) - 1.0) + 2.0);
        const double twoSqrtAAlpha = 2.0 * std::sqrt(a) * alpha;

        const double b0 = a * ((a + 1.0) - (a - 1.0) * cosW0 + twoSqrtAAlpha);
        const double b1 = 2.0 * a * ((a - 1.0) - (a + 1.0) * cosW0);
        const double b2 = a * ((a + 1.0) - (a - 1.0) * cosW0 - twoSqrtAAlpha);
        const double a0 = (a + 1.0) + (a - 1.0) * cosW0 + twoSqrtAAlpha;
        const double a1 = -2.0 * ((a - 1.0) + (a + 1.0) * cosW0);
        const double a2 = (a + 1.0) + (a - 1.0) * cosW0 - twoSqrtAAlpha;

        setNormalized(b0, b1, b2, a0, a1, a2);
    }

    void setHighShelf(double sampleRate, double freqHz, double gainDb, double slope = 0.75) noexcept {
        if (sampleRate <= 0.0 || std::abs(gainDb) < 1e-4) {
            setIdentity();
            return;
        }
        const double freq = std::clamp(freqHz, 10.0, sampleRate * 0.45);
        const double a = std::pow(10.0, gainDb / 40.0);
        const double w0 = 2.0 * kPi * freq / sampleRate;
        const double cosW0 = std::cos(w0);
        const double sinW0 = std::sin(w0);
        const double alpha = sinW0 * 0.5 * std::sqrt((a + 1.0 / a) * (1.0 / std::clamp(slope, 0.2, 2.0) - 1.0) + 2.0);
        const double twoSqrtAAlpha = 2.0 * std::sqrt(a) * alpha;

        const double b0 = a * ((a + 1.0) + (a - 1.0) * cosW0 + twoSqrtAAlpha);
        const double b1 = -2.0 * a * ((a - 1.0) + (a + 1.0) * cosW0);
        const double b2 = a * ((a + 1.0) + (a - 1.0) * cosW0 - twoSqrtAAlpha);
        const double a0 = (a + 1.0) - (a - 1.0) * cosW0 + twoSqrtAAlpha;
        const double a1 = 2.0 * ((a - 1.0) - (a + 1.0) * cosW0);
        const double a2 = (a + 1.0) - (a - 1.0) * cosW0 - twoSqrtAAlpha;

        setNormalized(b0, b1, b2, a0, a1, a2);
    }

    inline double processSample(double x) noexcept {
        const double y = b0_ * x + z1_;
        z1_ = b1_ * x - a1_ * y + z2_;
        z2_ = b2_ * x - a2_ * y;
        return y;
    }

private:
    static constexpr double kPi = 3.14159265358979323846;

    void setNormalized(double b0, double b1, double b2, double a0, double a1, double a2) noexcept {
        const double invA0 = 1.0 / a0;
        b0_ = b0 * invA0;
        b1_ = b1 * invA0;
        b2_ = b2 * invA0;
        a1_ = a1 * invA0;
        a2_ = a2 * invA0;
    }

    double b0_ = 1.0;
    double b1_ = 0.0;
    double b2_ = 0.0;
    double a1_ = 0.0;
    double a2_ = 0.0;
    double z1_ = 0.0;
    double z2_ = 0.0;
};

} // namespace tubeharmonics::dsp
