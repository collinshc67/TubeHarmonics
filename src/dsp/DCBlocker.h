#pragma once

#include <algorithm>
#include <cmath>

namespace tubeharmonics::dsp {

/**
 * First-order precision DC blocker (~10 Hz cutoff).
 * Essential after even-order harmonic generation (H2, H4), which introduces
 * signal-dependent DC offset due to asymmetrical waveshaping.
 */
class DCBlocker {
public:
    void prepare(double sampleRate, double cutoffHz = 10.0) noexcept {
        if (sampleRate <= 0.0) {
            r_ = 0.995;
            return;
        }
        const double clampedCutoff = std::clamp(cutoffHz, 1.0, sampleRate * 0.05);
        // R = exp(-2 * pi * fc / fs)
        r_ = std::exp(-2.0 * 3.14159265358979323846 * clampedCutoff / sampleRate);
        reset();
    }

    void reset() noexcept {
        x1_ = 0.0;
        y1_ = 0.0;
    }

    inline double processSample(double x) noexcept {
        // y[n] = x[n] - x[n-1] + R * y[n-1]
        // Normalized by (1 + R) / 2 so passband gain at Nyquist is exact 1.0
        const double gain = 0.5 * (1.0 + r_);
        const double y = gain * (x - x1_) + r_ * y1_;
        x1_ = x;
        y1_ = y;
        return y;
    }

private:
    double r_ = 0.9985;
    double x1_ = 0.0;
    double y1_ = 0.0;
};

} // namespace tubeharmonics::dsp
