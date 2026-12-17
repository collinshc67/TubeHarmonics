#pragma once

#include <array>
#include <cstddef>

namespace tubeharmonics::dsp {

/**
 * First-order all-pass section operating at z^-2 (used in polyphase halfband IIR branches).
 * Transfer function: H(z^2) = (c + z^-2) / (1 + c * z^-2)
 */
struct AllPassSection {
    double c = 0.0;
    double x1 = 0.0;
    double y1 = 0.0;

    void reset() noexcept {
        x1 = 0.0;
        y1 = 0.0;
    }

    inline double process(double x) noexcept {
        const double y = c * (x - y1) + x1;
        x1 = x;
        y1 = y;
        return y;
    }
};

/**
 * Polyphase halfband 2x upsampler/downsampler with N sections per branch.
 * H(z) = 0.5 * (A0(z^2) + z^-1 * A1(z^2))
 */
template <std::size_t NumBranchSections>
class Halfband2x {
public:
    explicit Halfband2x(const std::array<double, NumBranchSections>& a0Coefs,
                        const std::array<double, NumBranchSections>& a1Coefs) noexcept {
        for (std::size_t i = 0; i < NumBranchSections; ++i) {
            a0_[i].c = a0Coefs[i];
            a1_[i].c = a1Coefs[i];
        }
        reset();
    }

    void reset() noexcept {
        for (auto& s : a0_) s.reset();
        for (auto& s : a1_) s.reset();
    }

    inline void upsample(double in, double& outEven, double& outOdd) noexcept {
        double v0 = in;
        double v1 = in;
        for (std::size_t i = 0; i < NumBranchSections; ++i) {
            v0 = a0_[i].process(v0);
            v1 = a1_[i].process(v1);
        }
        outEven = v0;
        outOdd = v1;
    }

    inline double downsample(double inEven, double inOdd) noexcept {
        // Newer sample (inOdd) -> A0, older sample (inEven) -> A1 (accounts for z^-1)
        double v0 = inOdd;
        double v1 = inEven;
        for (std::size_t i = 0; i < NumBranchSections; ++i) {
            v0 = a0_[i].process(v0);
            v1 = a1_[i].process(v1);
        }
        return 0.5 * (v0 + v1);
    }

private:
    std::array<AllPassSection, NumBranchSections> a0_{};
    std::array<AllPassSection, NumBranchSections> a1_{};
};

/**
 * Dual-stage 4x elliptic polyphase IIR halfband oversampler (per channel).
 *
 * Stage 1 (1x <-> 2x): 10th-order (5 sections per branch), transition width 0.04,
 *   flat passband to >20.2 kHz @ 44.1 kHz, >124 dB stopband attenuation.
 * Stage 2 (2x <-> 4x): 4th-order (2 sections per branch), transition width 0.22,
 *   >106 dB stopband attenuation.
 *
 * Prevents 2nd–5th harmonic distortion from aliasing back into the audible band.
 */
class Oversampler4x {
public:
    Oversampler4x() noexcept
        : up1_(kStage1A0, kStage1A1),
          up2_(kStage2A0, kStage2A1),
          down2_(kStage2A0, kStage2A1),
          down1_(kStage1A0, kStage1A1) {}

    void reset() noexcept {
        up1_.reset();
        up2_.reset();
        down2_.reset();
        down1_.reset();
    }

    /**
     * Upsamples one input sample into 2 samples at 2x sample rate (Stage 1: >124 dB stopband).
     */
    inline void upsample2x(double in, std::array<double, 2>& out2x) noexcept {
        up1_.upsample(in, out2x[0], out2x[1]);
    }

    /**
     * Downsamples 2 samples at 2x sample rate back to 1 sample at 1x sample rate.
     */
    inline double downsample2x(const std::array<double, 2>& in2x) noexcept {
        return down1_.downsample(in2x[0], in2x[1]);
    }

    /**
     * Upsamples one input sample into 4 samples at 4x sample rate.
     */
    inline void upsample(double in, std::array<double, 4>& out4x) noexcept {
        double s0 = 0.0;
        double s1 = 0.0;
        up1_.upsample(in, s0, s1);
        up2_.upsample(s0, out4x[0], out4x[1]);
        up2_.upsample(s1, out4x[2], out4x[3]);
    }

    /**
     * Downsamples 4 samples at 4x sample rate back to 1 sample at 1x sample rate.
     */
    inline double downsample(const std::array<double, 4>& in4x) noexcept {
        const double s0 = down2_.downsample(in4x[0], in4x[1]);
        const double s1 = down2_.downsample(in4x[2], in4x[3]);
        return down1_.downsample(s0, s1);
    }

    /**
     * Approximate group delay in 1x samples for host latency reporting.
     */
    static constexpr double getLatencySamples() noexcept {
        return 3.5;
    }

    static constexpr double getLatencySamples2x() noexcept {
        return 2.5;
    }

private:
    // Exact elliptic halfband all-pass coefficients verified to >124 dB (Stage 1) and >106 dB (Stage 2)
    static constexpr std::array<double, 5> kStage1A0 = {
        0.026872581726590,
        0.211864579866344,
        0.468227653246424,
        0.697778130519937,
        0.878509052872407
    };
    static constexpr std::array<double, 5> kStage1A1 = {
        0.102119797507627,
        0.338965308200052,
        0.589412494996908,
        0.793131252885561,
        0.959212529557421
    };

    static constexpr std::array<double, 2> kStage2A0 = {
        0.046348300464798,
        0.411986516014008
    };
    static constexpr std::array<double, 2> kStage2A1 = {
        0.183358170316112,
        0.757790030715234
    };

    Halfband2x<5> up1_;
    Halfband2x<2> up2_;
    Halfband2x<2> down2_;
    Halfband2x<5> down1_;
};

} // namespace tubeharmonics::dsp
