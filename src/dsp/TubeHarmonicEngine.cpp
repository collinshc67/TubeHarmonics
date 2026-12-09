#include "TubeHarmonicEngine.h"

#include <algorithm>
#include <cmath>

namespace tubeharmonics::dsp {

namespace {
// Per-order maximum harmonic amplitudes at Drive=100%, Order=100%.
// Tuned for musical vacuum-tube balance across even (H2, H4) and odd (H3, H5) orders.
constexpr double kMaxH2 = 0.28;
constexpr double kMaxH3 = 0.24;
constexpr double kMaxH4 = 0.16;
constexpr double kMaxH5 = 0.14;

inline double dbToLinear(double db) noexcept {
    return std::pow(10.0, db * 0.05);
}

inline double onePoleAlpha(double sampleRate, double timeConstantSec) noexcept {
    if (sampleRate <= 0.0 || timeConstantSec <= 0.0) {
        return 1.0;
    }
    return 1.0 - std::exp(-1.0 / (sampleRate * timeConstantSec));
}
} // namespace

void TubeHarmonicEngine::prepare(double sampleRate, int /*maxBlockSize*/, int numChannels) {
    sampleRate_ = (sampleRate > 0.0) ? sampleRate : 48000.0;
    numChannels_ = std::max(1, numChannels);

    channels_.resize(static_cast<std::size_t>(numChannels_));

    // Parameter smoothing (~15 ms at 1x host rate)
    smoothCoeff_ = onePoleAlpha(sampleRate_, 0.015);

    // Dual-pole RMS tracker (65 ms per pole -> >75 dB ripple rejection at 100 Hz, >115 dB at 1 kHz)
    rmsAlpha1x_ = onePoleAlpha(sampleRate_, 0.065);
    rmsAlpha4x_ = onePoleAlpha(sampleRate_ * 4.0, 0.065);

    // Peak envelope release (120 ms) to catch sharp drum/percussion transients smoothly
    peakRelease1x_ = std::exp(-1.0 / (sampleRate_ * 0.120));
    peakRelease4x_ = std::exp(-1.0 / (sampleRate_ * 4.0 * 0.120));

    for (auto& ch : channels_) {
        ch.dcBlocker1x.prepare(sampleRate_, 10.0);
        ch.dcBlocker4x.prepare(sampleRate_ * 4.0, 10.0);
        ch.reset();
    }

    lastEqWarmth_ = -1.0;
    firstBlock_ = true;
    updateTubeEqFilters(targetParams_.tubeEqEnabled ? static_cast<double>(targetParams_.warmth * targetParams_.mix) : 0.0);
}

void TubeHarmonicEngine::reset() noexcept {
    for (auto& ch : channels_) {
        ch.reset();
    }
    firstBlock_ = true;
}

void TubeHarmonicEngine::setParameters(const TubeParameters& params) noexcept {
    targetParams_ = params;
    targetParams_.drive = std::clamp(params.drive, 0.0f, 1.0f);
    targetParams_.h2 = std::clamp(params.h2, 0.0f, 1.0f);
    targetParams_.h3 = std::clamp(params.h3, 0.0f, 1.0f);
    targetParams_.h4 = std::clamp(params.h4, 0.0f, 1.0f);
    targetParams_.h5 = std::clamp(params.h5, 0.0f, 1.0f);
    targetParams_.mix = std::clamp(params.mix, 0.0f, 1.0f);
    targetParams_.outputGainDb = std::clamp(params.outputGainDb, -12.0f, 12.0f);
    targetParams_.warmth = std::clamp(params.warmth, 0.0f, 1.0f);
}

void TubeHarmonicEngine::computeHarmonicWeights(const TubeParameters& params,
                                                double& k2, double& k3, double& k4, double& k5) noexcept {
    const double drive = std::clamp(static_cast<double>(params.drive), 0.0, 1.0);
    // Gentle perceptual drive taper so lower settings offer fine audiophile resolution
    const double driveCurve = std::pow(drive, 1.35);

    k2 = driveCurve * static_cast<double>(params.h2) * kMaxH2;
    k3 = driveCurve * static_cast<double>(params.h3) * kMaxH3;
    k4 = driveCurve * static_cast<double>(params.h4) * kMaxH4;
    k5 = driveCurve * static_cast<double>(params.h5) * kMaxH5;
}

double TubeHarmonicEngine::softPlateCeiling(double v) noexcept {
    // Strictly linear below 0.92 (-0.72 dBFS) so harmonic purity is untouched at normal levels,
    // smoothly approaching +/-1.0 like vacuum-tube plate saturation on hot peaks.
    constexpr double kKnee = 0.92;
    constexpr double kHeadroom = 1.0 - kKnee;
    const double absV = std::abs(v);
    if (absV <= kKnee) {
        return v;
    }
    const double excess = (absV - kKnee) / kHeadroom;
    const double shaped = kKnee + kHeadroom * std::tanh(excess);
    return (v >= 0.0) ? shaped : -shaped;
}

double TubeHarmonicEngine::processNonlinearSample(double x,
                                                  ChannelState& ch,
                                                  DCBlocker& dcBlocker,
                                                  double rmsAlpha,
                                                  double peakReleaseAlpha,
                                                  double k2, double k3, double k4, double k5,
                                                  double autoGain,
                                                  double mix) noexcept {
    // Update dual-pole RMS^2 tracker (very low ripple on steady tones)
    const double x2 = x * x;
    ch.rmsSq1 += rmsAlpha * (x2 - ch.rmsSq1);
    ch.rmsSq2 += rmsAlpha * (ch.rmsSq1 - ch.rmsSq2);

    // Update fast-attack, smooth-release peak envelope (prevents polynomial overshoot on transients)
    const double absX = std::abs(x);
    if (absX > ch.envPeak) {
        ch.envPeak = absX;
    } else {
        ch.envPeak *= peakReleaseAlpha;
    }

    const double rRms = std::sqrt(2.0 * std::max(0.0, ch.rmsSq2));
    const double r = std::max({rRms, ch.envPeak, 1.0e-6});

    // Smooth noise-floor gate (well below -60 dBFS) so silence produces exact zero
    const double gate = r / (r + 1.0e-4);

    // Normalized signal strictly bounded in [-1, 1] for orthogonal Chebyshev polynomials
    const double u = std::clamp(x / r, -1.0, 1.0);
    const double u2 = u * u;
    const double u3 = u2 * u;

    // Zero-at-origin Chebyshev harmonic terms for u = sin(theta):
    //   H2: 2u^2             = 1 - cos(2*theta)  (DC removed by DCBlocker -> pure 2nd harmonic)
    //   H3: -(4u^3 - 3u)     = +sin(3*theta)     (pure 3rd harmonic, zero fundamental shift)
    //   H4: 8u^4 - 8u^2      = cos(4*theta) - 1  (DC removed by DCBlocker -> pure 4th harmonic)
    //   H5: 16u^5 - 20u^3+5u = +sin(5*theta)     (pure 5th harmonic, zero fundamental shift)
    double harm = 0.0;
    if (k2 > 1.0e-7) {
        harm += k2 * (2.0 * u2);
    }
    if (k3 > 1.0e-7) {
        harm += k3 * (3.0 * u - 4.0 * u3);
    }
    if (k4 > 1.0e-7) {
        const double u4 = u2 * u2;
        harm += k4 * (8.0 * u4 - 8.0 * u2);
    }
    if (k5 > 1.0e-7) {
        const double u5 = u3 * u2;
        harm += k5 * (16.0 * u5 - 20.0 * u3 + 5.0 * u);
    }

    // Scale harmonic residual back to signal amplitude and strip even-order DC offset
    const double harmDelta = dcBlocker.processSample(harm * r * gate);

    // Combine fundamental + harmonics, apply Parseval auto-gain, then soft plate ceiling
    const double wet = softPlateCeiling((x + harmDelta) * autoGain);

    // Phase-coherent dry/wet blend inside the same rate domain (zero comb filtering)
    return x + mix * (wet - x);
}

void TubeHarmonicEngine::updateTubeEqFilters(double effectiveWarmth) noexcept {
    if (std::abs(effectiveWarmth - lastEqWarmth_) < 1.0e-4) {
        return;
    }
    lastEqWarmth_ = effectiveWarmth;

    if (effectiveWarmth <= 1.0e-4) {
        for (auto& ch : channels_) {
            ch.hpFilter.setIdentity();
            ch.lowShelf.setIdentity();
            ch.highShelf.setIdentity();
        }
        return;
    }

    // Classic vacuum-tube output transformer + Miller capacitance voicing:
    //  - Gentle sub-sonic transformer tightening at 22 Hz (only blended via low-shelf/warmth)
    //  - Warm low-mid fullness shelf around 115 Hz (up to +2.4 dB)
    //  - Velvety high-frequency roll-off shelf above 8.5 kHz (down to -2.4 dB)
    const double lowBoostDb = 2.4 * effectiveWarmth;
    const double highCutDb = -2.4 * effectiveWarmth;

    for (auto& ch : channels_) {
        if (effectiveWarmth > 0.05) {
            ch.hpFilter.setHighPass(sampleRate_, 20.0, 0.7071067811865476);
        } else {
            ch.hpFilter.setIdentity();
        }
        ch.lowShelf.setLowShelf(sampleRate_, 115.0, lowBoostDb, 0.70);
        ch.highShelf.setHighShelf(sampleRate_, 8500.0, highCutDb, 0.65);
    }
}

void TubeHarmonicEngine::process(float* const* channelData, int numChannels, int numSamples) noexcept {
    if (channelData == nullptr || numChannels <= 0 || numSamples <= 0) {
        return;
    }

    const int activeChannels = std::min(numChannels, static_cast<int>(channels_.size()));
    if (activeChannels <= 0) {
        return;
    }

    double targetK2 = 0.0;
    double targetK3 = 0.0;
    double targetK4 = 0.0;
    double targetK5 = 0.0;
    computeHarmonicWeights(targetParams_, targetK2, targetK3, targetK4, targetK5);

    const double harmonicEnergy = targetK2 * targetK2 + targetK3 * targetK3
                                + targetK4 * targetK4 + targetK5 * targetK5;
    const double targetAutoGain = targetParams_.autoGainEnabled
                                      ? (1.0 / std::sqrt(1.0 + harmonicEnergy))
                                      : 1.0;
    const double targetMix = static_cast<double>(targetParams_.mix);
    const double targetOutGain = dbToLinear(static_cast<double>(targetParams_.outputGainDb));
    const double targetEqWarmth = targetParams_.tubeEqEnabled
                                      ? static_cast<double>(targetParams_.warmth) * targetMix
                                      : 0.0;

    if (firstBlock_) {
        smoothed_.k2 = targetK2;
        smoothed_.k3 = targetK3;
        smoothed_.k4 = targetK4;
        smoothed_.k5 = targetK5;
        smoothed_.mix = targetMix;
        smoothed_.outGain = targetOutGain;
        smoothed_.autoGain = targetAutoGain;
        smoothed_.eqWarmth = targetEqWarmth;
        firstBlock_ = false;
    }

    const bool useOversampling = targetParams_.oversampling4x;

    for (int n = 0; n < numSamples; ++n) {
        // Smooth parameters once per sample across all channels
        smoothed_.k2 += smoothCoeff_ * (targetK2 - smoothed_.k2);
        smoothed_.k3 += smoothCoeff_ * (targetK3 - smoothed_.k3);
        smoothed_.k4 += smoothCoeff_ * (targetK4 - smoothed_.k4);
        smoothed_.k5 += smoothCoeff_ * (targetK5 - smoothed_.k5);
        smoothed_.mix += smoothCoeff_ * (targetMix - smoothed_.mix);
        smoothed_.outGain += smoothCoeff_ * (targetOutGain - smoothed_.outGain);
        smoothed_.autoGain += smoothCoeff_ * (targetAutoGain - smoothed_.autoGain);
        smoothed_.eqWarmth += smoothCoeff_ * (targetEqWarmth - smoothed_.eqWarmth);

        // Update Tube EQ biquads when warmth changes smoothly (every 16 samples is plenty)
        if ((n & 15) == 0) {
            updateTubeEqFilters(smoothed_.eqWarmth);
        }

        const bool applyEq = smoothed_.eqWarmth > 1.0e-4;

        for (int chIdx = 0; chIdx < activeChannels; ++chIdx) {
            auto& ch = channels_[static_cast<std::size_t>(chIdx)];
            double x = static_cast<double>(channelData[chIdx][n]);

            // Protect against NaN / Inf / denormals
            if (!std::isfinite(x)) {
                x = 0.0;
            }

            double y = x;
            if (useOversampling) {
                std::array<double, 4> buf4x{};
                ch.oversampler.upsample(x, buf4x);
                for (double& s : buf4x) {
                    s = processNonlinearSample(s, ch, ch.dcBlocker4x,
                                               rmsAlpha4x_, peakRelease4x_,
                                               smoothed_.k2, smoothed_.k3, smoothed_.k4, smoothed_.k5,
                                               smoothed_.autoGain, smoothed_.mix);
                }
                y = ch.oversampler.downsample(buf4x);
            } else {
                y = processNonlinearSample(x, ch, ch.dcBlocker1x,
                                           rmsAlpha1x_, peakRelease1x_,
                                           smoothed_.k2, smoothed_.k3, smoothed_.k4, smoothed_.k5,
                                           smoothed_.autoGain, smoothed_.mix);
            }

            if (applyEq) {
                y = ch.hpFilter.processSample(y);
                y = ch.lowShelf.processSample(y);
                y = ch.highShelf.processSample(y);
            }

            y *= smoothed_.outGain;

            // Flush denormals and write output
            if (std::abs(y) < 1.0e-20) {
                y = 0.0;
            }
            channelData[chIdx][n] = static_cast<float>(y);
        }
    }
}

void TubeHarmonicEngine::processMono(float* samples, int numSamples) noexcept {
    if (samples == nullptr || numSamples <= 0) {
        return;
    }
    float* ptrs[1] = { samples };
    process(ptrs, 1, numSamples);
}

int TubeHarmonicEngine::getLatencySamples() const noexcept {
    return targetParams_.oversampling4x
               ? static_cast<int>(std::lround(Oversampler4x::getLatencySamples()))
               : 0;
}

double TubeHarmonicEngine::evaluateTransferCurve(double x, const TubeParameters& params) noexcept {
    const double u = std::clamp(x, -1.0, 1.0);
    double k2 = 0.0;
    double k3 = 0.0;
    double k4 = 0.0;
    double k5 = 0.0;
    computeHarmonicWeights(params, k2, k3, k4, k5);

    const double u2 = u * u;
    const double u3 = u2 * u;
    const double u4 = u2 * u2;
    const double u5 = u3 * u2;

    // Centered Chebyshev polynomials (DC-removed analytical form for transfer curve visualization)
    const double harm = k2 * (2.0 * u2 - 1.0)
                      + k3 * (3.0 * u - 4.0 * u3)
                      + k4 * (8.0 * u4 - 8.0 * u2 + 1.0)
                      + k5 * (16.0 * u5 - 20.0 * u3 + 5.0 * u);

    // Subtract zero-crossing bias so the curve visually passes cleanly near origin while showing asymmetry
    const double zeroBias = k2 * (-1.0) + k4 * (1.0);
    const double centeredHarm = harm - zeroBias;

    const double harmonicEnergy = k2 * k2 + k3 * k3 + k4 * k4 + k5 * k5;
    const double autoGain = params.autoGainEnabled ? (1.0 / std::sqrt(1.0 + harmonicEnergy)) : 1.0;

    const double wet = softPlateCeiling((u + centeredHarm) * autoGain);
    const double mix = std::clamp(static_cast<double>(params.mix), 0.0, 1.0);
    return u + mix * (wet - u);
}

HarmonicReadout TubeHarmonicEngine::computeHarmonicReadout(const TubeParameters& params) noexcept {
    double k2 = 0.0;
    double k3 = 0.0;
    double k4 = 0.0;
    double k5 = 0.0;
    computeHarmonicWeights(params, k2, k3, k4, k5);

    const double mix = std::clamp(static_cast<double>(params.mix), 0.0, 1.0);
    const double e2 = k2 * mix;
    const double e3 = k3 * mix;
    const double e4 = k4 * mix;
    const double e5 = k5 * mix;

    HarmonicReadout out;
    out.h2Level = static_cast<float>(e2);
    out.h3Level = static_cast<float>(e3);
    out.h4Level = static_cast<float>(e4);
    out.h5Level = static_cast<float>(e5);
    out.estimatedThdPct = static_cast<float>(100.0 * std::sqrt(e2 * e2 + e3 * e3 + e4 * e4 + e5 * e5));
    return out;
}

const std::vector<TubePreset>& TubeHarmonicEngine::getFactoryPresets() {
    static const std::vector<TubePreset> presets = {
        {
            "300B Triode (SET)",
            "Classic Single-Ended Triode: lush dominant 2nd harmonic warmth",
            TubeParameters{ 0.38f, 0.78f, 0.14f, 0.08f, 0.02f, 1.0f, 0.0f, 0.45f, true, true, true }
        },
        {
            "EL34 Pentode",
            "British pentode richness: balanced 2nd & 3rd with crisp upper presence",
            TubeParameters{ 0.46f, 0.35f, 0.68f, 0.18f, 0.22f, 1.0f, 0.0f, 0.35f, true, true, true }
        },
        {
            "KT88 Push-Pull",
            "Symmetrical Class-AB push-pull power amp: punchy odd harmonics",
            TubeParameters{ 0.42f, 0.08f, 0.74f, 0.04f, 0.32f, 1.0f, 0.0f, 0.25f, true, true, true }
        },
        {
            "12AX7 Preamp Warmth",
            "Subtle audiophile tube preamp glow ideal for everyday listening",
            TubeParameters{ 0.22f, 0.58f, 0.24f, 0.06f, 0.04f, 1.0f, 0.0f, 0.30f, true, true, true }
        },
        {
            "Pure 2nd Harmonic (Even)",
            "Isolated 2nd-order even harmonic generator, flat EQ",
            TubeParameters{ 0.35f, 1.00f, 0.00f, 0.00f, 0.00f, 1.0f, 0.0f, 0.00f, false, true, true }
        },
        {
            "Pure 3rd Harmonic (Odd)",
            "Isolated 3rd-order odd harmonic generator, flat EQ",
            TubeParameters{ 0.35f, 0.00f, 1.00f, 0.00f, 0.00f, 1.0f, 0.0f, 0.00f, false, true, true }
        },
        {
            "Mastering Polish",
            "Ultra-subtle tube cohesion and analog glue for system audio",
            TubeParameters{ 0.16f, 0.32f, 0.42f, 0.05f, 0.10f, 0.85f, 0.0f, 0.18f, true, true, true }
        }
    };
    return presets;
}

} // namespace tubeharmonics::dsp
