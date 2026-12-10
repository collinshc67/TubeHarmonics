#include "TubeHarmonicEngine.h"

#include <algorithm>
#include <cmath>

namespace tubeharmonics::dsp {

namespace {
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

    constexpr double kButterworthQ = 0.7071067811865476;
    constexpr double kSplitFreqHz = 180.0;
    constexpr double kMidCeilingHz = 3400.0;

    for (auto& ch : channels_) {
        ch.full1x.prepare(sampleRate_);
        ch.low1x.prepare(sampleRate_);
        ch.mid1x.prepare(sampleRate_);
        ch.lowLp1x.setLowPass(sampleRate_, kSplitFreqHz, kButterworthQ);
        ch.midHp1x.setHighPass(sampleRate_, kSplitFreqHz, kButterworthQ);
        ch.midLp1x.setLowPass(sampleRate_, kMidCeilingHz, kButterworthQ);

        const double rate4x = sampleRate_ * 4.0;
        ch.full4x.prepare(rate4x);
        ch.low4x.prepare(rate4x);
        ch.mid4x.prepare(rate4x);
        ch.lowLp4x.setLowPass(rate4x, kSplitFreqHz, kButterworthQ);
        ch.midHp4x.setHighPass(rate4x, kSplitFreqHz, kButterworthQ);
        ch.midLp4x.setLowPass(rate4x, kMidCeilingHz, kButterworthQ);

        ch.reset();
    }

    lastEqWarmth_ = -1.0;
    firstBlock_ = true;
    const double effMix = targetParams_.bypassed ? 0.0 : static_cast<double>(targetParams_.mix);
    updateTubeEqFilters(targetParams_.tubeEqEnabled ? static_cast<double>(targetParams_.warmth) * effMix : 0.0);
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
    // Smooth logarithmic-feel drive taper: fine hi-fi control (0.5-6% THD) in 0-35%,
    // bold vintage saturation in 40-70%, heavy overdrive up to 75% H2 at 100% Drive.
    const double driveCurve = std::pow(drive, 1.65);

    k2 = driveCurve * static_cast<double>(params.h2) * kMaxH2;
    k3 = driveCurve * static_cast<double>(params.h3) * kMaxH3;
    k4 = driveCurve * static_cast<double>(params.h4) * kMaxH4;
    k5 = driveCurve * static_cast<double>(params.h5) * kMaxH5;
}

double TubeHarmonicEngine::softUnitBound(double v) noexcept {
    // Strictly linear up to 0.992 (preserves >65 dB Chebyshev harmonic isolation on steady tones),
    // with a 4x wider, smoother knee (kHead = 0.06) so sharp percussive spikes
    // round smoothly instead of injecting crinkly high-order odd bursts.
    constexpr double kKnee = 0.992;
    constexpr double kHead = 0.06;
    const double absV = std::abs(v);
    if (absV <= kKnee) {
        return v;
    }
    const double shaped = kKnee + kHead * std::tanh((absV - kKnee) / kHead);
    return (v >= 0.0) ? shaped : -shaped;
}

double TubeHarmonicEngine::softPlateCeiling(double v) noexcept {
    // High-headroom safety ceiling: linear up to 0.97 (-0.26 dBFS) so loud streaming
    // masters pass cleanly without rubbing against the ceiling, while still catching
    // hot peaks smoothly below 0 dBFS.
    constexpr double kKnee = 0.97;
    constexpr double kHeadroom = 1.0 - kKnee;
    const double absV = std::abs(v);
    if (absV <= kKnee) {
        return v;
    }
    const double excess = (absV - kKnee) / kHeadroom;
    const double shaped = kKnee + kHeadroom * std::tanh(excess);
    return (v >= 0.0) ? shaped : -shaped;
}

void TubeHarmonicEngine::synthesizeBandHarmonics(
    double xBand,
    double rFull,
    double rmsAlpha,
    HarmonicBandState& band,
    double k2, double k3, double k4, double k5,
    double& outH2, double& outH3, double& outH4, double& outH5) noexcept {
    // Per-band dual-pole RMS^2 tracker guarantees exact unit-amplitude Chebyshev orthogonality
    // for T2..T5 inside each band's passband, while (rBand / rFull)^2 weighting prevents
    // out-of-band leakage or quiet-band pumping.
    const double xb2 = xBand * xBand;
    band.rmsSq1 += rmsAlpha * (xb2 - band.rmsSq1);
    band.rmsSq2 += rmsAlpha * (band.rmsSq1 - band.rmsSq2);

    const double rBand = std::max(std::sqrt(2.0 * std::max(0.0, band.rmsSq2)), 1.0e-6);
    const double gate = rBand / (rBand + 1.0e-4);
    const double bandRatio = std::min(1.0, rBand / rFull);
    const double scale = rBand * gate * bandRatio * bandRatio;

    const double u = softUnitBound(xBand / rBand);
    const double u2 = u * u;
    const double u3 = u2 * u;

    // Zero-at-origin Chebyshev harmonic terms (DC-blocked separately for even orders so each order is isolated)
    const double rawH2 = (k2 > 1.0e-7) ? (k2 * (2.0 * u2) * scale) : 0.0;
    const double rawH4 = (k4 > 1.0e-7) ? (k4 * (8.0 * u2 * u2 - 8.0 * u2) * scale) : 0.0;

    outH2 = band.dcH2.processSample(rawH2);
    outH3 = (k3 > 1.0e-7) ? (k3 * (3.0 * u - 4.0 * u3) * scale) : 0.0;
    outH4 = band.dcH4.processSample(rawH4);
    outH5 = (k5 > 1.0e-7) ? (k5 * (16.0 * u3 * u2 - 20.0 * u3 + 5.0 * u) * scale) : 0.0;
}

TubeHarmonicEngine::SampleBreakdown TubeHarmonicEngine::processNonlinearSample(
    double x,
    double& rmsSq1,
    double& rmsSq2,
    HarmonicBandState& fullBand,
    HarmonicBandState& lowBand,
    HarmonicBandState& midBand,
    BiquadFilter& lowLp,
    BiquadFilter& midHp,
    BiquadFilter& midLp,
    double rmsAlpha,
    double k2, double k3, double k4, double k5,
    double autoGain,
    double mix,
    bool antiImd) noexcept {
    // Update shared dual-pole full-band RMS^2 tracker
    const double x2 = x * x;
    rmsSq1 += rmsAlpha * (x2 - rmsSq1);
    rmsSq2 += rmsAlpha * (rmsSq1 - rmsSq2);

    const double rFull = std::max(std::sqrt(2.0 * std::max(0.0, rmsSq2)), 1.0e-6);

    // Keep Anti-IMD sidechain filter states warm continuously so A/B toggling is click-free
    const double xLow = lowLp.processSample(x);
    const double xMid = midLp.processSample(midHp.processSample(x));

    double d2 = 0.0;
    double d3 = 0.0;
    double d4 = 0.0;
    double d5 = 0.0;

    if (antiImd) {
        // Dual-band + treble-safe harmonic sidechain:
        //  - Low band (< 180 Hz) and Mid band (180 Hz - 3.4 kHz) generate harmonics independently,
        //    preventing bass x treble intermodulation ("crinkle") and treble sibilance crunch.
        //  - Dry original audio x remains 100% untouched full-range (20 Hz - 20 kHz).
        double l2 = 0.0, l3 = 0.0, l4 = 0.0, l5 = 0.0;
        double m2 = 0.0, m3 = 0.0, m4 = 0.0, m5 = 0.0;
        synthesizeBandHarmonics(xLow, rFull, rmsAlpha, lowBand, k2, k3, k4, k5, l2, l3, l4, l5);
        synthesizeBandHarmonics(xMid, rFull, rmsAlpha, midBand, k2, k3, k4, k5, m2, m3, m4, m5);
        d2 = l2 + m2;
        d3 = l3 + m3;
        d4 = l4 + m4;
        d5 = l5 + m5;
    } else {
        // Raw single-stage full-band tube distortion (for authentic vintage behavior & A/B comparison)
        synthesizeBandHarmonics(x, rFull, rmsAlpha, fullBand, k2, k3, k4, k5, d2, d3, d4, d5);
    }

    const double harmDelta = d2 + d3 + d4 + d5;

    // Combine untouched full-range fundamental + harmonics, apply Parseval auto-gain, then safety ceiling
    const double wet = softPlateCeiling((x + harmDelta) * autoGain);

    // Phase-coherent dry/wet blend inside the same rate domain (zero comb filtering)
    const double out = x + mix * (wet - x);

    const double harmScale = mix * autoGain;
    SampleBreakdown res;
    res.output  = out;
    res.primary = x * (1.0 - mix + mix * autoGain);
    res.h2      = d2 * harmScale;
    res.h3      = d3 * harmScale;
    res.h4      = d4 * harmScale;
    res.h5      = d5 * harmScale;
    return res;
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
    //  - Sub-sonic transformer tightening at 20 Hz
    //  - Warm low-mid fullness shelf around 130 Hz (up to +3.5 dB)
    //  - Velvety high-frequency roll-off shelf above 8.0 kHz (down to -3.5 dB)
    const double lowBoostDb = 3.5 * effectiveWarmth;
    const double highCutDb = -3.5 * effectiveWarmth;

    for (auto& ch : channels_) {
        if (effectiveWarmth > 0.05) {
            ch.hpFilter.setHighPass(sampleRate_, 20.0, 0.7071067811865476);
        } else {
            ch.hpFilter.setIdentity();
        }
        ch.lowShelf.setLowShelf(sampleRate_, 130.0, lowBoostDb, 0.70);
        ch.highShelf.setHighShelf(sampleRate_, 8000.0, highCutDb, 0.65);
    }
}

void TubeHarmonicEngine::process(float* const* channelData,
                                 int numChannels,
                                 int numSamples,
                                 const HarmonicTapBuffers* taps) noexcept {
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
    const double targetMix = targetParams_.bypassed ? 0.0 : static_cast<double>(targetParams_.mix);
    const double targetOutGain = targetParams_.bypassed
                                     ? 1.0
                                     : dbToLinear(static_cast<double>(targetParams_.outputGainDb));
    const double targetEqWarmth = (targetParams_.tubeEqEnabled && !targetParams_.bypassed)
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
    const bool useAntiImd = targetParams_.antiImdEnabled;
    const bool writeTaps = (taps != nullptr && taps->primary != nullptr && taps->h2 != nullptr
                            && taps->h3 != nullptr && taps->h4 != nullptr && taps->h5 != nullptr);
    const double invChannels = 1.0 / static_cast<double>(activeChannels);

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

        double tapSumP = 0.0;
        double tapSum2 = 0.0;
        double tapSum3 = 0.0;
        double tapSum4 = 0.0;
        double tapSum5 = 0.0;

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
                double pAvg = 0.0, h2Avg = 0.0, h3Avg = 0.0, h4Avg = 0.0, h5Avg = 0.0;
                for (double& s : buf4x) {
                    const auto br = processNonlinearSample(s, ch.rmsSq1_4x, ch.rmsSq2_4x,
                                                           ch.full4x, ch.low4x, ch.mid4x,
                                                           ch.lowLp4x, ch.midHp4x, ch.midLp4x,
                                                           rmsAlpha4x_,
                                                           smoothed_.k2, smoothed_.k3, smoothed_.k4, smoothed_.k5,
                                                           smoothed_.autoGain, smoothed_.mix, useAntiImd);
                    s = br.output;
                    if (writeTaps) {
                        pAvg  += br.primary;
                        h2Avg += br.h2;
                        h3Avg += br.h3;
                        h4Avg += br.h4;
                        h5Avg += br.h5;
                    }
                }
                y = ch.oversampler.downsample(buf4x);
                if (writeTaps) {
                    tapSumP += 0.25 * pAvg;
                    tapSum2 += 0.25 * h2Avg;
                    tapSum3 += 0.25 * h3Avg;
                    tapSum4 += 0.25 * h4Avg;
                    tapSum5 += 0.25 * h5Avg;
                }
            } else {
                const auto br = processNonlinearSample(x, ch.rmsSq1_1x, ch.rmsSq2_1x,
                                                       ch.full1x, ch.low1x, ch.mid1x,
                                                       ch.lowLp1x, ch.midHp1x, ch.midLp1x,
                                                       rmsAlpha1x_,
                                                       smoothed_.k2, smoothed_.k3, smoothed_.k4, smoothed_.k5,
                                                       smoothed_.autoGain, smoothed_.mix, useAntiImd);
                y = br.output;
                if (writeTaps) {
                    tapSumP += br.primary;
                    tapSum2 += br.h2;
                    tapSum3 += br.h3;
                    tapSum4 += br.h4;
                    tapSum5 += br.h5;
                }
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

        if (writeTaps) {
            const double tapScale = invChannels * smoothed_.outGain;
            taps->primary[n] = static_cast<float>(tapSumP * tapScale);
            taps->h2[n]      = static_cast<float>(tapSum2 * tapScale);
            taps->h3[n]      = static_cast<float>(tapSum3 * tapScale);
            taps->h4[n]      = static_cast<float>(tapSum4 * tapScale);
            taps->h5[n]      = static_cast<float>(tapSum5 * tapScale);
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
    if (params.bypassed) {
        return u;
    }

    double k2 = 0.0;
    double k3 = 0.0;
    double k4 = 0.0;
    double k5 = 0.0;
    computeHarmonicWeights(params, k2, k3, k4, k5);

    const double u2 = u * u;
    const double u3 = u2 * u;
    const double u4 = u2 * u2;
    const double u5 = u3 * u2;

    const double harm = k2 * (2.0 * u2)
                      + k3 * (3.0 * u - 4.0 * u3)
                      + k4 * (8.0 * u4 - 8.0 * u2)
                      + k5 * (16.0 * u5 - 20.0 * u3 + 5.0 * u);

    const double harmonicEnergy = k2 * k2 + k3 * k3 + k4 * k4 + k5 * k5;
    const double autoGain = params.autoGainEnabled ? (1.0 / std::sqrt(1.0 + harmonicEnergy)) : 1.0;

    const double wet = softPlateCeiling((u + harm) * autoGain);
    const double mix = std::clamp(static_cast<double>(params.mix), 0.0, 1.0);
    return u + mix * (wet - u);
}

HarmonicReadout TubeHarmonicEngine::computeHarmonicReadout(const TubeParameters& params) noexcept {
    if (params.bypassed) {
        return {};
    }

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
            "300B - Single-Ended Triode",
            "Single-ended triode stage: silky 2nd-harmonic warmth (~4.5% THD)",
            TubeParameters{ 0.20f, 0.85f, 0.06f, 0.05f, 0.00f, 1.0f, 0.0f, 0.35f, true, true, true, false, true }
        },
        {
            "EL34 - Single-Ended Pentode",
            "Single-ended pentode stage: balanced 2nd & 3rd presence (~5.1% THD)",
            TubeParameters{ 0.23f, 0.45f, 0.70f, 0.15f, 0.10f, 1.0f, 0.0f, 0.30f, true, true, true, false, true }
        },
        {
            "KT88 - Push-Pull Tetrode",
            "Push-pull beam tetrode stage: tight odd harmonics (~4.4% THD)",
            TubeParameters{ 0.22f, 0.08f, 0.80f, 0.04f, 0.20f, 1.0f, 0.0f, 0.25f, true, true, true, false, true }
        },
        {
            "12AX7 - Dual-Triode Preamp",
            "Dual-triode preamp stage: clean audiophile glow (~2.4% THD)",
            TubeParameters{ 0.15f, 0.70f, 0.18f, 0.05f, 0.00f, 1.0f, 0.0f, 0.25f, true, true, true, false, true }
        },
        {
            "2A3 - Direct-Heated Triode",
            "Direct-heated triode stage: isolated 2nd-order even harmonic (~6.6% THD)",
            TubeParameters{ 0.23f, 1.00f, 0.00f, 0.00f, 0.00f, 1.0f, 0.0f, 0.00f, false, true, true, false, true }
        },
        {
            "6L6GC - Push-Pull Beam Tetrode",
            "Push-pull beam tetrode stage: isolated 3rd-order odd harmonic (~5.3% THD)",
            TubeParameters{ 0.22f, 0.00f, 1.00f, 0.00f, 0.00f, 1.0f, 0.0f, 0.00f, false, true, true, false, true }
        },
        {
            "6SN7GT - Dual-Triode Line Stage",
            "Dual-triode line stage: ultra-subtle studio cohesion (~0.9% THD)",
            TubeParameters{ 0.11f, 0.40f, 0.35f, 0.05f, 0.05f, 0.90f, 0.0f, 0.15f, true, true, true, false, true }
        }
    };
    return presets;
}

} // namespace tubeharmonics::dsp
