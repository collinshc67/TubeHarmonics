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

inline double onePoleLpAlpha(double sampleRate, double cutoffHz) noexcept {
    if (sampleRate <= 0.0 || cutoffHz <= 0.0) {
        return 1.0;
    }
    constexpr double kTwoPi = 6.28318530717958647692;
    const double fc = std::clamp(cutoffHz, 20.0, sampleRate * 0.45);
    return 1.0 - std::exp(-kTwoPi * fc / sampleRate);
}
} // namespace

void TubeHarmonicEngine::prepare(double sampleRate, int maxBlockSize, int numChannels) {
    sampleRate_ = (sampleRate > 0.0) ? sampleRate : 48000.0;
    numChannels_ = std::max(1, numChannels);

    // Target ~176.4-192 kHz internal nonlinear rate when oversampling is enabled:
    //  - 44.1 / 48 kHz -> 4x (176.4 / 192 kHz)
    //  - 88.2 / 96 kHz -> 2x (176.4 / 192 kHz)
    //  - >= 176.4 kHz  -> 1x (already >= 176.4 kHz, Nyquist >= 88.2 kHz)
    if (sampleRate_ >= 170000.0) {
        osFactor_ = 1;
    } else if (sampleRate_ >= 80000.0) {
        osFactor_ = 2;
    } else {
        osFactor_ = 4;
    }

    channels_.resize(static_cast<std::size_t>(numChannels_));

    // Parameter smoothing (~15 ms at 1x host rate)
    smoothCoeff_ = onePoleAlpha(sampleRate_, 0.015);

    // Dual-pole RMS tracker updated once per 1x sample (65 ms per pole -> >75 dB ripple rejection at 100 Hz)
    rmsAlpha1x_ = onePoleAlpha(sampleRate_, 0.065);

    // Fast-attack peak floor (10 ms hold + 35 ms release) prevents RMS lag clipping during
    // fade-ins and note attacks while remaining <= steady-state RMS on sustained tones.
    peakHoldSamples1x_ = std::max(1, static_cast<int>(std::lround(sampleRate_ * 0.010)));
    peakRelease1x_ = std::exp(-1.0 / (sampleRate_ * 0.035));

    // Gentle 1st-order Miller capacitance "silk" RC low-pass on generated harmonics ONLY (4.2 kHz)
    constexpr double kMillerSilkHz = 4200.0;
    silkAlpha1x_ = onePoleLpAlpha(sampleRate_, kMillerSilkHz);
    silkAlphaOs_ = onePoleLpAlpha(sampleRate_ * static_cast<double>(osFactor_), kMillerSilkHz);

    // Stereo Tube Stage filters (1x rate, applied strictly to harmonic delta so dry audio & sub-bass stay untouched)
    constexpr double kButterworthQ = 0.7071067811865476;
    stageSideHp_.setHighPass(sampleRate_, 120.0, kButterworthQ);
    stageMidHp_.setHighPass(sampleRate_, 250.0, kButterworthQ);
    stageAllpass_.setFrequency(sampleRate_, 1400.0);
    stageSideHp_.reset();
    stageMidHp_.reset();
    stageAllpass_.reset();
    stageSideDelay1_ = 0.0;
    stageSideDelay2_ = 0.0;

    const std::size_t scratchLen = static_cast<std::size_t>(std::max(maxBlockSize, 4096));
    harmScratch_[0].assign(scratchLen, 0.0);
    harmScratch_[1].assign(scratchLen, 0.0);

    const double osRate = sampleRate_ * static_cast<double>(osFactor_);
    const double effMix = targetParams_.bypassed ? 0.0 : static_cast<double>(targetParams_.mix);
    const double initWarmth = targetParams_.tubeEqEnabled ? static_cast<double>(targetParams_.warmth) * effMix : 0.0;

    for (auto& ch : channels_) {
        ch.domain1x.prepare(sampleRate_);
        ch.domainOs.prepare(osRate);
        ch.lastEqWarmth = -1.0;
        ch.reset();
        updateChannelEqFilters(ch, initWarmth);
    }

    firstBlock_ = true;
}

void TubeHarmonicEngine::reset() noexcept {
    for (auto& ch : channels_) {
        ch.reset();
    }
    stageSideHp_.reset();
    stageMidHp_.reset();
    stageAllpass_.reset();
    stageSideDelay1_ = 0.0;
    stageSideDelay2_ = 0.0;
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
    targetParams_.stage = std::clamp(params.stage, 0.0f, 1.0f);
}

void TubeHarmonicEngine::computeHarmonicWeights(const TubeParameters& params,
                                                double& k2, double& k3, double& k4, double& k5) noexcept {
    const double drive = std::clamp(static_cast<double>(params.drive), 0.0, 1.0);
    // Smooth quadratic drive taper: ultra-fine hi-fi resolution (0-10% THD) across 0-55% Drive,
    // warm vintage saturation (10-18% THD) across 55-75%, and bold overdrive up to ~36% THD at 100%.
    const double driveCurve = drive * drive;

    k2 = driveCurve * static_cast<double>(params.h2) * kMaxH2;
    k3 = driveCurve * static_cast<double>(params.h3) * kMaxH3;
    k4 = driveCurve * static_cast<double>(params.h4) * kMaxH4;
    k5 = driveCurve * static_cast<double>(params.h5) * kMaxH5;
}

inline double TubeHarmonicEngine::fastTanhPositive(double z) noexcept {
    // Padé [7/6] rational approximation for z >= 0: max error < 1.3e-5, ~5x faster than libm std::tanh.
    if (z >= 6.0) {
        return 1.0;
    }
    const double z2 = z * z;
    return z * (135135.0 + z2 * (17325.0 + z2 * (378.0 + z2)))
             / (135135.0 + z2 * (62370.0 + z2 * (3150.0 + z2 * 28.0)));
}

inline double TubeHarmonicEngine::softUnitBound(double v) noexcept {
    // Strictly linear up to 0.992 (preserves >65 dB Chebyshev harmonic isolation on steady tones),
    // with a 4x wider, smoother knee (kHead = 0.06) so sharp percussive spikes
    // round smoothly instead of injecting crinkly high-order odd bursts.
    constexpr double kKnee = 0.992;
    constexpr double kHead = 0.06;
    constexpr double kInvHead = 1.0 / kHead;
    const double absV = std::abs(v);
    if (absV <= kKnee) {
        return v;
    }
    const double shaped = kKnee + kHead * fastTanhPositive((absV - kKnee) * kInvHead);
    return (v >= 0.0) ? shaped : -shaped;
}

inline double TubeHarmonicEngine::softPlateCeiling(double v) noexcept {
    // High-headroom safety ceiling: linear up to 0.97 (-0.26 dBFS) so loud streaming
    // masters pass cleanly without rubbing against the ceiling, while still catching
    // hot peaks smoothly below 0 dBFS.
    constexpr double kKnee = 0.97;
    constexpr double kHeadroom = 1.0 - kKnee;
    constexpr double kInvHeadroom = 1.0 / kHeadroom;
    const double absV = std::abs(v);
    if (absV <= kKnee) {
        return v;
    }
    const double shaped = kKnee + kHeadroom * fastTanhPositive((absV - kKnee) * kInvHeadroom);
    return (v >= 0.0) ? shaped : -shaped;
}

inline void TubeHarmonicEngine::updateBandScale(double meanSq,
                                                double peakAbs,
                                                double invRFull4,
                                                double rmsAlpha1x,
                                                double peakRelease1x,
                                                int peakHoldSamples1x,
                                                BandRmsState& band,
                                                double& outInvRBand,
                                                double& outScale) noexcept {
    // Per-band dual-pole RMS^2 tracker + fast-attack peak floor (hoisted to 1x host rate):
    //  - Steady tones: peakEnv <= rRms, so rBand == rRms with exact Chebyshev orthogonality.
    //  - Fade-ins & attacks: peakEnv tracks immediately so |xBand / rBand| never overshoots into
    //    hard clipping, eliminating momentary high-order harmonic bursts.
    band.rmsSq1 += rmsAlpha1x * (meanSq - band.rmsSq1);
    band.rmsSq2 += rmsAlpha1x * (band.rmsSq1 - band.rmsSq2);

    if (peakAbs >= band.peakEnv) {
        band.peakEnv = peakAbs;
        band.peakHoldCount = peakHoldSamples1x;
    } else if (band.peakHoldCount > 0) {
        --band.peakHoldCount;
    } else {
        band.peakEnv *= peakRelease1x;
    }

    const double rRms = std::sqrt(2.0 * std::max(0.0, band.rmsSq2));
    const double rBand = std::max(std::max(rRms, band.peakEnv), 1.0e-6);
    outInvRBand = 1.0 / rBand;
    const double gate = rBand / (rBand + 1.0e-4);
    const double bandPresence = std::min(1.0, rBand * invRFull4);
    outScale = rBand * gate * bandPresence * bandPresence;
}

inline void TubeHarmonicEngine::evaluateChebyshev(double xBand,
                                                  double invRBand,
                                                  double scale,
                                                  double k2, double k3, double k4, double k5,
                                                  double& outH2, double& outH3, double& outH4, double& outH5) noexcept {
    const double u = softUnitBound(xBand * invRBand);
    const double u2 = u * u;
    const double u3 = u2 * u;

    outH2 = (k2 > 1.0e-7) ? (k2 * (2.0 * u2) * scale) : 0.0;
    outH3 = (k3 > 1.0e-7) ? (k3 * (3.0 * u - 4.0 * u3) * scale) : 0.0;
    outH4 = (k4 > 1.0e-7) ? (k4 * (8.0 * u2 * u2 - 8.0 * u2) * scale) : 0.0;
    outH5 = (k5 > 1.0e-7) ? (k5 * (16.0 * u3 * u2 - 20.0 * u3 + 5.0 * u) * scale) : 0.0;
}

void TubeHarmonicEngine::updateChannelEqFilters(ChannelState& ch, double effectiveWarmth) noexcept {
    if (std::abs(effectiveWarmth - ch.lastEqWarmth) < 1.0e-4) {
        return;
    }
    ch.lastEqWarmth = effectiveWarmth;

    if (effectiveWarmth <= 1.0e-4) {
        ch.hpFilter.setIdentity();
        ch.lowShelf.setIdentity();
        ch.highShelf.setIdentity();
        return;
    }

    // Classic vacuum-tube output transformer + Miller capacitance voicing:
    //  - Sub-sonic transformer tightening at 20 Hz
    //  - Warm low-mid fullness shelf around 130 Hz (up to +3.5 dB)
    //  - Velvety high-frequency roll-off shelf above 8.0 kHz (down to -3.5 dB)
    const double lowBoostDb = 3.5 * effectiveWarmth;
    const double highCutDb = -3.5 * effectiveWarmth;

    if (effectiveWarmth > 0.05) {
        ch.hpFilter.setHighPass(sampleRate_, 20.0, 0.7071067811865476);
    } else {
        ch.hpFilter.setIdentity();
    }
    ch.lowShelf.setLowShelf(sampleRate_, 130.0, lowBoostDb, 0.70);
    ch.highShelf.setHighShelf(sampleRate_, 8000.0, highCutDb, 0.65);
}

template <int OsFactor, bool WriteTaps>
void TubeHarmonicEngine::processChannelBlock(ChannelState& ch,
                                             float* channelSamples,
                                             int numSamples,
                                             const SmoothedValues& startSmoothed,
                                             const SmoothedValues& targetSmoothed,
                                             bool isSteady,
                                             const HarmonicTapBuffers* taps,
                                             int channelIndex,
                                             int activeChannels,
                                             double invChannels,
                                             double* harmDeltaOut,
                                             SmoothedValues& outEndSmoothed) noexcept {
    SmoothedValues s = startSmoothed;
    RateDomainState& dom = (OsFactor > 1) ? ch.domainOs : ch.domain1x;
    const double silkAlpha = (OsFactor > 1) ? silkAlphaOs_ : silkAlpha1x_;
    constexpr double invOs = 1.0 / static_cast<double>(OsFactor);
    const bool firstChannel = (channelIndex == 0);
    const double lrSign = (activeChannels >= 2) ? ((channelIndex == 0) ? 1.0 : -1.0) : 0.0;

    if (isSteady) {
        updateChannelEqFilters(ch, s.eqWarmth);

        // Fast bypass path (Power OFF or Mix=0% once settled): preserve exact oversampler
        // phase & latency while skipping all crossover, RMS, Chebyshev, and DC-blocker math.
        if (s.mix < 1.0e-6) {
            const bool applyEq = s.eqWarmth > 1.0e-4;
            const double outGain = s.outGain;
            const double tapScale = invChannels * outGain;

            for (int n = 0; n < numSamples; ++n) {
                double x = static_cast<double>(channelSamples[n]);
                if (!std::isfinite(x)) {
                    x = 0.0;
                }

                double y = x;
                if constexpr (OsFactor == 4) {
                    std::array<double, 4> buf4x{};
                    ch.oversampler.upsample(x, buf4x);
                    y = ch.oversampler.downsample(buf4x);
                } else if constexpr (OsFactor == 2) {
                    std::array<double, 2> buf2x{};
                    ch.oversampler.upsample2x(x, buf2x);
                    y = ch.oversampler.downsample2x(buf2x);
                }

                if (applyEq) {
                    y = ch.hpFilter.processSample(y);
                    y = ch.lowShelf.processSample(y);
                    y = ch.highShelf.processSample(y);
                }

                const double outSample = y * outGain;
                channelSamples[n] = static_cast<float>((std::abs(outSample) < 1.0e-20) ? 0.0 : outSample);
                if (harmDeltaOut != nullptr) {
                    harmDeltaOut[n] = 0.0;
                }

                if constexpr (WriteTaps) {
                    const float pTap = static_cast<float>(y * tapScale);
                    if (firstChannel) {
                        taps->primary[n] = pTap;
                        taps->h2[n] = 0.0f;
                        taps->h3[n] = 0.0f;
                        taps->h4[n] = 0.0f;
                        taps->h5[n] = 0.0f;
                    } else {
                        taps->primary[n] += pTap;
                    }
                }
            }
            outEndSmoothed = s;
            return;
        }
    }

    for (int n = 0; n < numSamples; ++n) {
        if (!isSteady) {
            const bool prevRawOnly = (s.antiImdBlend <= 1.0e-5);
            s.k2 += smoothCoeff_ * (targetSmoothed.k2 - s.k2);
            s.k3 += smoothCoeff_ * (targetSmoothed.k3 - s.k3);
            s.k4 += smoothCoeff_ * (targetSmoothed.k4 - s.k4);
            s.k5 += smoothCoeff_ * (targetSmoothed.k5 - s.k5);
            s.mix += smoothCoeff_ * (targetSmoothed.mix - s.mix);
            s.outGain += smoothCoeff_ * (targetSmoothed.outGain - s.outGain);
            s.autoGain += smoothCoeff_ * (targetSmoothed.autoGain - s.autoGain);
            s.eqWarmth += smoothCoeff_ * (targetSmoothed.eqWarmth - s.eqWarmth);
            s.antiImdBlend += smoothCoeff_ * (targetSmoothed.antiImdBlend - s.antiImdBlend);
            s.stage += smoothCoeff_ * (targetSmoothed.stage - s.stage);

            if (prevRawOnly && s.antiImdBlend > 1.0e-5) {
                dom.resetCrossovers();
            }

            if ((n & 15) == 0) {
                updateChannelEqFilters(ch, s.eqWarmth);
            }
        }

        // Subtle matched-pair L/R tube tolerance when Stereo Stage > 0 (zero effect when stage == 0 or mono)
        const double evenTol = 1.0 + lrSign * 0.10 * s.stage;
        const double oddTol  = 1.0 - lrSign * 0.08 * s.stage;
        const double k2Eff = s.k2 * evenTol;
        const double k3Eff = s.k3 * oddTol;
        const double k4Eff = s.k4 * evenTol;
        const double k5Eff = s.k5 * oddTol;

        double x = static_cast<double>(channelSamples[n]);
        if (!std::isfinite(x)) {
            x = 0.0;
        }

        std::array<double, OsFactor> buf{};
        if constexpr (OsFactor == 4) {
            ch.oversampler.upsample(x, buf);
        } else if constexpr (OsFactor == 2) {
            ch.oversampler.upsample2x(x, buf);
        } else {
            buf[0] = x;
        }

        // Update shared dual-pole full-band RMS^2 + peak floor once per 1x host sample
        double fullSqSum = 0.0;
        double fullPeakAbs = 0.0;
        for (int i = 0; i < OsFactor; ++i) {
            const double si = buf[static_cast<std::size_t>(i)];
            fullSqSum += si * si;
            fullPeakAbs = std::max(fullPeakAbs, std::abs(si));
        }
        const double fullMeanSq = fullSqSum * invOs;
        dom.rmsSq1 += rmsAlpha1x_ * (fullMeanSq - dom.rmsSq1);
        dom.rmsSq2 += rmsAlpha1x_ * (dom.rmsSq1 - dom.rmsSq2);
        if (fullPeakAbs >= dom.peakEnv) {
            dom.peakEnv = fullPeakAbs;
            dom.peakHoldCount = peakHoldSamples1x_;
        } else if (dom.peakHoldCount > 0) {
            --dom.peakHoldCount;
        } else {
            dom.peakEnv *= peakRelease1x_;
        }

        const double rFullRms = std::sqrt(2.0 * std::max(0.0, dom.rmsSq2));
        const double rFull = std::max(std::max(rFullRms, dom.peakEnv), 1.0e-6);
        const double invRFull4 = 4.0 / rFull;

        const bool needAntiImd = (s.antiImdBlend > 1.0e-5);
        const bool needRaw = (s.antiImdBlend < 1.0 - 1.0e-5);
        const bool hasH2 = (k2Eff > 1.0e-7);
        const bool hasH4 = (k4Eff > 1.0e-7);

        std::array<double, OsFactor> xLow{};
        std::array<double, OsFactor> xLowMid{};
        std::array<double, OsFactor> xHighMid{};
        double invRLow = 1.0, scaleLow = 0.0;
        double invRLowMid = 1.0, scaleLowMid = 0.0;
        double invRHighMid = 1.0, scaleHighMid = 0.0;

        if (needAntiImd) {
            double lowSq = 0.0, lowPeak = 0.0;
            double lowMidSq = 0.0, lowMidPeak = 0.0;
            double highMidSq = 0.0, highMidPeak = 0.0;
            for (int i = 0; i < OsFactor; ++i) {
                const std::size_t idx = static_cast<std::size_t>(i);
                const double si = buf[idx];
                const double xl = dom.lowLp.processSample(si);
                const double xMidTotal = dom.midCeilingLp.processSample(dom.aboveLowHp.processSample(si));
                const double xlm = dom.lowMidLp.processSample(xMidTotal);
                const double xhm = dom.highMidHp.processSample(xMidTotal);
                xLow[idx] = xl;
                xLowMid[idx] = xlm;
                xHighMid[idx] = xhm;
                lowSq += xl * xl;
                lowPeak = std::max(lowPeak, std::abs(xl));
                lowMidSq += xlm * xlm;
                lowMidPeak = std::max(lowMidPeak, std::abs(xlm));
                highMidSq += xhm * xhm;
                highMidPeak = std::max(highMidPeak, std::abs(xhm));
            }
            updateBandScale(lowSq * invOs,     lowPeak,     invRFull4, rmsAlpha1x_, peakRelease1x_, peakHoldSamples1x_, dom.low,     invRLow,     scaleLow);
            updateBandScale(lowMidSq * invOs,  lowMidPeak,  invRFull4, rmsAlpha1x_, peakRelease1x_, peakHoldSamples1x_, dom.lowMid,  invRLowMid,  scaleLowMid);
            updateBandScale(highMidSq * invOs, highMidPeak, invRFull4, rmsAlpha1x_, peakRelease1x_, peakHoldSamples1x_, dom.highMid, invRHighMid, scaleHighMid);
        }

        double invRFullBand = 1.0, scaleFull = 0.0;
        if (needRaw) {
            updateBandScale(fullMeanSq, fullPeakAbs, invRFull4, rmsAlpha1x_, peakRelease1x_, peakHoldSamples1x_, dom.full, invRFullBand, scaleFull);
        }

        double pAvg = 0.0, h2Avg = 0.0, h3Avg = 0.0, h4Avg = 0.0, h5Avg = 0.0;
        double harmAvg = 0.0;
        const double primaryScale = 1.0 - s.mix + s.mix * s.autoGain;
        const double harmScale = s.mix * s.autoGain;

        for (int i = 0; i < OsFactor; ++i) {
            const std::size_t idx = static_cast<std::size_t>(i);
            const double si = buf[idx];

            double raw2 = 0.0, raw3 = 0.0, raw4 = 0.0, raw5 = 0.0;
            if (needAntiImd && !needRaw) {
                double l2, l3, l4, l5;
                double lm2, lm3, lm4, lm5;
                double hm2, hm3, hm4, hm5;
                evaluateChebyshev(xLow[idx],     invRLow,     scaleLow,     k2Eff, k3Eff, k4Eff, k5Eff, l2,  l3,  l4,  l5);
                evaluateChebyshev(xLowMid[idx],  invRLowMid,  scaleLowMid,  k2Eff, k3Eff, k4Eff, k5Eff, lm2, lm3, lm4, lm5);
                evaluateChebyshev(xHighMid[idx], invRHighMid, scaleHighMid, k2Eff, k3Eff, k4Eff, k5Eff, hm2, hm3, hm4, hm5);
                raw2 = l2 + lm2 + hm2;
                raw3 = l3 + lm3 + hm3;
                raw4 = l4 + lm4 + hm4;
                raw5 = l5 + lm5 + hm5;
            } else if (needRaw && !needAntiImd) {
                evaluateChebyshev(si, invRFullBand, scaleFull, k2Eff, k3Eff, k4Eff, k5Eff, raw2, raw3, raw4, raw5);
            } else {
                // Click-free ~15 ms crossfade when toggling Anti-IMD A/B
                double l2, l3, l4, l5;
                double lm2, lm3, lm4, lm5;
                double hm2, hm3, hm4, hm5;
                double f2, f3, f4, f5;
                evaluateChebyshev(xLow[idx],     invRLow,     scaleLow,     k2Eff, k3Eff, k4Eff, k5Eff, l2,  l3,  l4,  l5);
                evaluateChebyshev(xLowMid[idx],  invRLowMid,  scaleLowMid,  k2Eff, k3Eff, k4Eff, k5Eff, lm2, lm3, lm4, lm5);
                evaluateChebyshev(xHighMid[idx], invRHighMid, scaleHighMid, k2Eff, k3Eff, k4Eff, k5Eff, hm2, hm3, hm4, hm5);
                evaluateChebyshev(si,            invRFullBand, scaleFull,   k2Eff, k3Eff, k4Eff, k5Eff, f2,  f3,  f4,  f5);
                const double w = s.antiImdBlend;
                const double iw = 1.0 - w;
                raw2 = iw * f2 + w * (l2 + lm2 + hm2);
                raw3 = iw * f3 + w * (l3 + lm3 + hm3);
                raw4 = iw * f4 + w * (l4 + lm4 + hm4);
                raw5 = iw * f5 + w * (l5 + lm5 + hm5);
            }

            // Consolidated linear DC blockers (exact by linearity across summed bands)
            double dc2 = 0.0;
            if (hasH2) {
                dc2 = dom.dcH2.processSample(raw2);
            } else {
                dom.dcH2.reset();
            }

            double dc4 = 0.0;
            if (hasH4) {
                dc4 = dom.dcH4.processSample(raw4);
            } else {
                dom.dcH4.reset();
            }

            double d2 = dc2;
            double d3 = raw3;
            double d4 = dc4;
            double d5 = raw5;

            if (needAntiImd) {
                dom.silk.h2 += silkAlpha * (dc2 - dom.silk.h2);
                dom.silk.h3 += silkAlpha * (raw3 - dom.silk.h3);
                dom.silk.h4 += silkAlpha * (dc4 - dom.silk.h4);
                dom.silk.h5 += silkAlpha * (raw5 - dom.silk.h5);

                if (!needRaw) {
                    d2 = dom.silk.h2;
                    d3 = dom.silk.h3;
                    d4 = dom.silk.h4;
                    d5 = dom.silk.h5;
                } else {
                    const double w = s.antiImdBlend;
                    d2 = dc2  + w * (dom.silk.h2 - dc2);
                    d3 = raw3 + w * (dom.silk.h3 - raw3);
                    d4 = dc4  + w * (dom.silk.h4 - dc4);
                    d5 = raw5 + w * (dom.silk.h5 - raw5);
                }
            }

            const double harmDelta = d2 + d3 + d4 + d5;
            const double wet = softPlateCeiling((si + harmDelta) * s.autoGain);
            buf[idx] = si + s.mix * (wet - si);

            if (harmDeltaOut != nullptr) {
                harmAvg += harmDelta * harmScale;
            }

            if constexpr (WriteTaps) {
                pAvg  += si * primaryScale;
                h2Avg += d2 * harmScale;
                h3Avg += d3 * harmScale;
                h4Avg += d4 * harmScale;
                h5Avg += d5 * harmScale;
            }
        }

        double y = buf[0];
        if constexpr (OsFactor == 4) {
            y = ch.oversampler.downsample(buf);
        } else if constexpr (OsFactor == 2) {
            y = ch.oversampler.downsample2x(buf);
        }

        if (s.eqWarmth > 1.0e-4) {
            y = ch.hpFilter.processSample(y);
            y = ch.lowShelf.processSample(y);
            y = ch.highShelf.processSample(y);
        }

        y *= s.outGain;
        if (std::abs(y) < 1.0e-20) {
            y = 0.0;
        }
        channelSamples[n] = static_cast<float>(y);

        if (harmDeltaOut != nullptr) {
            harmDeltaOut[n] = harmAvg * invOs * s.outGain;
        }

        if constexpr (WriteTaps) {
            const double tapScale = invChannels * invOs * s.outGain;
            const float tp = static_cast<float>(pAvg  * tapScale);
            const float t2 = static_cast<float>(h2Avg * tapScale);
            const float t3 = static_cast<float>(h3Avg * tapScale);
            const float t4 = static_cast<float>(h4Avg * tapScale);
            const float t5 = static_cast<float>(h5Avg * tapScale);
            if (firstChannel) {
                taps->primary[n] = tp;
                taps->h2[n]      = t2;
                taps->h3[n]      = t3;
                taps->h4[n]      = t4;
                taps->h5[n]      = t5;
            } else {
                taps->primary[n] += tp;
                taps->h2[n]      += t2;
                taps->h3[n]      += t3;
                taps->h4[n]      += t4;
                taps->h5[n]      += t5;
            }
        }
    }

    outEndSmoothed = s;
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

    SmoothedValues target{};
    computeHarmonicWeights(targetParams_, target.k2, target.k3, target.k4, target.k5);

    const double harmonicEnergy = target.k2 * target.k2 + target.k3 * target.k3
                                + target.k4 * target.k4 + target.k5 * target.k5;
    target.autoGain = targetParams_.autoGainEnabled
                          ? (1.0 / std::sqrt(1.0 + harmonicEnergy))
                          : 1.0;
    target.mix = targetParams_.bypassed ? 0.0 : static_cast<double>(targetParams_.mix);
    target.outGain = targetParams_.bypassed
                         ? 1.0
                         : dbToLinear(static_cast<double>(targetParams_.outputGainDb));
    target.eqWarmth = (targetParams_.tubeEqEnabled && !targetParams_.bypassed)
                          ? static_cast<double>(targetParams_.warmth) * target.mix
                          : 0.0;
    target.antiImdBlend = targetParams_.antiImdEnabled ? 1.0 : 0.0;
    target.stage = targetParams_.bypassed ? 0.0 : static_cast<double>(targetParams_.stage);

    if (firstBlock_) {
        smoothed_ = target;
        firstBlock_ = false;
    }

    constexpr double kEps = 1.0e-7;
    const bool isSteady =
        std::abs(target.k2 - smoothed_.k2) < kEps &&
        std::abs(target.k3 - smoothed_.k3) < kEps &&
        std::abs(target.k4 - smoothed_.k4) < kEps &&
        std::abs(target.k5 - smoothed_.k5) < kEps &&
        std::abs(target.mix - smoothed_.mix) < kEps &&
        std::abs(target.outGain - smoothed_.outGain) < kEps &&
        std::abs(target.autoGain - smoothed_.autoGain) < kEps &&
        std::abs(target.eqWarmth - smoothed_.eqWarmth) < kEps &&
        std::abs(target.antiImdBlend - smoothed_.antiImdBlend) < kEps &&
        std::abs(target.stage - smoothed_.stage) < kEps;

    if (isSteady) {
        smoothed_ = target;
    }

    const int effOs = getEffectiveOversampleFactor();
    const bool writeTaps = (taps != nullptr && taps->primary != nullptr && taps->h2 != nullptr
                            && taps->h3 != nullptr && taps->h4 != nullptr && taps->h5 != nullptr);
    const double invChannels = 1.0 / static_cast<double>(activeChannels);

    const bool useStage = (activeChannels >= 2)
                          && (smoothed_.stage > 1.0e-5 || target.stage > 1.0e-5)
                          && (smoothed_.mix > 1.0e-6 || target.mix > 1.0e-6)
                          && !harmScratch_[0].empty() && !harmScratch_[1].empty();

    const int maxChunk = useStage
                             ? static_cast<int>(std::min(harmScratch_[0].size(), harmScratch_[1].size()))
                             : numSamples;

    for (int offset = 0; offset < numSamples; offset += maxChunk) {
        const int chunkLen = std::min(maxChunk, numSamples - offset);
        const SmoothedValues chunkStart = smoothed_;
        SmoothedValues chunkEnd = smoothed_;

        HarmonicTapBuffers chunkTaps{};
        if (writeTaps) {
            chunkTaps.primary = taps->primary + offset;
            chunkTaps.h2      = taps->h2 + offset;
            chunkTaps.h3      = taps->h3 + offset;
            chunkTaps.h4      = taps->h4 + offset;
            chunkTaps.h5      = taps->h5 + offset;
        }

        auto dispatchChannel = [&](int chIdx) {
            auto& ch = channels_[static_cast<std::size_t>(chIdx)];
            double* harmOut = (useStage && chIdx < 2) ? harmScratch_[static_cast<std::size_t>(chIdx)].data() : nullptr;
            float* samplesPtr = channelData[chIdx] + offset;
            const HarmonicTapBuffers* tapPtr = writeTaps ? &chunkTaps : nullptr;

            if (effOs == 4) {
                if (writeTaps) {
                    processChannelBlock<4, true>(ch, samplesPtr, chunkLen, chunkStart, target, isSteady, tapPtr, chIdx, activeChannels, invChannels, harmOut, chunkEnd);
                } else {
                    processChannelBlock<4, false>(ch, samplesPtr, chunkLen, chunkStart, target, isSteady, nullptr, chIdx, activeChannels, invChannels, harmOut, chunkEnd);
                }
            } else if (effOs == 2) {
                if (writeTaps) {
                    processChannelBlock<2, true>(ch, samplesPtr, chunkLen, chunkStart, target, isSteady, tapPtr, chIdx, activeChannels, invChannels, harmOut, chunkEnd);
                } else {
                    processChannelBlock<2, false>(ch, samplesPtr, chunkLen, chunkStart, target, isSteady, nullptr, chIdx, activeChannels, invChannels, harmOut, chunkEnd);
                }
            } else {
                if (writeTaps) {
                    processChannelBlock<1, true>(ch, samplesPtr, chunkLen, chunkStart, target, isSteady, tapPtr, chIdx, activeChannels, invChannels, harmOut, chunkEnd);
                } else {
                    processChannelBlock<1, false>(ch, samplesPtr, chunkLen, chunkStart, target, isSteady, nullptr, chIdx, activeChannels, invChannels, harmOut, chunkEnd);
                }
            }
        };

        for (int chIdx = 0; chIdx < activeChannels; ++chIdx) {
            dispatchChannel(chIdx);
        }

        // 1x Stereo Tube Stage post-pass (strictly harmonic-only, zero dry-signal modification, 100% mono-compatible)
        if (useStage) {
            float* ch0 = channelData[0] + offset;
            float* ch1 = channelData[1] + offset;
            const double* hBuf0 = harmScratch_[0].data();
            const double* hBuf1 = harmScratch_[1].data();
            double st = chunkStart.stage;

            for (int n = 0; n < chunkLen; ++n) {
                if (!isSteady) {
                    st += smoothCoeff_ * (target.stage - st);
                }
                const double hL = hBuf0[n];
                const double hR = hBuf1[n];
                const double hMid  = 0.5 * (hL + hR);
                const double hSide = 0.5 * (hL - hR);

                // Align 1x Side harmonic stream with oversampler downsample group delay
                double hSideAligned = hSide;
                if (effOs == 4) {
                    hSideAligned = stageSideDelay2_;
                    stageSideDelay2_ = stageSideDelay1_;
                    stageSideDelay1_ = hSide;
                } else if (effOs == 2) {
                    hSideAligned = stageSideDelay1_;
                    stageSideDelay1_ = hSide;
                }

                // Keep sub-bass (<120 Hz) tight & mono; add silky Side harmonic bloom + quadrature all-pass halo
                const double hSideClean = stageSideHp_.processSample(hSideAligned);
                const double hMidAir    = stageMidHp_.processSample(hMid);
                const double halo       = stageAllpass_.processSample(hMidAir);

                const double sideDelta = st * (1.15 * hSideClean + 0.42 * halo);
                if (std::abs(sideDelta) > 1.0e-20) {
                    ch0[n] = static_cast<float>(softPlateCeiling(static_cast<double>(ch0[n]) + sideDelta));
                    ch1[n] = static_cast<float>(softPlateCeiling(static_cast<double>(ch1[n]) - sideDelta));
                }
            }
        }

        smoothed_ = chunkEnd;
    }
}

void TubeHarmonicEngine::processMono(float* samples, int numSamples) noexcept {
    if (samples == nullptr || numSamples <= 0) {
        return;
    }
    float* ptrs[1] = { samples };
    process(ptrs, 1, numSamples);
}

int TubeHarmonicEngine::getEffectiveOversampleFactor() const noexcept {
    return targetParams_.oversampling4x ? osFactor_ : 1;
}

int TubeHarmonicEngine::getLatencySamples() const noexcept {
    const int effOs = getEffectiveOversampleFactor();
    if (effOs == 4) {
        return static_cast<int>(std::lround(Oversampler4x::getLatencySamples()));
    }
    if (effOs == 2) {
        return static_cast<int>(std::lround(Oversampler4x::getLatencySamples2x()));
    }
    return 0;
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
            "Single-ended triode stage: silky 2nd-harmonic warmth (~4.4% THD)",
            TubeParameters{ 0.38f, 0.85f, 0.06f, 0.05f, 0.00f, 1.0f, 0.0f, 0.35f, true, true, true, false, true, 0.35f }
        },
        {
            "EL34 - Single-Ended Pentode",
            "Single-ended pentode stage: balanced 2nd & 3rd presence (~5.2% THD)",
            TubeParameters{ 0.44f, 0.45f, 0.70f, 0.15f, 0.10f, 1.0f, 0.0f, 0.30f, true, true, true, false, true, 0.35f }
        },
        {
            "KT88 - Push-Pull Tetrode",
            "Push-pull beam tetrode stage: tight odd harmonics (~4.3% THD)",
            TubeParameters{ 0.42f, 0.08f, 0.80f, 0.04f, 0.20f, 1.0f, 0.0f, 0.25f, true, true, true, false, true, 0.30f }
        },
        {
            "12AX7 - Dual-Triode Preamp",
            "Dual-triode preamp stage: clean audiophile glow (~2.3% THD)",
            TubeParameters{ 0.30f, 0.70f, 0.18f, 0.05f, 0.00f, 1.0f, 0.0f, 0.25f, true, true, true, false, true, 0.35f }
        },
        {
            "2A3 - Direct-Heated Triode",
            "Direct-heated triode stage: isolated 2nd-order even harmonic (~6.7% THD)",
            TubeParameters{ 0.43f, 1.00f, 0.00f, 0.00f, 0.00f, 1.0f, 0.0f, 0.00f, false, true, true, false, true, 0.00f }
        },
        {
            "6L6GC - Push-Pull Beam Tetrode",
            "Push-pull beam tetrode stage: isolated 3rd-order odd harmonic (~5.3% THD)",
            TubeParameters{ 0.42f, 0.00f, 1.00f, 0.00f, 0.00f, 1.0f, 0.0f, 0.00f, false, true, true, false, true, 0.00f }
        },
        {
            "6SN7GT - Dual-Triode Line Stage",
            "Dual-triode line stage: ultra-subtle studio cohesion (~0.9% THD)",
            TubeParameters{ 0.24f, 0.40f, 0.35f, 0.05f, 0.05f, 0.90f, 0.0f, 0.15f, true, true, true, false, true, 0.40f }
        }
    };
    return presets;
}

} // namespace tubeharmonics::dsp
