#pragma once

#include "BiquadFilter.h"
#include "DCBlocker.h"
#include "Oversampler4x.h"

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace tubeharmonics::dsp {

struct TubeParameters {
    float drive = 0.38f;          // 0.0 .. 1.0 (overall harmonic distortion amount)
    float h2 = 0.85f;             // 0.0 .. 1.0 (2nd order harmonic - warm even triode)
    float h3 = 0.06f;             // 0.0 .. 1.0 (3rd order harmonic - punchy odd pentode)
    float h4 = 0.05f;             // 0.0 .. 1.0 (4th order harmonic - upper even shimmer)
    float h5 = 0.00f;             // 0.0 .. 1.0 (5th order harmonic - crisp odd edge)
    float mix = 1.0f;             // 0.0 .. 1.0 (dry/wet blend)
    float outputGainDb = 0.0f;    // -12.0 .. +12.0 dB
    float warmth = 0.35f;         // 0.0 .. 1.0 (optional tube EQ voicing amount)
    bool tubeEqEnabled = true;    // Toggle tube transformer warmth + treble roll-off
    bool autoGainEnabled = true;  // Toggle Parseval RMS auto-gain compensation
    bool oversampling4x = true;   // Toggle 4x anti-aliasing oversampling
    bool bypassed = false;        // True when master Power switch is OFF
    bool antiImdEnabled = true;   // 3-band LR4 + Miller silk harmonic sidechain to eliminate IMD crinkle
    float stage = 0.35f;          // 0.0 .. 1.0 (stereo tube pair mismatch + Mid/Side harmonic bloom)
};

struct TubePreset {
    const char* name;
    const char* description;
    TubeParameters params;
};

struct HarmonicReadout {
    float h2Level = 0.0f;         // Effective relative 2nd harmonic amplitude
    float h3Level = 0.0f;         // Effective relative 3rd harmonic amplitude
    float h4Level = 0.0f;         // Effective relative 4th harmonic amplitude
    float h5Level = 0.0f;         // Effective relative 5th harmonic amplitude
    float estimatedThdPct = 0.0f; // Analytical THD% for the current settings
};

/**
 * Optional mono tap buffers filled during process() with the exact separated
 * output components (Primary fundamental + 2nd, 3rd, 4th, 5th harmonic streams)
 * for multi-line real-time FFT spectrum visualization.
 */
struct HarmonicTapBuffers {
    float* primary = nullptr;
    float* h2 = nullptr;
    float* h3 = nullptr;
    float* h4 = nullptr;
    float* h5 = nullptr;
};

/**
 * Pure C++17 vacuum tube amplifier harmonic emulator DSP engine.
 *
 * Uses RMS-normalized orthogonal Chebyshev harmonic synthesis (T2..T5) with:
 * - Independent 2nd, 3rd, 4th, and 5th harmonic order control
 * - Real-music RMS normalization + soft unit bounding (avoids crest-factor crushing)
 * - 3-band phase-coherent Linkwitz-Riley (LR4) Anti-IMD sidechain + Miller silk harmonic filter
 * - 4x elliptic polyphase IIR oversampling (>106 dB aliasing rejection)
 * - Double-precision DC blockers stripping even-order DC offset per order
 * - Parseval-exact RMS auto-gain compensation
 * - Optional vacuum-tube transformer EQ voicing (warm low-shelf + smooth high roll-off)
 * - Stereo Tube Stage (matched-pair L/R tolerance + Mid/Side harmonic bloom, dry-signal untouched)
 * - Phase-coherent dry/wet mixing & click-free power bypass
 */
class TubeHarmonicEngine {
public:
    // Per-order maximum harmonic amplitudes at Drive=100%, Order=100%.
    // Tuned for fine-grained hi-fi control across 0-55% Drive (0-10% THD), warm vintage
    // saturation across 55-75% Drive (10-18% THD), and heavy overdrive up to ~36% THD at 100%.
    static constexpr double kMaxH2 = 0.36;
    static constexpr double kMaxH3 = 0.30;
    static constexpr double kMaxH4 = 0.22;
    static constexpr double kMaxH5 = 0.18;

    TubeHarmonicEngine() = default;

    void prepare(double sampleRate, int maxBlockSize, int numChannels);
    void reset() noexcept;

    void setParameters(const TubeParameters& params) noexcept;
    const TubeParameters& getParameters() const noexcept { return targetParams_; }

    /**
     * Process an array of channel pointers in-place (float buffers, standard DAW/AU format).
     * Optionally populates mono-averaged per-order tap buffers for live multi-line FFT display.
     */
    void process(float* const* channelData,
                 int numChannels,
                 int numSamples,
                 const HarmonicTapBuffers* taps = nullptr) noexcept;

    /**
     * Convenience overload for single-channel processing (tests / mono).
     */
    void processMono(float* samples, int numSamples) noexcept;

    /**
     * Reported processing latency in samples at the host sample rate.
     */
    int getLatencySamples() const noexcept;

    /**
     * Returns the effective oversampling factor (1, 2, or 4) for the current sample rate
     * and oversampling toggle. Automatically scales down at high sample rates (2x at 88.2/96 kHz,
     * 1x at >=176.4 kHz) so the internal nonlinear rate stays ~176.4-192 kHz without wasted CPU.
     */
    int getEffectiveOversampleFactor() const noexcept;

    /**
     * Evaluates the static unit-amplitude transfer curve y = f(x) for x in [-1, 1],
     * used by the plugin UI's real-time transfer-curve visualizer.
     */
    static double evaluateTransferCurve(double x, const TubeParameters& params) noexcept;

    /**
     * Computes effective harmonic weights and analytical THD% for UI meters.
     */
    static HarmonicReadout computeHarmonicReadout(const TubeParameters& params) noexcept;

    /**
     * Curated vacuum tube amplifier presets.
     */
    static const std::vector<TubePreset>& getFactoryPresets();

private:
    struct SampleBreakdown {
        double output = 0.0;
        double primary = 0.0;
        double h2 = 0.0;
        double h3 = 0.0;
        double h4 = 0.0;
        double h5 = 0.0;
    };

    // 4th-order Linkwitz-Riley (24 dB/oct) crossover stage: cascaded 2nd-order Butterworth pair.
    // LP and HP outputs are exactly 0 degrees in-phase at every frequency (all orders H2..H5 sum cleanly).
    struct LR4Filter {
        BiquadFilter s1;
        BiquadFilter s2;

        void setLowPass(double rate, double cutoffHz) noexcept {
            constexpr double kButterworthQ = 0.7071067811865476;
            s1.setLowPass(rate, cutoffHz, kButterworthQ);
            s2.setLowPass(rate, cutoffHz, kButterworthQ);
        }

        void setHighPass(double rate, double cutoffHz) noexcept {
            constexpr double kButterworthQ = 0.7071067811865476;
            s1.setHighPass(rate, cutoffHz, kButterworthQ);
            s2.setHighPass(rate, cutoffHz, kButterworthQ);
        }

        void reset() noexcept {
            s1.reset();
            s2.reset();
        }

        inline double processSample(double x) noexcept {
            return s2.processSample(s1.processSample(x));
        }
    };

    // Unity-magnitude 1st-order all-pass filter for subtle harmonic-only stereo phase decorrelation.
    struct FirstOrderAllpass {
        double coeff = 0.0;
        double xPrev = 0.0;
        double yPrev = 0.0;

        void setFrequency(double rate, double freqHz) noexcept {
            if (rate <= 0.0) {
                coeff = 0.0;
                return;
            }
            constexpr double kPi = 3.14159265358979323846;
            const double fc = std::clamp(freqHz, 20.0, rate * 0.45);
            const double t = std::tan(kPi * fc / rate);
            coeff = (t - 1.0) / (t + 1.0);
        }

        void reset() noexcept {
            xPrev = 0.0;
            yPrev = 0.0;
        }

        inline double processSample(double x) noexcept {
            const double y = coeff * (x - yPrev) + xPrev;
            xPrev = x;
            yPrev = y;
            return y;
        }
    };

    // Per-band dual-pole RMS^2 tracker + fast-attack peak floor (updated once per 1x host sample).
    // On steady tones peakEnv <= rRms so normalization is bit-identical to exact RMS; on fade-ins
    // and rising attacks peakEnv tracks immediately so xBand/rBand never overshoots into hard clipping.
    struct BandRmsState {
        double rmsSq1 = 0.0;
        double rmsSq2 = 0.0;
        double peakEnv = 0.0;
        int peakHoldCount = 0;

        void reset() noexcept {
            rmsSq1 = 0.0;
            rmsSq2 = 0.0;
            peakEnv = 0.0;
            peakHoldCount = 0;
        }
    };

    // Gentle 1st-order Miller-capacitance "silk" RC low-pass applied to generated harmonics ONLY.
    struct MillerSilkState {
        double h2 = 0.0;
        double h3 = 0.0;
        double h4 = 0.0;
        double h5 = 0.0;

        void reset() noexcept {
            h2 = 0.0;
            h3 = 0.0;
            h4 = 0.0;
            h5 = 0.0;
        }
    };

    struct RateDomainState {
        double rmsSq1 = 0.0;
        double rmsSq2 = 0.0;
        double peakEnv = 0.0;
        int peakHoldCount = 0;

        BandRmsState full;
        BandRmsState low;           // < 180 Hz
        BandRmsState lowMid;        // 180 Hz - 800 Hz
        BandRmsState highMid;       // 800 Hz - 2.6 kHz

        LR4Filter lowLp;            // 180 Hz LR4 LP
        LR4Filter aboveLowHp;       // 180 Hz LR4 HP
        BiquadFilter midCeilingLp;  // 2800 Hz 2nd-order Butterworth LP (shared by lowMid & highMid for 0-deg phase alignment)
        LR4Filter lowMidLp;         // 800 Hz LR4 LP
        LR4Filter highMidHp;        // 800 Hz LR4 HP

        // Consolidated linear even-order DC blockers (exact by linearity across summed bands)
        DCBlocker dcH2;
        DCBlocker dcH4;

        MillerSilkState silk;

        void prepare(double rate) noexcept {
            constexpr double kButterworthQ = 0.7071067811865476;
            lowLp.setLowPass(rate, 180.0);
            aboveLowHp.setHighPass(rate, 180.0);
            midCeilingLp.setLowPass(rate, 2800.0, kButterworthQ);
            lowMidLp.setLowPass(rate, 800.0);
            highMidHp.setHighPass(rate, 800.0);
            dcH2.prepare(rate, 10.0);
            dcH4.prepare(rate, 10.0);
            reset();
        }

        void resetCrossovers() noexcept {
            low.reset();
            lowMid.reset();
            highMid.reset();
            lowLp.reset();
            aboveLowHp.reset();
            midCeilingLp.reset();
            lowMidLp.reset();
            highMidHp.reset();
        }

        void reset() noexcept {
            rmsSq1 = 0.0;
            rmsSq2 = 0.0;
            peakEnv = 0.0;
            peakHoldCount = 0;
            full.reset();
            resetCrossovers();
            dcH2.reset();
            dcH4.reset();
            silk.reset();
        }
    };

    struct ChannelState {
        Oversampler4x oversampler;

        RateDomainState domain1x;
        RateDomainState domainOs; // Prepared at sampleRate * osFactor_ (2x or 4x)

        // Optional output Tube EQ filters (1x rate)
        BiquadFilter hpFilter;
        BiquadFilter lowShelf;
        BiquadFilter highShelf;
        double lastEqWarmth = -1.0;

        void reset() noexcept {
            oversampler.reset();
            domain1x.reset();
            domainOs.reset();
            hpFilter.reset();
            lowShelf.reset();
            highShelf.reset();
        }
    };

    struct SmoothedValues {
        double k2 = 0.0;
        double k3 = 0.0;
        double k4 = 0.0;
        double k5 = 0.0;
        double mix = 1.0;
        double outGain = 1.0;
        double autoGain = 1.0;
        double eqWarmth = 0.0;
        double antiImdBlend = 1.0;
        double stage = 0.0;
    };

    static void computeHarmonicWeights(const TubeParameters& params,
                                       double& k2, double& k3, double& k4, double& k5) noexcept;
    static double fastTanhPositive(double z) noexcept;
    static double softUnitBound(double v) noexcept;
    static double softPlateCeiling(double v) noexcept;

    static void updateBandScale(double meanSq,
                                double peakAbs,
                                double invRFull4,
                                double rmsAlpha1x,
                                double peakRelease1x,
                                int peakHoldSamples1x,
                                BandRmsState& band,
                                double& outInvRBand,
                                double& outScale) noexcept;

    static inline void evaluateChebyshev(double xBand,
                                         double invRBand,
                                         double scale,
                                         double k2, double k3, double k4, double k5,
                                         double& outH2, double& outH3, double& outH4, double& outH5) noexcept;

    template <int OsFactor, bool WriteTaps>
    void processChannelBlock(ChannelState& ch,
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
                             SmoothedValues& outEndSmoothed) noexcept;

    void updateChannelEqFilters(ChannelState& ch, double effectiveWarmth) noexcept;

    double sampleRate_ = 48000.0;
    int numChannels_ = 2;
    int osFactor_ = 4; // Adaptive oversampling multiplier when oversampling4x is enabled (4, 2, or 1)
    TubeParameters targetParams_{};
    SmoothedValues smoothed_{};
    bool firstBlock_ = true;

    double smoothCoeff_ = 0.01;
    double rmsAlpha1x_ = 0.001;
    double peakRelease1x_ = 0.9994;
    int peakHoldSamples1x_ = 480;
    double silkAlpha1x_ = 0.4;
    double silkAlphaOs_ = 0.12;

    // 1x Stereo Tube Stage state (strictly harmonic-only, zero dry-signal modification)
    BiquadFilter stageSideHp_;
    BiquadFilter stageMidHp_;
    FirstOrderAllpass stageAllpass_;
    double stageSideDelay1_ = 0.0;
    double stageSideDelay2_ = 0.0;
    std::array<std::vector<double>, 2> harmScratch_;

    std::vector<ChannelState> channels_;
};

} // namespace tubeharmonics::dsp
