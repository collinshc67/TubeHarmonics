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
    float drive = 0.20f;          // 0.0 .. 1.0 (overall harmonic distortion amount)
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
 * - 4x elliptic polyphase IIR oversampling (>106 dB aliasing rejection)
 * - Double-precision DC blockers stripping even-order DC offset per order
 * - Parseval-exact RMS auto-gain compensation
 * - Optional vacuum-tube transformer EQ voicing (warm low-shelf + smooth high roll-off)
 * - Phase-coherent dry/wet mixing & click-free power bypass
 */
class TubeHarmonicEngine {
public:
    // Per-order maximum harmonic amplitudes at Drive=100%, Order=100%.
    // Generous range from subtle audiophile warmth (low Drive) to rich tube saturation (high Drive).
    static constexpr double kMaxH2 = 0.75;
    static constexpr double kMaxH3 = 0.65;
    static constexpr double kMaxH4 = 0.45;
    static constexpr double kMaxH5 = 0.40;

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

    struct ChannelState {
        Oversampler4x oversampler;
        DCBlocker dcH2_1x;
        DCBlocker dcH4_1x;
        DCBlocker dcH2_4x;
        DCBlocker dcH4_4x;
        BiquadFilter hpFilter;
        BiquadFilter lowShelf;
        BiquadFilter highShelf;

        // Dual-pole smoothed RMS^2 tracker for ripple-free, crest-factor-resilient Chebyshev normalization
        double rmsSq1 = 0.0;
        double rmsSq2 = 0.0;

        void reset() noexcept {
            oversampler.reset();
            dcH2_1x.reset();
            dcH4_1x.reset();
            dcH2_4x.reset();
            dcH4_4x.reset();
            hpFilter.reset();
            lowShelf.reset();
            highShelf.reset();
            rmsSq1 = 0.0;
            rmsSq2 = 0.0;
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
    };

    static void computeHarmonicWeights(const TubeParameters& params,
                                       double& k2, double& k3, double& k4, double& k5) noexcept;
    static double softUnitBound(double v) noexcept;
    static double softPlateCeiling(double v) noexcept;

    SampleBreakdown processNonlinearSample(double x,
                                           ChannelState& ch,
                                           DCBlocker& dcH2,
                                           DCBlocker& dcH4,
                                           double rmsAlpha,
                                           double k2, double k3, double k4, double k5,
                                           double autoGain,
                                           double mix) noexcept;

    void updateTubeEqFilters(double effectiveWarmth) noexcept;

    double sampleRate_ = 48000.0;
    int numChannels_ = 2;
    TubeParameters targetParams_{};
    SmoothedValues smoothed_{};
    bool firstBlock_ = true;

    double smoothCoeff_ = 0.01;
    double rmsAlpha1x_ = 0.001;
    double rmsAlpha4x_ = 0.00025;

    double lastEqWarmth_ = -1.0;
    std::vector<ChannelState> channels_;
};

} // namespace tubeharmonics::dsp
