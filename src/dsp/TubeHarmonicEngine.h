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
    float drive = 0.35f;          // 0.0 .. 1.0 (overall harmonic distortion amount)
    float h2 = 0.75f;             // 0.0 .. 1.0 (2nd order harmonic - warm even triode)
    float h3 = 0.15f;             // 0.0 .. 1.0 (3rd order harmonic - punchy odd pentode)
    float h4 = 0.08f;             // 0.0 .. 1.0 (4th order harmonic - upper even shimmer)
    float h5 = 0.02f;             // 0.0 .. 1.0 (5th order harmonic - crisp odd edge)
    float mix = 1.0f;             // 0.0 .. 1.0 (dry/wet blend)
    float outputGainDb = 0.0f;    // -12.0 .. +12.0 dB
    float warmth = 0.40f;         // 0.0 .. 1.0 (optional tube EQ voicing amount)
    bool tubeEqEnabled = true;    // Toggle tube transformer warmth + treble roll-off
    bool autoGainEnabled = true;  // Toggle Parseval RMS auto-gain compensation
    bool oversampling4x = true;   // Toggle 4x anti-aliasing oversampling
};

struct TubePreset {
    const char* name;
    const char* description;
    TubeParameters params;
};

struct HarmonicReadout {
    float h2Level = 0.0f;         // Effective relative 2nd harmonic amplitude (0..1)
    float h3Level = 0.0f;         // Effective relative 3rd harmonic amplitude (0..1)
    float h4Level = 0.0f;         // Effective relative 4th harmonic amplitude (0..1)
    float h5Level = 0.0f;         // Effective relative 5th harmonic amplitude (0..1)
    float estimatedThdPct = 0.0f; // Analytical THD% for the current settings
};

/**
 * Pure C++17 vacuum tube amplifier harmonic emulator DSP engine.
 *
 * Uses envelope-normalized Chebyshev harmonic synthesis (T2..T5) with:
 * - Independent 2nd, 3rd, 4th, and 5th harmonic order control
 * - 4x elliptic polyphase IIR oversampling (>106 dB aliasing rejection)
 * - Double-precision DC blocker stripping even-order DC offset
 * - Parseval-exact RMS auto-gain compensation
 * - Optional vacuum-tube transformer EQ voicing (warm low-shelf + smooth high roll-off)
 * - Phase-coherent dry/wet mixing (zero comb filtering)
 */
class TubeHarmonicEngine {
public:
    TubeHarmonicEngine() = default;

    void prepare(double sampleRate, int maxBlockSize, int numChannels);
    void reset() noexcept;

    void setParameters(const TubeParameters& params) noexcept;
    const TubeParameters& getParameters() const noexcept { return targetParams_; }

    /**
     * Process an array of channel pointers in-place (float buffers, standard DAW/AU format).
     */
    void process(float* const* channelData, int numChannels, int numSamples) noexcept;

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
    struct ChannelState {
        Oversampler4x oversampler;
        DCBlocker dcBlocker1x;
        DCBlocker dcBlocker4x;
        BiquadFilter hpFilter;
        BiquadFilter lowShelf;
        BiquadFilter highShelf;

        // Dual-pole smoothed RMS^2 tracker + fast peak envelope for clean Chebyshev normalization
        double rmsSq1 = 0.0;
        double rmsSq2 = 0.0;
        double envPeak = 0.0;

        void reset() noexcept {
            oversampler.reset();
            dcBlocker1x.reset();
            dcBlocker4x.reset();
            hpFilter.reset();
            lowShelf.reset();
            highShelf.reset();
            rmsSq1 = 0.0;
            rmsSq2 = 0.0;
            envPeak = 0.0;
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
    static double softPlateCeiling(double v) noexcept;

    double processNonlinearSample(double x,
                                  ChannelState& ch,
                                  DCBlocker& dcBlocker,
                                  double rmsAlpha,
                                  double peakReleaseAlpha,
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
    double peakRelease1x_ = 0.999;
    double peakRelease4x_ = 0.99975;

    double lastEqWarmth_ = -1.0;
    std::vector<ChannelState> channels_;
};

} // namespace tubeharmonics::dsp
