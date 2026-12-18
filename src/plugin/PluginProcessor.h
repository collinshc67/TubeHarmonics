#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_dsp/juce_dsp.h>

#include "dsp/TubeHarmonicEngine.h"

#include <array>
#include <atomic>

namespace tubeharmonics {

namespace ParamIDs {
inline constexpr const char* drive        = "drive";
inline constexpr const char* h2           = "h2";
inline constexpr const char* h3           = "h3";
inline constexpr const char* h4           = "h4";
inline constexpr const char* h5           = "h5";
inline constexpr const char* mix          = "mix";
inline constexpr const char* outputGain   = "outputGain";
inline constexpr const char* warmth       = "warmth";
inline constexpr const char* tubeEq       = "tubeEq";
inline constexpr const char* autoGain     = "autoGain";
inline constexpr const char* oversample4x = "oversample4x";
inline constexpr const char* power        = "power";
inline constexpr const char* antiImd      = "antiImd";
inline constexpr const char* stage        = "stage";
} // namespace ParamIDs

class TubeHarmonicsAudioProcessor final : public juce::AudioProcessor,
                                          private juce::AsyncUpdater {
public:
    TubeHarmonicsAudioProcessor();
    ~TubeHarmonicsAudioProcessor() override;

    void prepareToPlay(double sampleRate, int samplesPerBlock) override;
    void releaseResources() override;

    bool isBusesLayoutSupported(const BusesLayout& layouts) const override;
    using juce::AudioProcessor::processBlock;
    void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }

    const juce::String getName() const override { return JucePlugin_Name; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    bool isMidiEffect() const override { return false; }
    double getTailLengthSeconds() const override { return 0.02; }

    int getNumPrograms() override;
    int getCurrentProgram() override;
    void setCurrentProgram(int index) override;
    const juce::String getProgramName(int index) override;
    void changeProgramName(int index, const juce::String& newName) override;

    void getStateInformation(juce::MemoryBlock& destData) override;
    void setStateInformation(const void* data, int sizeInBytes) override;

    juce::AudioProcessorValueTreeState& getAPVTS() noexcept { return apvts_; }

    dsp::TubeParameters getCurrentTubeParameters() const noexcept;
    void applyPreset(int presetIndex);

    // Lock-free telemetry for UI meters and live FFT spectrum
    void setEditorOpen(bool open) noexcept { editorOpen_.store(open, std::memory_order_relaxed); }
    float getInputLevelL() const noexcept  { return inputLevelL_.load(std::memory_order_relaxed); }
    float getInputLevelR() const noexcept  { return inputLevelR_.load(std::memory_order_relaxed); }
    float getOutputLevelL() const noexcept { return outputLevelL_.load(std::memory_order_relaxed); }
    float getOutputLevelR() const noexcept { return outputLevelR_.load(std::memory_order_relaxed); }
    double getHostSampleRate() const noexcept { return currentSampleRate_.load(std::memory_order_relaxed); }

    struct SpectrumFrame {
        float combined = 0.0f;
        float primary = 0.0f;
        float h2 = 0.0f;
        float h3 = 0.0f;
        float h4 = 0.0f;
        float h5 = 0.0f;
    };

    /**
     * Drains newly processed mono-summed output & separated per-order harmonic frames
     * into dest for the UI's live FFT display. Returns the number of frames copied.
     */
    int popSpectrumFrames(SpectrumFrame* dest, int maxCount) noexcept;

    static juce::AudioProcessorValueTreeState::ParameterLayout createParameterLayout();

private:
    void handleAsyncUpdate() override;
    void pushSpectrumFrames(const juce::AudioBuffer<float>& buffer, int numSamples) noexcept;
    void syncEngineParameters() noexcept;

    juce::AudioProcessorValueTreeState apvts_;
    dsp::TubeHarmonicEngine engine_;

    // Cached atomic parameter pointers for zero-overhead real-time access
    std::atomic<float>* driveParam_        = nullptr;
    std::atomic<float>* h2Param_           = nullptr;
    std::atomic<float>* h3Param_           = nullptr;
    std::atomic<float>* h4Param_           = nullptr;
    std::atomic<float>* h5Param_           = nullptr;
    std::atomic<float>* mixParam_          = nullptr;
    std::atomic<float>* outputGainParam_   = nullptr;
    std::atomic<float>* warmthParam_       = nullptr;
    std::atomic<float>* stageParam_        = nullptr;
    std::atomic<float>* tubeEqParam_       = nullptr;
    std::atomic<float>* autoGainParam_     = nullptr;
    std::atomic<float>* oversample4xParam_ = nullptr;
    std::atomic<float>* powerParam_        = nullptr;
    std::atomic<float>* antiImdParam_      = nullptr;

    std::atomic<int> currentProgram_{ 0 };
    std::atomic<double> currentSampleRate_{ 48000.0 };
    std::atomic<int> pendingLatency_{ -1 };
    int lastReportedLatency_ = -1;

    std::atomic<bool> editorOpen_{ false };
    std::atomic<float> inputLevelL_{ 0.0f };
    std::atomic<float> inputLevelR_{ 0.0f };
    std::atomic<float> outputLevelL_{ 0.0f };
    std::atomic<float> outputLevelR_{ 0.0f };

    // Pre-allocated real-time safe tap scratch buffers (sized in prepareToPlay)
    std::vector<float> tapPrimary_;
    std::vector<float> tapH2_;
    std::vector<float> tapH3_;
    std::vector<float> tapH4_;
    std::vector<float> tapH5_;

    // Lock-free SPSC ring buffer for real-time combined + 5-order FFT spectrum visualization
    static constexpr int kFifoCapacity = 8192;
    juce::AbstractFifo spectrumFifo_{ kFifoCapacity };
    std::array<SpectrumFrame, kFifoCapacity> spectrumBuffer_{};

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(TubeHarmonicsAudioProcessor)
};

} // namespace tubeharmonics
