#include "PluginProcessor.h"
#include "PluginEditor.h"

#include <algorithm>
#include <cmath>

namespace tubeharmonics {

namespace {
float measurePeak(const juce::AudioBuffer<float>& buffer, int channel) noexcept {
    if (channel >= buffer.getNumChannels() || buffer.getNumSamples() <= 0) {
        return 0.0f;
    }
    return buffer.getMagnitude(channel, 0, buffer.getNumSamples());
}
} // namespace

TubeHarmonicsAudioProcessor::TubeHarmonicsAudioProcessor()
    : AudioProcessor(BusesProperties()
                         .withInput("Input", juce::AudioChannelSet::stereo(), true)
                         .withOutput("Output", juce::AudioChannelSet::stereo(), true)),
      apvts_(*this, nullptr, "TubeHarmonicsState", createParameterLayout()) {
    driveParam_        = apvts_.getRawParameterValue(ParamIDs::drive);
    h2Param_           = apvts_.getRawParameterValue(ParamIDs::h2);
    h3Param_           = apvts_.getRawParameterValue(ParamIDs::h3);
    h4Param_           = apvts_.getRawParameterValue(ParamIDs::h4);
    h5Param_           = apvts_.getRawParameterValue(ParamIDs::h5);
    mixParam_          = apvts_.getRawParameterValue(ParamIDs::mix);
    outputGainParam_   = apvts_.getRawParameterValue(ParamIDs::outputGain);
    warmthParam_       = apvts_.getRawParameterValue(ParamIDs::warmth);
    stageParam_        = apvts_.getRawParameterValue(ParamIDs::stage);
    tubeEqParam_       = apvts_.getRawParameterValue(ParamIDs::tubeEq);
    autoGainParam_     = apvts_.getRawParameterValue(ParamIDs::autoGain);
    oversample4xParam_ = apvts_.getRawParameterValue(ParamIDs::oversample4x);
    powerParam_        = apvts_.getRawParameterValue(ParamIDs::power);
    antiImdParam_      = apvts_.getRawParameterValue(ParamIDs::antiImd);

    syncEngineParameters();
}

TubeHarmonicsAudioProcessor::~TubeHarmonicsAudioProcessor() {
    cancelPendingUpdate();
}

juce::AudioProcessorValueTreeState::ParameterLayout TubeHarmonicsAudioProcessor::createParameterLayout() {
    std::vector<std::unique_ptr<juce::RangedAudioParameter>> params;

    auto pctAttrs = juce::AudioParameterFloatAttributes()
                        .withStringFromValueFunction([](float value, int) {
                            return juce::String(juce::roundToInt(value * 100.0f)) + "%";
                        });

    auto weightAttrs = juce::AudioParameterFloatAttributes()
                           .withStringFromValueFunction([](float value, int) {
                               return juce::String(juce::roundToInt(value * 100.0f));
                           });

    auto dbAttrs = juce::AudioParameterFloatAttributes()
                       .withStringFromValueFunction([](float value, int) {
                           return juce::String(value, 1) + " dB";
                       });

    // Default to calibrated hi-fi "300B - Single-Ended Triode" preset (~4.4% THD)
    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ ParamIDs::drive, 1 }, "Drive",
        juce::NormalisableRange<float>(0.0f, 1.0f, 0.001f), 0.38f, pctAttrs));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ ParamIDs::h2, 1 }, "2nd Harmonic (Even)",
        juce::NormalisableRange<float>(0.0f, 1.0f, 0.001f), 0.85f, weightAttrs));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ ParamIDs::h3, 1 }, "3rd Harmonic (Odd)",
        juce::NormalisableRange<float>(0.0f, 1.0f, 0.001f), 0.06f, weightAttrs));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ ParamIDs::h4, 1 }, "4th Harmonic (Even)",
        juce::NormalisableRange<float>(0.0f, 1.0f, 0.001f), 0.05f, weightAttrs));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ ParamIDs::h5, 1 }, "5th Harmonic (Odd)",
        juce::NormalisableRange<float>(0.0f, 1.0f, 0.001f), 0.00f, weightAttrs));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ ParamIDs::mix, 1 }, "Mix",
        juce::NormalisableRange<float>(0.0f, 1.0f, 0.001f), 1.0f, pctAttrs));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ ParamIDs::outputGain, 1 }, "Output Trim",
        juce::NormalisableRange<float>(-12.0f, 12.0f, 0.1f), 0.0f, dbAttrs));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ ParamIDs::warmth, 1 }, "Tube Warmth",
        juce::NormalisableRange<float>(0.0f, 1.0f, 0.001f), 0.35f, pctAttrs));

    params.push_back(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{ ParamIDs::stage, 1 }, "Tube Stage",
        juce::NormalisableRange<float>(0.0f, 1.0f, 0.001f), 0.35f, pctAttrs));

    params.push_back(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{ ParamIDs::tubeEq, 1 }, "Tube EQ Voicing", true));

    params.push_back(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{ ParamIDs::autoGain, 1 }, "Auto-Gain", true));

    params.push_back(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{ ParamIDs::oversample4x, 1 }, "4x Oversampling", true));

    params.push_back(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{ ParamIDs::power, 1 }, "Power", true));

    params.push_back(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{ ParamIDs::antiImd, 1 }, "Anti-IMD", true));

    return { params.begin(), params.end() };
}

void TubeHarmonicsAudioProcessor::prepareToPlay(double sampleRate, int samplesPerBlock) {
    currentSampleRate_.store(sampleRate, std::memory_order_relaxed);
    const int numChannels = std::max(1, getTotalNumOutputChannels());
    engine_.prepare(sampleRate, samplesPerBlock, numChannels);
    syncEngineParameters();

    const int latency = engine_.getLatencySamples();
    lastReportedLatency_ = latency;
    setLatencySamples(latency);

    const std::size_t scratchSize = static_cast<std::size_t>(std::max(samplesPerBlock, 4096));
    tapPrimary_.assign(scratchSize, 0.0f);
    tapH2_.assign(scratchSize, 0.0f);
    tapH3_.assign(scratchSize, 0.0f);
    tapH4_.assign(scratchSize, 0.0f);
    tapH5_.assign(scratchSize, 0.0f);

    spectrumFifo_.reset();
    spectrumBuffer_.fill(SpectrumFrame{});
}

void TubeHarmonicsAudioProcessor::releaseResources() {
    engine_.reset();
}

bool TubeHarmonicsAudioProcessor::isBusesLayoutSupported(const BusesLayout& layouts) const {
    const auto mainOut = layouts.getMainOutputChannelSet();
    const auto mainIn  = layouts.getMainInputChannelSet();
    if (mainOut != juce::AudioChannelSet::mono() && mainOut != juce::AudioChannelSet::stereo()) {
        return false;
    }
    return mainOut == mainIn;
}

dsp::TubeParameters TubeHarmonicsAudioProcessor::getCurrentTubeParameters() const noexcept {
    dsp::TubeParameters p;
    p.drive           = driveParam_->load(std::memory_order_relaxed);
    p.h2              = h2Param_->load(std::memory_order_relaxed);
    p.h3              = h3Param_->load(std::memory_order_relaxed);
    p.h4              = h4Param_->load(std::memory_order_relaxed);
    p.h5              = h5Param_->load(std::memory_order_relaxed);
    p.mix             = mixParam_->load(std::memory_order_relaxed);
    p.outputGainDb    = outputGainParam_->load(std::memory_order_relaxed);
    p.warmth          = warmthParam_->load(std::memory_order_relaxed);
    p.stage           = stageParam_->load(std::memory_order_relaxed);
    p.tubeEqEnabled   = tubeEqParam_->load(std::memory_order_relaxed) >= 0.5f;
    p.autoGainEnabled = autoGainParam_->load(std::memory_order_relaxed) >= 0.5f;
    p.oversampling4x  = oversample4xParam_->load(std::memory_order_relaxed) >= 0.5f;
    p.bypassed        = powerParam_->load(std::memory_order_relaxed) < 0.5f;
    p.antiImdEnabled  = antiImdParam_->load(std::memory_order_relaxed) >= 0.5f;
    return p;
}

void TubeHarmonicsAudioProcessor::syncEngineParameters() noexcept {
    engine_.setParameters(getCurrentTubeParameters());
}

void TubeHarmonicsAudioProcessor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midiMessages) {
    juce::ignoreUnused(midiMessages);
    juce::ScopedNoDenormals noDenormals;

    const int totalNumInputChannels  = getTotalNumInputChannels();
    const int totalNumOutputChannels = getTotalNumOutputChannels();
    const int numSamples = buffer.getNumSamples();

    for (int ch = totalNumInputChannels; ch < totalNumOutputChannels; ++ch) {
        buffer.clear(ch, 0, numSamples);
    }

    const bool uiOpen = editorOpen_.load(std::memory_order_relaxed);

    // Input metering (only needed when UI is open)
    if (uiOpen) {
        const float inL = measurePeak(buffer, 0);
        const float inR = (totalNumInputChannels > 1) ? measurePeak(buffer, 1) : inL;
        inputLevelL_.store(inL, std::memory_order_relaxed);
        inputLevelR_.store(inR, std::memory_order_relaxed);
    }

    // Sync parameters and process audio through vacuum-tube harmonic engine
    syncEngineParameters();

    const int latency = engine_.getLatencySamples();
    if (latency != lastReportedLatency_) {
        lastReportedLatency_ = latency;
        pendingLatency_.store(latency, std::memory_order_relaxed);
        triggerAsyncUpdate();
    }

    const bool canTap = uiOpen && (static_cast<std::size_t>(numSamples) <= tapPrimary_.size());
    dsp::HarmonicTapBuffers taps;
    if (canTap) {
        taps.primary = tapPrimary_.data();
        taps.h2      = tapH2_.data();
        taps.h3      = tapH3_.data();
        taps.h4      = tapH4_.data();
        taps.h5      = tapH5_.data();
    }

    engine_.process(buffer.getArrayOfWritePointers(), totalNumOutputChannels, numSamples,
                    canTap ? &taps : nullptr);

    if (uiOpen) {
        // Output metering
        const float outL = measurePeak(buffer, 0);
        const float outR = (totalNumOutputChannels > 1) ? measurePeak(buffer, 1) : outL;
        outputLevelL_.store(outL, std::memory_order_relaxed);
        outputLevelR_.store(outR, std::memory_order_relaxed);

        // Push combined output + separated per-order streams into lock-free FIFO for UI FFT display
        if (canTap) {
            pushSpectrumFrames(buffer, numSamples);
        }
    }
}

void TubeHarmonicsAudioProcessor::handleAsyncUpdate() {
    const int latency = pendingLatency_.load(std::memory_order_relaxed);
    if (latency >= 0) {
        setLatencySamples(latency);
    }
}

void TubeHarmonicsAudioProcessor::pushSpectrumFrames(const juce::AudioBuffer<float>& buffer, int numSamples) noexcept {
    const int numChannels = buffer.getNumChannels();
    if (numSamples <= 0 || numChannels <= 0) {
        return;
    }

    const int freeSpace = spectrumFifo_.getFreeSpace();
    const int toWrite = std::min(numSamples, freeSpace);
    if (toWrite <= 0) {
        return;
    }

    int start1 = 0, size1 = 0, start2 = 0, size2 = 0;
    spectrumFifo_.prepareToWrite(toWrite, start1, size1, start2, size2);

    const float* ch0 = buffer.getReadPointer(0);
    const float* ch1 = (numChannels > 1) ? buffer.getReadPointer(1) : ch0;

    auto writeSlice = [&](int dstStart, int srcStart, int count) {
        for (int i = 0; i < count; ++i) {
            const int s = srcStart + i;
            const std::size_t su = static_cast<std::size_t>(s);
            spectrumBuffer_[static_cast<std::size_t>(dstStart + i)] = SpectrumFrame{
                0.5f * (ch0[s] + ch1[s]),
                tapPrimary_[su],
                tapH2_[su],
                tapH3_[su],
                tapH4_[su],
                tapH5_[su]
            };
        }
    };

    writeSlice(start1, 0, size1);
    writeSlice(start2, size1, size2);

    spectrumFifo_.finishedWrite(size1 + size2);
}

int TubeHarmonicsAudioProcessor::popSpectrumFrames(SpectrumFrame* dest, int maxCount) noexcept {
    if (dest == nullptr || maxCount <= 0) {
        return 0;
    }
    const int available = spectrumFifo_.getNumReady();
    const int toRead = std::min(available, maxCount);
    if (toRead <= 0) {
        return 0;
    }

    int start1 = 0, size1 = 0, start2 = 0, size2 = 0;
    spectrumFifo_.prepareToRead(toRead, start1, size1, start2, size2);

    if (size1 > 0) {
        std::copy_n(spectrumBuffer_.data() + start1, size1, dest);
    }
    if (size2 > 0) {
        std::copy_n(spectrumBuffer_.data() + start2, size2, dest + size1);
    }

    spectrumFifo_.finishedRead(size1 + size2);
    return size1 + size2;
}

int TubeHarmonicsAudioProcessor::getNumPrograms() {
    return static_cast<int>(dsp::TubeHarmonicEngine::getFactoryPresets().size());
}

int TubeHarmonicsAudioProcessor::getCurrentProgram() {
    return currentProgram_.load(std::memory_order_relaxed);
}

void TubeHarmonicsAudioProcessor::setCurrentProgram(int index) {
    applyPreset(index);
}

const juce::String TubeHarmonicsAudioProcessor::getProgramName(int index) {
    const auto& presets = dsp::TubeHarmonicEngine::getFactoryPresets();
    if (index >= 0 && index < static_cast<int>(presets.size())) {
        return presets[static_cast<std::size_t>(index)].name;
    }
    return {};
}

void TubeHarmonicsAudioProcessor::changeProgramName(int, const juce::String&) {}

void TubeHarmonicsAudioProcessor::applyPreset(int presetIndex) {
    const auto& presets = dsp::TubeHarmonicEngine::getFactoryPresets();
    if (presetIndex < 0 || presetIndex >= static_cast<int>(presets.size())) {
        return;
    }
    currentProgram_.store(presetIndex, std::memory_order_relaxed);
    const auto& p = presets[static_cast<std::size_t>(presetIndex)].params;

    auto setParam = [this](const char* id, float plainValue) {
        if (auto* param = apvts_.getParameter(id)) {
            param->beginChangeGesture();
            param->setValueNotifyingHost(param->convertTo0to1(plainValue));
            param->endChangeGesture();
        }
    };

    setParam(ParamIDs::drive,        p.drive);
    setParam(ParamIDs::h2,           p.h2);
    setParam(ParamIDs::h3,           p.h3);
    setParam(ParamIDs::h4,           p.h4);
    setParam(ParamIDs::h5,           p.h5);
    setParam(ParamIDs::mix,          p.mix);
    setParam(ParamIDs::outputGain,   p.outputGainDb);
    setParam(ParamIDs::warmth,       p.warmth);
    setParam(ParamIDs::stage,        p.stage);
    setParam(ParamIDs::tubeEq,       p.tubeEqEnabled ? 1.0f : 0.0f);
    setParam(ParamIDs::autoGain,     p.autoGainEnabled ? 1.0f : 0.0f);
    setParam(ParamIDs::oversample4x, p.oversampling4x ? 1.0f : 0.0f);
}

void TubeHarmonicsAudioProcessor::getStateInformation(juce::MemoryBlock& destData) {
    auto state = apvts_.copyState();
    state.setProperty("selectedPreset", currentProgram_.load(std::memory_order_relaxed), nullptr);
    if (auto xml = state.createXml()) {
        copyXmlToBinary(*xml, destData);
    }
}

void TubeHarmonicsAudioProcessor::setStateInformation(const void* data, int sizeInBytes) {
    if (auto xml = getXmlFromBinary(data, sizeInBytes)) {
        if (xml->hasTagName(apvts_.state.getType())) {
            auto tree = juce::ValueTree::fromXml(*xml);
            const int savedPreset = static_cast<int>(tree.getProperty("selectedPreset", 0));
            currentProgram_.store(savedPreset, std::memory_order_relaxed);
            apvts_.replaceState(tree);
            syncEngineParameters();
        }
    }
}

juce::AudioProcessorEditor* TubeHarmonicsAudioProcessor::createEditor() {
    return new TubeHarmonicsAudioProcessorEditor(*this);
}

} // namespace tubeharmonics

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() {
    return new tubeharmonics::TubeHarmonicsAudioProcessor();
}
