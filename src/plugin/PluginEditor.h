#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_gui_basics/juce_gui_basics.h>

#include "PluginProcessor.h"
#include "SpectrumAndCurveDisplay.h"
#include "TubeLookAndFeel.h"
#include "TubeVisualComponent.h"

#include <memory>

namespace tubeharmonics {

class TubeHarmonicsAudioProcessorEditor final : public juce::AudioProcessorEditor,
                                                private juce::Timer {
public:
    explicit TubeHarmonicsAudioProcessorEditor(TubeHarmonicsAudioProcessor&);
    ~TubeHarmonicsAudioProcessorEditor() override;

    void paint(juce::Graphics&) override;
    void resized() override;

private:
    void timerCallback() override;
    void drawVacuumTubeGlow(juce::Graphics& g, juce::Rectangle<float> bounds) const;
    void drawStereoMeter(juce::Graphics& g, juce::Rectangle<float> bounds,
                         float leftLevel, float rightLevel, const juce::String& label) const;
    void setHarmonicWeights(float h2, float h3, float h4, float h5);

    TubeHarmonicsAudioProcessor& processor_;
    TubeLookAndFeel lookAndFeel_;

    // Header controls
    juce::ComboBox presetBox_;
    juce::ToggleButton powerButton_{ "POWER" };
    juce::ToggleButton oversampleButton_{ "4x OS" };
    juce::ToggleButton tubeEqButton_{ "Tube EQ" };
    juce::ToggleButton autoGainButton_{ "Auto-Gain" };

    // Live spectrum & transfer curve visualizer
    SpectrumAndCurveDisplay visualizer_;

    // Illuminated vacuum-tube showcase (changes model per preset, reacts to settings & audio)
    TubeVisualComponent tubeVisual_;
    int lastPresetIndex_ = -1;

    // Harmonic order vertical sliders (H2, H3, H4, H5) & Anti-IMD toggle
    juce::ToggleButton antiImdButton_{ "Anti-IMD" };
    juce::Slider h2Slider_;
    juce::Slider h3Slider_;
    juce::Slider h4Slider_;
    juce::Slider h5Slider_;

    juce::Label h2Title_{}, h2Value_{};
    juce::Label h3Title_{}, h3Value_{};
    juce::Label h4Title_{}, h4Value_{};
    juce::Label h5Title_{}, h5Value_{};

    // Quick harmonic character macro buttons
    juce::TextButton evenOnlyBtn_{ "Even Only" };
    juce::TextButton oddOnlyBtn_{ "Odd Only" };
    juce::TextButton balancedBtn_{ "Balanced" };
    juce::TextButton clearHarmBtn_{ "Clear" };

    // Master stage rotary knobs
    juce::Slider driveSlider_;
    juce::Slider warmthSlider_;
    juce::Slider stageSlider_;
    juce::Slider mixSlider_;
    juce::Slider outputSlider_;

    juce::Label driveTitle_{}, driveValue_{};
    juce::Label warmthTitle_{}, warmthValue_{};
    juce::Label stageTitle_{}, stageValue_{};
    juce::Label mixTitle_{}, mixValue_{};
    juce::Label outputTitle_{}, outputValue_{};

    // APVTS attachments
    using SliderAttachment = juce::AudioProcessorValueTreeState::SliderAttachment;
    using ButtonAttachment = juce::AudioProcessorValueTreeState::ButtonAttachment;

    std::unique_ptr<SliderAttachment> h2Attach_;
    std::unique_ptr<SliderAttachment> h3Attach_;
    std::unique_ptr<SliderAttachment> h4Attach_;
    std::unique_ptr<SliderAttachment> h5Attach_;

    std::unique_ptr<SliderAttachment> driveAttach_;
    std::unique_ptr<SliderAttachment> warmthAttach_;
    std::unique_ptr<SliderAttachment> stageAttach_;
    std::unique_ptr<SliderAttachment> mixAttach_;
    std::unique_ptr<SliderAttachment> outputAttach_;

    std::unique_ptr<ButtonAttachment> powerAttach_;
    std::unique_ptr<ButtonAttachment> oversampleAttach_;
    std::unique_ptr<ButtonAttachment> tubeEqAttach_;
    std::unique_ptr<ButtonAttachment> autoGainAttach_;
    std::unique_ptr<ButtonAttachment> antiImdAttach_;

    // Smoothed meter & filament glow telemetry
    float dispInL_ = 0.0f;
    float dispInR_ = 0.0f;
    float dispOutL_ = 0.0f;
    float dispOutR_ = 0.0f;
    float tubeGlow_ = 0.35f;
    float lastPaintedGlow_ = -1.0f;
    juce::Colour lastPaintedGlowCol_{};

    juce::Rectangle<int> tubeIconArea_;
    juce::Rectangle<int> harmonicPanelArea_;
    juce::Rectangle<int> masterPanelArea_;
    juce::Rectangle<int> inMeterArea_;
    juce::Rectangle<int> outMeterArea_;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(TubeHarmonicsAudioProcessorEditor)
};

} // namespace tubeharmonics
