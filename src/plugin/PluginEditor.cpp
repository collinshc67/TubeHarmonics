#include "PluginEditor.h"

#include <algorithm>
#include <cmath>

namespace tubeharmonics {

namespace {

float smoothMeter(float current, float target) noexcept {
    if (target > current) {
        return current + 0.65f * (target - current);
    }
    return current + 0.14f * (target - current);
}

float linearToMeterNorm(float peak) noexcept {
    if (peak <= 1.0e-5f) {
        return 0.0f;
    }
    const float db = 20.0f * std::log10(peak);
    return juce::jlimit(0.0f, 1.0f, (db + 54.0f) / 57.0f); // -54 dBFS .. +3 dBFS
}

void configureLabel(juce::Label& label, const juce::String& text, float fontSize,
                    juce::Colour colour, bool bold = false) {
    label.setText(text, juce::dontSendNotification);
    label.setJustificationType(juce::Justification::centred);
    label.setColour(juce::Label::textColourId, colour);
    auto opts = juce::FontOptions().withHeight(fontSize);
    if (bold) {
        opts = opts.withStyle("Bold");
    }
    label.setFont(juce::Font(opts));
}

void configureHarmonicFader(juce::Slider& slider, juce::Colour accent) {
    slider.setSliderStyle(juce::Slider::LinearVertical);
    slider.setTextBoxStyle(juce::Slider::NoTextBox, false, 0, 0);
    slider.setColour(juce::Slider::trackColourId, accent);
    slider.setDoubleClickReturnValue(true, 0.0);
}

void configureRotaryKnob(juce::Slider& slider, juce::Colour accent, double defaultVal) {
    slider.setSliderStyle(juce::Slider::RotaryHorizontalVerticalDrag);
    slider.setTextBoxStyle(juce::Slider::NoTextBox, false, 0, 0);
    slider.setRotaryParameters(juce::MathConstants<float>::pi * 1.25f,
                               juce::MathConstants<float>::pi * 2.75f, true);
    slider.setColour(juce::Slider::rotarySliderFillColourId, accent);
    slider.setDoubleClickReturnValue(true, defaultVal);
}

} // namespace

TubeHarmonicsAudioProcessorEditor::TubeHarmonicsAudioProcessorEditor(TubeHarmonicsAudioProcessor& p)
    : AudioProcessorEditor(&p),
      processor_(p),
      visualizer_(p) {
    setLookAndFeel(&lookAndFeel_);

    // Preset selector
    const auto& presets = dsp::TubeHarmonicEngine::getFactoryPresets();
    for (int i = 0; i < static_cast<int>(presets.size()); ++i) {
        presetBox_.addItem(presets[static_cast<std::size_t>(i)].name, i + 1);
    }
    const int initialPreset = processor_.getCurrentProgram();
    lastPresetIndex_ = initialPreset;
    presetBox_.setSelectedId(initialPreset + 1, juce::dontSendNotification);
    presetBox_.onChange = [this] {
        const int idx = presetBox_.getSelectedId() - 1;
        if (idx >= 0) {
            lastPresetIndex_ = idx;
            processor_.applyPreset(idx);
            tubeVisual_.setTubeModelFromPresetIndex(idx);
        }
    };
    addAndMakeVisible(presetBox_);

    // Header toggles (tactile master Power switch + utility pills)
    powerButton_.setComponentID("powerSwitch");
    powerButton_.setMouseCursor(juce::MouseCursor::PointingHandCursor);
    powerButton_.setTooltip("Master Power: turns off vacuum tube and bypasses all processing");
    addAndMakeVisible(powerButton_);
    oversampleButton_.setTooltip("Adaptive Oversampling: anti-aliases harmonics cleanly (~176-192 kHz internal: 4x at 44.1/48 kHz, 2x at 88.2/96 kHz, 1x at >=176.4 kHz)");
    addAndMakeVisible(oversampleButton_);
    addAndMakeVisible(tubeEqButton_);
    addAndMakeVisible(autoGainButton_);

    // Live visualizer & interactive glowing vacuum-tube showcase
    addAndMakeVisible(visualizer_);
    tubeVisual_.setTubeModelFromPresetIndex(initialPreset);
    tubeVisual_.onClicked = [this] {
        const int numPresets = processor_.getNumPrograms();
        if (numPresets > 0) {
            const int nextIdx = (processor_.getCurrentProgram() + 1) % numPresets;
            lastPresetIndex_ = nextIdx;
            presetBox_.setSelectedId(nextIdx + 1, juce::dontSendNotification);
            processor_.applyPreset(nextIdx);
            tubeVisual_.setTubeModelFromPresetIndex(nextIdx);
        }
    };
    addAndMakeVisible(tubeVisual_);

    // Harmonic order vertical faders & Anti-IMD A/B toggle
    antiImdButton_.setMouseCursor(juce::MouseCursor::PointingHandCursor);
    antiImdButton_.setTooltip("Anti-IMD: 3-band LR4 harmonic sidechain (<180 Hz, 180-800 Hz, 800 Hz-2.8 kHz) + 4.2 kHz Miller silk filter (dry audio stays 100% untouched)");
    addAndMakeVisible(antiImdButton_);

    configureHarmonicFader(h2Slider_, Palette::evenAmber);
    configureHarmonicFader(h3Slider_, Palette::oddCopper);
    configureHarmonicFader(h4Slider_, Palette::evenAmber);
    configureHarmonicFader(h5Slider_, Palette::oddCopper);

    addAndMakeVisible(h2Slider_);
    addAndMakeVisible(h3Slider_);
    addAndMakeVisible(h4Slider_);
    addAndMakeVisible(h5Slider_);

    configureLabel(h2Title_, "2ND  EVEN", 11.0f, Palette::evenAmber, true);
    configureLabel(h3Title_, "3RD  ODD",  11.0f, Palette::oddCopper, true);
    configureLabel(h4Title_, "4TH  EVEN", 11.0f, Palette::evenAmber, true);
    configureLabel(h5Title_, "5TH  ODD",  11.0f, Palette::oddCopper, true);

    configureLabel(h2Value_, "85", 12.0f, Palette::textPrimary, true);
    configureLabel(h3Value_, "6",  12.0f, Palette::textPrimary, true);
    configureLabel(h4Value_, "5",  12.0f, Palette::textPrimary, true);
    configureLabel(h5Value_, "0",  12.0f, Palette::textPrimary, true);

    for (auto* lbl : { &h2Title_, &h3Title_, &h4Title_, &h5Title_,
                       &h2Value_, &h3Value_, &h4Value_, &h5Value_ }) {
        addAndMakeVisible(*lbl);
    }

    // Quick harmonic macro buttons
    evenOnlyBtn_.onClick  = [this] { setHarmonicWeights(0.95f, 0.00f, 0.20f, 0.00f); };
    oddOnlyBtn_.onClick   = [this] { setHarmonicWeights(0.00f, 0.90f, 0.00f, 0.25f); };
    balancedBtn_.onClick  = [this] { setHarmonicWeights(0.60f, 0.45f, 0.15f, 0.10f); };
    clearHarmBtn_.onClick = [this] { setHarmonicWeights(0.00f, 0.00f, 0.00f, 0.00f); };

    for (auto* btn : { &evenOnlyBtn_, &oddOnlyBtn_, &balancedBtn_, &clearHarmBtn_ }) {
        btn->setColour(juce::TextButton::textColourOffId, Palette::textPrimary);
        addAndMakeVisible(*btn);
    }

    // Master stage rotary knobs
    configureRotaryKnob(driveSlider_,  Palette::oddCopper, 0.38);
    configureRotaryKnob(warmthSlider_, Palette::evenAmber, 0.35);
    configureRotaryKnob(stageSlider_,  Palette::evenAmber, 0.00);
    configureRotaryKnob(mixSlider_,    Palette::evenAmber, 1.00);
    configureRotaryKnob(outputSlider_, Palette::textPrimary, 0.0);

    stageSlider_.setTooltip("Tube Stage: stereo matched-pair L/R tube tolerance + clean Mid/Side ambience (>200 Hz) and mono-compatible all-pass depth (0% = OFF / pure dual-mono)");

    addAndMakeVisible(driveSlider_);
    addAndMakeVisible(warmthSlider_);
    addAndMakeVisible(stageSlider_);
    addAndMakeVisible(mixSlider_);
    addAndMakeVisible(outputSlider_);

    configureLabel(driveTitle_,  "DRIVE",   11.0f, Palette::textMuted, true);
    configureLabel(warmthTitle_, "WARMTH",  11.0f, Palette::textMuted, true);
    configureLabel(stageTitle_,  "STAGE",   11.0f, Palette::textMuted, true);
    configureLabel(mixTitle_,    "MIX",     11.0f, Palette::textMuted, true);
    configureLabel(outputTitle_, "OUTPUT",  11.0f, Palette::textMuted, true);

    configureLabel(driveValue_,  "38%",     11.5f, Palette::textPrimary, true);
    configureLabel(warmthValue_, "35%",     11.5f, Palette::textPrimary, true);
    configureLabel(stageValue_,  "OFF",     11.5f, Palette::textPrimary, true);
    configureLabel(mixValue_,    "100%",    11.5f, Palette::textPrimary, true);
    configureLabel(outputValue_, "0.0 dB",  11.5f, Palette::textPrimary, true);

    for (auto* lbl : { &driveTitle_, &warmthTitle_, &stageTitle_, &mixTitle_, &outputTitle_,
                       &driveValue_, &warmthValue_, &stageValue_, &mixValue_, &outputValue_ }) {
        addAndMakeVisible(*lbl);
    }

    // Attach controls to APVTS
    auto& apvts = processor_.getAPVTS();
    h2Attach_         = std::make_unique<SliderAttachment>(apvts, ParamIDs::h2, h2Slider_);
    h3Attach_         = std::make_unique<SliderAttachment>(apvts, ParamIDs::h3, h3Slider_);
    h4Attach_         = std::make_unique<SliderAttachment>(apvts, ParamIDs::h4, h4Slider_);
    h5Attach_         = std::make_unique<SliderAttachment>(apvts, ParamIDs::h5, h5Slider_);
    driveAttach_      = std::make_unique<SliderAttachment>(apvts, ParamIDs::drive, driveSlider_);
    warmthAttach_     = std::make_unique<SliderAttachment>(apvts, ParamIDs::warmth, warmthSlider_);
    stageAttach_      = std::make_unique<SliderAttachment>(apvts, ParamIDs::stage, stageSlider_);
    mixAttach_        = std::make_unique<SliderAttachment>(apvts, ParamIDs::mix, mixSlider_);
    outputAttach_     = std::make_unique<SliderAttachment>(apvts, ParamIDs::outputGain, outputSlider_);
    powerAttach_      = std::make_unique<ButtonAttachment>(apvts, ParamIDs::power, powerButton_);
    oversampleAttach_ = std::make_unique<ButtonAttachment>(apvts, ParamIDs::oversample4x, oversampleButton_);
    tubeEqAttach_     = std::make_unique<ButtonAttachment>(apvts, ParamIDs::tubeEq, tubeEqButton_);
    autoGainAttach_   = std::make_unique<ButtonAttachment>(apvts, ParamIDs::autoGain, autoGainButton_);
    antiImdAttach_    = std::make_unique<ButtonAttachment>(apvts, ParamIDs::antiImd, antiImdButton_);

    // Heroic proportions tailored for SoundSource, eqMac Pro, and DAWs with full photorealistic tube bay
    setSize(860, 568);
    processor_.setEditorOpen(true);
    startTimerHz(24);
}

TubeHarmonicsAudioProcessorEditor::~TubeHarmonicsAudioProcessorEditor() {
    stopTimer();
    processor_.setEditorOpen(false);
    setLookAndFeel(nullptr);
}

void TubeHarmonicsAudioProcessorEditor::setHarmonicWeights(float h2, float h3, float h4, float h5) {
    auto& apvts = processor_.getAPVTS();
    auto setVal = [&](const char* id, float val) {
        if (auto* param = apvts.getParameter(id)) {
            param->beginChangeGesture();
            param->setValueNotifyingHost(param->convertTo0to1(val));
            param->endChangeGesture();
        }
    };
    setVal(ParamIDs::h2, h2);
    setVal(ParamIDs::h3, h3);
    setVal(ParamIDs::h4, h4);
    setVal(ParamIDs::h5, h5);
}

void TubeHarmonicsAudioProcessorEditor::timerCallback() {
    // Pause FFTs, repaints, and audio-thread spectrum taps whenever Standalone or plugin UI is minimized/hidden
    const auto* peer = getPeer();
    const bool uiVisible = isShowing() && (peer == nullptr || !peer->isMinimised());
    if (!uiVisible) {
        processor_.setEditorOpen(false);
        return;
    }
    processor_.setEditorOpen(true);

    const auto p = processor_.getCurrentTubeParameters();

    // Keep dropdown & tube visual synced if the host switched presets externally
    const int currentPreset = processor_.getCurrentProgram();
    if (currentPreset != lastPresetIndex_) {
        lastPresetIndex_ = currentPreset;
        presetBox_.setSelectedId(currentPreset + 1, juce::dontSendNotification);
        tubeVisual_.setTubeModelFromPresetIndex(currentPreset);
    }

    // Update live numeric readouts (harmonic order sliders use unitless 0-100 weight scale)
    h2Value_.setText(juce::String(juce::roundToInt(p.h2 * 100.0f)), juce::dontSendNotification);
    h3Value_.setText(juce::String(juce::roundToInt(p.h3 * 100.0f)), juce::dontSendNotification);
    h4Value_.setText(juce::String(juce::roundToInt(p.h4 * 100.0f)), juce::dontSendNotification);
    h5Value_.setText(juce::String(juce::roundToInt(p.h5 * 100.0f)), juce::dontSendNotification);

    driveValue_.setText(juce::String(juce::roundToInt(p.drive * 100.0f)) + "%", juce::dontSendNotification);
    warmthValue_.setText(p.tubeEqEnabled ? (juce::String(juce::roundToInt(p.warmth * 100.0f)) + "%") : "OFF",
                         juce::dontSendNotification);
    warmthSlider_.setEnabled(p.tubeEqEnabled);
    warmthSlider_.setAlpha(p.tubeEqEnabled ? 1.0f : 0.4f);
    const int stagePct = juce::roundToInt(p.stage * 100.0f);
    stageValue_.setText(stagePct > 0 ? (juce::String(stagePct) + "%") : "OFF", juce::dontSendNotification);
    mixValue_.setText(juce::String(juce::roundToInt(p.mix * 100.0f)) + "%", juce::dontSendNotification);
    const juce::String sign = (p.outputGainDb > 0.05f) ? "+" : "";
    outputValue_.setText(sign + juce::String(p.outputGainDb, 1) + " dB", juce::dontSendNotification);

    // Smooth stereo level meters and dynamic vacuum-tube filament glow
    const float prevInL  = dispInL_;
    const float prevInR  = dispInR_;
    const float prevOutL = dispOutL_;
    const float prevOutR = dispOutR_;
    const float prevTubeGlow = tubeGlow_;

    dispInL_  = smoothMeter(dispInL_,  processor_.getInputLevelL());
    dispInR_  = smoothMeter(dispInR_,  processor_.getInputLevelR());
    dispOutL_ = smoothMeter(dispOutL_, processor_.getOutputLevelL());
    dispOutR_ = smoothMeter(dispOutR_, processor_.getOutputLevelR());

    const float audioEnergy = std::max(dispOutL_, dispOutR_);
    const float targetGlow = p.bypassed
                                 ? 0.0f
                                 : juce::jlimit(0.24f, 1.0f, 0.30f + 0.45f * std::pow(p.drive, 0.6f) + 0.35f * audioEnergy);
    tubeGlow_ += 0.18f * (targetGlow - tubeGlow_);
    if (p.bypassed && tubeGlow_ < 0.005f) {
        tubeGlow_ = 0.0f;
    }

    // Update interactive photorealistic glowing tube showcase and FFT spectrum / transfer curve
    tubeVisual_.updateState(p, audioEnergy);
    visualizer_.updateFromAudio();

    // Only repaint the full 860x568 chassis when ambient light spill noticeably changes;
    // otherwise repaint just the small meter & header icon regions to keep low-spec GPUs/CPUs light.
    const float liveGlow = juce::jlimit(0.0f, 1.0f, tubeVisual_.getCurrentGlow());
    const auto liveCol = tubeVisual_.getCurrentGlowColour();
    if (std::abs(liveGlow - lastPaintedGlow_) > 0.012f || liveCol != lastPaintedGlowCol_) {
        lastPaintedGlow_ = liveGlow;
        lastPaintedGlowCol_ = liveCol;
        repaint();
    } else {
        if (std::abs(dispInL_ - prevInL) > 1.0e-4f || std::abs(dispInR_ - prevInR) > 1.0e-4f) {
            repaint(inMeterArea_);
        }
        if (std::abs(dispOutL_ - prevOutL) > 1.0e-4f || std::abs(dispOutR_ - prevOutR) > 1.0e-4f) {
            repaint(outMeterArea_);
        }
        if (std::abs(tubeGlow_ - prevTubeGlow) > 0.003f) {
            repaint(tubeIconArea_);
        }
    }
}

void TubeHarmonicsAudioProcessorEditor::drawVacuumTubeGlow(juce::Graphics& g,
                                                           juce::Rectangle<float> bounds) const {
    const auto c = bounds.getCentre();
    const float r = std::min(bounds.getWidth(), bounds.getHeight()) * 0.46f;

    // Warm radial filament bloom (completely dark when Power is OFF)
    if (tubeGlow_ > 0.01f) {
        juce::ColourGradient bloom(Palette::evenAmber.withAlpha(0.55f * tubeGlow_), c.x, c.y,
                                   Palette::oddCopper.withAlpha(0.0f), c.x + r * 1.4f, c.y + r * 1.4f, true);
        g.setGradientFill(bloom);
        g.fillEllipse(c.x - r * 1.35f, c.y - r * 1.35f, r * 2.7f, r * 2.7f);
    }

    // Glass vacuum tube silhouette
    const juce::Rectangle<float> glass(c.x - r * 0.52f, c.y - r * 0.85f, r * 1.04f, r * 1.55f);
    g.setColour(juce::Colour(0xff23202a));
    g.fillRoundedRectangle(glass, r * 0.48f);
    g.setColour(tubeGlow_ > 0.01f
                    ? Palette::evenAmber.withAlpha(0.45f + 0.45f * tubeGlow_)
                    : Palette::panelBorder.brighter(0.15f));
    g.drawRoundedRectangle(glass, r * 0.48f, 1.3f);

    // Tungsten cathode heater core (dim dark metal when Power is OFF)
    const juce::Rectangle<float> filament(c.x - r * 0.16f, c.y - r * 0.35f, r * 0.32f, r * 0.72f);
    g.setColour(tubeGlow_ > 0.01f
                    ? Palette::evenAmber.brighter(0.35f).withAlpha(0.45f + 0.55f * tubeGlow_)
                    : juce::Colour(0xff34303d));
    g.fillRoundedRectangle(filament, 2.5f);

    // Tube socket base
    g.setColour(juce::Colour(0xff3a3544));
    g.fillRoundedRectangle(c.x - r * 0.44f, glass.getBottom() - 2.0f, r * 0.88f, r * 0.32f, 2.0f);
}

void TubeHarmonicsAudioProcessorEditor::drawStereoMeter(juce::Graphics& g,
                                                        juce::Rectangle<float> bounds,
                                                        float leftLevel, float rightLevel,
                                                        const juce::String& label) const {
    auto labelArea = bounds.removeFromBottom(14.0f);
    g.setColour(Palette::textMuted);
    g.setFont(juce::Font(juce::FontOptions().withHeight(9.5f).withStyle("Bold")));
    g.drawText(label, labelArea, juce::Justification::centred, false);

    bounds = bounds.reduced(3.0f, 2.0f);
    const float gap = 3.0f;
    const float barW = (bounds.getWidth() - gap) * 0.5f;
    const float levels[2] = { linearToMeterNorm(leftLevel), linearToMeterNorm(rightLevel) };

    for (int ch = 0; ch < 2; ++ch) {
        const juce::Rectangle<float> bar(bounds.getX() + static_cast<float>(ch) * (barW + gap),
                                         bounds.getY(), barW, bounds.getHeight());
        g.setColour(Palette::displayBg);
        g.fillRoundedRectangle(bar, 2.5f);

        constexpr int kSegments = 14;
        const float segGap = 1.5f;
        const float segH = (bar.getHeight() - segGap * (kSegments + 1)) / static_cast<float>(kSegments);
        const int litSegments = juce::roundToInt(levels[ch] * static_cast<float>(kSegments));

        for (int s = 0; s < kSegments; ++s) {
            const float y = bar.getBottom() - segGap - static_cast<float>(s + 1) * segH - static_cast<float>(s) * segGap;
            const bool isLit = s < litSegments;
            juce::Colour segCol = Palette::meterGreen;
            if (s >= kSegments - 2) {
                segCol = Palette::meterRed;
            } else if (s >= kSegments - 5) {
                segCol = Palette::meterAmber;
            }
            g.setColour(isLit ? segCol : Palette::trackDark.withAlpha(0.75f));
            g.fillRoundedRectangle(bar.getX() + 1.5f, y, bar.getWidth() - 3.0f, segH, 1.0f);
        }
    }
}

void TubeHarmonicsAudioProcessorEditor::paint(juce::Graphics& g) {
    // Brushed obsidian chassis background
    juce::ColourGradient bgGrad(juce::Colour(0xff17151c), 0.0f, 0.0f,
                                Palette::chassisDark, 0.0f, static_cast<float>(getHeight()), false);
    g.setGradientFill(bgGrad);
    g.fillAll();

    // Live warm tungsten light spill radiating outward from the glowing tube across the dark faceplate!
    const float liveGlow = juce::jlimit(0.0f, 1.0f, tubeVisual_.getCurrentGlow());
    const auto liveCol = tubeVisual_.getCurrentGlowColour();
    const auto tubeCenter = tubeVisual_.getBounds().getCentre().toFloat();

    if (liveGlow > 0.02f && !tubeVisual_.getBounds().isEmpty()) {
        const float spillR = 360.0f * (0.75f + 0.35f * liveGlow);
        juce::ColourGradient chassisSpill(liveCol.withAlpha(0.24f * liveGlow), tubeCenter.x, tubeCenter.y,
                                          liveCol.withAlpha(0.0f), tubeCenter.x + spillR, tubeCenter.y, true);
        g.setGradientFill(chassisSpill);
        g.fillAll();
    }

    // Header bar separator
    g.setColour(Palette::panelBorder.withAlpha(0.8f));
    g.drawHorizontalLine(54, 14.0f, static_cast<float>(getWidth() - 14));

    // Glowing tube filament icon
    drawVacuumTubeGlow(g, tubeIconArea_.toFloat());

    // Brand Title, Version Badge & Subtitle
    const auto titleFont = juce::Font(juce::FontOptions().withHeight(18.0f).withStyle("Bold"));
    g.setColour(Palette::textPrimary);
    g.setFont(titleFont);
    g.drawText("TUBE HARMONICS", 56, 10, 180, 22, juce::Justification::left, false);

    const float titleW = juce::GlyphArrangement::getStringWidth(titleFont, "TUBE HARMONICS");
    const float badgeX = std::min(56.0f + titleW + 8.0f, 226.0f);
    const juce::String versionText = juce::String("v") + JucePlugin_VersionString;
    const auto verFont = juce::Font(juce::FontOptions().withHeight(10.0f).withStyle("Bold"));
    const float verW = std::max(38.0f, juce::GlyphArrangement::getStringWidth(verFont, versionText) + 10.0f);
    const juce::Rectangle<float> verBadge(badgeX, 13.5f, std::min(verW, 274.0f - badgeX), 15.0f);
    g.setColour(Palette::panelBg);
    g.fillRoundedRectangle(verBadge, 4.0f);
    g.setColour(Palette::panelBorder.brighter(0.15f));
    g.drawRoundedRectangle(verBadge, 4.0f, 1.0f);
    g.setColour(Palette::textMuted);
    g.setFont(verFont);
    g.drawText(versionText, verBadge, juce::Justification::centred, false);

    g.setColour(Palette::evenAmber.withAlpha(0.85f));
    g.setFont(juce::Font(juce::FontOptions().withHeight(9.5f).withStyle("Bold")));
    g.drawText("LOKALIA AUDIO - VACUUM TUBE EMULATOR", 56, 31, 224, 14, juce::Justification::left, false);

    // Harmonic Order Mixer panel card (catches warm grazing light from the tube on its left side!)
    {
        const auto hRect = harmonicPanelArea_.toFloat();
        g.setColour(Palette::panelBg.withAlpha(0.94f));
        g.fillRoundedRectangle(hRect, 10.0f);

        if (liveGlow > 0.02f) {
            juce::Graphics::ScopedSaveState clip(g);
            juce::Path p;
            p.addRoundedRectangle(hRect, 10.0f);
            g.reduceClipRegion(p);

            // Soft warm ambient wash bleeding onto the left side of the harmonic mixer bay
            juce::ColourGradient sideWash(liveCol.withAlpha(0.15f * liveGlow), hRect.getX() - 10.0f, hRect.getCentreY(),
                                          liveCol.withAlpha(0.0f), hRect.getX() + 190.0f, hRect.getCentreY(), true);
            g.setGradientFill(sideWash);
            g.fillRect(hRect);
        }

        // Grazing metallic border reflection facing the tube
        juce::ColourGradient borderGrad(Palette::panelBorder.interpolatedWith(liveCol, 0.45f * liveGlow),
                                        hRect.getX(), hRect.getCentreY(),
                                        Palette::panelBorder,
                                        hRect.getX() + 140.0f, hRect.getCentreY(), false);
        g.setGradientFill(borderGrad);
        g.drawRoundedRectangle(hRect, 10.0f, 1.2f);
    }

    g.setColour(Palette::textMuted);
    g.setFont(juce::Font(juce::FontOptions().withHeight(10.5f).withStyle("Bold")));
    g.drawText("HARMONIC ORDER MIXER  (CHEBYSHEV SYNTHESIS)",
               harmonicPanelArea_.getX() + 14, harmonicPanelArea_.getY() + 8, 340, 16,
               juce::Justification::left, false);

    // Master Stage panel card (catches warm top-left light spill from the tube bay above it!)
    {
        const auto mRect = masterPanelArea_.toFloat();
        g.setColour(Palette::panelBg.withAlpha(0.95f));
        g.fillRoundedRectangle(mRect, 10.0f);

        if (liveGlow > 0.02f) {
            juce::Graphics::ScopedSaveState clip(g);
            juce::Path p;
            p.addRoundedRectangle(mRect, 10.0f);
            g.reduceClipRegion(p);

            juce::ColourGradient topWash(liveCol.withAlpha(0.13f * liveGlow), tubeCenter.x, mRect.getY() - 8.0f,
                                         liveCol.withAlpha(0.0f), tubeCenter.x + 170.0f, mRect.getBottom() + 20.0f, true);
            g.setGradientFill(topWash);
            g.fillRect(mRect);
        }

        juce::ColourGradient mBorderGrad(Palette::panelBorder.interpolatedWith(liveCol, 0.36f * liveGlow),
                                         tubeCenter.x, mRect.getY(),
                                         Palette::panelBorder,
                                         tubeCenter.x + 180.0f, mRect.getBottom(), false);
        g.setGradientFill(mBorderGrad);
        g.drawRoundedRectangle(mRect, 10.0f, 1.2f);
    }

    g.setColour(Palette::textMuted);
    g.setFont(juce::Font(juce::FontOptions().withHeight(10.5f).withStyle("Bold")));
    g.drawText("AMPLIFIER STAGE",
               masterPanelArea_.getX() + 14, masterPanelArea_.getY() + 8, 180, 16,
               juce::Justification::left, false);

    // Stereo Input & Output Meters
    drawStereoMeter(g, inMeterArea_.toFloat(),  dispInL_,  dispInR_,  "IN");
    drawStereoMeter(g, outMeterArea_.toFloat(), dispOutL_, dispOutR_, "OUT");
}

void TubeHarmonicsAudioProcessorEditor::resized() {
    auto area = getLocalBounds().reduced(14, 10);

    // 1. Header row (42 px): [Icon + Brand] ... [Tactile POWER] [Tube Preset Dropdown] [4x OS | Tube EQ | Auto-Gain]
    auto header = area.removeFromTop(42);
    tubeIconArea_ = header.removeFromLeft(38);
    header.removeFromLeft(228); // Brand title & Lokalia Audio subtitle

    auto utilityPills = header.removeFromRight(252);
    oversampleButton_.setBounds(utilityPills.removeFromLeft(70).reduced(2, 6));
    utilityPills.removeFromLeft(4);
    tubeEqButton_.setBounds(utilityPills.removeFromLeft(78).reduced(2, 6));
    utilityPills.removeFromLeft(4);
    autoGainButton_.setBounds(utilityPills.removeFromLeft(96).reduced(2, 6));

    header.removeFromRight(10);

    // Tactile master POWER switch sits directly to the left of the tube preset selector dropdown
    powerButton_.setBounds(header.removeFromLeft(86).reduced(0, 4));
    header.removeFromLeft(8);
    presetBox_.setBounds(header.reduced(0, 6));

    area.removeFromTop(10);

    // 2. Live Spectrum + Transfer Curve Visualizer (148 px)
    visualizer_.setBounds(area.removeFromTop(148));
    area.removeFromTop(10);

    // 3. Photorealistic Vacuum Tube Showcase (left, 190x214) + Harmonic Order Mixer Panel (right)
    auto midRow = area.removeFromTop(214);
    tubeVisual_.setBounds(midRow.removeFromLeft(190));
    midRow.removeFromLeft(10);
    harmonicPanelArea_ = midRow;
    {
        // Compact Anti-IMD A/B pill in the top-right header of the Harmonic Order Mixer bay
        antiImdButton_.setBounds(harmonicPanelArea_.getRight() - 14 - 84,
                                 harmonicPanelArea_.getY() + 6,
                                 84, 20);

        auto inner = harmonicPanelArea_.reduced(14, 10);
        inner.removeFromTop(20); // Section title space

        // Right-hand quick harmonic macro buttons
        auto macroCol = inner.removeFromRight(104);
        macroCol.removeFromTop(20);
        const int btnH = 30;
        const int btnGap = 7;
        evenOnlyBtn_.setBounds(macroCol.removeFromTop(btnH));
        macroCol.removeFromTop(btnGap);
        oddOnlyBtn_.setBounds(macroCol.removeFromTop(btnH));
        macroCol.removeFromTop(btnGap);
        balancedBtn_.setBounds(macroCol.removeFromTop(btnH));
        macroCol.removeFromTop(btnGap);
        clearHarmBtn_.setBounds(macroCol.removeFromTop(btnH));

        inner.removeFromRight(12);

        // 4 vertical faders for H2, H3, H4, H5
        const int colW = inner.getWidth() / 4;
        struct HarmonicCol {
            juce::Slider* slider;
            juce::Label* title;
            juce::Label* value;
        };
        const HarmonicCol cols[4] = {
            { &h2Slider_, &h2Title_, &h2Value_ },
            { &h3Slider_, &h3Title_, &h3Value_ },
            { &h4Slider_, &h4Title_, &h4Value_ },
            { &h5Slider_, &h5Title_, &h5Value_ }
        };

        for (int i = 0; i < 4; ++i) {
            auto col = inner.removeFromLeft(colW);
            cols[i].value->setBounds(col.removeFromTop(18));
            cols[i].title->setBounds(col.removeFromBottom(18));
            cols[i].slider->setBounds(col.reduced(8, 0));
        }
    }

    area.removeFromTop(10);

    // 4. Master Amplifier Stage + Stereo Meters (remaining height ~112 px)
    masterPanelArea_ = area;
    {
        auto inner = masterPanelArea_.reduced(14, 10);
        inner.removeFromTop(18);

        // Stereo IN & OUT meters on right
        outMeterArea_ = inner.removeFromRight(36);
        inner.removeFromRight(8);
        inMeterArea_ = inner.removeFromRight(36);
        inner.removeFromRight(14);

        // 5 vintage rotary knobs: DRIVE, WARMTH, STAGE, MIX, OUTPUT
        const int knobColW = inner.getWidth() / 5;
        struct KnobCol {
            juce::Slider* slider;
            juce::Label* title;
            juce::Label* value;
        };
        const KnobCol knobs[5] = {
            { &driveSlider_,  &driveTitle_,  &driveValue_ },
            { &warmthSlider_, &warmthTitle_, &warmthValue_ },
            { &stageSlider_,  &stageTitle_,  &stageValue_ },
            { &mixSlider_,    &mixTitle_,    &mixValue_ },
            { &outputSlider_, &outputTitle_, &outputValue_ }
        };

        for (int i = 0; i < 5; ++i) {
            auto col = inner.removeFromLeft(knobColW);
            knobs[i].title->setBounds(col.removeFromTop(15));
            knobs[i].value->setBounds(col.removeFromBottom(16));
            knobs[i].slider->setBounds(col.reduced(8, 0));
        }
    }
}

} // namespace tubeharmonics
