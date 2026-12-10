#pragma once

#include <juce_gui_basics/juce_gui_basics.h>

namespace tubeharmonics {

namespace Palette {
inline const juce::Colour chassisDark   { 0xff121116 };
inline const juce::Colour panelBg       { 0xff1a1820 };
inline const juce::Colour panelBorder   { 0xff2e2a36 };
inline const juce::Colour displayBg     { 0xff0d0c10 };
inline const juce::Colour textPrimary   { 0xfff5ede2 };
inline const juce::Colour textMuted     { 0xff9b9188 };
inline const juce::Colour evenAmber     { 0xffffa63b }; // Warm tungsten amber for even harmonics (H2, H4)
inline const juce::Colour oddCopper     { 0xffff683b }; // Warm copper-red for odd harmonics (H3, H5)
inline const juce::Colour glowSoft      { 0x44ff9c38 };
inline const juce::Colour trackDark     { 0xff26232e };
inline const juce::Colour meterGreen    { 0xff5fd17c };
inline const juce::Colour meterAmber    { 0xffffb84d };
inline const juce::Colour meterRed      { 0xffff4f4f };
} // namespace Palette

class TubeLookAndFeel final : public juce::LookAndFeel_V4 {
public:
    TubeLookAndFeel() {
        setColour(juce::ResizableWindow::backgroundColourId, Palette::chassisDark);
        setColour(juce::Label::textColourId, Palette::textPrimary);
        setColour(juce::ComboBox::backgroundColourId, Palette::panelBg);
        setColour(juce::ComboBox::outlineColourId, Palette::panelBorder);
        setColour(juce::ComboBox::textColourId, Palette::textPrimary);
        setColour(juce::ComboBox::arrowColourId, Palette::evenAmber);
        setColour(juce::PopupMenu::backgroundColourId, Palette::panelBg);
        setColour(juce::PopupMenu::textColourId, Palette::textPrimary);
        setColour(juce::PopupMenu::highlightedBackgroundColourId, Palette::evenAmber.withAlpha(0.25f));
        setColour(juce::PopupMenu::highlightedTextColourId, Palette::textPrimary);
    }

    void drawRotarySlider(juce::Graphics& g,
                          int x, int y, int width, int height,
                          float sliderPosProportional,
                          float rotaryStartAngle, float rotaryEndAngle,
                          juce::Slider& slider) override {
        const auto bounds = juce::Rectangle<float>(static_cast<float>(x), static_cast<float>(y),
                                                   static_cast<float>(width), static_cast<float>(height)).reduced(4.0f);
        const float radius = juce::jmin(bounds.getWidth(), bounds.getHeight()) * 0.5f;
        const auto centre = bounds.getCentre();
        const float arcRadius = radius - 3.0f;
        const float knobRadius = radius - 9.0f;
        const float angle = rotaryStartAngle + sliderPosProportional * (rotaryEndAngle - rotaryStartAngle);

        const auto accent = slider.findColour(juce::Slider::rotarySliderFillColourId, true);
        const auto activeAccent = accent.isTransparent() ? Palette::evenAmber : accent;

        // Background track arc
        juce::Path bgArc;
        bgArc.addCentredArc(centre.x, centre.y, arcRadius, arcRadius, 0.0f,
                            rotaryStartAngle, rotaryEndAngle, true);
        g.setColour(Palette::trackDark);
        g.strokePath(bgArc, juce::PathStrokeType(3.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

        // Active value arc with warm glow
        if (sliderPosProportional > 0.001f) {
            juce::Path valueArc;
            valueArc.addCentredArc(centre.x, centre.y, arcRadius, arcRadius, 0.0f,
                                   rotaryStartAngle, angle, true);
            g.setColour(activeAccent.withAlpha(0.28f));
            g.strokePath(valueArc, juce::PathStrokeType(7.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
            g.setColour(activeAccent);
            g.strokePath(valueArc, juce::PathStrokeType(3.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
        }

        // Machined aluminum/bakelite knob body
        juce::ColourGradient knobGrad(juce::Colour(0xff322e3a), centre.x - knobRadius * 0.4f, centre.y - knobRadius * 0.5f,
                                      juce::Colour(0xff17151c), centre.x + knobRadius * 0.6f, centre.y + knobRadius * 0.7f,
                                      true);
        g.setGradientFill(knobGrad);
        g.fillEllipse(centre.x - knobRadius, centre.y - knobRadius, knobRadius * 2.0f, knobRadius * 2.0f);

        // Subtle rim highlight
        g.setColour(juce::Colour(0x33ffffff));
        g.drawEllipse(centre.x - knobRadius, centre.y - knobRadius, knobRadius * 2.0f, knobRadius * 2.0f, 1.0f);

        // Glowing pointer line
        juce::Path pointer;
        const float pointerLength = knobRadius * 0.62f;
        const float pointerThickness = 2.6f;
        pointer.addRoundedRectangle(-pointerThickness * 0.5f, -knobRadius + 3.0f, pointerThickness, pointerLength, 1.2f);
        pointer.applyTransform(juce::AffineTransform::rotation(angle).translated(centre.x, centre.y));

        g.setColour(activeAccent);
        g.fillPath(pointer);
    }

    void drawLinearSlider(juce::Graphics& g,
                          int x, int y, int width, int height,
                          float sliderPos, float /*minSliderPos*/, float /*maxSliderPos*/,
                          const juce::Slider::SliderStyle style,
                          juce::Slider& slider) override {
        if (style != juce::Slider::LinearVertical) {
            LookAndFeel_V4::drawLinearSlider(g, x, y, width, height, sliderPos, 0.0f, 0.0f, style, slider);
            return;
        }

        const auto accent = slider.findColour(juce::Slider::trackColourId, true);
        const auto activeAccent = accent.isTransparent() ? Palette::evenAmber : accent;

        const float cx = static_cast<float>(x) + static_cast<float>(width) * 0.5f;
        const float trackW = 8.0f;
        const float top = static_cast<float>(y) + 8.0f;
        const float bottom = static_cast<float>(y + height) - 8.0f;
        const float clampedPos = juce::jlimit(top, bottom, sliderPos);

        // Subtle scale ticks beside the fader slot
        g.setColour(Palette::panelBorder.brighter(0.15f));
        for (int i = 0; i <= 4; ++i) {
            const float ty = top + (bottom - top) * (static_cast<float>(i) / 4.0f);
            g.drawHorizontalLine(juce::roundToInt(ty), cx - 14.0f, cx - 8.0f);
            g.drawHorizontalLine(juce::roundToInt(ty), cx + 8.0f, cx + 14.0f);
        }

        // Recessed fader track
        g.setColour(Palette::displayBg);
        g.fillRoundedRectangle(cx - trackW * 0.5f, top, trackW, bottom - top, 4.0f);
        g.setColour(Palette::panelBorder);
        g.drawRoundedRectangle(cx - trackW * 0.5f, top, trackW, bottom - top, 4.0f, 1.0f);

        // Illuminated active fill from bottom up to thumb
        const float fillH = bottom - clampedPos;
        if (fillH > 1.0f) {
            g.setColour(activeAccent.withAlpha(0.25f));
            g.fillRoundedRectangle(cx - trackW * 0.85f, clampedPos, trackW * 1.7f, fillH, 5.0f);

            juce::ColourGradient fillGrad(activeAccent.brighter(0.2f), cx, clampedPos,
                                          activeAccent.darker(0.35f), cx, bottom, false);
            g.setGradientFill(fillGrad);
            g.fillRoundedRectangle(cx - trackW * 0.38f, clampedPos, trackW * 0.76f, fillH, 3.0f);
        }

        // Tactile machined fader cap
        const float capW = 28.0f;
        const float capH = 14.0f;
        const juce::Rectangle<float> capRect(cx - capW * 0.5f, clampedPos - capH * 0.5f, capW, capH);

        juce::ColourGradient capGrad(juce::Colour(0xff423d4d), capRect.getX(), capRect.getY(),
                                     juce::Colour(0xff201d27), capRect.getX(), capRect.getBottom(), false);
        g.setGradientFill(capGrad);
        g.fillRoundedRectangle(capRect, 4.0f);

        g.setColour(juce::Colour(0x44ffffff));
        g.drawRoundedRectangle(capRect, 4.0f, 1.0f);

        // Glowing center grip indicator on cap
        g.setColour(activeAccent);
        g.fillRoundedRectangle(cx - 8.0f, clampedPos - 1.2f, 16.0f, 2.4f, 1.0f);
    }

    void drawToggleButton(juce::Graphics& g,
                          juce::ToggleButton& button,
                          bool shouldDrawButtonAsHighlighted,
                          bool shouldDrawButtonAsDown) override {
        const auto bounds = button.getLocalBounds().toFloat().reduced(1.0f);
        const bool isOn = button.getToggleState();

        // Dedicated tactile machined hardware POWER switch (placed left of preset dropdown)
        if (button.getComponentID() == "powerSwitch") {
            // Outer recessed anodized metal bezel
            g.setColour(Palette::displayBg);
            g.fillRoundedRectangle(bounds, 7.0f);

            const auto inner = bounds.reduced(2.0f);
            if (isOn) {
                // Warm illuminated brushed-metal tactile rocker cap
                juce::ColourGradient capGrad(juce::Colour(0xff3e2c1b), inner.getX(), inner.getY(),
                                             juce::Colour(0xff241a12), inner.getX(), inner.getBottom(), false);
                g.setGradientFill(capGrad);
                g.fillRoundedRectangle(inner, 5.5f);

                // Warm top bevel highlight & amber glow border
                g.setColour(Palette::evenAmber.withAlpha(shouldDrawButtonAsHighlighted ? 0.95f : 0.78f));
                g.drawRoundedRectangle(inner, 5.5f, 1.3f);
            } else {
                // Matte dark unpowered tactile cap
                juce::ColourGradient capGrad(juce::Colour(shouldDrawButtonAsHighlighted ? 0xff282530 : 0xff211e28),
                                             inner.getX(), inner.getY(),
                                             juce::Colour(0xff141219), inner.getX(), inner.getBottom(), false);
                g.setGradientFill(capGrad);
                g.fillRoundedRectangle(inner, 5.5f);
                g.setColour(Palette::panelBorder.brighter(shouldDrawButtonAsHighlighted ? 0.25f : 0.05f));
                g.drawRoundedRectangle(inner, 5.5f, 1.1f);
            }

            // Slight tactile press offset
            const float yOff = shouldDrawButtonAsDown ? 0.8f : 0.0f;

            // Crisp vector Power icon (arc + vertical stem) on the left
            const float iconCx = inner.getX() + 15.0f;
            const float iconCy = inner.getCentreY() + yOff;
            const float iconR  = 5.6f;

            if (isOn) {
                g.setColour(Palette::evenAmber.withAlpha(0.32f));
                g.fillEllipse(iconCx - iconR * 1.9f, iconCy - iconR * 1.9f, iconR * 3.8f, iconR * 3.8f);
            }

            juce::Path powerArc;
            powerArc.addCentredArc(iconCx, iconCy, iconR, iconR, 0.0f, 0.55f, juce::MathConstants<float>::twoPi - 0.55f, true);
            const auto iconCol = isOn ? Palette::evenAmber.brighter(0.25f) : Palette::textMuted.withAlpha(0.65f);
            g.setColour(iconCol);
            g.strokePath(powerArc, juce::PathStrokeType(1.8f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
            g.drawLine(iconCx, iconCy - iconR - 1.2f, iconCx, iconCy - 0.8f, 1.8f);

            // Clear status text ("PWR ON" / "PWR OFF")
            g.setColour(isOn ? Palette::textPrimary : Palette::textMuted.withAlpha(0.75f));
            g.setFont(juce::Font(juce::FontOptions().withHeight(11.0f).withStyle("Bold")));
            g.drawText(isOn ? "POWER" : "OFF",
                       inner.withTrimmedLeft(24.0f).withTrimmedRight(4.0f).translated(0.0f, yOff),
                       juce::Justification::centred, false);
            return;
        }

        const auto pillBounds = bounds.reduced(0.5f);
        g.setColour(isOn ? Palette::evenAmber.withAlpha(0.18f)
                         : (shouldDrawButtonAsHighlighted ? Palette::panelBg.brighter(0.08f) : Palette::panelBg));
        g.fillRoundedRectangle(pillBounds, 6.0f);

        g.setColour(isOn ? Palette::evenAmber.withAlpha(0.85f) : Palette::panelBorder);
        g.drawRoundedRectangle(pillBounds, 6.0f, 1.2f);

        // LED indicator dot (adapts cleanly for compact chart pills)
        const bool compact = pillBounds.getHeight() < 23.0f;
        const float dotR = compact ? 2.6f : 3.5f;
        const float dotX = pillBounds.getX() + (compact ? 9.0f : 11.0f);
        const float dotY = pillBounds.getCentreY();
        if (isOn) {
            g.setColour(Palette::evenAmber.withAlpha(0.35f));
            g.fillEllipse(dotX - dotR * 2.0f, dotY - dotR * 2.0f, dotR * 4.0f, dotR * 4.0f);
            g.setColour(Palette::evenAmber);
        } else {
            g.setColour(Palette::textMuted.withAlpha(0.4f));
        }
        g.fillEllipse(dotX - dotR, dotY - dotR, dotR * 2.0f, dotR * 2.0f);

        g.setColour(isOn ? Palette::textPrimary : Palette::textMuted);
        g.setFont(juce::Font(juce::FontOptions().withHeight(compact ? 10.5f : 12.0f).withStyle("Bold")));
        g.drawText(button.getButtonText(),
                   pillBounds.withTrimmedLeft(compact ? 15.0f : 19.0f).withTrimmedRight(5.0f),
                   juce::Justification::centred, false);
    }

    void drawButtonBackground(juce::Graphics& g,
                              juce::Button& button,
                              const juce::Colour& /*backgroundColour*/,
                              bool shouldDrawButtonAsHighlighted,
                              bool shouldDrawButtonAsDown) override {
        const auto bounds = button.getLocalBounds().toFloat().reduced(1.0f);
        auto bg = Palette::panelBg.brighter(shouldDrawButtonAsDown ? 0.14f : (shouldDrawButtonAsHighlighted ? 0.07f : 0.0f));
        g.setColour(bg);
        g.fillRoundedRectangle(bounds, 5.0f);
        g.setColour(shouldDrawButtonAsHighlighted ? Palette::evenAmber.withAlpha(0.6f) : Palette::panelBorder);
        g.drawRoundedRectangle(bounds, 5.0f, 1.0f);
    }

    void drawComboBox(juce::Graphics& g,
                      int width, int height,
                      bool /*isButtonDown*/,
                      int buttonX, int buttonY, int buttonW, int buttonH,
                      juce::ComboBox& /*box*/) override {
        const auto bounds = juce::Rectangle<float>(0.0f, 0.0f, static_cast<float>(width), static_cast<float>(height)).reduced(1.0f);
        g.setColour(Palette::displayBg);
        g.fillRoundedRectangle(bounds, 6.0f);
        g.setColour(Palette::panelBorder);
        g.drawRoundedRectangle(bounds, 6.0f, 1.1f);

        // Downward chevron arrow
        juce::Path arrow;
        const float cx = static_cast<float>(buttonX) + static_cast<float>(buttonW) * 0.5f;
        const float cy = static_cast<float>(buttonY) + static_cast<float>(buttonH) * 0.5f;
        arrow.startNewSubPath(cx - 4.0f, cy - 2.0f);
        arrow.lineTo(cx, cy + 2.5f);
        arrow.lineTo(cx + 4.0f, cy - 2.0f);
        g.setColour(Palette::evenAmber);
        g.strokePath(arrow, juce::PathStrokeType(1.6f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
    }
};

} // namespace tubeharmonics
