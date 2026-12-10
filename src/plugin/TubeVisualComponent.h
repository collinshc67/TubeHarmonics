#pragma once

#include <juce_gui_basics/juce_gui_basics.h>

#include "dsp/TubeHarmonicEngine.h"
#include "TubeLookAndFeel.h"

#include <algorithm>
#include <cmath>
#include <functional>

namespace tubeharmonics {

enum class TubeModel {
    Triode300B = 0, // Preset 0: 300B Triode (SET) — iconic ST shouldered "coke-bottle" globe
    PentodeEL34,    // Preset 1: EL34 Pentode — tall slim cylindrical power bottle
    TetrodeKT88,    // Preset 2: KT88 Push-Pull — stout wide-body muscular bottle
    Preamp12AX7,    // Preset 3: 12AX7 Preamp — compact 9-pin Noval with pinched exhaust tip
    Triode2A3,      // Preset 4: Pure 2nd Harmonic (Even) — classic ST-16 golden triode
    Tetrode6L6GC,   // Preset 5: Pure 3rd Harmonic (Odd) — classic stepped-shoulder beam tetrode
    DualTriode6SN7  // Preset 6: Mastering Polish — tall black-base studio reference dual-triode
};

/**
 * Interactive illuminated vacuum-tube amplifier showcase component.
 *
 * - Renders distinct tube silhouettes, internal plate structures, filaments, and sockets
 *   matching the active preset (300B, EL34, KT88, 12AX7, 2A3, 6L6GC, 6SN7GT).
 * - Dynamically scales filament incandescence, ambient chamber glow, and color temperature
 *   in response to Drive, H2–H5 harmonic weights, Mix, Warmth, Bypass, and live audio signal.
 * - Clicking the tube cycles to the next tube preset for playful hands-on exploration.
 */
class TubeVisualComponent final : public juce::Component,
                                  public juce::SettableTooltipClient {
public:
    TubeVisualComponent() {
        setMouseCursor(juce::MouseCursor::PointingHandCursor);
        setTooltip("Click to cycle vacuum tube presets");
    }

    std::function<void()> onClicked;

    void setTubeModelFromPresetIndex(int presetIndex) noexcept {
        const int clamped = juce::jlimit(0, 6, presetIndex);
        const auto next = static_cast<TubeModel>(clamped);
        if (next != model_) {
            model_ = next;
            repaint();
        }
    }

    void updateState(const dsp::TubeParameters& params, float audioLevel) noexcept {
        // Compute effective harmonic activity from Drive, H2..H5, Mix, and Warmth
        const float evenSum = params.h2 + 0.65f * params.h4;
        const float oddSum  = params.h3 + 0.65f * params.h5;
        const float totalHarm = juce::jlimit(0.0f, 1.0f, (evenSum + oddSum) * 0.62f);

        const float oddRatio = (evenSum + oddSum > 1.0e-4f)
                                   ? juce::jlimit(0.0f, 1.0f, oddSum / (evenSum + oddSum))
                                   : 0.0f;

        float targetBrightness = 0.0f;
        if (!params.bypassed) {
            const float activeMix = 0.15f + 0.85f * params.mix;
            const float driveContribution = 0.14f + 0.58f * params.drive;
            const float harmContribution  = 0.28f * totalHarm * (0.35f + 0.65f * params.drive);
            const float warmthBoost       = params.tubeEqEnabled ? (0.08f * params.warmth) : 0.0f;
            const float signalPulse       = 0.22f * juce::jlimit(0.0f, 1.0f, audioLevel) * (0.4f + 0.6f * params.drive);
            targetBrightness = juce::jlimit(0.08f, 1.0f,
                                            (driveContribution + harmContribution + warmthBoost + signalPulse) * activeMix);
        }

        // Smooth organic filament thermal inertia (warms up & cools down like tungsten!)
        const float rate = (targetBrightness > brightness_) ? 0.22f : 0.12f;
        brightness_ += rate * (targetBrightness - brightness_);
        oddBias_    += 0.20f * (oddRatio - oddBias_);
        bypassed_    = params.bypassed;
        driveLevel_  = params.drive;
        phase_      += 0.09f;
        if (phase_ > juce::MathConstants<float>::twoPi) {
            phase_ -= juce::MathConstants<float>::twoPi;
        }
        repaint();
    }

    void mouseUp(const juce::MouseEvent& e) override {
        if (e.mouseWasClicked() && onClicked) {
            onClicked();
        }
    }

    void paint(juce::Graphics& g) override {
        const auto bounds = getLocalBounds().toFloat();

        // Dark recessed amplifier tube chamber
        g.setColour(Palette::displayBg);
        g.fillRoundedRectangle(bounds, 10.0f);

        // Subtle vertical cage shadow / brushed inner backdrop
        {
            juce::ColourGradient chamberGrad(juce::Colour(0xff17151c), bounds.getCentreX(), bounds.getY(),
                                             juce::Colour(0xff0a090d), bounds.getCentreX(), bounds.getBottom(), false);
            g.setGradientFill(chamberGrad);
            g.fillRoundedRectangle(bounds.reduced(1.5f), 9.0f);
        }

        // Subtle organic heater shimmer (tiny ~2% flicker like warm filament)
        const float shimmer = 1.0f + 0.025f * std::sin(phase_) + 0.015f * std::sin(phase_ * 2.7f);
        const float glow = juce::jlimit(0.0f, 1.0f, brightness_ * shimmer);

        // Determine filament color temperature based on tube type + Even/Odd balance
        const juce::Colour warmGold  (0xffffb94a);
        const juce::Colour hotCopper (0xffff642b);
        const juce::Colour filamentCore = warmGold.interpolatedWith(hotCopper, oddBias_ * 0.72f);
        const juce::Colour hotWhite (0xfffff3d1);

        // Power pentodes/tetrodes (EL34, KT88, 6L6GC) get subtle authentic blue glass fluorescence when driven!
        const bool hasBlueFluorescence = (model_ == TubeModel::PentodeEL34 ||
                                          model_ == TubeModel::TetrodeKT88 ||
                                          model_ == TubeModel::Tetrode6L6GC);

        // Layout: top label area, central tube stage, bottom model caption
        auto inner = bounds.reduced(8.0f, 7.0f);
        auto headerArea = inner.removeFromTop(14.0f);
        auto footerArea = inner.removeFromBottom(24.0f);
        auto stage = inner.reduced(4.0f, 2.0f);

        const float cx = stage.getCentreX();
        const float cy = stage.getCentreY() + 2.0f;

        // Ambient radial glow illuminating the chamber behind the tube
        if (glow > 0.02f) {
            const float bloomR = std::max(stage.getWidth(), stage.getHeight()) * (0.52f + 0.35f * glow);
            juce::ColourGradient bloom(filamentCore.withAlpha(0.42f * glow), cx, cy,
                                       filamentCore.withAlpha(0.0f), cx + bloomR, cy + bloomR * 0.8f, true);
            g.setGradientFill(bloom);
            g.fillRoundedRectangle(bounds.reduced(2.0f), 9.0f);

            if (hasBlueFluorescence && glow > 0.35f) {
                const float blueAlpha = 0.18f * (glow - 0.35f) / 0.65f;
                juce::ColourGradient blueGlow(juce::Colour(0xff4da6ff).withAlpha(blueAlpha), cx, cy - 6.0f,
                                              juce::Colour(0x004da6ff), cx + bloomR * 0.75f, cy, true);
                g.setGradientFill(blueGlow);
                g.fillRoundedRectangle(bounds.reduced(2.0f), 9.0f);
            }
        }

        // Draw the active vacuum tube geometry
        drawTube(g, stage, glow, filamentCore, hotWhite, hasBlueFluorescence);

        // Chamber outer border (warms subtly with tube brightness)
        g.setColour(Palette::panelBorder.interpolatedWith(filamentCore, 0.32f * glow));
        g.drawRoundedRectangle(bounds.reduced(0.6f), 10.0f, 1.2f);

        // Top mini status label
        g.setColour(bypassed_ ? Palette::textMuted.withAlpha(0.6f) : filamentCore.withAlpha(0.85f));
        g.setFont(juce::Font(juce::FontOptions().withHeight(9.5f).withStyle("Bold")));
        g.drawText(bypassed_ ? "STANDBY" : "VACUUM TUBE", headerArea, juce::Justification::centred, false);

        // Footer tube model badge & topology subtitle
        auto nameRow = footerArea.removeFromTop(13.0f);
        g.setColour(Palette::textPrimary);
        g.setFont(juce::Font(juce::FontOptions().withHeight(11.5f).withStyle("Bold")));
        g.drawText(getTubeShortName(), nameRow, juce::Justification::centred, false);

        g.setColour(Palette::textMuted);
        g.setFont(juce::Font(juce::FontOptions().withHeight(9.0f)));
        g.drawText(getTubeSubtitle(), footerArea, juce::Justification::centred, false);
    }

private:
    const char* getTubeShortName() const noexcept {
        switch (model_) {
            case TubeModel::Triode300B:     return "300B";
            case TubeModel::PentodeEL34:    return "EL34";
            case TubeModel::TetrodeKT88:    return "KT88";
            case TubeModel::Preamp12AX7:    return "12AX7";
            case TubeModel::Triode2A3:      return "2A3";
            case TubeModel::Tetrode6L6GC:   return "6L6GC";
            case TubeModel::DualTriode6SN7: return "6SN7GT";
        }
        return "300B";
    }

    const char* getTubeSubtitle() const noexcept {
        switch (model_) {
            case TubeModel::Triode300B:     return "SET TRIODE";
            case TubeModel::PentodeEL34:    return "POWER PENTODE";
            case TubeModel::TetrodeKT88:    return "PUSH-PULL BEAM";
            case TubeModel::Preamp12AX7:    return "MINI DUAL TRIODE";
            case TubeModel::Triode2A3:      return "PURE EVEN TRIODE";
            case TubeModel::Tetrode6L6GC:   return "PURE ODD BEAM";
            case TubeModel::DualTriode6SN7: return "STUDIO TRIODE";
        }
        return "SET TRIODE";
    }

    juce::Path buildGlassPath(juce::Rectangle<float> glassRect) const {
        const float l = glassRect.getX();
        const float r = glassRect.getRight();
        const float t = glassRect.getY();
        const float b = glassRect.getBottom();
        const float cx = glassRect.getCentreX();
        const float w = glassRect.getWidth();
        const float h = glassRect.getHeight();

        juce::Path p;

        if (model_ == TubeModel::Triode300B || model_ == TubeModel::Triode2A3) {
            // Classic ST "Coke-bottle" shouldered triode silhouette
            const float topW = (model_ == TubeModel::Triode300B) ? w * 0.62f : w * 0.58f;
            const float shoulderY = t + h * 0.34f;
            const float waistY = t + h * 0.50f;
            p.startNewSubPath(l + w * 0.08f, b);
            p.cubicTo(l - w * 0.03f, b - h * 0.25f, l - w * 0.02f, waistY, l + w * 0.06f, shoulderY);
            p.cubicTo(l + w * 0.12f, t + h * 0.16f, cx - topW * 0.52f, t + h * 0.02f, cx, t);
            p.cubicTo(cx + topW * 0.52f, t + h * 0.02f, r - w * 0.12f, t + h * 0.16f, r - w * 0.06f, shoulderY);
            p.cubicTo(r + w * 0.02f, waistY, r + w * 0.03f, b - h * 0.25f, r - w * 0.08f, b);
            p.closeSubPath();
        } else if (model_ == TubeModel::Preamp12AX7) {
            // Compact miniature 9-pin tube with iconic pinched glass exhaust tip on top
            const float tipH = h * 0.12f;
            const float shoulderY = t + tipH + h * 0.16f;
            p.startNewSubPath(l, b);
            p.lineTo(l, shoulderY);
            p.cubicTo(l, t + tipH, cx - w * 0.18f, t + tipH, cx - w * 0.09f, t + tipH * 0.55f);
            p.quadraticTo(cx, t - 1.0f, cx + w * 0.09f, t + tipH * 0.55f);
            p.cubicTo(cx + w * 0.18f, t + tipH, r, t + tipH, r, shoulderY);
            p.lineTo(r, b);
            p.closeSubPath();
        } else if (model_ == TubeModel::TetrodeKT88 || model_ == TubeModel::Tetrode6L6GC) {
            // Muscular wide-body bottle with slight stepped top dome
            const float domeY = t + h * 0.24f;
            p.startNewSubPath(l + w * 0.04f, b);
            p.lineTo(l, domeY + h * 0.08f);
            p.cubicTo(l, t + h * 0.06f, cx - w * 0.38f, t, cx, t);
            p.cubicTo(cx + w * 0.38f, t, r, t + h * 0.06f, r, domeY + h * 0.08f);
            p.lineTo(r - w * 0.04f, b);
            p.closeSubPath();
        } else {
            // EL34 / 6SN7GT: sleek straight tubular cylinder with rounded glass dome
            const float domeR = w * 0.5f;
            p.startNewSubPath(l, b);
            p.lineTo(l, t + domeR * 0.85f);
            p.cubicTo(l, t + domeR * 0.15f, cx - domeR * 0.65f, t, cx, t);
            p.cubicTo(cx + domeR * 0.65f, t, r, t + domeR * 0.15f, r, t + domeR * 0.85f);
            p.lineTo(r, b);
            p.closeSubPath();
        }

        return p;
    }

    void drawTube(juce::Graphics& g,
                  juce::Rectangle<float> stage,
                  float glow,
                  juce::Colour filamentCore,
                  juce::Colour hotWhite,
                  bool hasBlueFluorescence) const {
        const float cx = stage.getCentreX();
        const float maxH = stage.getHeight();

        // Proportions customized per vacuum tube family
        float glassW = 50.0f;
        float glassH = maxH * 0.78f;
        float baseH  = maxH * 0.18f;
        float baseW  = 46.0f;
        bool hasMetalRing = false;
        bool isMiniaturePins = false;

        switch (model_) {
            case TubeModel::Triode300B:
                glassW = 64.0f; glassH = maxH * 0.79f; baseH = maxH * 0.18f; baseW = 46.0f;
                break;
            case TubeModel::PentodeEL34:
                glassW = 44.0f; glassH = maxH * 0.80f; baseH = maxH * 0.17f; baseW = 44.0f;
                hasMetalRing = true;
                break;
            case TubeModel::TetrodeKT88:
                glassW = 66.0f; glassH = maxH * 0.78f; baseH = maxH * 0.18f; baseW = 54.0f;
                hasMetalRing = true;
                break;
            case TubeModel::Preamp12AX7:
                glassW = 36.0f; glassH = maxH * 0.68f; baseH = maxH * 0.13f; baseW = 34.0f;
                isMiniaturePins = true;
                break;
            case TubeModel::Triode2A3:
                glassW = 58.0f; glassH = maxH * 0.77f; baseH = maxH * 0.18f; baseW = 44.0f;
                break;
            case TubeModel::Tetrode6L6GC:
                glassW = 54.0f; glassH = maxH * 0.78f; baseH = maxH * 0.18f; baseW = 48.0f;
                hasMetalRing = true;
                break;
            case TubeModel::DualTriode6SN7:
                glassW = 46.0f; glassH = maxH * 0.75f; baseH = maxH * 0.21f; baseW = 46.0f;
                break;
        }

        const float totalH = glassH + baseH;
        const float topY = stage.getBottom() - totalH - (isMiniaturePins ? 5.0f : 1.0f);
        const juce::Rectangle<float> glassRect(cx - glassW * 0.5f, topY, glassW, glassH);
        const juce::Rectangle<float> baseRect(cx - baseW * 0.5f, glassRect.getBottom() - 2.0f, baseW, baseH);

        const auto glassPath = buildGlassPath(glassRect);

        // 1. Glass bulb dark smoked fill
        {
            juce::ColourGradient glassFill(juce::Colour(0xff25222c), glassRect.getX(), glassRect.getY(),
                                           juce::Colour(0xff121016), glassRect.getRight(), glassRect.getBottom(), false);
            g.setGradientFill(glassFill);
            g.fillPath(glassPath);
        }

        // Clip internal tube hardware (getter, mica, plates, filaments, inner glow) cleanly inside glass envelope
        {
            juce::Graphics::ScopedSaveState clipState(g);
            g.reduceClipRegion(glassPath);

            // Chrome barium getter flash coating inside top dome
            const float getterH = glassH * ((model_ == TubeModel::Preamp12AX7) ? 0.24f : 0.19f);
            juce::ColourGradient getterGrad(juce::Colour(0xaa9a98a8), cx - glassW * 0.15f, glassRect.getY(),
                                            juce::Colour(0x0024222c), cx, glassRect.getY() + getterH, false);
            g.setGradientFill(getterGrad);
            g.fillRect(glassRect.getX(), glassRect.getY(), glassW, getterH);

            // Subtle blue inner-glass electron fluorescence for power pentodes/tetrodes
            if (hasBlueFluorescence && glow > 0.25f) {
                const float blueStrength = juce::jlimit(0.0f, 1.0f, (glow - 0.25f) / 0.75f);
                g.setColour(juce::Colour(0xff52a8ff).withAlpha(0.24f * blueStrength));
                g.strokePath(glassPath, juce::PathStrokeType(4.5f));
            }

            // Internal warm radiance filling the glass cavity
            if (glow > 0.01f) {
                const float glowCy = glassRect.getCentreY() + glassH * 0.06f;
                juce::ColourGradient innerGlow(filamentCore.withAlpha(0.68f * glow), cx, glowCy,
                                               filamentCore.withAlpha(0.0f), cx + glassW * 0.65f, glowCy + glassH * 0.45f, true);
                g.setGradientFill(innerGlow);
                g.fillRect(glassRect);
            }

            // Top and bottom translucent mica spacer discs
            const float micaW = glassW * 0.68f;
            const float topMicaY = glassRect.getY() + glassH * 0.28f;
            const float botMicaY = glassRect.getBottom() - glassH * 0.17f;
            g.setColour(juce::Colour(0x44d8d2c8));
            g.fillRoundedRectangle(cx - micaW * 0.5f, topMicaY, micaW, 2.5f, 1.0f);
            g.fillRoundedRectangle(cx - micaW * 0.5f, botMicaY, micaW, 2.5f, 1.0f);

            // Internal metallic anode plate structure & glowing cathode heaters
            const float plateTop = topMicaY + 3.0f;
            const float plateBot = botMicaY - 2.0f;
            const float plateH = std::max(10.0f, plateBot - plateTop);

            // Vertical support rods
            g.setColour(juce::Colour(0x88767282));
            g.drawVerticalLine(juce::roundToInt(cx - micaW * 0.34f), topMicaY - 4.0f, glassRect.getBottom());
            g.drawVerticalLine(juce::roundToInt(cx + micaW * 0.34f), topMicaY - 4.0f, glassRect.getBottom());

            if (model_ == TubeModel::Preamp12AX7 || model_ == TubeModel::DualTriode6SN7) {
                // Dual side-by-side triode plates with twin orange cathode heater tips!
                const float eachW = glassW * 0.25f;
                const float offset = glassW * 0.17f;
                for (float side : { -1.0f, 1.0f }) {
                    const float px = cx + side * offset - eachW * 0.5f;
                    g.setColour(juce::Colour(0xff2c2934));
                    g.fillRoundedRectangle(px, plateTop, eachW, plateH, 2.0f);
                    g.setColour(juce::Colour(0x558e8a9c));
                    g.drawRoundedRectangle(px, plateTop, eachW, plateH, 2.0f, 0.9f);

                    // Glowing heater tips peeking above & below each plate
                    if (glow > 0.02f) {
                        const float hx = cx + side * offset;
                        const float rGlow = 5.5f + 5.0f * glow;
                        for (float hy : { plateTop - 2.0f, plateBot + 2.0f }) {
                            juce::ColourGradient tipG(hotWhite.withAlpha(0.95f * glow), hx, hy,
                                                      filamentCore.withAlpha(0.0f), hx + rGlow, hy + rGlow, true);
                            g.setGradientFill(tipG);
                            g.fillEllipse(hx - rGlow, hy - rGlow, rGlow * 2.0f, rGlow * 2.0f);

                            g.setColour(hotWhite.interpolatedWith(filamentCore, 0.35f).withAlpha(0.9f * glow));
                            g.fillEllipse(hx - 2.2f, hy - 2.2f, 4.4f, 4.4f);
                        }
                    }
                }
            } else {
                // Large central power-tube anode box plate with glowing filament windows
                const float plateW = glassW * ((model_ == TubeModel::TetrodeKT88) ? 0.56f : 0.48f);
                const juce::Rectangle<float> plate(cx - plateW * 0.5f, plateTop, plateW, plateH);

                // Side cooling fins
                g.setColour(juce::Colour(0xff23202a));
                g.fillRect(plate.getX() - 4.0f, plateTop + 4.0f, 4.0f, plateH - 8.0f);
                g.fillRect(plate.getRight(), plateTop + 4.0f, 4.0f, plateH - 8.0f);

                // Anode plate body
                juce::ColourGradient plateGrad(juce::Colour(0xff383442), plate.getX(), plate.getY(),
                                               juce::Colour(0xff1f1d26), plate.getRight(), plate.getBottom(), false);
                g.setGradientFill(plateGrad);
                g.fillRoundedRectangle(plate, 3.0f);
                g.setColour(juce::Colour(0x559894a6));
                g.drawRoundedRectangle(plate, 3.0f, 1.0f);

                // Glowing filament core visible through central plate slits & top/bottom ends
                if (glow > 0.02f) {
                    const float coreW = plateW * 0.24f;
                    const juce::Rectangle<float> slit(cx - coreW * 0.5f, plateTop + 5.0f, coreW, plateH - 10.0f);

                    // Radiant halo around central filament window
                    const float haloR = plateW * (0.55f + 0.35f * glow);
                    juce::ColourGradient halo(filamentCore.withAlpha(0.85f * glow), cx, plate.getCentreY(),
                                              filamentCore.withAlpha(0.0f), cx + haloR, plate.getCentreY(), true);
                    g.setGradientFill(halo);
                    g.fillEllipse(cx - haloR, plate.getCentreY() - haloR * 0.9f, haloR * 2.0f, haloR * 1.8f);

                    // Incandescent filament bar
                    const auto coreColor = filamentCore.interpolatedWith(hotWhite, 0.35f + 0.55f * glow);
                    g.setColour(coreColor.withAlpha(0.25f + 0.75f * glow));
                    g.fillRoundedRectangle(slit, coreW * 0.45f);

                    // Bright cathode heater glow peeking out top & bottom of anode
                    for (float hy : { plateTop - 1.5f, plateBot + 1.5f }) {
                        const float hr = 7.0f + 5.0f * glow;
                        juce::ColourGradient capG(hotWhite.withAlpha(0.9f * glow), cx, hy,
                                                  filamentCore.withAlpha(0.0f), cx + hr, hy, true);
                        g.setGradientFill(capG);
                        g.fillEllipse(cx - hr, hy - hr * 0.65f, hr * 2.0f, hr * 1.3f);
                    }
                }

                // Horizontal grid ribs across plate window
                g.setColour(juce::Colour(0x6616141a));
                for (int r = 1; r <= 4; ++r) {
                    const float ry = plateTop + plateH * (static_cast<float>(r) / 5.0f);
                    g.drawHorizontalLine(juce::roundToInt(ry), plate.getX() + 3.0f, plate.getRight() - 3.0f);
                }
            }

            // Glass specular highlight streak on left curve
            juce::Path highlight;
            highlight.startNewSubPath(glassRect.getX() + glassW * 0.22f, glassRect.getY() + glassH * 0.20f);
            highlight.quadraticTo(glassRect.getX() + glassW * 0.14f, glassRect.getCentreY(),
                                  glassRect.getX() + glassW * 0.20f, glassRect.getBottom() - glassH * 0.14f);
            g.setColour(juce::Colour(0x30ffffff));
            g.strokePath(highlight, juce::PathStrokeType(2.2f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
        }

        // 2. Crisp glass bulb outline
        g.setColour(juce::Colour(0x55ffffff).interpolatedWith(filamentCore, 0.45f * glow));
        g.strokePath(glassPath, juce::PathStrokeType(1.3f));

        // 3. Tube socket / base
        if (isMiniaturePins) {
            // Miniature metallic 9-pin socket collar + tiny pins
            juce::ColourGradient sockGrad(juce::Colour(0xff524d5c), baseRect.getX(), baseRect.getY(),
                                          juce::Colour(0xff25222c), baseRect.getRight(), baseRect.getBottom(), false);
            g.setGradientFill(sockGrad);
            g.fillRoundedRectangle(baseRect, 3.0f);
            g.setColour(juce::Colour(0x44ffffff));
            g.drawRoundedRectangle(baseRect, 3.0f, 0.9f);

            g.setColour(juce::Colour(0xffb5a898));
            for (int pin = -2; pin <= 2; ++pin) {
                const float px = cx + static_cast<float>(pin) * 5.0f;
                g.fillRect(px - 0.8f, baseRect.getBottom(), 1.6f, 4.5f);
            }
        } else {
            // Classic Bakelite octal / UX4 base
            juce::ColourGradient baseGrad(juce::Colour(0xff38333f), baseRect.getX(), baseRect.getY(),
                                          juce::Colour(0xff16141b), baseRect.getRight(), baseRect.getBottom(), false);
            g.setGradientFill(baseGrad);
            g.fillRoundedRectangle(baseRect, 3.5f);

            if (hasMetalRing) {
                // Brushed chrome/nickel collar band (classic EL34 / KT88 / 6L6GC)
                g.setColour(juce::Colour(0x88b4b0be));
                g.fillRect(baseRect.getX() + 1.0f, baseRect.getY() + 1.5f, baseRect.getWidth() - 2.0f, 4.0f);
            }

            // Subtle warm reflection on top edge of socket
            if (glow > 0.05f) {
                g.setColour(filamentCore.withAlpha(0.45f * glow));
                g.drawHorizontalLine(juce::roundToInt(baseRect.getY() + 1.0f),
                                     baseRect.getX() + 4.0f, baseRect.getRight() - 4.0f);
            }

            g.setColour(juce::Colour(0x33ffffff));
            g.drawRoundedRectangle(baseRect, 3.5f, 1.0f);
        }
    }

    TubeModel model_ = TubeModel::Triode300B;
    float brightness_ = 0.45f;
    float oddBias_ = 0.15f;
    float driveLevel_ = 0.50f;
    float phase_ = 0.0f;
    bool bypassed_ = false;
};

} // namespace tubeharmonics
