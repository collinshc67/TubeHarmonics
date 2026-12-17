#pragma once

#include <juce_gui_basics/juce_gui_basics.h>
#include <BinaryData.h>

#include "dsp/TubeHarmonicEngine.h"
#include "TubeLookAndFeel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>

namespace tubeharmonics {

enum class TubeModel {
    Triode300B = 0, // Preset 0: 300B Triode (SET)
    PentodeEL34,    // Preset 1: EL34 Pentode
    TetrodeKT88,    // Preset 2: KT88 Push-Pull
    Preamp12AX7,    // Preset 3: 12AX7 Preamp Warmth
    Triode2A3,      // Preset 4: Pure 2nd Harmonic (Even)
    Tetrode6L6GC,   // Preset 5: Pure 3rd Harmonic (Odd)
    DualTriode6SN7  // Preset 6: Mastering Polish
};

/**
 * Photorealistic illuminated vacuum-tube amplifier showcase component.
 *
 * Uses studio-rendered dark/lit/bloom PNG layers embedded via BinaryData for each of
 * the 7 vacuum tube models, combined with:
 * - Real-time multi-layer incandescent filament heating & volumetric bloom
 * - Authentic subtle blue glass fluorescence on driven power pentodes/tetrodes
 * - Dark mirrored brushed-metal amplifier deck reflecting the live tube glow
 * - Live glow & color telemetry exposed so PluginEditor can cast warm ambient light spill
 *   outward across the surrounding plugin faceplate
 */
class TubeVisualComponent final : public juce::Component,
                                  public juce::SettableTooltipClient {
public:
    TubeVisualComponent() {
        setMouseCursor(juce::MouseCursor::PointingHandCursor);
        setTooltip("Click to swap vacuum tube presets");
        loadTubeAssets();
    }

    std::function<void()> onClicked;

    void setTubeModelFromPresetIndex(int presetIndex) noexcept {
        const int clamped = juce::jlimit(0, static_cast<int>(kNumModels) - 1, presetIndex);
        const auto next = static_cast<TubeModel>(clamped);
        if (next != model_) {
            model_ = next;
            repaint();
        }
    }

    void updateState(const dsp::TubeParameters& params, float audioLevel) noexcept {
        const float evenSum = params.h2 + 0.65f * params.h4;
        const float oddSum  = params.h3 + 0.65f * params.h5;
        const float totalHarm = juce::jlimit(0.0f, 1.0f, (evenSum + oddSum) * 0.65f);

        const float oddRatio = (evenSum + oddSum > 1.0e-4f)
                                   ? juce::jlimit(0.0f, 1.0f, oddSum / (evenSum + oddSum))
                                   : 0.0f;

        float targetBrightness = 0.0f;
        if (!params.bypassed) {
            const float activeMix = 0.16f + 0.84f * params.mix;
            // Nonlinear perceptual curve so hi-fi 25-45% Drive has a warm, inviting tungsten glow,
            // while cranking Drive toward 100% blazes dramatically brighter!
            const float driveVis = std::pow(juce::jlimit(0.0f, 1.0f, params.drive), 0.72f);
            const float driveContribution = 0.22f + 0.52f * driveVis;
            const float harmContribution  = 0.28f * totalHarm * (0.45f + 0.55f * driveVis);
            const float warmthBoost       = params.tubeEqEnabled ? (0.07f * params.warmth) : 0.0f;
            const float signalPulse       = 0.22f * juce::jlimit(0.0f, 1.0f, audioLevel) * (0.45f + 0.55f * driveVis);
            targetBrightness = juce::jlimit(0.10f, 1.15f,
                                            (driveContribution + harmContribution + warmthBoost + signalPulse) * activeMix);
        }

        const float prevBrightness = brightness_;
        const bool prevBypassed = bypassed_;

        // Smooth tungsten thermal inertia (heats up promptly, cools completely to 0 when Power is OFF)
        const float rate = (targetBrightness > brightness_) ? 0.20f : 0.14f;
        brightness_ += rate * (targetBrightness - brightness_);
        if (params.bypassed && brightness_ < 0.005f) {
            brightness_ = 0.0f;
        }
        oddBias_    += 0.18f * (oddRatio - oddBias_);
        bypassed_    = params.bypassed;
        if (!bypassed_ || brightness_ > 0.0f) {
            phase_ += 0.085f;
            if (phase_ > juce::MathConstants<float>::twoPi) {
                phase_ -= juce::MathConstants<float>::twoPi;
            }
            repaint();
        } else if (prevBypassed != bypassed_ || prevBrightness > 0.0f) {
            repaint();
        }
    }

    float getCurrentGlow() const noexcept {
        const float shimmer = 1.0f + 0.022f * std::sin(phase_) + 0.012f * std::sin(phase_ * 2.6f);
        return juce::jlimit(0.0f, 1.15f, brightness_ * shimmer);
    }

    juce::Colour getCurrentGlowColour() const noexcept {
        const juce::Colour warmGold  (0xffffb547);
        const juce::Colour hotCopper (0xffff5f24);
        return warmGold.interpolatedWith(hotCopper, oddBias_ * 0.68f);
    }

    void mouseUp(const juce::MouseEvent& e) override {
        if (e.mouseWasClicked() && onClicked) {
            onClicked();
        }
    }

    void paint(juce::Graphics& g) override {
        const auto bounds = getLocalBounds().toFloat();
        const float glow = getCurrentGlow();
        const float normGlow = juce::jlimit(0.0f, 1.0f, glow);
        const auto glowCol = getCurrentGlowColour();
        const auto hotCoreCol = glowCol.interpolatedWith(juce::Colour(0xfffff2cc), 0.55f);

        const auto& meta = getMeta(model_);

        // 1. Deep dark-room listening chamber background
        {
            juce::Graphics::ScopedSaveState clip(g);
            juce::Path chamberClip;
            chamberClip.addRoundedRectangle(bounds, 10.0f);
            g.reduceClipRegion(chamberClip);

            juce::ColourGradient bgGrad(juce::Colour(0xff0b0a0e), bounds.getCentreX(), bounds.getY(),
                                        juce::Colour(0xff050407), bounds.getCentreX(), bounds.getBottom(), false);
            g.setGradientFill(bgGrad);
            g.fillRect(bounds);

            // Layout regions inside chamber
            auto inner = bounds.reduced(6.0f, 6.0f);
            auto topLabelArea = inner.removeFromTop(14.0f);
            auto deckArea = bounds.withTop(bounds.getBottom() - 40.0f);
            const float deckLineY = deckArea.getY() + 2.0f;

            // Tube image destination rectangle (seated directly on deckLineY)
            const float availH = std::max(40.0f, deckLineY - topLabelArea.getBottom() + 4.0f);
            const float aspect = 260.0f / 340.0f;
            float imgH = availH;
            float imgW = imgH * aspect;
            if (imgW > bounds.getWidth() - 10.0f) {
                imgW = bounds.getWidth() - 10.0f;
                imgH = imgW / aspect;
            }
            const juce::Rectangle<float> imgRect(
                bounds.getCentreX() - imgW * 0.5f,
                deckLineY - imgH + 4.0f,
                imgW,
                imgH);

            // Pre-scale the active model's PNG layers once per model/size (avoids expensive
            // high-quality software resampling 120+ times/sec on low-spec CPUs)
            ensureScaledCache(imgW, imgH);
            const auto& imgs = scaledCache_;

            const float fx = imgRect.getX() + meta.filamentX * imgRect.getWidth();
            const float fy = imgRect.getY() + meta.filamentY * imgRect.getHeight();

            // 2. Back-chamber volumetric light bloom illuminating the dark backdrop behind the glass
            if (glow > 0.02f) {
                const float wideR = std::max(bounds.getWidth(), bounds.getHeight()) * (0.58f + 0.36f * normGlow);
                juce::ColourGradient wideBloom(glowCol.withAlpha(0.46f * normGlow), fx, fy,
                                               glowCol.withAlpha(0.0f), fx + wideR, fy + wideR * 0.85f, true);
                g.setGradientFill(wideBloom);
                g.fillRect(bounds);

                // Tighter intense core radiance right behind the filament
                const float midR = imgW * (0.48f + 0.25f * normGlow);
                juce::ColourGradient midBloom(hotCoreCol.withAlpha(0.38f * normGlow), fx, fy,
                                              glowCol.withAlpha(0.0f), fx + midR, fy + midR, true);
                g.setGradientFill(midBloom);
                g.fillEllipse(fx - midR, fy - midR, midR * 2.0f, midR * 2.0f);

                // Authentic subtle cobalt-blue power-tube glass plasma halo (EL34, KT88, 6L6GC)
                if (meta.hasBlueFluorescence && normGlow > 0.32f) {
                    const float blueAmt = (normGlow - 0.32f) / 0.68f;
                    const float blueR = imgW * 0.65f;
                    juce::ColourGradient blueG(juce::Colour(0xff4da6ff).withAlpha(0.24f * blueAmt),
                                               imgRect.getCentreX(), imgRect.getCentreY(),
                                               juce::Colour(0x004da6ff),
                                               imgRect.getCentreX() + blueR, imgRect.getCentreY(), true);
                    g.setGradientFill(blueG);
                    g.fillEllipse(imgRect.getCentreX() - blueR, imgRect.getCentreY() - blueR,
                                  blueR * 2.0f, blueR * 2.0f);
                }
            }

            // 3. Reflective Dark Brushed-Metal Amplifier Deck beneath the socket
            {
                juce::ColourGradient deckGrad(juce::Colour(0xff1b1822), bounds.getCentreX(), deckLineY,
                                              juce::Colour(0xff0b0a0e), bounds.getCentreX(), bounds.getBottom(), false);
                g.setGradientFill(deckGrad);
                g.fillRect(deckArea);

                // Subtle specular metallic deck horizon line catching tube light
                const auto horizonCol = Palette::panelBorder.interpolatedWith(glowCol, 0.55f * normGlow);
                g.setColour(horizonCol.withAlpha(0.65f));
                g.drawHorizontalLine(juce::roundToInt(deckLineY), bounds.getX() + 4.0f, bounds.getRight() - 4.0f);

                // Mirrored warm light pool reflected onto the polished dark chassis deck
                if (glow > 0.02f) {
                    const float poolW = bounds.getWidth() * (0.62f + 0.32f * normGlow);
                    const float poolH = 26.0f + 12.0f * normGlow;
                    juce::ColourGradient poolGrad(glowCol.withAlpha(0.42f * normGlow), bounds.getCentreX(), deckLineY + 4.0f,
                                                  glowCol.withAlpha(0.0f), bounds.getCentreX() + poolW * 0.5f, deckLineY + poolH, true);
                    g.setGradientFill(poolGrad);
                    g.fillEllipse(bounds.getCentreX() - poolW * 0.5f, deckLineY - 2.0f, poolW, poolH);

                    // Vertically flipped faded reflection of the glowing filament bloom on the deck!
                    if (imgs.bloom.isValid()) {
                        juce::Graphics::ScopedSaveState reflState(g);
                        g.reduceClipRegion(deckArea.toNearestInt());
                        const float reflScaleY = 0.42f;
                        const auto reflTransform = juce::AffineTransform::scale(1.0f, -reflScaleY)
                                                       .translated(0.0f, deckLineY + deckLineY * reflScaleY + 2.0f);
                        g.addTransform(reflTransform);
                        g.setImageResamplingQuality(juce::Graphics::mediumResamplingQuality);
                        g.setOpacity(0.45f * normGlow);
                        g.drawImage(imgs.bloom, imgRect, juce::RectanglePlacement::stretchToFit);
                    }
                }

                // Recessed circular metal socket shadow directly under tube base
                g.setColour(juce::Colour(0xcc050407));
                g.fillEllipse(bounds.getCentreX() - imgW * 0.34f, deckLineY - 3.5f, imgW * 0.68f, 9.0f);
                g.setColour(juce::Colour(0x33ffffff).interpolatedWith(glowCol, 0.35f * normGlow));
                g.drawEllipse(bounds.getCentreX() - imgW * 0.34f, deckLineY - 3.5f, imgW * 0.68f, 9.0f, 0.9f);
            }

            // 4. Photorealistic 3-Layer Vacuum Tube Compositing (fast blit from pre-scaled cache)
            g.setImageResamplingQuality(juce::Graphics::mediumResamplingQuality);

            // Layer A: Unlit / Standby physical glass & chrome dome (always solid 100%)
            if (imgs.dark.isValid()) {
                g.setOpacity(1.0f);
                g.drawImage(imgs.dark, imgRect, juce::RectanglePlacement::stretchToFit);
            }

            // Layer B: Photorealistic lit filament tube (smoothly heats up with Drive & Harmonics)
            if (imgs.lit.isValid() && glow > 0.01f) {
                const float litOpacity = juce::jlimit(0.0f, 1.0f, std::pow(normGlow, 0.78f) * 1.12f);
                g.setOpacity(litOpacity);
                g.drawImage(imgs.lit, imgRect, juce::RectanglePlacement::stretchToFit);
            }

            // Layer C: Luminous volumetric filament bloom (intensifies dramatically when driven!)
            if (imgs.bloom.isValid() && glow > 0.04f) {
                const float bloomPrimary = juce::jlimit(0.0f, 1.0f, std::pow(glow, 1.05f) * 0.92f);
                g.setOpacity(bloomPrimary);
                g.drawImage(imgs.bloom, imgRect, juce::RectanglePlacement::stretchToFit);

                // Extra over-driven incandescent bloom expansion + color-temperature tint
                if (glow > 0.35f) {
                    const float hotExtra = juce::jlimit(0.0f, 0.95f, (glow - 0.35f) * 1.25f);
                    const auto expanded = imgRect.expanded(imgW * 0.045f * hotExtra, imgH * 0.035f * hotExtra);
                    g.setColour(glowCol.withAlpha(0.75f * hotExtra));
                    g.drawImage(imgs.bloom, expanded, juce::RectanglePlacement::stretchToFit, true);

                    // Soft incandescent pinpoint flare centered right over the glowing filament
                    const float flareR = imgW * (0.24f + 0.16f * hotExtra);
                    juce::ColourGradient flare(hotCoreCol.withAlpha(0.32f * hotExtra), fx, fy,
                                               glowCol.withAlpha(0.0f), fx + flareR, fy + flareR, true);
                    g.setGradientFill(flare);
                    g.fillEllipse(fx - flareR, fy - flareR, flareR * 2.0f, flareR * 2.0f);
                }
            }

            g.setOpacity(1.0f);

            // Top power/live micro-caption
            g.setColour(bypassed_ ? Palette::textMuted.withAlpha(0.55f) : glowCol.withAlpha(0.85f));
            g.setFont(juce::Font(juce::FontOptions().withHeight(9.5f).withStyle("Bold")));
            g.drawText(bypassed_ ? "POWER OFF" : "VACUUM TUBE", topLabelArea, juce::Justification::centred, false);

            // Model nameplate engraved cleanly on the dark brushed-metal deck
            auto plateArea = deckArea.reduced(8.0f, 4.0f);
            auto titleRow = plateArea.removeFromTop(16.0f);
            g.setColour(Palette::textPrimary);
            g.setFont(juce::Font(juce::FontOptions().withHeight(12.5f).withStyle("Bold")));
            g.drawText(meta.shortName, titleRow, juce::Justification::centred, false);

            g.setColour(Palette::textMuted.interpolatedWith(glowCol, 0.28f * normGlow));
            g.setFont(juce::Font(juce::FontOptions().withHeight(9.0f).withStyle("Bold")));
            g.drawText(meta.subtitle, plateArea, juce::Justification::centred, false);
        }

        // Outer illuminated bezel catching the live tungsten glow
        g.setColour(Palette::panelBorder.interpolatedWith(glowCol, 0.45f * normGlow));
        g.drawRoundedRectangle(bounds.reduced(0.6f), 10.0f, 1.3f);
    }

private:
    static constexpr std::size_t kNumModels = 7;

    struct TubeImages {
        juce::Image dark;
        juce::Image lit;
        juce::Image bloom;
    };

    struct TubeMeta {
        const char* shortName;
        const char* subtitle;
        float filamentX;
        float filamentY;
        bool hasBlueFluorescence;
    };

    static const TubeMeta& getMeta(TubeModel m) noexcept {
        static constexpr std::array<TubeMeta, kNumModels> kMeta = {{
            { "300B",   "SINGLE-ENDED TRIODE",     0.498f, 0.587f, false },
            { "EL34",   "SINGLE-ENDED PENTODE",    0.495f, 0.430f, true  },
            { "KT88",   "PUSH-PULL TETRODE",       0.496f, 0.531f, true  },
            { "12AX7",  "DUAL-TRIODE PREAMP",      0.500f, 0.577f, false },
            { "2A3",    "DIRECT-HEATED TRIODE",    0.507f, 0.467f, false },
            { "6L6GC",  "PUSH-PULL BEAM TETRODE",  0.496f, 0.546f, true  },
            { "6SN7GT", "DUAL-TRIODE LINE STAGE",  0.505f, 0.430f, false }
        }};
        return kMeta[static_cast<std::size_t>(m)];
    }

    void loadTubeAssets() {
        auto load = [](const void* data, int size) {
            return juce::ImageCache::getFromMemory(data, size);
        };

        images_[0] = {
            load(BinaryData::tube_300b_dark_png,  BinaryData::tube_300b_dark_pngSize),
            load(BinaryData::tube_300b_lit_png,   BinaryData::tube_300b_lit_pngSize),
            load(BinaryData::tube_300b_bloom_png, BinaryData::tube_300b_bloom_pngSize)
        };
        images_[1] = {
            load(BinaryData::tube_el34_dark_png,  BinaryData::tube_el34_dark_pngSize),
            load(BinaryData::tube_el34_lit_png,   BinaryData::tube_el34_lit_pngSize),
            load(BinaryData::tube_el34_bloom_png, BinaryData::tube_el34_bloom_pngSize)
        };
        images_[2] = {
            load(BinaryData::tube_kt88_dark_png,  BinaryData::tube_kt88_dark_pngSize),
            load(BinaryData::tube_kt88_lit_png,   BinaryData::tube_kt88_lit_pngSize),
            load(BinaryData::tube_kt88_bloom_png, BinaryData::tube_kt88_bloom_pngSize)
        };
        images_[3] = {
            load(BinaryData::tube_12ax7_dark_png,  BinaryData::tube_12ax7_dark_pngSize),
            load(BinaryData::tube_12ax7_lit_png,   BinaryData::tube_12ax7_lit_pngSize),
            load(BinaryData::tube_12ax7_bloom_png, BinaryData::tube_12ax7_bloom_pngSize)
        };
        images_[4] = {
            load(BinaryData::tube_2a3_dark_png,  BinaryData::tube_2a3_dark_pngSize),
            load(BinaryData::tube_2a3_lit_png,   BinaryData::tube_2a3_lit_pngSize),
            load(BinaryData::tube_2a3_bloom_png, BinaryData::tube_2a3_bloom_pngSize)
        };
        images_[5] = {
            load(BinaryData::tube_6l6gc_dark_png,  BinaryData::tube_6l6gc_dark_pngSize),
            load(BinaryData::tube_6l6gc_lit_png,   BinaryData::tube_6l6gc_lit_pngSize),
            load(BinaryData::tube_6l6gc_bloom_png, BinaryData::tube_6l6gc_bloom_pngSize)
        };
        images_[6] = {
            load(BinaryData::tube_6sn7_dark_png,  BinaryData::tube_6sn7_dark_pngSize),
            load(BinaryData::tube_6sn7_lit_png,   BinaryData::tube_6sn7_lit_pngSize),
            load(BinaryData::tube_6sn7_bloom_png, BinaryData::tube_6sn7_bloom_pngSize)
        };
    }

    void ensureScaledCache(float imgW, float imgH) {
        const auto* disp = juce::Desktop::getInstance().getDisplays().getDisplayForRect(getScreenBounds());
        const float scale = (disp != nullptr) ? juce::jlimit(1.0f, 2.0f, static_cast<float>(disp->scale)) : 1.0f;
        const int targetW = std::max(1, juce::roundToInt(imgW * scale));
        const int targetH = std::max(1, juce::roundToInt(imgH * scale));

        if (cachedModel_ == model_ && cachedScaledW_ == targetW && cachedScaledH_ == targetH) {
            return;
        }

        const auto& src = images_[static_cast<std::size_t>(model_)];
        auto scaleImg = [targetW, targetH](const juce::Image& img) {
            return img.isValid()
                       ? img.rescaled(targetW, targetH, juce::Graphics::highResamplingQuality)
                       : juce::Image{};
        };

        scaledCache_.dark  = scaleImg(src.dark);
        scaledCache_.lit   = scaleImg(src.lit);
        scaledCache_.bloom = scaleImg(src.bloom);
        cachedModel_ = model_;
        cachedScaledW_ = targetW;
        cachedScaledH_ = targetH;
    }

    std::array<TubeImages, kNumModels> images_{};
    TubeImages scaledCache_{};
    TubeModel model_ = TubeModel::Triode300B;
    TubeModel cachedModel_ = TubeModel::Triode300B;
    int cachedScaledW_ = 0;
    int cachedScaledH_ = 0;
    float brightness_ = 0.50f;
    float oddBias_ = 0.15f;
    float phase_ = 0.0f;
    bool bypassed_ = false;
};

} // namespace tubeharmonics
