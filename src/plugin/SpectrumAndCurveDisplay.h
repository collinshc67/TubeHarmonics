#pragma once

#include <juce_dsp/juce_dsp.h>
#include <juce_gui_basics/juce_gui_basics.h>

#include "PluginProcessor.h"
#include "TubeLookAndFeel.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace tubeharmonics {

/**
 * Dual real-time visualizer panel:
 *  - Left (60%): Live 2048-point Hann-windowed FFT spectrum analyzer (25 Hz - 20 kHz log scale)
 *                with a built-in "Orders" toggle button switching between:
 *                  * Combined Output view (single warm amber output spectrum + H2..H5 parameter bars)
 *                  * Multi-Order Split view (5 separate color-coded live FFT lines:
 *                    1st Primary, 2nd Even, 3rd Odd, 4th Even, 5th Odd + color legend)
 *  - Right (40%): Exact live vacuum-tube transfer curve y = f(x) vs linear 1:1 diagonal.
 */
class SpectrumAndCurveDisplay final : public juce::Component {
public:
    explicit SpectrumAndCurveDisplay(TubeHarmonicsAudioProcessor& processor)
        : processor_(processor),
          fft_(kFftOrder),
          window_(kFftSize, juce::dsp::WindowingFunction<float>::hann) {
        for (auto& rb : ringBuffers_) {
            rb.fill(0.0f);
        }
        for (auto& spec : smoothedSpectraDb_) {
            spec.fill(kMinDb);
        }

        ordersToggle_.setToggleState(true, juce::dontSendNotification);
        ordersToggle_.setMouseCursor(juce::MouseCursor::PointingHandCursor);
        ordersToggle_.setTooltip("Toggle separate live spectrum lines for 1st, 2nd, 3rd, 4th, and 5th harmonic orders");
        ordersToggle_.onClick = [this] { repaint(); };
        addAndMakeVisible(ordersToggle_);
    }

    void updateFromAudio() {
        std::array<TubeHarmonicsAudioProcessor::SpectrumFrame, 1024> temp{};
        int totalPulled = 0;
        while (true) {
            const int n = processor_.popSpectrumFrames(temp.data(), static_cast<int>(temp.size()));
            if (n <= 0) {
                break;
            }
            for (int i = 0; i < n; ++i) {
                const auto idx = static_cast<std::size_t>(ringWritePos_);
                const auto& f = temp[static_cast<std::size_t>(i)];
                ringBuffers_[kCombined][idx] = f.combined;
                ringBuffers_[kPrimary][idx]  = f.primary;
                ringBuffers_[kH2][idx]       = f.h2;
                ringBuffers_[kH3][idx]       = f.h3;
                ringBuffers_[kH4][idx]       = f.h4;
                ringBuffers_[kH5][idx]       = f.h5;
                ringWritePos_ = (ringWritePos_ + 1) & (kFftSize - 1);
            }
            totalPulled += n;
        }

        auto decayChannel = [this](StreamIndex streamIdx) {
            bool changed = false;
            for (float& db : smoothedSpectraDb_[streamIdx]) {
                if (db > kMinDb) {
                    db = std::max(kMinDb, db - 1.5f);
                    changed = true;
                }
            }
            return changed;
        };

        bool needsRepaint = false;
        if (totalPulled > 0) {
            needsRepaint = true;
            if (ordersToggle_.getToggleState()) {
                const auto p = processor_.getCurrentTubeParameters();
                const bool harmActive = !p.bypassed && p.drive > 1.0e-4f && p.mix > 1.0e-4f;
                computeSpectrumChannel(kPrimary);
                if (harmActive && p.h2 > 1.0e-4f) computeSpectrumChannel(kH2); else decayChannel(kH2);
                if (harmActive && p.h3 > 1.0e-4f) computeSpectrumChannel(kH3); else decayChannel(kH3);
                if (harmActive && p.h4 > 1.0e-4f) computeSpectrumChannel(kH4); else decayChannel(kH4);
                if (harmActive && p.h5 > 1.0e-4f) computeSpectrumChannel(kH5); else decayChannel(kH5);
            } else {
                computeSpectrumChannel(kCombined);
            }
        } else {
            for (std::size_t s = 0; s < kNumStreams; ++s) {
                if (decayChannel(static_cast<StreamIndex>(s))) {
                    needsRepaint = true;
                }
            }
        }
        if (needsRepaint) {
            repaint();
        }
    }

    void resized() override {
        auto area = getLocalBounds();
        const int gap = 10;
        const int specWidth = static_cast<int>(static_cast<float>(area.getWidth() - gap) * 0.60f);
        auto specBounds = area.removeFromLeft(specWidth);

        // Place compact "Split" toggle button right next to the THD% badge in the spectrum top bar
        auto topBar = specBounds.reduced(10, 4).removeFromTop(20);
        topBar.removeFromRight(94); // Leave room for THD% pill badge
        topBar.removeFromRight(6);
        ordersToggle_.setBounds(topBar.removeFromRight(64));
    }

    void paint(juce::Graphics& g) override {
        auto area = getLocalBounds().toFloat();
        const float gap = 10.0f;
        const float specWidth = (area.getWidth() - gap) * 0.60f;
        auto specBounds = area.removeFromLeft(specWidth);
        area.removeFromLeft(gap);
        auto curveBounds = area;

        drawSpectrumPanel(g, specBounds);
        drawTransferCurvePanel(g, curveBounds);
    }

private:
    enum StreamIndex : std::size_t {
        kCombined = 0,
        kPrimary  = 1,
        kH2       = 2,
        kH3       = 3,
        kH4       = 4,
        kH5       = 5,
        kNumStreams = 6
    };

    static constexpr int kFftOrder = 11; // 2048 points
    static constexpr int kFftSize = 1 << kFftOrder;
    static constexpr int kNumBins = kFftSize / 2;
    static constexpr float kMinDb = -90.0f;
    static constexpr float kMaxDb = 0.0f;

    void computeSpectrumChannel(StreamIndex streamIdx) {
        const auto& ring = ringBuffers_[streamIdx];
        for (int i = 0; i < kFftSize; ++i) {
            const int idx = (ringWritePos_ + i) & (kFftSize - 1);
            fftData_[static_cast<std::size_t>(i)] = ring[static_cast<std::size_t>(idx)];
        }
        std::fill(fftData_.begin() + kFftSize, fftData_.end(), 0.0f);

        window_.multiplyWithWindowingTable(fftData_.data(), kFftSize);
        fft_.performFrequencyOnlyForwardTransform(fftData_.data());

        const float norm = 4.0f / static_cast<float>(kFftSize);
        auto& smoothedBins = smoothedSpectraDb_[streamIdx];
        for (int bin = 0; bin < kNumBins; ++bin) {
            const float mag = fftData_[static_cast<std::size_t>(bin)] * norm;
            const float db = juce::jlimit(kMinDb, kMaxDb, 20.0f * std::log10(std::max(mag, 1.0e-6f)));
            float& smoothed = smoothedBins[static_cast<std::size_t>(bin)];
            if (db > smoothed) {
                smoothed = smoothed + 0.55f * (db - smoothed);
            } else {
                smoothed = smoothed + 0.16f * (db - smoothed);
            }
        }
    }

    void drawPanelFrame(juce::Graphics& g, juce::Rectangle<float> bounds, const juce::String& title) const {
        g.setColour(Palette::displayBg);
        g.fillRoundedRectangle(bounds, 8.0f);
        g.setColour(Palette::panelBorder);
        g.drawRoundedRectangle(bounds, 8.0f, 1.2f);

        g.setColour(Palette::textMuted);
        g.setFont(juce::Font(juce::FontOptions().withHeight(10.5f).withStyle("Bold")));
        g.drawText(title, bounds.reduced(10.0f, 6.0f).removeFromTop(14.0f), juce::Justification::left, false);
    }

    void traceSpectrumCurve(const std::array<float, kNumBins>& binsDb,
                            juce::Rectangle<float> plot,
                            float logMin, float logMax, double binHz,
                            juce::Path& strokePath,
                            juce::Path* fillPath,
                            float& maxDbSeen) const {
        const int numPixels = std::max(32, static_cast<int>(plot.getWidth()));
        maxDbSeen = kMinDb;

        for (int px = 0; px < numPixels; ++px) {
            const float frac = static_cast<float>(px) / static_cast<float>(numPixels - 1);
            const float freq = std::pow(10.0f, logMin + frac * (logMax - logMin));
            const float binF = static_cast<float>(freq / binHz);
            const int b0 = juce::jlimit(1, kNumBins - 2, static_cast<int>(binF));
            const int b1 = b0 + 1;
            const float t = juce::jlimit(0.0f, 1.0f, binF - static_cast<float>(b0));
            const float db = binsDb[static_cast<std::size_t>(b0)] * (1.0f - t)
                           + binsDb[static_cast<std::size_t>(b1)] * t;
            maxDbSeen = std::max(maxDbSeen, db);

            const float normY = juce::jlimit(0.0f, 1.0f, (db - kMinDb) / (kMaxDb - kMinDb));
            const float x = plot.getX() + frac * plot.getWidth();
            const float y = plot.getBottom() - normY * plot.getHeight();

            if (px == 0) {
                strokePath.startNewSubPath(x, y);
                if (fillPath != nullptr) {
                    fillPath->startNewSubPath(x, plot.getBottom());
                    fillPath->lineTo(x, y);
                }
            } else {
                strokePath.lineTo(x, y);
                if (fillPath != nullptr) {
                    fillPath->lineTo(x, y);
                }
            }
        }
        if (fillPath != nullptr) {
            fillPath->lineTo(plot.getRight(), plot.getBottom());
            fillPath->closeSubPath();
        }
    }

    void drawSpectrumPanel(juce::Graphics& g, juce::Rectangle<float> bounds) const {
        drawPanelFrame(g, bounds, "LIVE OUTPUT SPECTRUM");

        const auto params = processor_.getCurrentTubeParameters();
        const auto readout = dsp::TubeHarmonicEngine::computeHarmonicReadout(params);

        // THD% pill badge in top-right of spectrum display, color-coded by distortion zone:
        //  0-8%  Hi-Fi sweet spot (warm amber)
        //  8-14% Vintage saturation (deep copper-orange)
        //  >14%  Heavy tube overdrive (hot red-orange)
        const float thd = readout.estimatedThdPct;
        juce::Colour thdCol = Palette::evenAmber;
        if (params.bypassed) {
            thdCol = Palette::textMuted;
        } else if (thd > 14.0f) {
            thdCol = juce::Colour(0xffff4d4d);
        } else if (thd > 8.0f) {
            thdCol = Palette::oddCopper;
        }

        auto badgeArea = bounds.reduced(10.0f, 5.0f).removeFromTop(18.0f).removeFromRight(92.0f);
        g.setColour(thdCol.withAlpha(params.bypassed ? 0.08f : 0.15f));
        g.fillRoundedRectangle(badgeArea, 4.0f);
        g.setColour(thdCol.withAlpha(params.bypassed ? 0.35f : 0.65f));
        g.drawRoundedRectangle(badgeArea, 4.0f, 0.9f);
        g.setColour(thdCol);
        g.setFont(juce::Font(juce::FontOptions().withHeight(10.5f).withStyle("Bold")));
        g.drawText("THD " + juce::String(thd, 1) + "%", badgeArea, juce::Justification::centred, false);

        auto plot = bounds.reduced(10.0f, 10.0f);
        plot.removeFromTop(18.0f);
        auto labelsRow = plot.removeFromBottom(14.0f);
        auto dbAxisCol = plot.removeFromLeft(28.0f);
        labelsRow.removeFromLeft(28.0f);

        // Log frequency grid: 50, 200, 1k, 5k, 15k Hz
        constexpr float minFreq = 25.0f;
        constexpr float maxFreq = 20000.0f;
        const float logMin = std::log10(minFreq);
        const float logMax = std::log10(maxFreq);
        const auto freqToX = [&](float f) {
            const float norm = (std::log10(juce::jlimit(minFreq, maxFreq, f)) - logMin) / (logMax - logMin);
            return plot.getX() + norm * plot.getWidth();
        };

        const std::array<std::pair<float, const char*>, 5> gridFreqs = {{
            { 50.0f, "50" }, { 200.0f, "200" }, { 1000.0f, "1k" }, { 5000.0f, "5k" }, { 15000.0f, "15k" }
        }};

        g.setFont(juce::Font(juce::FontOptions().withHeight(9.5f)));
        for (const auto& [freq, label] : gridFreqs) {
            const float x = freqToX(freq);
            g.setColour(Palette::panelBorder.withAlpha(0.55f));
            g.drawVerticalLine(juce::roundToInt(x), plot.getY(), plot.getBottom());
            g.setColour(Palette::textMuted.withAlpha(0.8f));
            g.drawText(label, juce::Rectangle<float>(x - 16.0f, labelsRow.getY(), 32.0f, labelsRow.getHeight()),
                       juce::Justification::centred, false);
        }

        // Horizontal dB grid lines + crisp logarithmic vertical axis labels (0, -24, -48, -72 dB)
        const std::array<std::pair<float, const char*>, 4> dbTicks = {{
            {   0.0f, "0dB" },
            { -24.0f, "-24" },
            { -48.0f, "-48" },
            { -72.0f, "-72" }
        }};
        g.setFont(juce::Font(juce::FontOptions().withHeight(9.0f)));
        for (const auto& [db, label] : dbTicks) {
            const float normY = (db - kMinDb) / (kMaxDb - kMinDb);
            const float y = plot.getBottom() - normY * plot.getHeight();
            if (db < -1.0f) {
                g.setColour(Palette::panelBorder.withAlpha(0.45f));
                g.drawHorizontalLine(juce::roundToInt(y), plot.getX(), plot.getRight());
            }
            g.setColour(Palette::textMuted.withAlpha(0.82f));
            g.drawText(label,
                       juce::Rectangle<float>(dbAxisCol.getX(), y - 6.0f, dbAxisCol.getWidth() - 4.0f, 12.0f),
                       juce::Justification::centredRight, false);
        }

        const double sr = std::max(22050.0, processor_.getHostSampleRate());
        const double binHz = sr / static_cast<double>(kFftSize);

        const bool splitOrders = ordersToggle_.getToggleState();

        if (!splitOrders) {
            // Classic single combined output spectrum curve
            juce::Path strokePath;
            juce::Path fillPath;
            float maxDb = kMinDb;
            traceSpectrumCurve(smoothedSpectraDb_[kCombined], plot, logMin, logMax, binHz,
                               strokePath, &fillPath, maxDb);

            juce::ColourGradient fillGrad(Palette::evenAmber.withAlpha(0.36f), plot.getX(), plot.getY(),
                                          Palette::oddCopper.withAlpha(0.03f), plot.getX(), plot.getBottom(), false);
            g.setGradientFill(fillGrad);
            g.fillPath(fillPath);

            g.setColour(Palette::evenAmber);
            g.strokePath(strokePath, juce::PathStrokeType(1.8f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

            // Compact live 2nd..5th contribution mini-bars in top-left overlay
            const std::array<std::pair<const char*, float>, 4> hBars = {{
                { "2nd", readout.h2Level / static_cast<float>(dsp::TubeHarmonicEngine::kMaxH2) },
                { "3rd", readout.h3Level / static_cast<float>(dsp::TubeHarmonicEngine::kMaxH3) },
                { "4th", readout.h4Level / static_cast<float>(dsp::TubeHarmonicEngine::kMaxH4) },
                { "5th", readout.h5Level / static_cast<float>(dsp::TubeHarmonicEngine::kMaxH5) }
            }};
            float bx = plot.getX() + 4.0f;
            const float by = plot.getY() + 2.0f;
            for (std::size_t i = 0; i < hBars.size(); ++i) {
                const bool isEven = (i % 2 == 0);
                const auto col = isEven ? Palette::evenAmber : Palette::oddCopper;
                const float level = juce::jlimit(0.0f, 1.0f, hBars[i].second);
                const juce::Rectangle<float> barBox(bx, by, 32.0f, 22.0f);

                g.setColour(Palette::panelBg.withAlpha(0.75f));
                g.fillRoundedRectangle(barBox, 3.0f);

                const float fillW = (barBox.getWidth() - 4.0f) * level;
                g.setColour(col.withAlpha(0.85f));
                g.fillRoundedRectangle(barBox.getX() + 2.0f, barBox.getBottom() - 5.5f, fillW, 3.0f, 1.5f);

                g.setColour(col.withAlpha(0.95f));
                g.setFont(juce::Font(juce::FontOptions().withHeight(9.5f).withStyle("Bold")));
                g.drawText(hBars[i].first, barBox.withTrimmedBottom(5.5f), juce::Justification::centred, false);
                bx += 36.0f;
            }
        } else {
            // Multi-Order Split View: 5 distinct color-coded live FFT lines (1st, 2nd, 3rd, 4th, 5th)
            struct OrderVisual {
                StreamIndex stream;
                const char* label;
                juce::Colour colour;
                float strokeWidth;
                bool isPrimary;
            };

            const std::array<OrderVisual, 5> orders = {{
                { kPrimary, "1st", juce::Colour(0xffeae4da), 1.5f, true  },
                { kH2,      "2nd", juce::Colour(0xffffb03b), 1.8f, false },
                { kH3,      "3rd", juce::Colour(0xffff6436), 1.8f, false },
                { kH4,      "4th", juce::Colour(0xfff5e05b), 1.5f, false },
                { kH5,      "5th", juce::Colour(0xffff4571), 1.5f, false }
            }};

            // Draw Primary first with a gentle translucent backdrop fill, then H2..H5 lines on top
            for (const auto& ov : orders) {
                juce::Path strokePath;
                juce::Path fillPath;
                float maxDb = kMinDb;
                traceSpectrumCurve(smoothedSpectraDb_[ov.stream], plot, logMin, logMax, binHz,
                                   strokePath, ov.isPrimary ? &fillPath : nullptr, maxDb);

                if (ov.isPrimary) {
                    juce::ColourGradient pGrad(ov.colour.withAlpha(0.16f), plot.getX(), plot.getY(),
                                               ov.colour.withAlpha(0.01f), plot.getX(), plot.getBottom(), false);
                    g.setGradientFill(pGrad);
                    g.fillPath(fillPath);

                    g.setColour(ov.colour.withAlpha(0.72f));
                    g.strokePath(strokePath, juce::PathStrokeType(ov.strokeWidth, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
                } else if (maxDb > kMinDb + 1.5f) {
                    // Draw glowing harmonic order line only when active above noise floor
                    g.setColour(ov.colour.withAlpha(0.24f));
                    g.strokePath(strokePath, juce::PathStrokeType(ov.strokeWidth + 2.2f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
                    g.setColour(ov.colour.withAlpha(0.95f));
                    g.strokePath(strokePath, juce::PathStrokeType(ov.strokeWidth, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
                }
            }

            // Crisp color-coded legend strip in top-left of plot
            float lx = plot.getX() + 4.0f;
            const float ly = plot.getY() + 2.0f;
            g.setFont(juce::Font(juce::FontOptions().withHeight(9.5f).withStyle("Bold")));
            for (const auto& ov : orders) {
                const juce::Rectangle<float> chip(lx, ly, 36.0f, 15.0f);
                g.setColour(Palette::panelBg.withAlpha(0.78f));
                g.fillRoundedRectangle(chip, 3.0f);

                // Colored line swatch
                g.setColour(ov.colour);
                g.fillRoundedRectangle(chip.getX() + 4.0f, chip.getCentreY() - 1.2f, 8.0f, 2.4f, 1.0f);

                g.setColour(ov.colour.brighter(0.15f));
                g.drawText(ov.label, chip.withTrimmedLeft(13.0f), juce::Justification::centredLeft, false);
                lx += 39.0f;
            }
        }
    }

    void drawTransferCurvePanel(juce::Graphics& g, juce::Rectangle<float> bounds) const {
        drawPanelFrame(g, bounds, "TUBE TRANSFER CURVE");

        const auto params = processor_.getCurrentTubeParameters();
        auto plot = bounds.reduced(12.0f, 10.0f);
        plot.removeFromTop(18.0f);

        const float side = std::min(plot.getWidth(), plot.getHeight());
        auto sq = plot.withSizeKeepingCentre(side, side);

        // Center crosshair axes
        g.setColour(Palette::panelBorder.withAlpha(0.75f));
        g.drawHorizontalLine(juce::roundToInt(sq.getCentreY()), sq.getX(), sq.getRight());
        g.drawVerticalLine(juce::roundToInt(sq.getCentreX()), sq.getY(), sq.getBottom());
        g.drawRect(sq, 0.8f);

        // Dashed 1:1 linear reference diagonal
        juce::Path linearRef;
        linearRef.startNewSubPath(sq.getX(), sq.getBottom());
        linearRef.lineTo(sq.getRight(), sq.getY());
        const float dashes[2] = { 4.0f, 4.0f };
        juce::Path dashedRef;
        juce::PathStrokeType(1.0f).createDashedStroke(dashedRef, linearRef, dashes, 2);
        g.setColour(Palette::textMuted.withAlpha(0.38f));
        g.fillPath(dashedRef);

        // Plot live vacuum-tube transfer curve y = f(x)
        juce::Path curve;
        constexpr int kSteps = 128;
        for (int i = 0; i <= kSteps; ++i) {
            const double x = -1.0 + 2.0 * (static_cast<double>(i) / static_cast<double>(kSteps));
            const double y = dsp::TubeHarmonicEngine::evaluateTransferCurve(x, params);
            const float px = sq.getX() + static_cast<float>((x + 1.0) * 0.5) * sq.getWidth();
            const float py = sq.getBottom() - static_cast<float>((juce::jlimit(-1.05, 1.05, y) + 1.0) * 0.5) * sq.getHeight();
            if (i == 0) {
                curve.startNewSubPath(px, py);
            } else {
                curve.lineTo(px, py);
            }
        }

        const float evenSum = params.h2 + params.h4;
        const float oddSum  = params.h3 + params.h5;
        const float oddBias = (evenSum + oddSum > 1e-4f) ? (oddSum / (evenSum + oddSum)) : 0.0f;
        const auto curveCol = Palette::evenAmber.interpolatedWith(Palette::oddCopper, oddBias);

        g.setColour(curveCol.withAlpha(0.28f));
        g.strokePath(curve, juce::PathStrokeType(5.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
        g.setColour(curveCol);
        g.strokePath(curve, juce::PathStrokeType(2.2f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

        juce::String charLabel = "LINEAR";
        if (!params.bypassed && params.drive > 0.01f && params.mix > 0.01f && (evenSum + oddSum) > 0.01f) {
            if (evenSum > oddSum * 1.6f) {
                charLabel = "ASYM / EVEN";
            } else if (oddSum > evenSum * 1.6f) {
                charLabel = "SYM / ODD";
            } else {
                charLabel = "HYBRID TUBE";
            }
        }
        g.setColour(curveCol.withAlpha(0.9f));
        g.setFont(juce::Font(juce::FontOptions().withHeight(9.5f).withStyle("Bold")));
        g.drawText(charLabel, bounds.reduced(10.0f, 6.0f).removeFromTop(14.0f), juce::Justification::right, false);
    }

    TubeHarmonicsAudioProcessor& processor_;
    juce::dsp::FFT fft_;
    juce::dsp::WindowingFunction<float> window_;
    juce::ToggleButton ordersToggle_{ "Split" };

    std::array<std::array<float, kFftSize>, kNumStreams> ringBuffers_{};
    int ringWritePos_ = 0;

    std::array<float, kFftSize * 2> fftData_{};
    std::array<std::array<float, kNumBins>, kNumStreams> smoothedSpectraDb_{};
};

} // namespace tubeharmonics
