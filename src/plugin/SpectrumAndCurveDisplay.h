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
 *  - Left (60%): Live 2048-point Hann-windowed FFT spectrum analyzer (20 Hz - 20 kHz log scale)
 *                with live estimated THD% badge and active H2..H5 harmonic strength bars.
 *  - Right (40%): Exact live vacuum-tube transfer curve y = f(x) vs linear 1:1 diagonal,
 *                 showing even asymmetry vs odd S-curve saturation in real time.
 */
class SpectrumAndCurveDisplay final : public juce::Component {
public:
    explicit SpectrumAndCurveDisplay(TubeHarmonicsAudioProcessor& processor)
        : processor_(processor),
          fft_(kFftOrder),
          window_(kFftSize, juce::dsp::WindowingFunction<float>::hann) {
        ringBuffer_.fill(0.0f);
        smoothedSpectrumDb_.fill(kMinDb);
    }

    void updateFromAudio() {
        std::array<float, 1024> temp{};
        int totalPulled = 0;
        while (true) {
            const int n = processor_.popSpectrumSamples(temp.data(), static_cast<int>(temp.size()));
            if (n <= 0) {
                break;
            }
            for (int i = 0; i < n; ++i) {
                ringBuffer_[static_cast<std::size_t>(ringWritePos_)] = temp[static_cast<std::size_t>(i)];
                ringWritePos_ = (ringWritePos_ + 1) & (kFftSize - 1);
            }
            totalPulled += n;
        }

        if (totalPulled > 0) {
            computeSpectrum();
        } else {
            // Smoothly decay spectrum toward noise floor when silent
            for (float& db : smoothedSpectrumDb_) {
                db = std::max(kMinDb, db - 1.5f);
            }
        }
        repaint();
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
    static constexpr int kFftOrder = 11; // 2048 points
    static constexpr int kFftSize = 1 << kFftOrder;
    static constexpr int kNumBins = kFftSize / 2;
    static constexpr float kMinDb = -90.0f;
    static constexpr float kMaxDb = 0.0f;

    void computeSpectrum() {
        // Copy chronologically ordered ring buffer into FFT work array
        for (int i = 0; i < kFftSize; ++i) {
            const int idx = (ringWritePos_ + i) & (kFftSize - 1);
            fftData_[static_cast<std::size_t>(i)] = ringBuffer_[static_cast<std::size_t>(idx)];
        }
        std::fill(fftData_.begin() + kFftSize, fftData_.end(), 0.0f);

        window_.multiplyWithWindowingTable(fftData_.data(), kFftSize);
        fft_.performFrequencyOnlyForwardTransform(fftData_.data());

        // Normalize for Hann window coherent gain (0.5 * N / 2 = N / 4)
        const float norm = 4.0f / static_cast<float>(kFftSize);
        for (int bin = 0; bin < kNumBins; ++bin) {
            const float mag = fftData_[static_cast<std::size_t>(bin)] * norm;
            const float db = juce::jlimit(kMinDb, kMaxDb, 20.0f * std::log10(std::max(mag, 1.0e-6f)));
            float& smoothed = smoothedSpectrumDb_[static_cast<std::size_t>(bin)];
            if (db > smoothed) {
                smoothed = smoothed + 0.55f * (db - smoothed); // Fast attack
            } else {
                smoothed = smoothed + 0.14f * (db - smoothed); // Smooth release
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

    void drawSpectrumPanel(juce::Graphics& g, juce::Rectangle<float> bounds) const {
        drawPanelFrame(g, bounds, "LIVE OUTPUT SPECTRUM");

        const auto params = processor_.getCurrentTubeParameters();
        const auto readout = dsp::TubeHarmonicEngine::computeHarmonicReadout(params);

        // THD% pill badge in top-right of spectrum display
        auto badgeArea = bounds.reduced(10.0f, 5.0f).removeFromTop(16.0f).removeFromRight(92.0f);
        g.setColour(Palette::evenAmber.withAlpha(0.14f));
        g.fillRoundedRectangle(badgeArea, 4.0f);
        g.setColour(Palette::evenAmber.withAlpha(0.6f));
        g.drawRoundedRectangle(badgeArea, 4.0f, 0.9f);
        g.setColour(Palette::evenAmber);
        g.setFont(juce::Font(juce::FontOptions().withHeight(10.5f).withStyle("Bold")));
        g.drawText("THD " + juce::String(readout.estimatedThdPct, 1) + "%", badgeArea, juce::Justification::centred, false);

        auto plot = bounds.reduced(10.0f, 10.0f);
        plot.removeFromTop(16.0f);
        auto labelsRow = plot.removeFromBottom(14.0f);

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

        // Horizontal dB grid lines (-24, -48, -72 dB)
        for (float db : { -24.0f, -48.0f, -72.0f }) {
            const float normY = (db - kMinDb) / (kMaxDb - kMinDb);
            const float y = plot.getBottom() - normY * plot.getHeight();
            g.setColour(Palette::panelBorder.withAlpha(0.45f));
            g.drawHorizontalLine(juce::roundToInt(y), plot.getX(), plot.getRight());
        }

        // Build smooth log-frequency spectrum path
        const double sr = std::max(22050.0, processor_.getHostSampleRate());
        const double binHz = sr / static_cast<double>(kFftSize);

        juce::Path strokePath;
        juce::Path fillPath;
        const int numPixels = std::max(32, static_cast<int>(plot.getWidth()));

        for (int px = 0; px < numPixels; ++px) {
            const float frac = static_cast<float>(px) / static_cast<float>(numPixels - 1);
            const float freq = std::pow(10.0f, logMin + frac * (logMax - logMin));
            const float binF = static_cast<float>(freq / binHz);
            const int b0 = juce::jlimit(1, kNumBins - 2, static_cast<int>(binF));
            const int b1 = b0 + 1;
            const float t = juce::jlimit(0.0f, 1.0f, binF - static_cast<float>(b0));
            const float db = smoothedSpectrumDb_[static_cast<std::size_t>(b0)] * (1.0f - t)
                           + smoothedSpectrumDb_[static_cast<std::size_t>(b1)] * t;

            const float normY = juce::jlimit(0.0f, 1.0f, (db - kMinDb) / (kMaxDb - kMinDb));
            const float x = plot.getX() + frac * plot.getWidth();
            const float y = plot.getBottom() - normY * plot.getHeight();

            if (px == 0) {
                strokePath.startNewSubPath(x, y);
                fillPath.startNewSubPath(x, plot.getBottom());
                fillPath.lineTo(x, y);
            } else {
                strokePath.lineTo(x, y);
                fillPath.lineTo(x, y);
            }
        }
        fillPath.lineTo(plot.getRight(), plot.getBottom());
        fillPath.closeSubPath();

        juce::ColourGradient fillGrad(Palette::evenAmber.withAlpha(0.36f), plot.getX(), plot.getY(),
                                      Palette::oddCopper.withAlpha(0.03f), plot.getX(), plot.getBottom(), false);
        g.setGradientFill(fillGrad);
        g.fillPath(fillPath);

        g.setColour(Palette::evenAmber);
        g.strokePath(strokePath, juce::PathStrokeType(1.8f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

        // Compact live H2..H5 contribution mini-bars in top-left overlay
        const std::array<std::pair<const char*, float>, 4> hBars = {{
            { "H2", readout.h2Level / static_cast<float>(dsp::TubeHarmonicEngine::kMaxH2) },
            { "H3", readout.h3Level / static_cast<float>(dsp::TubeHarmonicEngine::kMaxH3) },
            { "H4", readout.h4Level / static_cast<float>(dsp::TubeHarmonicEngine::kMaxH4) },
            { "H5", readout.h5Level / static_cast<float>(dsp::TubeHarmonicEngine::kMaxH5) }
        }};
        float bx = plot.getX() + 4.0f;
        const float by = plot.getY() + 4.0f;
        for (std::size_t i = 0; i < hBars.size(); ++i) {
            const bool isEven = (i % 2 == 0);
            const auto col = isEven ? Palette::evenAmber : Palette::oddCopper;
            const float level = juce::jlimit(0.0f, 1.0f, hBars[i].second);
            const juce::Rectangle<float> barBox(bx, by, 28.0f, 24.0f);

            g.setColour(Palette::panelBg.withAlpha(0.75f));
            g.fillRoundedRectangle(barBox, 3.0f);

            const float fillW = (barBox.getWidth() - 4.0f) * level;
            g.setColour(col.withAlpha(0.85f));
            g.fillRoundedRectangle(barBox.getX() + 2.0f, barBox.getBottom() - 6.0f, fillW, 3.5f, 1.5f);

            g.setColour(col.withAlpha(0.95f));
            g.setFont(juce::Font(juce::FontOptions().withHeight(9.5f).withStyle("Bold")));
            g.drawText(hBars[i].first, barBox.withTrimmedBottom(6.0f), juce::Justification::centred, false);
            bx += 32.0f;
        }
    }

    void drawTransferCurvePanel(juce::Graphics& g, juce::Rectangle<float> bounds) const {
        drawPanelFrame(g, bounds, "TUBE TRANSFER CURVE");

        const auto params = processor_.getCurrentTubeParameters();
        auto plot = bounds.reduced(12.0f, 10.0f);
        plot.removeFromTop(16.0f);

        // Keep plot square-ish and centered inside right panel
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

        // Blend curve color smoothly between warm amber (even-dominant) and copper-orange (odd-dominant)
        const float evenSum = params.h2 + params.h4;
        const float oddSum  = params.h3 + params.h5;
        const float oddBias = (evenSum + oddSum > 1e-4f) ? (oddSum / (evenSum + oddSum)) : 0.0f;
        const auto curveCol = Palette::evenAmber.interpolatedWith(Palette::oddCopper, oddBias);

        g.setColour(curveCol.withAlpha(0.28f));
        g.strokePath(curve, juce::PathStrokeType(5.5f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
        g.setColour(curveCol);
        g.strokePath(curve, juce::PathStrokeType(2.2f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));

        // Character readout in bottom-right of curve box
        juce::String charLabel = "LINEAR";
        if (params.drive > 0.01f && params.mix > 0.01f && (evenSum + oddSum) > 0.01f) {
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

    std::array<float, kFftSize> ringBuffer_{};
    int ringWritePos_ = 0;

    std::array<float, kFftSize * 2> fftData_{};
    std::array<float, kNumBins> smoothedSpectrumDb_{};
};

} // namespace tubeharmonics
