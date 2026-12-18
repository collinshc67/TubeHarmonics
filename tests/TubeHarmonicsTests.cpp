#include "dsp/TubeHarmonicEngine.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

using namespace tubeharmonics::dsp;

namespace {

constexpr double kPi = 3.14159265358979323846;

// Simple radix-2 Cooley-Tukey FFT for spectral verification
void fft(std::vector<std::complex<double>>& a) {
    const std::size_t n = a.size();
    for (std::size_t i = 1, j = 0; i < n; ++i) {
        std::size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            std::swap(a[i], a[j]);
        }
    }
    for (std::size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2.0 * kPi / static_cast<double>(len);
        const std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (std::size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (std::size_t j = 0; j < len / 2; ++j) {
                const auto u = a[i + j];
                const auto v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
}

struct SpectrumAnalysis {
    double dcMag = 0.0;
    double h1Mag = 0.0;
    double h2Mag = 0.0;
    double h3Mag = 0.0;
    double h4Mag = 0.0;
    double h5Mag = 0.0;
    double maxSpuriousMag = 0.0;
};

// Analyze steady-state spectrum of a coherent bin-aligned sine wave
SpectrumAnalysis analyzeHarmonics(const std::vector<float>& buffer,
                                  std::size_t startOffset,
                                  std::size_t fftSize,
                                  int fundamentalBin) {
    std::vector<std::complex<double>> data(fftSize);
    for (std::size_t i = 0; i < fftSize; ++i) {
        data[i] = std::complex<double>(static_cast<double>(buffer[startOffset + i]), 0.0);
    }
    fft(data);

    const double scale = 2.0 / static_cast<double>(fftSize);
    SpectrumAnalysis res;
    res.dcMag = std::abs(data[0]) / static_cast<double>(fftSize);
    res.h1Mag = std::abs(data[static_cast<std::size_t>(fundamentalBin)]) * scale;
    res.h2Mag = std::abs(data[static_cast<std::size_t>(2 * fundamentalBin)]) * scale;
    res.h3Mag = std::abs(data[static_cast<std::size_t>(3 * fundamentalBin)]) * scale;
    res.h4Mag = std::abs(data[static_cast<std::size_t>(4 * fundamentalBin)]) * scale;
    res.h5Mag = std::abs(data[static_cast<std::size_t>(5 * fundamentalBin)]) * scale;

    for (std::size_t bin = 1; bin < fftSize / 2; ++bin) {
        if (bin == static_cast<std::size_t>(fundamentalBin) ||
            bin == static_cast<std::size_t>(2 * fundamentalBin) ||
            bin == static_cast<std::size_t>(3 * fundamentalBin) ||
            bin == static_cast<std::size_t>(4 * fundamentalBin) ||
            bin == static_cast<std::size_t>(5 * fundamentalBin)) {
            continue;
        }
        const double m = std::abs(data[bin]) * scale;
        res.maxSpuriousMag = std::max(res.maxSpuriousMag, m);
    }
    return res;
}

double toDb(double ratio) {
    return 20.0 * std::log10(std::max(ratio, 1.0e-12));
}

int gFailures = 0;

void check(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "[FAIL] " << message << "\n";
        ++gFailures;
    } else {
        std::cout << "[PASS] " << message << "\n";
    }
}

void testIsolatedHarmonicOrder(int targetOrder) {
    constexpr double sampleRate = 48000.0;
    constexpr std::size_t fftSize = 8192;
    constexpr int fundBin = 170; // ~996.09 Hz, coherent with FFT window
    const double freq = sampleRate * static_cast<double>(fundBin) / static_cast<double>(fftSize);
    constexpr double amplitude = 0.5; // -6 dBFS

    // Warm up for 1.5 seconds so RMS tracker and DC blocker reach exact steady state
    const std::size_t warmupSamples = 72000;
    const std::size_t totalSamples = warmupSamples + fftSize;
    std::vector<float> signal(totalSamples);
    for (std::size_t n = 0; n < totalSamples; ++n) {
        signal[n] = static_cast<float>(amplitude * std::sin(2.0 * kPi * freq * static_cast<double>(n) / sampleRate));
    }

    TubeParameters params;
    params.drive = 0.85f;
    params.h2 = (targetOrder == 2) ? 1.0f : 0.0f;
    params.h3 = (targetOrder == 3) ? 1.0f : 0.0f;
    params.h4 = (targetOrder == 4) ? 1.0f : 0.0f;
    params.h5 = (targetOrder == 5) ? 1.0f : 0.0f;
    params.mix = 1.0f;
    params.outputGainDb = 0.0f;
    params.tubeEqEnabled = false;
    params.autoGainEnabled = true;
    params.oversampling4x = true;

    TubeHarmonicEngine engine;
    engine.prepare(sampleRate, 512, 1);
    engine.setParameters(params);

    // Process in realistic audio blocks of 256 samples
    for (std::size_t offset = 0; offset < totalSamples; offset += 256) {
        const int block = static_cast<int>(std::min<std::size_t>(256, totalSamples - offset));
        engine.processMono(signal.data() + offset, block);
    }

    const auto spec = analyzeHarmonics(signal, warmupSamples, fftSize, fundBin);
    const double mags[6] = { 0.0, spec.h1Mag, spec.h2Mag, spec.h3Mag, spec.h4Mag, spec.h5Mag };
    const double targetRatio = mags[targetOrder] / spec.h1Mag;
    const double targetDb = toDb(targetRatio);

    double worstOther = 0.0;
    for (int order = 2; order <= 5; ++order) {
        if (order != targetOrder) {
            worstOther = std::max(worstOther, mags[order] / spec.h1Mag);
        }
    }
    const double isolationDb = toDb(mags[targetOrder] / std::max(worstOther, 1.0e-12));
    const double dcDb = toDb(spec.dcMag / spec.h1Mag);

    std::cout << "  Order H" << targetOrder
              << ": level=" << std::fixed << std::setprecision(2) << targetDb << " dBc"
              << ", isolation=" << isolationDb << " dB"
              << ", DC=" << dcDb << " dBc\n";

    check(targetDb > -24.0 && targetDb < -2.0,
          "Isolated H" + std::to_string(targetOrder) + " generated at expected musical level");
    check(isolationDb > 45.0,
          "Isolated H" + std::to_string(targetOrder) + " has >45 dB separation from other harmonics");
    check(dcDb < -80.0,
          "Isolated H" + std::to_string(targetOrder) + " has DC offset stripped below -80 dBc");
}

void testOversamplingAliasingRejection() {
    // 7 kHz sine wave -> 5th harmonic is 35 kHz!
    // At 48 kHz sample rate (Nyquist 24 kHz):
    //   - Without oversampling: 35 kHz aliases directly to 48 - 35 = 13 kHz!
    //   - With 4x oversampling: 35 kHz stays below 96 kHz Nyquist and is removed before downsampling!
    constexpr double sampleRate = 48000.0;
    constexpr std::size_t fftSize = 8192;
    constexpr int fundBin = 1195; // ~7002 Hz
    const double freq = sampleRate * static_cast<double>(fundBin) / static_cast<double>(fftSize);
    const int aliased5thBin = static_cast<int>(fftSize) - ((5 * fundBin) % static_cast<int>(fftSize));
    // Actually compute exact folded bin: 5*1195 = 5975; folded around 4096 -> 8192 - 5975 = 2217 (~12.99 kHz)
    const int foldedBin = static_cast<int>(fftSize) - (5 * fundBin);
    (void)aliased5thBin;

    auto runCase = [&](bool oversample) -> double {
        const std::size_t warmup = 48000;
        const std::size_t total = warmup + fftSize;
        std::vector<float> sig(total);
        for (std::size_t n = 0; n < total; ++n) {
            sig[n] = static_cast<float>(0.5 * std::sin(2.0 * kPi * freq * static_cast<double>(n) / sampleRate));
        }

        TubeParameters p;
        p.drive = 0.85f;
        p.h2 = 0.0f;
        p.h3 = 0.0f;
        p.h4 = 0.0f;
        p.h5 = 1.0f;
        p.mix = 1.0f;
        p.tubeEqEnabled = false;
        p.autoGainEnabled = true;
        p.oversampling4x = oversample;
        p.antiImdEnabled = false;

        TubeHarmonicEngine engine;
        engine.prepare(sampleRate, 256, 1);
        engine.setParameters(p);
        for (std::size_t off = 0; off < total; off += 256) {
            engine.processMono(sig.data() + off, static_cast<int>(std::min<std::size_t>(256, total - off)));
        }

        std::vector<std::complex<double>> data(fftSize);
        for (std::size_t i = 0; i < fftSize; ++i) {
            data[i] = std::complex<double>(sig[warmup + i], 0.0);
        }
        fft(data);
        const double fundMag = std::abs(data[static_cast<std::size_t>(fundBin)]);
        const double aliasMag = std::abs(data[static_cast<std::size_t>(foldedBin)]);
        return toDb(aliasMag / std::max(fundMag, 1.0e-12));
    };

    const double alias1xDb = runCase(false);
    const double alias4xDb = runCase(true);
    std::cout << "  7 kHz H5 aliasing at 13 kHz: 1x=" << alias1xDb << " dBc, 4x=" << alias4xDb << " dBc\n";

    check(alias1xDb > -35.0, "1x mode exhibits expected aliasing for 35 kHz 5th harmonic");
    check(alias4xDb < -90.0, "4x oversampling suppresses 35 kHz 5th-harmonic aliasing below -90 dBc");
}

void testAutoGainAndMix() {
    constexpr double sampleRate = 48000.0;
    constexpr std::size_t total = 96000;
    constexpr double freq = 1000.0;

    auto computeRms = [](const std::vector<float>& buf, std::size_t start) {
        double sum = 0.0;
        const std::size_t count = buf.size() - start;
        for (std::size_t i = start; i < buf.size(); ++i) {
            sum += static_cast<double>(buf[i]) * static_cast<double>(buf[i]);
        }
        return std::sqrt(sum / static_cast<double>(count));
    };

    std::vector<float> dry(total);
    for (std::size_t n = 0; n < total; ++n) {
        dry[n] = static_cast<float>(0.4 * std::sin(2.0 * kPi * freq * static_cast<double>(n) / sampleRate));
    }
    const double dryRms = computeRms(dry, 48000);

    // 1. Test Auto-Gain keeps RMS within +/-0.3 dB even at high drive
    std::vector<float> wet = dry;
    TubeParameters p;
    p.drive = 0.90f;
    p.h2 = 0.8f;
    p.h3 = 0.6f;
    p.h4 = 0.4f;
    p.h5 = 0.3f;
    p.mix = 1.0f;
    p.tubeEqEnabled = false;
    p.autoGainEnabled = true;
    p.oversampling4x = true;

    TubeHarmonicEngine engine;
    engine.prepare(sampleRate, 512, 1);
    engine.setParameters(p);
    engine.processMono(wet.data(), static_cast<int>(total));

    const double wetRms = computeRms(wet, 48000);
    const double rmsDiffDb = std::abs(toDb(wetRms / dryRms));
    std::cout << "  Auto-Gain RMS delta at high drive: " << rmsDiffDb << " dB\n";
    check(rmsDiffDb < 0.35, "Parseval Auto-Gain keeps RMS within +/-0.35 dB");

    // 2. Test Mix=0% produces pure dry level (zero distortion added)
    std::vector<float> dryBypass = dry;
    p.mix = 0.0f;
    p.tubeEqEnabled = true;
    p.warmth = 1.0f;
    engine.reset();
    engine.setParameters(p);
    engine.processMono(dryBypass.data(), static_cast<int>(total));
    const double bypassDiffDb = std::abs(toDb(computeRms(dryBypass, 48000) / dryRms));
    check(bypassDiffDb < 0.05, "Mix=0% passes dry signal cleanly at unity gain");
}

void testTubeEqVoicing() {
    constexpr double sampleRate = 48000.0;
    constexpr std::size_t total = 48000;

    auto measureGainDb = [&](double freqHz, bool eqEnabled) {
        std::vector<float> sig(total);
        for (std::size_t n = 0; n < total; ++n) {
            sig[n] = static_cast<float>(0.3 * std::sin(2.0 * kPi * freqHz * static_cast<double>(n) / sampleRate));
        }
        TubeParameters p;
        p.drive = 0.0f;
        p.mix = 1.0f;
        p.warmth = 1.0f;
        p.tubeEqEnabled = eqEnabled;
        p.oversampling4x = true;

        TubeHarmonicEngine engine;
        engine.prepare(sampleRate, 512, 1);
        engine.setParameters(p);
        engine.processMono(sig.data(), static_cast<int>(total));

        double sum = 0.0;
        for (std::size_t n = 24000; n < total; ++n) {
            sum += static_cast<double>(sig[n]) * static_cast<double>(sig[n]);
        }
        const double outRms = std::sqrt(sum / 24000.0);
        const double inRms = 0.3 / std::sqrt(2.0);
        return toDb(outRms / inRms);
    };

    const double bassDb = measureGainDb(60.0, true);
    const double midDb = measureGainDb(1000.0, true);
    const double highDb = measureGainDb(14000.0, true);
    const double flatHighDb = measureGainDb(14000.0, false);

    std::cout << "  Tube EQ voicing (100% warmth): 60Hz=" << bassDb << " dB, 1kHz=" << midDb
              << " dB, 14kHz=" << highDb << " dB (EQ off 14kHz=" << flatHighDb << " dB)\n";

    check(bassDb > 2.0 && bassDb < 4.2, "Tube EQ boosts warm low-end around 60 Hz");
    check(std::abs(midDb) < 0.5, "Tube EQ keeps 1 kHz midrange balanced");
    check(highDb < -2.0 && highDb > -4.2, "Tube EQ smoothly rolls off treble at 14 kHz");
    check(std::abs(flatHighDb) < 0.05, "Tube EQ OFF keeps 14 kHz ruler-flat");
}

void testHighCrestFactorMusicAndBypass() {
    // Realistic music-like signal: warm chord body + sharp drum transients (~10-12 dB crest factor)
    constexpr double sampleRate = 48000.0;
    constexpr std::size_t total = 96000;
    std::vector<float> music(total);
    for (std::size_t n = 0; n < total; ++n) {
        const double t = static_cast<double>(n) / sampleRate;
        const double body = 0.14 * std::sin(2.0 * kPi * 196.0 * t)
                          + 0.12 * std::sin(2.0 * kPi * 293.66 * t)
                          + 0.10 * std::sin(2.0 * kPi * 392.0 * t);
        const double spike = 0.85 * std::exp(-static_cast<double>(n % 4096) / 24.0)
                           * std::sin(2.0 * kPi * 1800.0 * t);
        music[n] = static_cast<float>(body + spike);
    }

    auto computeDiffRatioDb = [](const std::vector<float>& a, const std::vector<float>& b, std::size_t start) {
        double diffSq = 0.0;
        double refSq = 0.0;
        for (std::size_t i = start; i < a.size(); ++i) {
            const double d = static_cast<double>(a[i]) - static_cast<double>(b[i]);
            diffSq += d * d;
            refSq += static_cast<double>(b[i]) * static_cast<double>(b[i]);
        }
        return toDb(std::sqrt(diffSq / std::max(refSq, 1.0e-12)));
    };

    // Compare processed H2=100%, Drive=60% against clean dry (both 4x oversampled so phase aligns)
    std::vector<float> dryRef = music;
    TubeParameters pDry;
    pDry.drive = 0.0f;
    pDry.mix = 0.0f;
    pDry.tubeEqEnabled = false;
    pDry.oversampling4x = true;

    TubeHarmonicEngine engDry;
    engDry.prepare(sampleRate, 512, 1);
    engDry.setParameters(pDry);
    engDry.processMono(dryRef.data(), static_cast<int>(total));

    std::vector<float> wetH2 = music;
    TubeParameters pH2;
    pH2.drive = 0.85f;
    pH2.h2 = 1.0f;
    pH2.h3 = 0.0f;
    pH2.h4 = 0.0f;
    pH2.h5 = 0.0f;
    pH2.mix = 1.0f;
    pH2.tubeEqEnabled = false;
    pH2.autoGainEnabled = true;
    pH2.oversampling4x = true;

    TubeHarmonicEngine engH2;
    engH2.prepare(sampleRate, 512, 1);
    engH2.setParameters(pH2);
    engH2.processMono(wetH2.data(), static_cast<int>(total));

    const double h2DeltaDb = computeDiffRatioDb(wetH2, dryRef, 48000);
    std::cout << "  High-crest music delta (Drive=85%, H2=100%): " << h2DeltaDb << " dB rel\n";
    check(h2DeltaDb > -14.0, "High-crest-factor music produces strong, clearly audible H2 energy (>-14 dB rel)");

    // Verify Power OFF (bypassed) matches dry reference cleanly
    std::vector<float> bypassed = music;
    pH2.bypassed = true;
    pH2.tubeEqEnabled = true;
    pH2.warmth = 1.0f;
    TubeHarmonicEngine engBypass;
    engBypass.prepare(sampleRate, 512, 1);
    engBypass.setParameters(pH2);
    engBypass.processMono(bypassed.data(), static_cast<int>(total));

    const double bypassDeltaDb = computeDiffRatioDb(bypassed, dryRef, 48000);
    std::cout << "  Power OFF residual vs dry reference: " << bypassDeltaDb << " dB\n";
    check(bypassDeltaDb < -90.0, "Power OFF bypasses all processing with <-90 dB residual");
}

void testSafetyAndPresets() {
    TubeHarmonicEngine engine;
    engine.prepare(48000.0, 256, 2);

    // Check NaN / Inf / extreme transient safety
    std::vector<float> left = { 0.0f, 10.0f, -10.0f, std::nanf(""), std::numeric_limits<float>::infinity(), 0.5f, -0.5f, 0.0f };
    std::vector<float> right = left;

    const auto& presets = TubeHarmonicEngine::getFactoryPresets();
    check(presets.size() >= 7, "Factory presets include Triode, Pentode, Push-Pull, and more");

    for (const auto& preset : presets) {
        const auto readout = TubeHarmonicEngine::computeHarmonicReadout(preset.params);
        check(readout.estimatedThdPct >= 0.5f && readout.estimatedThdPct <= 7.5f,
              std::string("Preset '") + preset.name + "' is calibrated to clean hi-fi THD ("
                  + std::to_string(readout.estimatedThdPct) + "%)");

        engine.setParameters(preset.params);
        auto lCopy = left;
        auto rCopy = right;
        float* p[2] = { lCopy.data(), rCopy.data() };
        engine.process(p, 2, static_cast<int>(lCopy.size()));
        bool allFinite = true;
        for (float v : lCopy) {
            if (!std::isfinite(v)) allFinite = false;
        }
        check(allFinite, std::string("Preset '") + preset.name + "' handles NaN/Inf/hot peaks safely");
    }
}

void testAntiImdSuppression() {
    // Verify 3-band LR4 + Miller silk Anti-IMD suppression at ~18.6% THD (Drive=72%, H2=100%):
    //  Case A: Bass x Treble (58.6 Hz + 6000 Hz)
    //  Case B: Low-Mid Chords x Upper-Mid Vocals (252 Hz + 2203 Hz)
    constexpr double sampleRate = 48000.0;
    constexpr std::size_t fftSize = 8192;

    struct ImdResult {
        double imdSidebandDb = 0.0;
        double lowToneH2Db = 0.0;
        double highFundamentalMag = 0.0;
    };

    auto runTwoTone = [&](int binLow, int binHigh, bool antiImd) -> ImdResult {
        const double fLow = sampleRate * static_cast<double>(binLow) / static_cast<double>(fftSize);
        const double fHigh = sampleRate * static_cast<double>(binHigh) / static_cast<double>(fftSize);
        const std::size_t warmup = 72000;
        const std::size_t total = warmup + fftSize;
        std::vector<float> sig(total);
        for (std::size_t n = 0; n < total; ++n) {
            const double t = static_cast<double>(n) / sampleRate;
            sig[n] = static_cast<float>(0.35 * std::sin(2.0 * kPi * fLow * t)
                                      + 0.35 * std::sin(2.0 * kPi * fHigh * t));
        }

        TubeParameters p;
        p.drive = 0.72f; // ~18.6% THD
        p.h2 = 1.0f;
        p.h3 = 0.0f;
        p.h4 = 0.0f;
        p.h5 = 0.0f;
        p.mix = 1.0f;
        p.tubeEqEnabled = false;
        p.autoGainEnabled = true;
        p.oversampling4x = true;
        p.antiImdEnabled = antiImd;

        TubeHarmonicEngine engine;
        engine.prepare(sampleRate, 256, 1);
        engine.setParameters(p);
        for (std::size_t off = 0; off < total; off += 256) {
            engine.processMono(sig.data() + off, static_cast<int>(std::min<std::size_t>(256, total - off)));
        }

        std::vector<std::complex<double>> data(fftSize);
        for (std::size_t i = 0; i < fftSize; ++i) {
            data[i] = std::complex<double>(sig[warmup + i], 0.0);
        }
        fft(data);

        const double scale = 2.0 / static_cast<double>(fftSize);
        const double magLow = std::abs(data[static_cast<std::size_t>(binLow)]) * scale;
        const double magHigh = std::abs(data[static_cast<std::size_t>(binHigh)]) * scale;
        const double magImdLo = std::abs(data[static_cast<std::size_t>(binHigh - binLow)]) * scale;
        const double magImdHi = std::abs(data[static_cast<std::size_t>(binHigh + binLow)]) * scale;
        const double magLowH2 = std::abs(data[static_cast<std::size_t>(2 * binLow)]) * scale;

        ImdResult r;
        r.imdSidebandDb = toDb(std::max(magImdLo, magImdHi) / std::max(magHigh, 1.0e-12));
        r.lowToneH2Db = toDb(magLowH2 / std::max(magLow, 1.0e-12));
        r.highFundamentalMag = magHigh;
        return r;
    };

    // Case A: 58.6 Hz Bass + 6000 Hz Treble
    const auto rawBT = runTwoTone(10, 1024, false);
    const auto cleanBT = runTwoTone(10, 1024, true);
    const double supBT = rawBT.imdSidebandDb - cleanBT.imdSidebandDb;
    const double trebleDeltaDb = std::abs(toDb(cleanBT.highFundamentalMag / std::max(rawBT.highFundamentalMag, 1.0e-12)));

    std::cout << "  60Hz+6kHz IMD (@18.6% THD): OFF=" << std::fixed << std::setprecision(2)
              << rawBT.imdSidebandDb << " dBc, ON=" << cleanBT.imdSidebandDb << " dBc"
              << " (suppression=" << supBT << " dB, bass H2=" << cleanBT.lowToneH2Db
              << " dBc, 6kHz dry delta=" << trebleDeltaDb << " dB)\n";

    check(supBT > 35.0,
          "3-band Anti-IMD suppresses 60 Hz x 6 kHz bass/treble IMD crinkle by >35 dB");
    check(cleanBT.lowToneH2Db > -22.0,
          "3-band Anti-IMD preserves warm 117 Hz bass 2nd-harmonic energy");
    check(trebleDeltaDb < 0.25,
          "3-band Anti-IMD leaves 6 kHz dry treble fundamental completely untouched");

    // Case B: 252 Hz Low-Mid Chord + 2203 Hz Upper-Mid Vocal (bins 43 & 376)
    const auto rawMM = runTwoTone(43, 376, false);
    const auto cleanMM = runTwoTone(43, 376, true);
    const double supMM = rawMM.imdSidebandDb - cleanMM.imdSidebandDb;

    std::cout << "  252Hz+2.2kHz Intra-Mid IMD (@18.6% THD): OFF="
              << rawMM.imdSidebandDb << " dBc, ON=" << cleanMM.imdSidebandDb << " dBc"
              << " (suppression=" << supMM << " dB, 252Hz H2=" << cleanMM.lowToneH2Db << " dBc)\n";

    check(supMM > 25.0,
          "3-band Anti-IMD suppresses 252 Hz x 2.2 kHz intra-mid chord/vocal IMD by >25 dB");
    check(cleanMM.lowToneH2Db > -22.0,
          "3-band Anti-IMD preserves lush 504 Hz low-mid 2nd-harmonic warmth");
}

void testAdaptiveOversamplingAndTransitions() {
    // 1. Verify sample-rate-aware oversampling factors and latency reporting
    TubeHarmonicEngine eng48, eng96, eng192;
    TubeParameters p;
    p.oversampling4x = true;

    eng48.prepare(48000.0, 256, 2);
    eng48.setParameters(p);
    eng96.prepare(96000.0, 256, 2);
    eng96.setParameters(p);
    eng192.prepare(192000.0, 256, 2);
    eng192.setParameters(p);

    check(eng48.getEffectiveOversampleFactor() == 4 && eng48.getLatencySamples() == 4,
          "48 kHz uses 4x oversampling (internal 192 kHz, 4-sample latency)");
    check(eng96.getEffectiveOversampleFactor() == 2 && eng96.getLatencySamples() == 3,
          "96 kHz uses 2x oversampling (internal 192 kHz, 3-sample latency)");
    check(eng192.getEffectiveOversampleFactor() == 1 && eng192.getLatencySamples() == 0,
          "192 kHz bypasses redundant oversampling (1x, 0-sample latency)");

    // 2. Verify 96 kHz 2x oversampling suppresses 15 kHz 5th-harmonic aliasing (75 kHz -> folded 21 kHz)
    constexpr double sr96 = 96000.0;
    constexpr std::size_t fftSize = 8192;
    constexpr int fundBin = 1280; // exactly 15,000 Hz
    const int foldedBin = static_cast<int>(fftSize) - (5 * fundBin); // 8192 - 6400 = 1792 (21,000 Hz)

    auto run96 = [&](bool osEnabled) -> double {
        const std::size_t warmup = 48000;
        const std::size_t total = warmup + fftSize;
        std::vector<float> sig(total);
        for (std::size_t n = 0; n < total; ++n) {
            sig[n] = static_cast<float>(0.5 * std::sin(2.0 * kPi * 15000.0 * static_cast<double>(n) / sr96));
        }

        TubeParameters tp;
        tp.drive = 0.85f;
        tp.h2 = 0.0f;
        tp.h3 = 0.0f;
        tp.h4 = 0.0f;
        tp.h5 = 1.0f;
        tp.mix = 1.0f;
        tp.tubeEqEnabled = false;
        tp.autoGainEnabled = true;
        tp.oversampling4x = osEnabled;
        tp.antiImdEnabled = false;

        TubeHarmonicEngine eng;
        eng.prepare(sr96, 256, 1);
        eng.setParameters(tp);
        for (std::size_t off = 0; off < total; off += 256) {
            eng.processMono(sig.data() + off, static_cast<int>(std::min<std::size_t>(256, total - off)));
        }

        std::vector<std::complex<double>> data(fftSize);
        for (std::size_t i = 0; i < fftSize; ++i) {
            data[i] = std::complex<double>(sig[warmup + i], 0.0);
        }
        fft(data);
        const double fundMag = std::abs(data[static_cast<std::size_t>(fundBin)]);
        const double aliasMag = std::abs(data[static_cast<std::size_t>(foldedBin)]);
        return toDb(aliasMag / std::max(fundMag, 1.0e-12));
    };

    const double alias96Off = run96(false);
    const double alias96On  = run96(true);
    std::cout << "  96 kHz 15 kHz H5 aliasing at 21 kHz: 1x=" << alias96Off
              << " dBc, adaptive 2x=" << alias96On << " dBc\n";
    check(alias96Off > -35.0, "96 kHz 1x mode exhibits expected aliasing for 75 kHz 5th harmonic");
    check(alias96On < -90.0,  "96 kHz adaptive 2x oversampling suppresses 75 kHz aliasing below -90 dBc");

    // 3. Verify click-free live toggling of Anti-IMD and Power bypass on a steady 440 Hz stereo sine
    constexpr double sr48 = 48000.0;
    constexpr int blk = 256;
    constexpr int numBlocks = 60; // ~320 ms
    TubeHarmonicEngine eng;
    eng.prepare(sr48, blk, 2);
    TubeParameters tp = TubeHarmonicEngine::getFactoryPresets()[0].params;
    tp.drive = 0.75f;
    eng.setParameters(tp);

    float prevL = 0.0f;
    float maxDelta = 0.0f;
    int sampleIndex = 0;
    std::vector<float> bufL(blk), bufR(blk);
    float* ptrs[2] = { bufL.data(), bufR.data() };

    for (int b = 0; b < numBlocks; ++b) {
        if (b == 15) { tp.antiImdEnabled = false; eng.setParameters(tp); }
        if (b == 30) { tp.antiImdEnabled = true;  eng.setParameters(tp); }
        if (b == 40) { tp.bypassed = true;        eng.setParameters(tp); }
        if (b == 50) { tp.bypassed = false;       eng.setParameters(tp); }

        for (int i = 0; i < blk; ++i) {
            const float v = static_cast<float>(0.4 * std::sin(2.0 * kPi * 440.0 * static_cast<double>(sampleIndex++) / sr48));
            bufL[static_cast<std::size_t>(i)] = v;
            bufR[static_cast<std::size_t>(i)] = v;
        }
        eng.process(ptrs, 2, blk);

        if (b >= 5) { // ignore initial start-up
            for (int i = 0; i < blk; ++i) {
                const float cur = bufL[static_cast<std::size_t>(i)];
                maxDelta = std::max(maxDelta, std::abs(cur - prevL));
                prevL = cur;
            }
        } else {
            prevL = bufL.back();
        }
    }

    // Max slope of a 0.4-amp 440 Hz sine (+ harmonics) is ~0.045/sample; a click would jump >0.15
    std::cout << "  Max sample-to-sample delta across Anti-IMD & Bypass toggles: " << maxDelta << "\n";
    check(maxDelta < 0.08f, "Live Anti-IMD and Power bypass toggles remain click-free");
}

void testFadeInCleanliness() {
    // Regression test for RMS-lag clipping during sine-wave fade-ins:
    // A 300 ms linear fade-in of a 1 kHz sine through isolated H2 (or H3) must NOT
    // generate spurious high-order clipping bursts (H4/H6/H8 or H5/H7/H9).
    constexpr double sr = 48000.0;
    constexpr double freq = 1000.0;
    constexpr int total = 24000;   // 500 ms
    constexpr int fadeLen = 14400; // 300 ms fade-in
    constexpr int winSize = 2048;

    auto measureWorstSpuriousDb = [&](bool testH2) -> double {
        std::vector<float> sig(total);
        for (int n = 0; n < total; ++n) {
            const double env = (n < fadeLen) ? (static_cast<double>(n) / fadeLen) : 1.0;
            sig[static_cast<std::size_t>(n)] =
                static_cast<float>(0.5 * env * std::sin(2.0 * kPi * freq * static_cast<double>(n) / sr));
        }

        TubeParameters tp;
        tp.drive = 0.65f;
        tp.h2 = testH2 ? 1.0f : 0.0f;
        tp.h3 = testH2 ? 0.0f : 1.0f;
        tp.h4 = 0.0f;
        tp.h5 = 0.0f;
        tp.mix = 1.0f;
        tp.tubeEqEnabled = false;
        tp.autoGainEnabled = true;
        tp.oversampling4x = true;
        tp.antiImdEnabled = true;

        TubeHarmonicEngine eng;
        eng.prepare(sr, 256, 1);
        eng.setParameters(tp);
        for (int off = 0; off < total; off += 256) {
            eng.processMono(sig.data() + off, std::min(256, total - off));
        }

        const int b1 = static_cast<int>(std::lround(freq * winSize / sr));
        double worstSpurious = -200.0;

        // Inspect windows across the entire fade-in (40 ms, 120 ms, 220 ms, 300 ms)
        for (int start : { 1920, 5760, 10560, 14400 }) {
            std::vector<std::complex<double>> data(winSize);
            for (int i = 0; i < winSize; ++i) {
                const double w = 0.5 * (1.0 - std::cos(2.0 * kPi * static_cast<double>(i) / (winSize - 1)));
                data[static_cast<std::size_t>(i)] = std::complex<double>(sig[static_cast<std::size_t>(start + i)] * w, 0.0);
            }
            fft(data);

            auto peakNear = [&](int bin) {
                double m = 0.0;
                for (int k = std::max(1, bin - 2); k <= std::min(winSize / 2 - 1, bin + 2); ++k) {
                    m = std::max(m, std::abs(data[static_cast<std::size_t>(k)]));
                }
                return m;
            };

            const double h1 = peakNear(b1);
            const int targetOrder = testH2 ? 2 : 3;
            for (int order = 2; order <= 8; ++order) {
                if (order == targetOrder) {
                    continue;
                }
                worstSpurious = std::max(worstSpurious, toDb(peakNear(order * b1) / std::max(h1, 1.0e-12)));
            }
        }
        return worstSpurious;
    };

    const double worstH2 = measureWorstSpuriousDb(true);
    const double worstH3 = measureWorstSpuriousDb(false);
    std::cout << "  300 ms fade-in worst spurious harmonic: H2-only=" << std::fixed << std::setprecision(2)
              << worstH2 << " dBc, H3-only=" << worstH3 << " dBc\n";

    check(worstH2 < -55.0, "Pure H2 fade-in keeps spurious higher harmonics below -55 dBc");
    check(worstH3 < -55.0, "Pure H3 fade-in keeps spurious higher harmonics below -55 dBc");
}

void testStereoTubeStage() {
    constexpr double sr = 48000.0;
    constexpr int total = 48000;
    constexpr int start = 24000;

    auto runStereo = [&](const std::vector<float>& inL, const std::vector<float>& inR,
                         TubeParameters p, std::vector<float>& outL, std::vector<float>& outR) {
        outL = inL;
        outR = inR;
        TubeHarmonicEngine eng;
        eng.prepare(sr, 256, 2);
        eng.setParameters(p);
        for (int off = 0; off < total; off += 256) {
            const int blk = std::min(256, total - off);
            float* ptrs[2] = { outL.data() + off, outR.data() + off };
            eng.process(ptrs, 2, blk);
        }
    };

    auto rmsDiff = [](const std::vector<float>& a, const std::vector<float>& b, int s) {
        double sq = 0.0;
        for (int i = s; i < static_cast<int>(a.size()); ++i) {
            const double d = static_cast<double>(a[static_cast<std::size_t>(i)])
                           - static_cast<double>(b[static_cast<std::size_t>(i)]);
            sq += d * d;
        }
        return std::sqrt(sq / static_cast<double>(a.size() - static_cast<std::size_t>(s)));
    };

    auto rmsSide = [](const std::vector<float>& l, const std::vector<float>& r, int s) {
        double sq = 0.0;
        for (int i = s; i < static_cast<int>(l.size()); ++i) {
            const double side = 0.5 * (static_cast<double>(l[static_cast<std::size_t>(i)])
                                     - static_cast<double>(r[static_cast<std::size_t>(i)]));
            sq += side * side;
        }
        return std::sqrt(sq / static_cast<double>(l.size() - static_cast<std::size_t>(s)));
    };

    auto rmsMid = [](const std::vector<float>& l, const std::vector<float>& r, int s) {
        double sq = 0.0;
        for (int i = s; i < static_cast<int>(l.size()); ++i) {
            const double mid = 0.5 * (static_cast<double>(l[static_cast<std::size_t>(i)])
                                    + static_cast<double>(r[static_cast<std::size_t>(i)]));
            sq += mid * mid;
        }
        return std::sqrt(sq / static_cast<double>(l.size() - static_cast<std::size_t>(s)));
    };

    // 1. Stereo test signal: centered 440 Hz body + stereo-panned 700 Hz / 1100 Hz ambience
    std::vector<float> inL(total), inR(total);
    for (int n = 0; n < total; ++n) {
        const double t = static_cast<double>(n) / sr;
        const double center = 0.25 * std::sin(2.0 * kPi * 440.0 * t);
        inL[static_cast<std::size_t>(n)] = static_cast<float>(center + 0.18 * std::sin(2.0 * kPi * 700.0 * t));
        inR[static_cast<std::size_t>(n)] = static_cast<float>(center + 0.18 * std::sin(2.0 * kPi * 1100.0 * t));
    }

    // Check A: Pure 1 kHz stereo sine at Drive=0%, Stage=100% must add ZERO distortion/aliasing crackles!
    constexpr std::size_t fftSize = 8192;
    constexpr int fundBin = 170; // ~996 Hz
    const double fPure = sr * static_cast<double>(fundBin) / static_cast<double>(fftSize);
    std::vector<float> pureL(total), pureR(total);
    for (int n = 0; n < total; ++n) {
        const double t = static_cast<double>(n) / sr;
        pureL[static_cast<std::size_t>(n)] = static_cast<float>(0.65 * std::sin(2.0 * kPi * fPure * t));
        pureR[static_cast<std::size_t>(n)] = static_cast<float>(0.35 * std::sin(2.0 * kPi * fPure * t));
    }
    TubeParameters pLinear;
    pLinear.drive = 0.0f;
    pLinear.tubeEqEnabled = false;
    pLinear.stage = 1.0f;
    std::vector<float> linL, linR;
    runStereo(pureL, pureR, pLinear, linL, linR);
    const auto specL = analyzeHarmonics(linL, static_cast<std::size_t>(start), fftSize, fundBin);
    const double stageSpuriousDb = toDb(std::max({ specL.h2Mag, specL.h3Mag, specL.h4Mag, specL.h5Mag, specL.maxSpuriousMag })
                                        / std::max(specL.h1Mag, 1.0e-12));
    check(stageSpuriousDb < -110.0, "Tube Stage=100% is strictly linear with ZERO added distortion/crackles (<-110 dBc)");

    // Check B: Stage=0% on mono input produces bit-identical L and R
    std::vector<float> monoIn(total);
    for (int n = 0; n < total; ++n) {
        monoIn[static_cast<std::size_t>(n)] = static_cast<float>(0.35 * std::sin(2.0 * kPi * 500.0 * static_cast<double>(n) / sr));
    }
    TubeParameters pTube;
    pTube.drive = 0.38f;
    pTube.h2 = 0.85f;
    pTube.h3 = 0.06f;
    pTube.tubeEqEnabled = false;
    pTube.stage = 0.0f;
    std::vector<float> m0L, m0R, m1L, m1R;
    runStereo(monoIn, monoIn, pTube, m0L, m0R);
    const double mono0Diff = rmsDiff(m0L, m0R, start);
    check(mono0Diff < 1.0e-7, "Tube Stage=0% runs strictly bit-identical dual-mono");

    // Check C: Stage=100% creates clean, audible out-of-head all-pass depth even on centered mono audio
    pTube.stage = 1.0f;
    runStereo(monoIn, monoIn, pTube, m1L, m1R);
    const double monoHaloSideDb = toDb(rmsSide(m1L, m1R, start) / std::max(rmsMid(m1L, m1R, start), 1.0e-12));
    check(monoHaloSideDb > -24.0 && monoHaloSideDb < -14.0,
          "Tube Stage=100% creates smooth, audible mono-compatible depth halo (-24 to -14 dB Side/Mid)");

    // Check D: Stereo track Side/Mid width ratio increases clearly (+2.0 to +4.2 dB) at Stage=100%
    pTube.stage = 0.0f;
    std::vector<float> s0L, s0R, s1L, s1R;
    runStereo(inL, inR, pTube, s0L, s0R);
    pTube.stage = 1.0f;
    runStereo(inL, inR, pTube, s1L, s1R);
    const double smRatio0 = rmsSide(s0L, s0R, start) / std::max(rmsMid(s0L, s0R, start), 1.0e-12);
    const double smRatio1 = rmsSide(s1L, s1R, start) / std::max(rmsMid(s1L, s1R, start), 1.0e-12);
    const double widthBoostDb = toDb(smRatio1 / std::max(smRatio0, 1.0e-12));

    // Check E: 50 Hz sub-bass stays tightly centered (200 Hz / 250 Hz HPFs protect sub-bass)
    std::vector<float> subIn(total);
    for (int n = 0; n < total; ++n) {
        subIn[static_cast<std::size_t>(n)] = static_cast<float>(0.35 * std::sin(2.0 * kPi * 50.0 * static_cast<double>(n) / sr));
    }
    std::vector<float> subL, subR;
    runStereo(subIn, subIn, pTube, subL, subR);
    const double subSideDb = toDb(rmsSide(subL, subR, start) / std::max(rmsMid(subL, subR, start), 1.0e-12));

    std::cout << "  Stereo Tube Stage: spurious=" << std::fixed << std::setprecision(2) << stageSpuriousDb
              << " dBc, stereo S/M width=+" << widthBoostDb << " dB, mono halo="
              << monoHaloSideDb << " dB, 50Hz sub-bass side=" << subSideDb << " dBc\n";

    check(widthBoostDb > 2.0 && widthBoostDb < 4.5,
          "Tube Stage=100% delivers clearly audible, natural stereo widening (+2.0 to +4.5 dB S/M)");
    check(subSideDb < -35.0,
          "Tube Stage keeps 50 Hz sub-bass tightly centered (<-35 dBc Side)");

    // Check F: All factory presets default to Stage = OFF (0%)
    for (const auto& preset : TubeHarmonicEngine::getFactoryPresets()) {
        check(preset.params.stage == 0.0f,
              std::string("Preset '") + preset.name + "' defaults to Stage = OFF (0%)");
    }
}

} // namespace

int main() {
    std::cout << "=== TubeHarmonics DSP & Spectral Verification Suite ===\n\n";

    std::cout << "1. Isolated Harmonic Order Verification (H2, H3, H4, H5):\n";
    testIsolatedHarmonicOrder(2);
    testIsolatedHarmonicOrder(3);
    testIsolatedHarmonicOrder(4);
    testIsolatedHarmonicOrder(5);

    std::cout << "\n2. 4x Oversampling Anti-Aliasing Verification:\n";
    testOversamplingAliasingRejection();

    std::cout << "\n3. Auto-Gain Compensation & Dry/Wet Mix:\n";
    testAutoGainAndMix();

    std::cout << "\n4. Tube EQ Voicing Frequency Response:\n";
    testTubeEqVoicing();

    std::cout << "\n5. High-Crest-Factor Real Music Audibility & Bypass:\n";
    testHighCrestFactorMusicAndBypass();

    std::cout << "\n6. Numerical Safety & Factory Presets:\n";
    testSafetyAndPresets();

    std::cout << "\n7. Anti-IMD Dual-Band Crinkle Suppression (60 Hz + 6 kHz):\n";
    testAntiImdSuppression();

    std::cout << "\n8. Adaptive Oversampling (48/96/192 kHz) & Click-Free Toggles:\n";
    testAdaptiveOversamplingAndTransitions();

    std::cout << "\n9. Sine-Wave Fade-In Artifact Rejection:\n";
    testFadeInCleanliness();

    std::cout << "\n10. Stereo Tube Stage (Pair Tolerance + Mid/Side Harmonic Bloom):\n";
    testStereoTubeStage();

    std::cout << "\n========================================\n";
    if (gFailures == 0) {
        std::cout << "ALL TESTS PASSED!\n";
        return 0;
    }
    std::cerr << gFailures << " TEST(S) FAILED!\n";
    return 1;
}
