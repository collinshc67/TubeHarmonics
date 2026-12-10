#include "dsp/TubeHarmonicEngine.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <iomanip>
#include <iostream>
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
    params.drive = 0.65f;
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
    pH2.drive = 0.65f;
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
    std::cout << "  High-crest music delta (Drive=65%, H2=100%): " << h2DeltaDb << " dB rel\n";
    check(h2DeltaDb > -12.0, "High-crest-factor music produces strong, clearly audible H2 energy (>-12 dB rel)");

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
    // Classic SMPTE-style two-tone IMD test: 58.6 Hz bass + 6000 Hz treble simultaneously.
    // Raw full-band tube distortion creates audible crinkle sidebands at 6000 +/- 58.6 Hz.
    // Anti-IMD mode splits bass (<180 Hz) & mid (180 Hz-3.4 kHz) in the harmonic sidechain
    // while keeping dry audio 100% full-range, drastically suppressing bass x treble IMD!
    constexpr double sampleRate = 48000.0;
    constexpr std::size_t fftSize = 8192;
    constexpr int binLow = 10;     // 58.59 Hz
    constexpr int binHigh = 1024;  // 6000.0 Hz
    constexpr int binImdLo = binHigh - binLow; // 5941.4 Hz
    constexpr int binImdHi = binHigh + binLow; // 6058.6 Hz
    constexpr int binBassH2 = 2 * binLow;      // 117.19 Hz

    const double fLow = sampleRate * static_cast<double>(binLow) / static_cast<double>(fftSize);
    const double fHigh = sampleRate * static_cast<double>(binHigh) / static_cast<double>(fftSize);

    struct ImdResult {
        double imdSidebandDb = 0.0;
        double bassH2Db = 0.0;
        double highFundamentalMag = 0.0;
    };

    auto runCase = [&](bool antiImd) -> ImdResult {
        const std::size_t warmup = 72000;
        const std::size_t total = warmup + fftSize;
        std::vector<float> sig(total);
        for (std::size_t n = 0; n < total; ++n) {
            const double t = static_cast<double>(n) / sampleRate;
            sig[n] = static_cast<float>(0.35 * std::sin(2.0 * kPi * fLow * t)
                                      + 0.35 * std::sin(2.0 * kPi * fHigh * t));
        }

        TubeParameters p;
        p.drive = 0.50f;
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
        const double magImdLo = std::abs(data[static_cast<std::size_t>(binImdLo)]) * scale;
        const double magImdHi = std::abs(data[static_cast<std::size_t>(binImdHi)]) * scale;
        const double magBassH2 = std::abs(data[static_cast<std::size_t>(binBassH2)]) * scale;

        ImdResult r;
        r.imdSidebandDb = toDb(std::max(magImdLo, magImdHi) / std::max(magHigh, 1.0e-12));
        r.bassH2Db = toDb(magBassH2 / std::max(magLow, 1.0e-12));
        r.highFundamentalMag = magHigh;
        return r;
    };

    const auto raw = runCase(false);
    const auto clean = runCase(true);
    const double suppressionDb = raw.imdSidebandDb - clean.imdSidebandDb;
    const double trebleDeltaDb = std::abs(toDb(clean.highFundamentalMag / std::max(raw.highFundamentalMag, 1.0e-12)));

    std::cout << "  60Hz+6kHz IMD sidebands: Anti-IMD OFF=" << std::fixed << std::setprecision(2)
              << raw.imdSidebandDb << " dBc, ON=" << clean.imdSidebandDb << " dBc"
              << " (suppression=" << suppressionDb << " dB, bass H2=" << clean.bassH2Db
              << " dBc, 6kHz dry delta=" << trebleDeltaDb << " dB)\n";

    check(suppressionDb > 22.0,
          "Anti-IMD suppresses 60 Hz x 6 kHz intermodulation crinkle sidebands by >22 dB");
    check(clean.bassH2Db > -22.0,
          "Anti-IMD preserves warm 117 Hz bass 2nd-harmonic energy");
    check(trebleDeltaDb < 0.25,
          "Anti-IMD leaves 6 kHz dry treble fundamental completely untouched");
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

    std::cout << "\n========================================\n";
    if (gFailures == 0) {
        std::cout << "ALL TESTS PASSED!\n";
        return 0;
    }
    std::cerr << gFailures << " TEST(S) FAILED!\n";
    return 1;
}
