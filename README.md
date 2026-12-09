# TubeHarmonics — Vacuum Tube Amplifier Audio Unit Plugin

**TubeHarmonics** is a macOS Audio Unit (`.component`), VST3, and Standalone audio plugin designed for **SoundSource**, **eqMac Pro**, and macOS DAWs (Logic Pro, GarageBand, Audio Hijack, Ableton Live, etc.). It emulates the harmonic character and tonal warmth of vacuum-tube amplifiers with precise, independent control over **2nd, 3rd, 4th, and 5th harmonic distortion**.

---

## Features

- **Independent Harmonic Order Control (H2–H5)**
  - Uses envelope-normalized orthogonal Chebyshev harmonic synthesis ($T_2, T_3, T_4, T_5$) so each fader cleanly generates its specific harmonic order (>99 dB harmonic separation verified by FFT tests) regardless of playback volume across YouTube, Spotify, Apple Music, or games.
  - **2nd (Even):** Warm, lush Single-Ended Triode (SET) body & depth.
  - **3rd (Odd):** Punchy, focused Push-Pull / Pentode presence & midrange density.
  - **4th (Even):** Shimmering upper-octave richness.
  - **5th (Odd):** Crisp vintage edge & harmonic sparkle.
  - Quick macro buttons (**Even Only**, **Odd Only**, **Balanced**, **Clear**) for instant A/B comparisons.
- **Curated Vacuum-Tube Presets**
  - *300B Triode (SET)*, *EL34 Pentode*, *KT88 Push-Pull*, *12AX7 Preamp Warmth*, *Pure 2nd Harmonic (Even)*, *Pure 3rd Harmonic (Odd)*, and *Mastering Polish*.
- **4x Anti-Aliasing Oversampling & Precision DC Blocker**
  - Dual-stage elliptic polyphase IIR halfband oversampler (>106 dB aliasing rejection) prevents high-frequency 4th/5th harmonics from folding back into the audible band.
  - Double-precision 10 Hz DC blocker eliminates asymmetrical DC offset from even harmonics.
- **Optional Tube EQ Voicing**
  - Toggleable transformer warmth low-shelf (~115 Hz) and smooth Miller-capacitance treble roll-off (~8.5 kHz), scaled smoothly by the **Warmth** knob and **Mix** control.
- **Parseval RMS Auto-Gain & Phase-Coherent Wet/Dry Mix**
  - Automatically compensates loudness as you raise Drive or harmonics so A/B listening is honest and level-matched.
  - Dry/wet blending happens inside the oversampled domain for zero comb filtering.
- **Live Spectrum & Transfer Curve Visualizer**
  - Real-time 2048-point FFT output spectrum analyzer with live THD% readout and per-harmonic level indicators.
  - Live transfer-curve display ($y = f(x)$) showing asymmetric even bowing vs. symmetric odd S-curve saturation.

---

## Building on macOS (for SoundSource & eqMac)

### Prerequisites
1. **Xcode Command Line Tools**:
   ```bash
   xcode-select --install
   ```
2. **CMake** (3.22+):
   ```bash
   brew install cmake
   ```

### One-Command Universal Build (Apple Silicon + Intel)
```bash
cd TubeHarmonics
./build_macos.sh
```

What this script does automatically:
1. Downloads JUCE 8.0.15 via CMake `FetchContent` (no manual SDK setup).
2. Compiles a Universal Binary (`arm64` + `x86_64`) for **Audio Unit (`.component`)**, **VST3**, and **Standalone**.
3. Runs the C++ DSP & FFT spectral verification test suite (`TubeHarmonicsTests`).
4. Installs `TubeHarmonics.component` to `~/Library/Audio/Plug-Ins/Components/` and ad-hoc signs it.
5. Refreshes `AudioComponentRegistrar` and validates the Audio Unit with `auval -v aufx Tbhx Agty`.

> **Tip (GitHub Actions):** If you push this folder to a GitHub repository, the included workflow at `.github/workflows/build-macos.yml` will automatically compile and package `TubeHarmonics-macOS-Universal.zip` on a macOS runner for you.

---

## Loading in SoundSource or eqMac

### SoundSource (Rogue Amoeba)
1. Quit and reopen **SoundSource** after installing so macOS refreshes its AU list.
2. Under **System Output** (or any individual app), click **Add Effect** → **Audio Unit Effects** → **Antigravity Audio** → **TubeHarmonics**.
3. Click the plugin row to open the custom vacuum-tube UI and tweak Drive, H2–H5, Warmth, or choose a preset.

### eqMac (eqMac Pro)
1. Restart **eqMac** after building/installing the `.component`.
2. Open the **Audio Units** section in eqMac Pro, click **+**, and select **TubeHarmonics**.
3. Click the plugin to open its interface and place it before or after your headphone EQ!

---

## Project Structure

```text
TubeHarmonics/
├── CMakeLists.txt                  # Cross-platform CMake + JUCE 8 build
├── build_macos.sh                  # One-command macOS Universal AU build & auval check
├── .github/workflows/build-macos.yml
├── src/
│   ├── dsp/                        # Dependency-free C++17 DSP core
│   │   ├── BiquadFilter.h
│   │   ├── DCBlocker.h
│   │   ├── Oversampler4x.h
│   │   ├── TubeHarmonicEngine.h
│   │   └── TubeHarmonicEngine.cpp
│   └── plugin/                     # JUCE 8 AU / VST3 / Standalone wrapper & GUI
│       ├── PluginProcessor.h/.cpp
│       ├── PluginEditor.h/.cpp
│       ├── TubeLookAndFeel.h
│       └── SpectrumAndCurveDisplay.h
└── tests/
    └── TubeHarmonicsTests.cpp      # FFT spectral isolation, anti-aliasing & EQ tests
```
