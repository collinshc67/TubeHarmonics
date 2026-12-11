# TubeHarmonics — Vacuum Tube Amplifier Emulator Plugin

**TubeHarmonics** by **Lokalia Audio** is a cross-platform audio plugin (**AU**, **VST3**, **LV2**, and **Standalone**) for **macOS**, **Windows**, and **Linux**. It emulates the harmonic character and tonal warmth of vacuum-tube amplifiers with independent control over **2nd, 3rd, 4th, and 5th harmonic distortion** — designed for system-wide listening (**SoundSource**, **eqMac Pro**, **EasyEffects**, **Carla/Element**) as well as DAWs.

---

## Features

- **Independent Harmonic Order Control (2nd–5th)**
  - Uses RMS-normalized orthogonal Chebyshev harmonic synthesis ($T_2, T_3, T_4, T_5$) with `0–100` unitless harmonic order faders and quick macro buttons (**Even Only**, **Odd Only**, **Balanced**, **Clear**).
  - **2nd (Even):** Warm, lush Single-Ended Triode body & depth.
  - **3rd (Odd):** Punchy, focused Push-Pull / Pentode presence & midrange density.
  - **4th (Even):** Shimmering upper-octave richness.
  - **5th (Odd):** Crisp vintage edge & harmonic sparkle.
- **3-Band LR4 Anti-IMD Engine + Miller "Silk" Harmonic Filter**
  - Toggleable **`Anti-IMD`** sidechain (default ON) splits the harmonic generator into three phase-coherent 24 dB/oct Linkwitz-Riley bands (`<180 Hz`, `180–800 Hz`, `800 Hz–2.8 kHz`) plus a `4.2 kHz` Miller RC low-pass on generated harmonics only — suppressing bass×treble IMD by >120 dB and intra-mid chord×vocal IMD by >28 dB while leaving your original dry audio (`20 Hz–20 kHz`) 100% untouched.
- **7 Calibrated Vacuum-Tube Presets + Photorealistic Glowing Tube Bay**
  - *300B - Single-Ended Triode*, *EL34 - Single-Ended Pentode*, *KT88 - Push-Pull Tetrode*, *12AX7 - Dual-Triode Preamp*, *2A3 - Direct-Heated Triode*, *6L6GC - Push-Pull Beam Tetrode*, and *6SN7GT - Dual-Triode Line Stage* — each paired with a live studio-rendered glowing tube visual and tactile master **POWER** bypass switch.
- **4x Anti-Aliasing Oversampling & Precision DC Blocker**
  - Dual-stage elliptic polyphase IIR halfband oversampler (>120 dB aliasing rejection) and double-precision 10 Hz DC blockers per even order.
- **Optional Tube EQ Voicing & Parseval RMS Auto-Gain**
  - Toggleable transformer warmth low-shelf (`130 Hz`) and Miller-capacitance treble roll-off (`8 kHz`), plus automatic RMS level matching.
- **Live Split-Order FFT Spectrum & Transfer Curve Visualizer**
  - Real-time 2048-point Hann FFT with **`Split`** toggle showing 5 separate color-coded live lines (`1st`, `2nd`, `3rd`, `4th`, `5th`), color-coded **THD %** zone badge, and live transfer curve (`y = f(x)`).

---

## Prebuilt Downloads (macOS, Windows, Linux)

Every push builds native packages automatically via GitHub Actions (`.github/workflows/build.yml`):

- **macOS (Apple Silicon + Intel Universal):** `TubeHarmonics-macOS-Universal.zip` — `TubeHarmonics.component` (AU) + `TubeHarmonics.vst3`
- **Windows (x64):** `TubeHarmonics-Windows-x64.zip` — `TubeHarmonics.vst3` + `TubeHarmonics.exe` (Standalone)
- **Linux (x86_64):** `TubeHarmonics-Linux-x86_64.tar.gz` — `TubeHarmonics.vst3` + `TubeHarmonics.lv2` + `TubeHarmonics` (Standalone)

---

## Installation

### macOS (SoundSource, eqMac Pro, Logic, Ableton, Reaper)
1. Copy `TubeHarmonics.component` to `~/Library/Audio/Plug-Ins/Components/` (and optionally `TubeHarmonics.vst3` to `~/Library/Audio/Plug-Ins/VST3/`).
2. Clear the macOS download quarantine flag and refresh the AU cache:
   ```bash
   xattr -dr com.apple.quarantine ~/Library/Audio/Plug-Ins/Components/TubeHarmonics.component
   killall -9 AudioComponentRegistrar
   ```
3. Restart **SoundSource** or **eqMac Pro** and load **Lokalia Audio → TubeHarmonics**.

### Windows (DAWs, OBS, Carla, Element, Cantabile)
1. Copy the `TubeHarmonics.vst3` folder to:
   ```text
   C:\Program Files\Common Files\VST3\
   ```
2. Rescan plugins in your DAW or host (or run `TubeHarmonics.exe` directly as a standalone app).

### Linux (EasyEffects, Carla, Ardour, Reaper, Bitwig)
1. Extract `TubeHarmonics-Linux-x86_64.tar.gz` and copy the formats you need:
   ```bash
   mkdir -p ~/.lv2 ~/.vst3
   cp -R TubeHarmonics.lv2 ~/.lv2/
   cp -R TubeHarmonics.vst3 ~/.vst3/
   ```
2. Restart **EasyEffects** (loads `LV2` natively for system-wide PipeWire audio!) or your DAW.

---

## Building from Source

```bash
# macOS Universal (AU + VST3 + Standalone + auval check)
./build_macos.sh

# Windows (x64 VST3 + Standalone)
cmake -B build-windows -A x64 -DTUBEHARMONICS_COPY_PLUGIN=OFF
cmake --build build-windows --config Release --parallel
ctest --test-dir build-windows -C Release --output-on-failure

# Linux (x86_64 VST3 + LV2 + Standalone)
cmake -B build-linux -G Ninja -DCMAKE_BUILD_TYPE=Release -DTUBEHARMONICS_COPY_PLUGIN=OFF
cmake --build build-linux -j $(nproc)
ctest --test-dir build-linux --output-on-failure
```

---

## License

Copyright (c) 2026 **Lokalia Audio**.

TubeHarmonics is free and open-source software licensed under the **GNU Affero General Public License v3.0 (AGPLv3)** — see [LICENSE](LICENSE) for full terms.

- You are free to download, use, study, and modify this plugin for personal or studio use.
- If you redistribute or publish modified versions, you must retain the Lokalia Audio copyright notices and release the complete corresponding source code under **AGPLv3** (in line with JUCE 8's open-source license).

