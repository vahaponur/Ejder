# Ejder

**Multiband saturation and distortion, from gentle warmth to total destruction.**

[![Build](../../actions/workflows/build.yml/badge.svg?branch=main)](../../actions/workflows/build.yml)

Ejder splits your sound into up to 6 frequency bands and gives each one its own kind of distortion. You can warm up the bass, add bite to the middle and leave the top clean, and make almost any control move on its own. It comes as **VST3**, **Audio Unit** (macOS) and a **standalone app**, for macOS, Windows and Linux. Free for everyone and open source.

![Ejder with the preset Vocal Lantern: four colored bands, each with its own distortion style](docs/ui_main.png)

## Highlights

- **Up to 6 bands.** Each has its own style, drive, tone, dynamics, feedback, pan and width.
- **25 distortion styles.** Tube, tape, transformer, guitar amp, clipping, folding, digital and broken sounds.
- **See what each band does.** Every band shows its distortion curve and its level while the music plays.
- **Drag to modulate.** Drop an LFO or an envelope follower on a knob or a crossover line and it starts to move.
- **Minimum or linear phase.** Split the bands with almost no latency, or without shifting their phase.
- **Up to 8x oversampling.** Cleaner highs when you need them, less CPU when you do not.
- **18 factory presets,** from a light touch for a mix to complete destruction.

## Screenshots

| Modulation | Heavy distortion |
| --- | --- |
| ![Ejder with the preset Crossfire Sweep and the modulation panel open](docs/ui_modulation.png) | ![Ejder with the preset Scorched Earth: five bands with five different distortion styles](docs/ui_heavy.png) |
| The preset Crossfire Sweep: two LFOs move the crossover lines in time with the song. | The preset Scorched Earth: five bands, five styles. |

## Download

**[Download the latest version](../../releases/latest)**

| System | File | Status |
| --- | --- | --- |
| macOS 11 or newer, Apple Silicon and Intel | `Ejder-<version>-macOS-installer.pkg` | Passes the automatic tests on both kinds of Mac. Not yet tried by hand in a DAW |
| Windows 10 or newer, 64-bit | `Ejder-<version>-Windows-installer.exe` | New. Passes the automatic tests. Not yet tried by hand in a DAW |
| Linux, 64-bit (x86-64, glibc 2.35 or newer) | `Ejder-<version>-Linux-x64.tar.gz` | New. Passes the automatic tests. Not yet tried by hand in a DAW |

The installers put the plugin in the right place. The `.zip` files on the same page are for installing by hand.

## Install

**macOS**

1. Download `Ejder-<version>-macOS-installer.pkg` and double-click it. macOS says that it was not opened. Click **Done** (not **Move to Trash**).
2. Open **System Settings > Privacy & Security**, scroll down and click **Open Anyway** next to the name of the file. Enter your Mac password.
3. In the installer, click **Continue** and **Install**.

**Windows**

1. Download `Ejder-<version>-Windows-installer.exe` and double-click it.
2. If you see "Windows protected your PC", click **More info** and **Run anyway**. Then allow the installer to make changes.
3. Click **Install**, then **Finish**.

**Linux**

1. Unpack `Ejder-<version>-Linux-x64.tar.gz` and copy the whole `Ejder.vst3` folder to `~/.vst3/`.
2. The `Ejder` file is the standalone app and runs from any folder.

Then open your music program and look for **Ejder** by **Asynced Labs**. If it is not in the list yet, rescan plugins in the settings of your music program.

> **Why does my system warn me?** The files are not signed with a paid Apple or Microsoft certificate. The warning appears once, when you open the installer. Nothing has to be typed into Terminal.

<details>
<summary><b>Install by hand, without the installer</b></summary>

**macOS:** unpack `Ejder-<version>-macOS-universal.zip`. In Finder, **Go > Go to Folder** opens a folder by its path.

1. Copy `Ejder.vst3` to `~/Library/Audio/Plug-Ins/VST3/`. For Logic Pro and GarageBand, copy `Ejder.component` to `~/Library/Audio/Plug-Ins/Components/`. `Ejder.app` is the standalone app. It works on the live sound from your audio input, so macOS asks for permission to use the microphone. You do not need it if you use a music program.
2. macOS blocks files that were downloaded and copied by hand. Run the line for each file you copied in Terminal:

   ```bash
   xattr -dr com.apple.quarantine ~/Library/Audio/Plug-Ins/VST3/Ejder.vst3
   ```

   ```bash
   xattr -dr com.apple.quarantine ~/Library/Audio/Plug-Ins/Components/Ejder.component
   ```

   ```bash
   xattr -dr com.apple.quarantine /Applications/Ejder.app
   ```

**Windows:** unpack `Ejder-<version>-Windows-x64.zip` and copy the whole `Ejder.vst3` folder to `C:\Program Files\Common Files\VST3\`. `Ejder.exe` is the standalone app and runs from any folder.

</details>

## Where the downloads come from

Every download is compiled from the code in this repository by [GitHub Actions](../../actions/workflows/build.yml), not on someone's private computer.

- **The recipe is public.** [`build.yml`](.github/workflows/build.yml) lists every step, and [`package.sh`](scripts/package.sh) creates the archives.
- **Each archive explains itself.** `BUILD-INFO.txt` links to the source commit and the run that built it.
- **Checksums are included.** Each release lists them in `SHA256SUMS.txt`.

To confirm that a file was built here and has not been changed since, use the [GitHub CLI](https://cli.github.com):

```bash
gh attestation verify <downloaded-file> --repo vahaponur/Ejder
```

## Quick start

1. Load Ejder on a track, play some music and pick a preset from the menu at the top.
2. **Double-click** inside a band on the display to split it in two.
3. Click the **style name** in a band to choose another kind of distortion.
4. Turn up **DRIVE**. Use **MIX** to blend in the clean sound.
5. Open **MODULATION** at the bottom and drag the title of an LFO onto any knob.

## Using it

### On the display

| Action | Result |
| --- | --- |
| Double-click inside a band | Split it there |
| Drag a crossover line | Change its frequency. Hold Shift for fine control |
| Double-click a crossover line | Remove it |
| Right-click a crossover line | Menu: remove, type a frequency, modulation |
| Click the style name on a band | Choose a style |
| S, M and the power button on a band | Solo, mute and bypass |
| Drag the horizontal handle | Level of the band |

### Knobs

| Action | Result |
| --- | --- |
| Drag up or down, or mouse wheel | Change the value |
| Shift + drag | Fine control |
| Double-click | Reset |
| Click the number | Type a value |
| Right-click | Add, edit or remove modulation |
| Alt + drag on a modulated knob | Depth of its latest modulation |

### Styles

| Group | Styles |
| --- | --- |
| Tube | Soft Triode, Warm Pentode, Hot Stack |
| Tape | Smooth, Hot, Worn |
| Iron | Console, Transformer, Op-Amp |
| Amp | Clean, Crunch, Lead |
| Clip | Soft Clip, Hard Clip, Diode, Fuzz |
| Fold | Foldback, Sine Fold, Rectify |
| Digital | Bit Crush, Decimate |
| Enhance | Exciter, Warmth |
| Broken | Sputter, Shred |

### Controls of a band

- **DRIVE, MIX and LEVEL:** how much distortion, how much of it you hear, and how loud the band is.
- **FDBK and FREQ:** feedback and the frequency it rings at.
- **BASS, MID, TREB and PRES:** tone.
- **DYNAMICS:** turn left for a gate, right for a compressor.
- **PAN and WIDTH:** position and stereo width.

### Modulation

- **SOURCES:** 4 LFOs and 2 envelope followers with a live view. An LFO can be a sine, triangle, saw up or down, square, random steps (S&H) or slow drift, and run freely or in time with your song.
- **To connect one,** drag its title onto a knob or a crossover line.
- **MATRIX:** a list of up to 16 connections with source, target and depth. There are 81 possible targets.

### Quality and latency

Your DAW is told about the latency automatically.

| Quality | Minimum Phase | Linear Phase at 44.1 and 48 kHz |
| --- | --- | --- |
| Eco (1x) | None | 2048 samples |
| Normal (2x) | 71 samples, about 1.5 ms | 2119 samples |
| High (4x) | 77 samples | 2125 samples |
| Ultra (8x) | 79 samples | 2127 samples |

At 88.2 and 96 kHz, the linear-phase split adds 4096 samples instead of 2048. The crossovers can be set to 6, 12, 24 or 48 dB per octave.

### Presets

The menu at the top holds 18 factory presets and your own. You can also undo and redo, and compare two settings with A/B.


### Where your presets are saved

| System | Folder |
| --- | --- |
| macOS | `~/Library/Audio/Presets/Asynced Labs/Ejder/` |
| Windows | `%APPDATA%\Asynced Labs\Ejder\Presets` |
| Linux | `~/.config/Asynced Labs/Ejder/Presets` |

If you saved presets with version 1.0.0, they are copied to this folder the first time a newer version starts. The old folder is left as it is.

## Good to know

- **With DRIVE and FDBK at 0 %, a band is completely clean,** bit for bit. As soon as you turn up DRIVE, the style also adds its own tone, such as a speaker cabinet or a tape head.
- **Some styles react to loudness:** Soft Clip, Hard Clip, Op-Amp, Foldback and Shred do little in the first half of DRIVE when the music is quiet. Turn up INPUT or DRIVE.
- **Feedback** rings for a long time at 100 % but does not start to howl on its own. The exception is Bit Crush, which may hold on to a tone.
- **Changing the number of bands, slope, phase mode or quality** makes a short fade of about 13 ms, without a click.
- **Eco (1x)** can sound harsh on bright music because of aliasing. Use High or Ultra for clean highs.

### CPU

Measured on an Apple M4 at 48 kHz with a buffer of 512 samples:

| Setting | CPU |
| --- | --- |
| 3 bands, Normal | About 0.7 % |
| 6 bands, High | About 2.9 % |
| 6 bands, Ultra, with feedback | About 6 % |


### What has been tested

- **Automatically, on every change:** macOS on Apple Silicon and Intel, Windows and Linux. Each run includes the sound engine tests, the plugin tests and pluginval at its strictest level. On macOS, Apple's `auval` checks the Audio Unit too.
- **Not yet by hand or by ear in a real DAW.** The styles were tuned by measuring harmonics, frequency response and level. Trust your own ears.
- **Windows and Linux are newer.** They use a replacement for a math library that only exists on Macs. The results are the same to within rounding, with a little more CPU. The figures on this page were measured on a Mac.


### What is missing

There is no AAX (Pro Tools), VST2, CLAP or LV2 version, no version for Windows or Linux on ARM, and no installer.

## Build from source

You need Git, CMake 3.22 or newer and a C++20 version of Clang. JUCE 8.0.15 is downloaded for you if it is not in `third_party/JUCE`.

**macOS** (Xcode Command Line Tools, CMake and Ninja):

```bash
./scripts/build.sh --test
```

```bash
./scripts/install.sh
```

The first command builds everything and runs the tests. The second copies the plugins into your own plugin folders.

**Windows** (Visual Studio 2022 with the "C++ Clang tools" component):

```bash
cmake -B build -A x64 -T ClangCL
```

```bash
cmake --build build --config Release --parallel 4
```

**Linux** (Clang and the packages listed in [`build.yml`](.github/workflows/build.yml)):

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
```

```bash
cmake --build build --parallel 4
```

Everything you built is in `build/Ejder_artefacts/Release`. To use another copy of JUCE, add `-DEJDER_JUCE_DIR=/path/to/JUCE`.

## Development

| Folder | What is inside |
| --- | --- |
| `core/` | The sound engine and its tests, without JUCE |
| `plugin/` | The JUCE plugin, its interface and the factory presets |
| `tools/` | Command-line tools: `snapshot` draws the interface to a PNG, `processor_check` tests the plugin |
| `docs/` | [ARCHITECTURE.md](docs/ARCHITECTURE.md), the design and specification |
| `scripts/` | Build, install, validate, package and screenshot scripts |

`./scripts/validate.sh` runs pluginval and `auval` on a Mac. It looks for pluginval in `third_party/pluginval`, in `/Applications` or at the path in `PLUGINVAL`.

There are 43 tests for the sound engine and 27 for the plugin, and the engine is also checked with sanitizers. Measured results: bit-exact in the neutral setting, exact latency, level compensation within 0.16 dB for the analog styles, and at least 10 dB less aliasing with each quality step.

## Contributing

Found a problem or have an idea? Open an [issue](../../issues) and mention your system, your DAW and the plugin version. Pull requests are welcome, and GitHub builds and tests each one.

## More free plugins

- [Cyberpsychosis](https://github.com/vahaponur/Cyberpsychosis): a loud synthesizer for industrial, cyberpunk and horror sounds
- [Menekşe](https://github.com/vahaponur/Menekse): an acid bassline synthesizer in the style of the TB-303
- [Terazi](https://github.com/vahaponur/Terazi): a 24-band equalizer

## License

Copyright (C) 2026-2027 Asynced Labs

Ejder is free software under the [GNU Affero General Public License v3.0](LICENSE) (version 3 only). You may use, change and share it under those terms. It comes without any warranty.

It is made with [JUCE](https://juce.com), used here under the AGPLv3. The VST3 SDK that comes with JUCE is under the MIT license.
