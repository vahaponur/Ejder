# Ejder — architecture and specification

Ejder ("the dragon") is a multiband distortion / saturation plugin (VST3 + AU + Standalone; macOS, Windows, Linux) by
Vahap Labs: up to six frequency bands, each with its own distortion style (25 of them, from
gentle tube and tape colour to wavefolding and bit crushing), drive, feedback, dynamics, tone,
level, pan and width; minimum-phase or linear-phase crossovers; oversampling up to 8x; and a
modulation system (4 LFOs, 2 envelope followers, 16 routing slots) that can move almost every
control.

It is an original product with its own name, look and code. Do not copy the visual design, texts,
style names or presets of any existing commercial plugin.

---------------------------------------------------------------------------------------------------

## 1. Repository layout

```
Ejder/
  CMakeLists.txt            everything is globbed: adding files never needs a CMake edit
  docs/ARCHITECTURE.md      this file
  core/                     pure C++20 DSP library (namespace ejder), NO JUCE
    include/ejder/*.h       public headers
    portable/               the vDSP / vForce functions the core uses, in plain C++, for systems without Accelerate
    src/*.cpp               shared basics, always built (FFT.cpp)
    src/<module>/*.cpp      one folder per module
    stub/EngineStub.cpp     pass-through engine, used with -DEJDER_STUB_ENGINE=ON
    tests/tfw.h             tiny test framework (TEST_CASE / CHECK / CHECK_NEAR / CHECK_MSG / TFW_MAIN)
    tests/cpu_time.h        the clock for tests that judge cost (independent of machine load)
    tests/test_*.cpp        tests of the shared basics
    tests/<module>/test_*.cpp   -> executable + ctest entry (name = file name, must be unique)
    tests/<module>/bench_*.cpp  -> executable only (benchmarks, measurement tools)
  plugin/Source/            JUCE processor + editor (links ejder_core)
  plugin/Assets/            every file here is embedded (namespace EjderAssets, "EjderAssets.h")
  tools/*.cpp               JUCE-based command line tools, each becomes ejder_<name>
  third_party/              optional local copies of JUCE 8.0.15 and pluginval.app, not under version control
```

Core modules (sub-folders of `core/src` and `core/tests`):

| Module | Public headers | Responsibility |
|---|---|---|
| *(root)* | `FFT.h`, `Basics.h`, `Params.h`, `Engine.h` | vDSP FFT wrapper, small helpers (cookbook biquad, smoothers, delay line), the data model, the engine interface |
| `crossover` | `Crossover.h` | band splitting: minimum-phase (IIR) and linear-phase (FIR) |
| `oversampling` | `Oversampler.h` | 2x / 4x / 8x linear-phase polyphase resampling with integer latency |
| `styles` | `Styles.h` | the 25 distortion styles, drive mapping, level compensation, static transfer curves |
| `band` | `BandDynamics.h`, `ToneStack.h`, `FeedbackPath.h` | per-band dynamics, tone controls, resonant feedback path |
| `modulation` | `Modulation.h` | LFOs, envelope followers, the routing matrix |
| `analyzer` | `Analyzer.h` | lock-free audio FIFO + spectrum processing for the display |
| `engine` | (implements `Engine.h`) | everything wired together |

### Building

Always use an out-of-tree build directory of your own (never share one with somebody else):

```bash
# core only (seconds). Restrict to the modules you need so other people's work in progress
# cannot break your build:
cmake -S . -B <your-build-dir> -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DEJDER_BUILD_PLUGIN=OFF -DEJDER_CORE_MODULES="styles"
cmake --build <your-build-dir> && ctest --test-dir <your-build-dir> --output-on-failure

# sanitizers (core + tests):  -DEJDER_SANITIZE=address,undefined   or   -DEJDER_SANITIZE=thread
# whole plugin (about 40 s from scratch):  -DEJDER_BUILD_PLUGIN=ON   [-DEJDER_STUB_ENGINE=ON]
#   artefacts: <build>/Ejder_artefacts/Release/{VST3,AU,Standalone}
```

### Looking at the UI without a window

`tools/snapshot.cpp` (`<build>/ejder_snapshot`) creates the processor and editor headlessly, runs
audio through it in real time, replays scripted mouse/keyboard/parameter actions and writes PNGs.
Read the comment at the top of the file for all options.

### Validation

```bash
third_party/pluginval/pluginval.app/Contents/MacOS/pluginval --strictness-level 10 \
    --validate-in-process --timeout-ms 300000 --validate <build>/Ejder_artefacts/Release/VST3/Ejder.vst3
```

---------------------------------------------------------------------------------------------------

## 2. Conventions

* C++20, namespace `ejder` in the core. No JUCE in the core. Warnings are on; keep the code
  warning-free.
* **Real-time rules** for everything reachable from `Engine::setParams/setTransport/process` and
  from the analyzer's audio-side push: no allocation, no locks, no system calls, no exceptions, no
  unbounded loops. Allocate in `prepare()`. Mark audio-path functions `noexcept`.
* Audio I/O is `float`. Recursive filters keep `double` state. Block-based maths may be `float`
  and should use Accelerate (vDSP / vForce) where it pays off: at 8x oversampling with six stereo
  bands the nonlinear stages run 4.6 million samples per second.
* Never produce NaN/Inf or unbounded output: sanitise parameters (clamp to the ranges of
  `Params.h`); every style and the feedback path must be bounded-input/bounded-output; if a
  non-finite value ever reaches a state variable, flush it.
* Results must not depend on how the host chops the stream into blocks: any sequence of block
  sizes (1 .. 8192, irregular) must give the same output as one big block, to within -100 dB.
  Drive control-rate updates from an absolute sample counter, not from block boundaries.
* Every module ships tests under `core/tests/<module>/`. Tests are the proof: numbers that this
  document asks for must be measured in a test or a `bench_*` tool and reported.
* Do not edit files owned by another module. If you need something from another module that is
  missing, write it locally (or note the gap in your report), do not change their headers.
* Comments explain *why* (the maths, the trade-off), not what the next line does.

---------------------------------------------------------------------------------------------------

## 3. Data model

`core/include/ejder/Params.h` is the contract: `BandParams`, `GlobalParams`, `ModParams`,
`EngineParams`, the style table, the modulation target numbering and ranges. Read it first.

---------------------------------------------------------------------------------------------------

## 4. DSP design

### 4.1 Signal flow

```
in --+--> crossover (base rate) --> band 1..N inputs
     |                                  |
     |        for every band:           v
     |          dry tap  = band input, delayed by the oversampling latency
     |          wet path = input gain -> dynamics -> [ up-sample -> drive -> (+feedback)
     |                       -> style -> DC block -> level compensation -> down-sample -> safety stage ] -> tone
     |          band out = level * width/pan ( mix * wet + (1 - mix) * (input gain * dry tap) )
     |                                  |
     |        wet sum  = sum of band outs (mute / solo applied)
     |        dry sum  = sum of dry taps  (= the input through the crossover, WITHOUT input gain)
     v
   out = output gain * ( global mix * wet sum + (1 - global mix) * dry sum )
   bypass: out = in delayed by the total latency (cross-faded)
```

Rules that follow from this picture:

* **Transparency**: a band with drive 0, feedback 0, dynamics 0, flat tone, level 0, pan 0,
  width 1 is exactly its dry tap; the nonlinear section (including the resamplers) is switched
  out of the path, with a short cross-fade, whenever drive and feedback are both 0. With one
  band and neutral settings the plugin output equals its input delayed by the latency to within
  -120 dB. Exception: while a band's drive or feedback is the target of a modulation slot the
  section stays in the path at drive 0 as well (an LFO that takes the drive to 0 would otherwise
  switch it out and in once per cycle); such a band is clean at drive 0, not bit-transparent.
* **Coherent mixing**: every dry tap is delayed by exactly the latency of the wet path, so band
  mix and global mix never comb-filter. The global dry signal is the *sum of the dry taps*, not
  the raw input, so it is phase-coherent with the wet sum in both crossover modes.
* **Bypassed band** (`enabled == false`): band out = dry tap, nothing else applied.
  **Mute**: band out = 0. **Solo**: if any band is soloed, all others are muted.
* **Latency** = crossover latency + oversampling latency. It depends only on crossover mode,
  quality and sample rate (`Engine::latencyFor`), never on band settings: bands that are clean
  are delayed, not shortened.

### 4.2 Crossover (module `crossover`)

1 to 6 bands, slopes 6 / 12 / 24 / 48 dB/oct, frequencies 30 Hz .. 18 kHz, neighbours kept at
least `kMinCrossoverRatio` apart (the crossover sanitises its input; it never trusts ordering).
Works at the base sample rate. Frequencies move click-free (they are modulation targets).

* **Minimum phase**: 6 dB/oct = first-order low/high pair (sums to unity exactly); 12 / 24 / 48 =
  Linkwitz-Riley of order 2 / 4 / 8 (two cascaded Butterworth filters of half the order; for
  order 2 the high band is polarity-inverted so the pair sums to an all-pass). Multi-way splits
  need all-pass compensation so that *all* bands stay phase-aligned: split sequentially from the
  bottom, and pass every lower band through all-pass filters equal to (low + high) of each
  crossover above it. Then `sum of bands = cascade of the crossover all-passes applied to the
  input`: flat magnitude, to within +/-0.01 dB, for any number of bands and any slope.
* **Linear phase**: FIR low-passes with the same magnitude responses, zero phase; band k =
  `LP_k(x) - LP_(k-1)(x)` with `LP_0 = 0` and `LP_N` = a pure delay. The bands then sum to the
  delayed input *exactly* (to within -120 dB) by construction. FFT-partitioned convolution with
  shared input spectra keeps it cheap. Redesign on frequency changes must be click-free and must
  not burst CPU on the audio thread (design off-thread or spread out; rate-limit under
  modulation). Fixed latency per sample rate.

### 4.3 Oversampling (module `oversampling`)

2x / 4x / 8x with cascaded half-band polyphase FIR stages (steep first stage, relaxed later
stages), linear phase, **integer latency at the base rate** (pad at the high rate if needed) so
dry taps can be aligned exactly. Targets at 44.1 kHz: pass-band flat within +/-0.05 dB to 20 kHz
for a full up+down round trip, stop-band (images and alias products) at least 90 dB down;
round-trip of a band-limited signal equals the delayed input to within those tolerances.
1x is a no-op with zero latency.

### 4.4 Styles (module `styles`)

Each style is a nonlinearity with whatever pre/post filtering and internal state its character
needs (bias and DC blocking for asymmetric curves, pre/de-emphasis for tape, inter-stage
filtering for amps, a hold register for the decimator ...). Requirements for all of them:

* `drive` 0..1 maps to an internal gain range chosen per style so the whole knob travel is
  musically useful: subtle colour in the first third, clearly distorted by two thirds.
  **The drive law** makes that measurable and the same for all 25 styles. THD of a 1 kHz sine
  through the engine (one band, 48 kHz, 4x; Transformer and Warmth at 80 Hz, Exciter at 5 kHz,
  where they work; THD+N for Bit Crush and Decimate):

  | drive | 0 | 0.02 | 0.10 | 0.33 | 0.66 | 1.00 |
  |---|---|---|---|---|---|---|
  | at -12 dBFS | exactly clean | < 1 % | 0.1 .. 3 % | 1 .. 10 % | 8 .. 35 % | >= 20 % and at least 1.25 times the value at 0.66 |

  and never falling from one of these settings to the next at -18, -12 and -6 dBFS
  (`test_styles_voicing_law`). Worn Tape ends at 19 %: its de-emphasis and worn top end take the
  harmonics away again. A wavefolder's THD cannot rise for ever - the fundamental passes through
  zero as the wave folds over - so between those settings Foldback, Sine Fold and Shred are
  monotonic only up to their first such null (for a -12 dBFS tone at drive 0.8, 1.0 and 0.9;
  for a -6 dBFS tone at about 0.65, 0.75 and 0.7).
  Each style is voiced with `DriveGain { dB at 0, dB at 1, bend }` plus what its nature needs:
  * **Onset.** Over the first eighth of the travel the signal is turned down by up to 30 dB in
    front of the style and up again behind it (`onsetOf`, applied by `StyleProcessor`; the
    styles with nothing level-dependent - Rectify, Bit Crush, Decimate - blend their effect in
    instead). The distortion therefore falls away towards drive 0 (below 0.15 % at drive 0.002
    for every style) and leaving 0 is not a jump in harmonics. Fixed voicing filters (an amp's
    cabinet, a tape's head) are not faded: they are there from the first step of the knob.
  * **Threshold styles** (Soft Clip, Hard Clip, Op-Amp, Foldback, Shred's clipper) start with
    7 .. 10 dB of gain and, except Soft Clip, a knee that is wide at the bottom of the knob and
    narrows to the style's hard corner by 50 .. 60 % (`KneeLaw`): a -12 dBFS tone meets the knee
    below a tenth of the travel and the ceiling at 30 .. 40 %; a tone at -18 dBFS meets the knee
    at about half way. Foldback's reflection is blended in from a clipper with the fourth power
    of the drive.
  * **Fuzz** is starved with the cube of the drive (symmetric and properly biased at the bottom,
    one-sided pulses at the top), so its distortion rises all the way (93 % at the top).
  * **Bit Crush** runs from 10 bits to 3.25 (8 bits at a tenth of the travel, 4 at two thirds; at
    3.25 bits a -18 dBFS tone is still above the first step). **Decimate** runs from 28 kHz to
    250 Hz, slowly at first (19 kHz at a third, 5.6 kHz at two thirds); its high-pass is at 14 Hz.
* **Low end.** No style thins the bass by its DC blocking (30 Hz within 0.5 dB of 1 kHz at low
  drive). The amp styles keep the lows out of the distortion with one shelf in front whose exact
  inverse follows the power amp; their couplings only block DC (10 Hz) and the cabinet is a
  20 Hz high-pass with a small resonance. Small-signal response against 1 kHz: within 6 dB down
  to 40 Hz and within 12 dB at 20 Hz for all three.
* Unity small-signal gain at low drive, and **level compensation** so that turning the drive up
  changes the tone and density, not the loudness: output loudness (pink noise at -18 dBFS RMS)
  stays within +/-1.5 dB of the input across the drive range for the "analog" styles
  (Tube/Tape/Iron/Amp/Clip/Enhance) and within +/-3 dB for the others. Calibrate numerically.
* Bounded: for any finite input the output is finite and its peak stays below +12 dBFS
  for inputs up to +24 dBFS. No DC at the output for symmetric input (asymmetric styles block DC).
  The style's own limiter works at the oversampled rate, and the down-sampler's filter can
  overshoot what it limited; a **safety stage** behind the down-sampler (identity below
  +9.5 dBFS, ceiling +11.9 dBFS) makes the bound hold at the base rate.
* Each style has a recognisable harmonic signature (document odd/even balance and how it changes
  with drive) and they are audibly different from one another.
* Block-based processing, cheap enough for the CPU targets in 4.8; a static memoryless
  `transfer (style, drive, x)` approximation is exported for the UI's curve display.
* Style changes are click-free (the engine may cross-fade two instances).

### 4.5 Band processing (module `band`)

* **Dynamics**: one bipolar control. Positive: compression in front of the distortion (lower
  threshold and higher ratio as the amount increases, soft knee, program-dependent timing that is
  slower for low bands, partial automatic make-up) — evens out how hard the style is hit.
  Negative: downward expansion / gating (cleans up noise and tails between notes at high drive).
  0 is exactly neutral. Stereo-linked. Publishes the applied gain for metering.
* **Tone**: four gentle filters (bass shelf, mid bell, treble bell, presence shelf, +/-12 dB)
  whose frequencies adapt to the band's frequency range, so every control does something useful
  in every band. Flat is exactly neutral.
* **Feedback**: a short tuned delay around the style (inside the oversampled section). `feedback`
  sets the amount, `feedbackFreqHz` the resonance (delay = 1/f). The fed-back signal passes a
  soft limiter and a gentle low-pass, so the loop is unconditionally stable and the output
  bounded for any style.
  * **Loop gain.** The style adds the fed-back signal behind its drive gain, and what is fed back
    is its level-compensated output. The engine therefore multiplies the fed-back signal by
    1 / compensation (so the amount means the same at every drive setting) and by
    1 / (the largest small-signal gain of the style's core between 20 Hz and 20 kHz) where that
    exceeds 1 (the amplifiers' mid push and presence, Hot Tape's head bump). `LoopTuning`
    measures that gain once per process from the impulse response at the feedback input. At
    100 % the small-signal loop gain is 0.98 where the style is loudest and lower elsewhere: a
    long ring that dies away, never an oscillation out of nothing. (A quantiser in a loop holds
    a level it has been given: Bit Crush at high drive keeps a tone at about -18 dBFS.)
  * **Tuning.** The style's own filters turn the phase of the loop; `LoopTuning` measures that
    phase (two drive settings, ten frequencies, with and without oversampling) and the path is
    retuned so that path and style together resonate on the dial: within 20 cents from 60 Hz to
    4 kHz. The correction follows up to 1.2 radians, which covers the amplifiers up to about
    2 kHz (0 .. 2 cents at 60, 250 and 1000 Hz); above that their resonance falls flat (450 cents
    at 4 kHz). Decimate (its delay is its hold time) is not tuned.
* Level, pan (constant-power balance), width (mid/side scaling); all ignored sensibly in mono.

### 4.6 Modulation (module `modulation`)

* 4 LFOs: sine, triangle, saw up/down, square, sample-and-hold, smooth random ("Drift"); free
  0.01 .. 40 Hz or tempo-synced (`kSyncDivisions`), phase offset. While the host plays, synced
  LFOs are locked to the song position (same phase at the same bar every pass); when it stops
  they free-run.
* 2 envelope followers (input, side-chain or any band; attack, release, sensitivity), output
  0 .. 1 over a useful dB window.
* 16 slots: source -> target (`ejder::target`), depth -1 .. +1 in units of the target's full
  normalised range (logarithmic for frequencies). Several slots may hit one target (they add).
  `modulated = clamp (normalised (base) + sum (depth * source), 0, 1)`.
* Evaluated at control rate (every 32 base-rate samples, from an absolute sample counter) and
  smoothed, so modulation is free of zipper noise; published for the UI. A parameter that is a
  modulation target is not smoothed like a knob (5 ms, which took 4 dB off a 40 Hz LFO) but by a
  **modulation follower**: a slew limit of 6 ms for the full range followed by a 1.5 ms pole.
  Feedback amount and dynamics amount keep the 20 ms ramps of their modules.

### 4.7 Engine (module `engine`)

Wires everything according to 4.1; smooths every parameter; handles band count changes, style
changes, quality and crossover-mode changes without clicks (short fades); bypass; meters
(`Engine::BandMeters`, including "heat", a 0..1 measure of how hard a band's nonlinearity is
working); stability under abuse (random parameter jumps every block, non-finite input, sample
rates 22.05 .. 384 kHz, 1 or 2 channels, blocks of 1 .. 8192 samples).

### 4.8 CPU targets (Apple M4, 48 kHz, stereo, 512-sample blocks, one core)

* 3 bands, Normal (2x), typical analog styles: < 3 %
* 6 bands, High (4x): < 12 %
* 6 bands, Ultra (8x), with feedback on every band: < 30 %
* Idle (all bands clean): < 0.5 %

---------------------------------------------------------------------------------------------------

## 5. Plugin layer (`plugin/Source`)

* `PluginProcessor`: `juce::AudioProcessorValueTreeState` with the parameters below; each block it
  reads the atomics into an `ejder::EngineParams`, forwards the host transport, and calls the
  engine. Mono and stereo main bus, plus an optional side-chain input bus.
* Latency: `setLatencySamples (Engine::latencyFor (...))` whenever crossover mode, quality or
  sample rate change — from the message thread (never from the audio thread).
* The host bypass parameter is `bypass`; `processBlockBypassed` must keep the latency.
* Band structure edits are processor-level operations wrapped in one undo transaction:
  *split band at frequency f* (insert a crossover; the new upper band copies the settings of the
  band that was split; bands above shift up; modulation slots are re-indexed) and *remove
  crossover k* (merge: keep the lower band's settings; bands above shift down).
* Analyzer taps (input and output) and input/output peak meters.
* State: the APVTS tree plus a `ui` child (editor size, selected band, analyzer options, which
  panels are open, A/B slots, preset name). Forward compatible.
* Presets: factory presets embedded from `plugin/Assets/*.ejderpreset`; user presets as files in
  `~/Library/Audio/Presets/Vahap Labs/Ejder/`. Undo/redo through `juce::UndoManager`.

### Parameters

Per band, ID `band<1..6>_<suffix>` (`ParamIDs::forBand`):

| Suffix | Kind | Range | Default |
|---|---|---|---|
| `style` | choice | the 25 names of `ejder::kStyleInfo` | Warm Pentode |
| `drive` | float | 0 .. 100 % | 0 |
| `mix` | float | 0 .. 100 % | 100 |
| `level` | float | -24 .. +24 dB | 0 |
| `pan` | float | -100 .. +100 | 0 |
| `width` | float | 0 .. 200 % | 100 |
| `fb` | float | 0 .. 100 % | 0 |
| `fb_freq` | float | 20 .. 20000 Hz, logarithmic | 250 |
| `dyn` | float | -100 .. +100 | 0 |
| `tone_bass`, `tone_mid`, `tone_treble`, `tone_presence` | float | -12 .. +12 dB | 0 |
| `enabled` | bool | | on |
| `mute`, `solo` | bool | | off |

Global:

| ID | Kind | Range | Default |
|---|---|---|---|
| `num_bands` | int | 1 .. 6 | 1 |
| `xover<1..5>_freq` | float | 30 .. 18000 Hz, logarithmic | 120, 500, 2000, 6000, 12000 |
| `xover_slope` | choice | 6, 12, 24, 48 dB/oct | 24 |
| `xover_mode` | choice | Minimum Phase, Linear Phase | Minimum Phase |
| `quality` | choice | Eco (1x), Normal (2x), High (4x), Ultra (8x) | Normal |
| `in_gain`, `out_gain` | float | -24 .. +24 dB | 0 |
| `mix` | float | 0 .. 100 % | 100 |
| `bypass` | bool | | off |

Modulation:

| ID | Kind | Range | Default |
|---|---|---|---|
| `lfo<1..4>_shape` | choice | `kLfoShapeNames` | Sine |
| `lfo<1..4>_sync` | bool | | off |
| `lfo<1..4>_rate` | float | 0.01 .. 40 Hz, logarithmic | 1 |
| `lfo<1..4>_div` | choice | `kSyncDivisions` names | 1/4 |
| `lfo<1..4>_phase` | float | 0 .. 360 degrees | 0 |
| `env<1..2>_source` | choice | `kEnvSourceNames` | Input |
| `env<1..2>_attack` | float | 0.1 .. 500 ms, logarithmic | 10 |
| `env<1..2>_release` | float | 5 .. 5000 ms, logarithmic | 200 |
| `env<1..2>_sens` | float | -24 .. +24 dB | 0 |
| `mod<1..16>_src` | choice | `kModSourceNames` | None |
| `mod<1..16>_dst` | choice | 81 targets (`ejder::target`), readable names | None |
| `mod<1..16>_depth` | float | -100 .. +100 % | 0 |

Parameter IDs are permanent. New parameters may only be appended.

---------------------------------------------------------------------------------------------------

## 6. User interface

### Identity

Original look: "ember and iron". Warm near-black background (#110E0D to #0C0A09), surfaces
#1A1614 / #221C19, hairlines #33291F, text #F2EAE2 / #A3948A / #5E524A. Brand accent is fire:
#FF7A2F with a heat ramp from deep red #E0372B through orange to amber #FFB23E used for anything
that shows *drive* or *heat* (drive arcs, the glow of a band that is saturating). Bands have
identity colours running warm to cool from low to high: #FF5A3C, #FF9F1C, #F2D03B, #58C4A7,
#4CA8F0, #A77BF3. Modulation sources have their own small set of tints, distinct from the band
colours. Typeface: "Avenir Next" (falls back to the default sans). Everything is vector-drawn
with `juce::Graphics`; no bitmap assets. Crisp at any scale, resizable (default 1180 x 740,
minimum 960 x 620), 60 fps while audio is moving, idle when nothing changes.

### Layout

* **Header** (44 px): logo "EJDER"; preset bar (previous / name with menu / next / save); undo,
  redo; A/B compare with copy; crossover slope and mode; quality; a live latency read-out; global
  bypass.
* **Display**: log frequency axis 20 Hz .. 20 kHz; spectrum before (dim) and after (bright, tinted
  by band); band regions separated by draggable crossover lines with frequency flags; each region
  is tinted in its band colour and glows from the bottom according to the band's heat meter; a
  chip at the top of each region shows the band number and style name (click = style menu) with
  small solo / mute / bypass buttons; a horizontal handle per band shows and sets its level.
  Double-click inside a band = split it there; double-click or right-click a crossover = remove
  it. Clicking a region selects that band.
* **Band strips** (below the display): one card per active band, in the band's colour and in the
  same left-to-right order: style selector (name + category, opens a menu grouped by category
  with the one-line descriptions as tooltips), a large DRIVE knob with a heat arc, MIX and LEVEL,
  FEEDBACK with its frequency, DYNAMICS (bipolar, centre = off, labelled Gate on the left and
  Compress on the right), TONE (bass / mid / treble / presence), PAN and WIDTH, solo / mute /
  bypass, a small live transfer-curve display with an input-level dot, and gain-reduction and
  level meters. Cards share the available width; the layout must still work with six of them at
  the minimum window size (secondary controls may collapse into a compact row).
* **Master column** (right): input and output meters with peak hold, INPUT, OUTPUT and MIX.
* **Modulation dock** (bottom, collapsible): six source tiles (LFO 1-4, ENV 1-2), each with a live
  scope, its controls, and a drag handle. Drag a handle onto any modulatable control (knob,
  crossover line) to create a routing with a sensible default depth; modulated controls show the
  modulation range as an arc in the source's tint plus a live dot at the current modulated
  value; hovering a source highlights everything it drives. A matrix view lists all 16 slots
  (source, target, depth, remove). Right-click a control: add / edit / remove modulation.

### Interaction

* Knobs: drag vertically, Shift = fine, double-click = default, click the value to type it,
  mouse wheel steps. Alt-drag on a modulated knob edits the depth of the most recent routing.
* Crossover lines: drag horizontally (neighbours block each other), Shift = fine.
* Every control has a tooltip. Colours and behaviour stay consistent between display and strips.
