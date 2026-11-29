# Pulsar VCO (wavetable) — Workshop System Computer card

Pulsar synthesis (Curtis Roads, *Microsound*, pp. 137–157), in the spirit of the Disting mk4 Pulsar algorithm.
A **pulsaret** read from a wavetable is restarted once per fundamental period and followed by silence.
The pulsaret rate (**formant**) sets timbre without changing pitch.

## Repository layout

```
main.cpp
CMakeLists.txt
README.md
tools/wav2table.py          WAV -> C header converter (runs automatically at build time)
wavetables/                 <-- put your .wav files here
.github/workflows/build.yml
```

## Wavetables

Drop `.wav` files into `wavetables/`, commit, push. The build converts them and bakes them into the firmware (flash).

- Format: **64 frames × 256 samples = 16384 samples**, mono. 8/16/24/32-bit PCM and 32/64-bit float, incl. "extensible" headers.
- Stereo is mixed to mono. A file with a different number of frames is resampled to 64 (a one-frame file is repeated).
  A length that isn't a multiple of 256 drops the tail (warning in the build log).
- Per frame DC offset is removed; each table is peak-normalised (all frames share one gain, so loudness differences between frames survive).
- Files are ordered **by file name**: first file = table 1, second = table 2 … (prefix names `01_`, `02_` to control order).
- **Table 0 is always the built-in sine → triangle → saw morph**, so the card works with zero WAVs.
- Budget: **40 tables (1.25 MB)**. More than that fails the build with an error (the rest of the flash is kept for code and system data).
  Change with `--max-tables` / `--max-bytes` in `CMakeLists.txt` at your own risk.

## Panel

```
 ┌───────────────────────────────────────────────────────────────┐
 │ [LED0] [LED1]        MAIN              [LED2] [LED3]          │
 │ out1   out2      ┌──────────┐          pulsaret pulsaret      │
 │ level  level     │  Z up    : OCTAVE C0..C5       on out1/out2│
 │                  │  Z down  : FINE TUNE (12 st)               │
 │                  │  Z mid   : MASK COUNT (0..N)  [LED4] [LED5]│
 │                  └──────────┘                   locked  pulse │
 │                                                  in 1 (0.8 s) │
 │                                                               │
 │   X                                   Y                       │
 │   Z up   : WAVE position in table     Z up/down : FORMANT     │
 │   Z down : TABLE select (0..N)                      5 Hz-22 kHz│
 │   Z mid  : WINDOW                     Z mid     : MASK RANGE N│
 │            rect|attack|decay|gauss                      0..99 │
 │                                                               │
 │   CV1 = 1V/Oct fundamental     CV2 = bidirectional formant    │
 │   Audio In 1 = 0-5V wave position offset                      │
 │   Audio In 2 = 0-5V mask count offset                         │
 │   Pulse In 1 = next wavetable (wraps)                         │
 │   Audio Out 1 = pulsar         Audio Out 2 = inverse mask     │
 │   CV Out, Pulse In 2, Pulse Out: unused                       │
 └───────────────────────────────────────────────────────────────┘
```

| Control | Z up | Z down | Z middle |
|---|---|---|---|
| Main | Octave, 6 steps C0 (16.35 Hz) … C5 (523.25 Hz) | Fine tune, 12-semitone range (±6 st, centre = exact C) | Number M of pulsarets masked per group |
| X | **Wave**: position in the table, smooth scan through 64 frames (table 0: sine → tri → saw) | **Table**: select wavetable 0…N (stepped) | Window: rectangular / linear attack / linear decay / gaussian |
| Y | Formant 5 Hz – 22 kHz (independent of pitch) | same as Z up | Group size N, 0 – 99 |
| CV1 | +1 V/Oct to fundamental | | |
| CV2 | ± offset to formant (1 V/Oct, bidirectional) | | |
| Audio In 1 | 0…5 V → adds 0…full range to the **wave position** | (same, always active) | (same) |
| Audio In 2 | 0…5 V → adds 0…full range to the **mask count** | (same) | (same) |
| Pulse In 1 | each pulse → **next wavetable**; after the last, back to the first | (same) | (same) |

Pitch = octave + fine tune + CV1. All parameters stay active when their page is not selected.

## Patch notes

- **Scan + select:** pick a table with Z down / X, flip Z up and scan frames with X. The frame blend is interpolated,
  so sweeping X (or turning it slowly) morphs smoothly through the table.
- **Audio In 1 / 2 as 0–5 V offsets:** the input value is *added* to the knob setting and clamped, so 5 V reaches the end of the
  range whatever the knob says. Negative voltages and an **unpatched jack give no offset** (a ~90 mV dead zone, plus light smoothing),
  so the card behaves exactly as before until you patch something. Wave position: scan the table with an envelope or LFO.
  Mask count: a 0–5 V signal sweeps from "nothing masked" to "everything on Out 2".
- **Pulse In 1 → next wavetable:** steps 0 → 1 → … → N → 0 (table 0 = built-in morph is part of the loop). The knob (Z down, X) still
  works: moving it jumps to that table, and the next pulse continues from there. LED 5 lights for 0.8 s on every pulse
  (a new pulse restarts the 0.8 s). With no WAVs loaded the pulse only flashes the LED.
- **Table changes** are applied at the start of the next pulsaret, so switching never clicks mid-grain.
  The table knob has hysteresis between cells to avoid flicker.
- **Random mask:** pulsarets are counted in groups of N. In each group exactly M are masked, at random positions.
  M = 0 → everything on Out 1; M = N → everything on Out 2; N = 0 → no masking.
- **Inverse outputs:** Out 1 plays un-masked pulsarets, Out 2 the masked ones; together they contain every pulsaret once.
- **Formant vs fundamental:** formant below the fundamental truncates the pulsaret; above it shortens it and leaves silence.
- **Knob pickup:** after switching page a knob is locked (LED 4 on) until it reaches the stored value.
  X means *wave position* on Z up and *table* on Z down, so X needs pickup when you flip between them.
- **Boot defaults:** octave C2, fine tune centre, table 0, wave position 0, no masking, rectangular window.
  The page selected at boot takes its three values straight from the knobs.

## Assumptions / limitations

- Wavetable frames are read cyclically with linear interpolation (4 reads/sample). They are **not band-limited**:
  a bright table played with a high formant rate (short pulsaret) will alias.
- Audio In 2 is used for the mask offset (Audio In 1 is already the wave-position offset). "LED 6" is taken as the sixth LED (index 5);
  the old Z-middle indicator on that LED was removed.
- Audio In scaling assumes ±2048 counts ≈ ±6 V, so 5 V ≈ 1707 counts. "Off when nothing is patched" is done with the dead zone
  rather than jack-detection, so a signal that stays below ~90 mV also counts as "off".
- Fine tune is ±6 semitones around the octave's C (`-DFINE_TUNE_BIPOLAR=0` for 0…+12 semitones).
- CV scaling assumes ±2048 counts ≈ ±6 V. CV2 is 1 V/Oct (`-DCV2_Q12_PER_COUNT=…` to change). Unpatched CV inputs are
  not normalisation-detected; they simply add ≈ 0 V.
- Pulsaret retrigger is sample-accurate (no sub-sample correction); no DC blocker.
- Build layout: code runs from flash except `ProcessSample()`, which is placed in RAM (`.time_critical`); the wavetables are
  read from flash through the XIP cache. `ProcessSample()` is fixed-point only (no float, 64-bit, division or heap).
  Not yet timed on real hardware.

## Build

GitHub: put the repository contents at the repo root, push, download the `pulsar_vco-uf2` artifact from the
*Build Pulsar VCO* run. The log prints which WAV became which table and the flash usage.

Locally (needs Python 3 + numpy):
```
export PICO_SDK_PATH=/path/to/pico-sdk
cmake -S . -B build -DCOMPUTERCARD_DIR=/path/to/Workshop_Computer/<folder containing ComputerCard.h>
cmake --build build        # -> build/pulsar_vco.uf2
```
