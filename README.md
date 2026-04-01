# Field recorder (first pass)

Portable audio recorder: **microphone → analog conditioning → audio codec → Teensy 4.1** for capture, digital control/processing, and export to SD; **codec DAC → headphones** for monitoring.

## Signal flow

1. **Microphone** — Captures acoustic input.
2. **Preamp (MAX9814 module)** — Boosts the mic to a usable level; outputs an amplified analog signal.
3. **Analog filter stage (homebrew RC)** — High-pass for DC / low-frequency rumble; low-pass as a simple **anti-alias** ahead of the ADC (corner frequencies should be chosen once **sample rate** is fixed).
4. **Audio codec (Teensy audio shield)** — ADC digitizes the conditioned signal; **I2S** carries audio to/from the Teensy. DAC feeds monitoring.
5. **Teensy 4.1** — Digital handling: a few adjustable parameters, metering/UI logic, and **writing audio to an external SD card** in more than one **format / bitrate** (exact codecs TBD; uncompressed WAV is the natural first milestone).
6. **OLED (1.5", 128×128)** — **I2C** for status, levels, modes, battery, etc.
7. **Controls** — Potentiometer and buttons for user adjustment of parameters.
8. **Power** — e.g. **3× AA (~4.5 V)** through an on/off switch into the system; downstream rails (e.g. 3.3 V) must support codec, Teensy, SD, display, and peak SD-write current without brownouts.

## Component stack

| Role | Part |
|------|------|
| MCU + DSP / file I/O | Teensy 4.1 |
| ADC/DAC + I2S | Audio codec shield |
| Display | 1.5" 128×128 OLED (I2C) |
| Analog front end | Homebrew RC filter stage |
| Mic + gain | Microphone + MAX9814 module |
| Storage | External SD card |
| Power | Battery housing (e.g. 3× AA) |

## Design notes for this pass

- **Architecture**: Classic field-recorder split—analog front end and anti-alias thinking **before** the codec, then one strong MCU for real-time audio and SD I/O.
- **Formats**: “Multiple formats / bitrates” may mean sample rate, bit depth, and WAV variants first; lossy encoding on-device is a separate, heavier software decision.
- **MAX9814**: Handy AGC; if levels need to be very predictable, plan metering and possibly mitigation (digital limiting or a fixed-gain path later).
- **Power**: Watch voltage sag during SD activity; low-battery indication and adequate bulk capacitance matter for glitch-free recording.
- **Layout**: Keep analog paths short and returns clean; digital noise (SD, display) near sensitive analog inputs can limit noise floor.

This README reflects the **first-pass** block diagram and strategy; details will tighten as the exact shield (codec), sample rates, and export formats are locked in.
