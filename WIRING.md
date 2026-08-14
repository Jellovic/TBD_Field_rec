# tbd — Soldering / Wiring Reference

Pin numbers are Teensy 4.1 GPIO labels (the white silkscreen numbers).
All pin assignments derived from `tbd.ino`.

## Teensy 4.1 — pin usage at a glance

| Pin | Used by | Direction |
|----|---|---|
| 2 | Record button (`BUTTON_PIN`) | Input (`INPUT_PULLUP`) |
| 3 | Encoder CLK | Input |
| 4 | Encoder DT | Input |
| 5 | Encoder SW (`ENC_SW_PIN`) | Input (`INPUT_PULLUP`) |
| 7 | Audio Shield I2S TX (codec DIN) | Output |
| 8 | Audio Shield I2S RX (codec DOUT) | Input |
| 9 | Back button (`BACK_PIN`) | Input (`INPUT_PULLUP`) |
| 16 | OLED I2C — `SCL1` (Wire1) | Output |
| 17 | OLED I2C — `SDA1` (Wire1) | Bidir |
| 18 | Audio Shield I2C — `SDA0` (control SGTL5000) | Bidir |
| 19 | Audio Shield I2C — `SCL0` | Output |
| 20 | Audio Shield I2S `LRCLK` | Output |
| 21 | Audio Shield I2S `BCLK` | Output |
| 23 | Audio Shield I2S `MCLK` | Output |
| 3.3V rail | OLED VCC, encoder +, MAX9814 Vdd, MAX9814 Gain pin | — |
| GND rail | OLED GND, encoder GND, both buttons (one leg), MAX9814 GND, Audio Shield AGND | — |
| BUILTIN_SDCARD | Teensy 4.1 underside microSD slot — uses SDIO, no GPIO | — |

Pins **0, 1, 6, 10–15, 22** and **24+** are all free.

---

## Audio Shield Rev D (stacked on Teensy via headers)

Sits directly on top of the Teensy. The headers below carry every signal it uses — none of the per-pin wiring is "yours" except the two solder pads where you bring in the mic.

| Audio Shield pad | Connects to |
|---|---|
| `LINEIN_L` | MAX9814 **Out** |
| `AGND` (analog ground pad) | MAX9814 **GND** |

> `LINEIN_R` is unused (firmware records only channel 0).

---

## MAX9814 mic module

| Mic pin | Connects to | Notes |
|---|---|---|
| **GND** | Teensy GND (or Audio Shield AGND pad) | Single ground reference |
| **Vdd** | Teensy **3.3V** | Module accepts 2.7–5.5 V; 3.3 V keeps everything in one rail |
| **Gain** | Teensy **3.3V** | Tie to Vdd → **40 dB** gain. This is the hardware fix from the earlier clipping plan. (Float = 60 dB, GND = 50 dB) |
| **AR** | leave floating | Default attack/release |
| **Out** | Audio Shield **`LINEIN_L`** pad | Audio signal in. SGTL5000 has internal AC-coupling, so no series cap needed |

---

## OLED — Adafruit SH1107 128×128 (I²C, addr `0x3C`)

| OLED pin | Connects to |
|---|---|
| VCC | Teensy 3.3V |
| GND | Teensy GND |
| SDA | Teensy pin **17** (`SDA1`) |
| SCL | Teensy pin **16** (`SCL1`) |

> The firmware bumps `Wire1` to **1 MHz** in `setup()`. Keep these traces short (a few cm). If you see corrupted pixels or I²C errors after soldering, drop the clock to 400 kHz in code.

---

## Rotary encoder (KY-040 style — 5 pins)

| Encoder pin | Connects to |
|---|---|
| **CLK** (A) | Teensy pin **3** |
| **DT** (B) | Teensy pin **4** |
| **SW** | Teensy pin **5** |
| **+** | Teensy 3.3V |
| **GND** | Teensy GND |

> If you're using a **bare** encoder (just the rotary mechanism, no PCB), the CLK/DT lines need 10 kΩ pull-ups to 3.3V — KY-040 modules already include them.

---

## Record button (momentary, pin 2)

| Button leg | Connects to |
|---|---|
| Leg 1 | Teensy pin **2** |
| Leg 2 | Teensy GND |

---

## Back button (momentary, pin 9)

| Button leg | Connects to |
|---|---|
| Leg 1 | Teensy pin **9** |
| Leg 2 | Teensy GND |

> Both buttons rely on the Teensy's internal pull-ups (`INPUT_PULLUP`) — no external resistors. Optionally a 0.1 µF cap across the legs for hardware debounce, but firmware already debounces 30 ms.

---

## Quick wiring sanity checklist before powering up

- [ ] Audio Shield headers fully seated on the Teensy — solder all 24 pins on each long side, plus the 5-pin and 3-pin auxiliary headers.
- [ ] One common GND across Teensy GND, OLED GND, encoder GND, both buttons, MAX9814 GND, and Audio Shield AGND.
- [ ] MAX9814 **Gain** pin tied to Vdd (this is the gain fix from earlier — without it, line-in clips on loud sounds).
- [ ] OLED on `Wire1` (pins 16/17), Audio Shield on `Wire0` (pins 18/19) — they're on different I²C buses, so address 0x3C on the OLED won't collide with the SGTL5000 (0x0A).
- [ ] microSD seated in the **underside** Teensy slot, not anywhere on the audio shield.
