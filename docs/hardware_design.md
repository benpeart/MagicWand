# Magic Wand — Hardware, Wiring, Feedback & Power Management Design Guide

This document is the hardware source of truth for two builds:

* **Prototype (hand-wired):** Unexpected Maker OMGS3 + Adafruit BNO085 breakout, with an optional haptic motor. No external LEDs; LED feedback comes from the OMGS3's onboard RGB LED (Section 2.3). Sections 2–3 and 5.
* **Custom wand PCB (final):** OMGS3 module soldered to a carrier board with a BNO086 (or BNO085), a TI LP5813 LED driver for up to four RGB LEDs on a shaft flex strip, USB-C, a TI DRV2605L haptic driver with an LRA, and an optional speaker (MAX98357A amplifier and a phone-style microspeaker). **Section 4 is the complete schematic and netlist.** [pcb_design_prompt.md](pcb_design_prompt.md) is the prompt for laying it out.

What the wand shows and plays after a cast, and why the haptic and speaker parts were chosen, is in **Section 6**.

Firmware hardware options live in `idf.py menuconfig` → **Magic Wand Hardware** ([main/Kconfig.projbuild](../main/Kconfig.projbuild)); defaults are in [sdkconfig.defaults](../sdkconfig.defaults).

---

## 1. System Summary & Pin Allocation

| Subsystem | Prototype | Custom PCB |
| :--- | :--- | :--- |
| **MCU** | Unexpected Maker OMGS3 (`ESP32-S3-PICO-1-N8R2`): 25 × 10 mm castellated module with 8 MB flash, 2 MB PSRAM, MAX17048 fuel gauge (`IO8`/`IO9`, `0x36`), LP4055A charger (≈ 330 mA), NCP167 low-Iq 3.3 V LDO, onboard WS2812B powered from `IO34` | Same module, soldered to the carrier board |
| **IMU** | Adafruit BNO085 breakout, SPI at 3 MHz | BNO086 (or BNO085) LGA-28 directly on the PCB, SPI at 3 MHz |
| **Status LEDs** | None wired. The OMGS3's onboard WS2812B (`IO34` power, `IO35` data), powered only while lit (Section 2.3) | TI **LP5813** boost + 4×3 time-multiplexed driver on the OMGS3 I2C bus, `EN` on `IO1`; 1–4 common-anode RGB LEDs on 4 shared traces, no MOSFETs or resistors |
| **Haptic** | 3 V coin ERM motor on an N-MOSFET, PWM on `IO7` (optional) | TI **DRV2605L** haptic driver on the I2C bus with an LRA; `IO7` enables it (and the speaker amplifier) |
| **Speaker (optional)** | None | **MAX98357A** I2S class-D amplifier + phone-style microspeaker; I2S on `IO2`/`IO43`/`IO44` |
| **USB** | OMGUSB / "POGO YO" adapter or a USB-C breakout on the `5V`/`D-`/`D+`/`GND` pads | USB-C receptacle on the PCB with CC resistors and ESD protection |
| **Battery** | 1S LiPo, 350–600 mAh (≥ 330 mAh so the 330 mA charge current stays ≤ 1C), with its own protection circuit | Same, via JST-PH or solder pads and a removable 0 Ω current-measurement link |
| **Firmware LED backend** | `CONFIG_WAND_LED_BACKEND_OMGS3_ONBOARD` (or `NONE`) | `CONFIG_WAND_LED_BACKEND_LP5813` (default) |

### Pin Allocation

| OMGS3 pad | Location | Prototype | Custom PCB | Notes |
| :---: | :--- | :--- | :--- | :--- |
| `IO4` | Left edge (`CLK`) | BNO085 `SCL` (SPI SCLK) | BNO pin 19 `H_SCL/SCK` | Held HIGH in deep sleep |
| `IO5` | Left edge (`MI`) | BNO085 `SDA` (SPI MISO) | BNO pin 20 `H_SDA/H_MISO` | Pull-up held in deep sleep |
| `IO6` | Left edge (`MO`) | BNO085 `DI` (SPI MOSI) | BNO pin 17 `SA0/H_MOSI` | Held HIGH in deep sleep |
| `IO10` | Right edge | BNO085 `CS` | BNO pin 18 `H_CSN` | Held HIGH in deep sleep |
| `IO12` | Right edge | BNO085 `P0` | BNO pin 6 `PS0/WAKE` | Held HIGH in deep sleep |
| `IO13` | Right edge | BNO085 `RST` | BNO pin 11 `NRST` | Held HIGH in deep sleep |
| `IO14` | Right edge | BNO085 `INT` | BNO pin 14 `H_INTN` | EXT0 deep-sleep wake (active LOW) |
| `IO1` | Left edge | Spare | **LP5813 `EN`** (100 kΩ pull-down) | Held LOW in deep sleep (custom PCB) |
| `IO2` | Left edge | Spare | `I2S_DIN` to the speaker amplifier (or a test pad if no speaker) | |
| `IO11` | Right edge | Spare | BNO pin 4 `BOOTN` via solder jumper SJ1 (default **open**) | Optional BNO firmware update |
| `IO7` | Right edge (bottom) | Haptic MOSFET gate (PWM) | `FB_EN`: DRV2605L `EN` and MAX98357A `SD_MODE` (100 kΩ pull-down) | Held LOW in deep sleep: both chips shut down |
| `IO8` / `IO9` | Right edge | — (fuel gauge only) | I2C `SDA` / `SCL` to LP5813 and DRV2605L (shared with onboard MAX17048) | OMGS3 has 10 kΩ pull-ups onboard |
| `IO3` | Left edge | Spare (strapping pin) | Spare (strapping pin), no connection | Avoid |
| `IO43` / `IO44` | Left edge (bottom) | UART0 `TX` / `RX` (unused; the console is native USB) | `I2S_BCLK` / `I2S_LRCLK` to the speaker amplifier (test pads if no speaker) | The console is native USB, so UART0 isn't needed |
| `IO0` | End-pad row | — | BOOT test pad / optional button | Strapping pin |
| `RESET` | End-pad row | — | RESET test pad / optional button | |
| `3V3 EN` | Left edge (top) | No connection | No connection | Pulled up onboard (100 kΩ to the battery side), so the 3.3 V regulator stays on. The wand can be laid down anywhere; it turns itself off with wake-on-motion deep sleep (Section 7) |
| `IO21` / `IO33` / `IO34` / `IO35` | Internal | Fuel-gauge `ALERT` / `VBUS` sense / WS2812B `VDD` / WS2812B `DATA` | same | Onboard; `IO34`/`IO35` LOW (LED unpowered) except while the `OMGS3_ONBOARD` backend shows a color; held LOW in deep sleep |

### Why the BNO085 Uses `IO4/5/6` and Not the ESP32-S3 "Dedicated" SPI Pins

**Short answer:** for the BNO085 the two choices work equally well, so `IO4/5/6` were picked for wiring convenience: they are the OMGS3's labelled SPI pins, and they keep the IMU's pins neatly grouped. Nothing is lost by not using the dedicated pins.

**What "dedicated" means.** The ESP32-S3's SPI2 peripheral has a fixed set of pins with a direct internal connection (the **IO MUX**): `IO10` = CS, `IO11` = MOSI, `IO12` = CLK, `IO13` = MISO (ESP32-S3 datasheet, Table 2-4). Any other pin connects to SPI2 through the **GPIO matrix**, a flexible internal switch that adds a small signal delay.

**Why that doesn't matter here:**

* **Speed:** the extra delay only matters at SPI clocks of tens of MHz. The BNO085's maximum is **3 MHz**.
* **Deep sleep:** `IO0`–`IO21` are all RTC GPIOs, so either set can be held with `gpio_hold_en()` through deep sleep.

**Why `IO4/5/6` were chosen:**

* **They're the OMGS3's SPI pins by convention.** Unexpected Maker labels them `CLK`/`MI`/`MO` on the board and pinout card, and their examples and Arduino helper use them. The labels describe that convention, not a hardware connection: these pins also go through the GPIO matrix.
* **They keep the IMU's pins grouped by edge.** The three SPI data lines sit together on the left edge, and the four BNO control lines (`CS` `IO10`, `WAKE` `IO12`, `RST` `IO13`, `INT` `IO14`) sit together on the right edge. That makes the prototype's hand-wiring tidy and gives the custom PCB short, simple routes.
* **The dedicated pins would crowd the right edge.** `IO10–13` are all on the right edge, which would leave only `IO7` and `IO14` there for `WAKE`, `RST`, `INT` and the haptic motor. One of them would have to move to the left edge, which is just a messier arrangement.

---

## 2. Prototype Wiring (Hand-Wired)

The `P0`/`P1` pull-down check (Mod M2) is done: **no pull-downs**. This wiring is final for the prototype.

### 2.1 OMGS3 ↔ Adafruit BNO085 (9 wires)

```text
        OMGS3 (ESP32-S3)                                       Adafruit BNO085 breakout
 ┌──────────────────────────┐                             ┌───────────────────────────────┐
 │ 3V3   end-pad row (right)●─────── RED ─────── 3.3 V ───●  VIN    bottom row, pin 1     │
 │ GND   end-pad row (left) ●─────── BLACK ───── GND ─────●  GND    bottom row, pin 3     │
 │                          │                             ●  3Vo    bottom row, pin 2  NC │
 │                          │                             │                               │
 │ IO4   left edge  "CLK"   ●─────── YELLOW ──── SCLK ────●  SCL    bottom row, pin 4     │
 │ IO5   left edge  "MI"    ●─────── GREEN ───── MISO ────●  SDA    bottom row, pin 5     │
 │ IO6   left edge  "MO"    ●─────── BLUE ────── MOSI ────●  DI     top row,    pin 5     │
 │ IO10  right edge         ●─────── BROWN ───── CS ──────●  CS     top row,    pin 6     │
 │                          │                             │                               │
 │ IO12  right edge         ●─────── ORANGE ──── WAKE ────●  P0     top row,    pin 2     │
 │ IO13  right edge         ●─────── GREY ────── RST ─────●  RST    top row,    pin 4     │
 │ IO14  right edge         ●─────── PURPLE ──── INT ─────●  INT    bottom row, pin 6     │
 │                          │                             │                               │
 │                          │        rear "PS1" jumper ───●  P1     top row,    pin 3     │
 │                          │        BRIDGED with solder  │         (= HIGH via VIN)      │
 │                          │                             ●  BT     top row,    pin 1  NC │
 │                          │        rear "PS0" jumper    │                               │
 │                          │        must stay OPEN       │                               │
 └──────────────────────────┘                             └───────────────────────────────┘
   NC = no connection. Wire colors are suggestions; keep every lead < 8–10 cm.
```

### 2.2 OMGS3 Pad Map (component side up, antenna end at the bottom)

```text
                 GND   RESET   5V    IO0    D-    D+    3V3        ◄── end-pad row
                 [■]    [ ]   [u]    [ ]   [u]   [u]   [■]
                 BNO                                   BNO
                 GND                                   VIN       u = USB adapter / USB-C breakout

               ┌─────────────────────────────────────────────┐
    3V3 EN  [ ]│   no connection (pulled up onboard)         │[■] VBAT ── LiPo (+), motor (+)
       IO6  [■]│── BNO DI   (MOSI)               (BNO INT) ──│[■] IO14
       IO5  [■]│── BNO SDA  (MISO)               (BNO RST) ──│[■] IO13
       IO4  [■]│── BNO SCL  (SCLK)          (BNO P0/WAKE)  ──│[■] IO12
       IO3  [ ]│   spare (strap pin, avoid)          (spare)   │[ ] IO11
       IO2  [ ]│   spare                            (BNO CS) ──│[■] IO10
       IO1  [ ]│   spare                     (fuel gauge SCL)  │[x] IO9
      IO44  [ ]│   UART RX                (fuel gauge SDA)   │[x] IO8
      IO43  [ ]│   UART TX                (haptic FET gate) ─│[■] IO7
               │              ESP32-S3-PICO-1                │
               │            [ antenna — keep clear ]         │
               └─────────────────────────────────────────────┘
   [■] used   [ ] free   [x] onboard, do not use
```

### 2.3 Prototype LED Feedback & Haptic Motor

**No external LEDs are wired on the prototype.** `IO1`, `IO2` and `IO11` are free.

* **OMGS3 onboard RGB LED (`CONFIG_WAND_LED_BACKEND_OMGS3_ONBOARD`).** The WS2812B-1515 addressable LED on the module, powered from `IO34` and driven from `IO35`, so there's nothing to wire. Select it in `idf.py menuconfig` → **Magic Wand Hardware** → **Status LED driver**.
  * **Power:** `IO34` powers the LED only while it shows a color. A powered WS2812 draws ≈ 0.5–1 mA even when dark (Section 4.6), so dark states and deep sleep cost nothing. While lit it doesn't model the custom PCB's LED power.
  * **Brightness:** `WAND_ONBOARD_LED_BRIGHTNESS` (default 50 %) scales every state color; the LED runs straight off a GPIO.
  * **Color order:** the OMGS3 schematic and Unexpected Maker's Arduino helper use GRB (the default); their CircuitPython sample uses RGB. If red or yellow (the "didn't work" blinks, the "wait" glow) look green, set `WAND_ONBOARD_LED_ORDER` to RGB.
  * **Light sleep:** a WS2812 holds its color with no signal, so the RMT runs only for the ≈ 30 µs it takes to send a color and Auto Light-Sleep is unaffected.
* **No LED (`CONFIG_WAND_LED_BACKEND_NONE`).** The firmware tracks LED states but drives nothing. The default `LP5813` backend behaves the same on the prototype: it finds no chip, logs a warning and runs without LEDs.
* **Later: one LED driven directly from a GPIO (to model power).** A plain LED and series resistor from a spare pin (`IO1`, `IO2` or `IO11`) to `GND`, lit when the pin is HIGH. At 3.3 V only red (Vf ≈ 2.0 V) gets reliable headroom; green and blue (Vf ≈ 3.0–3.3 V) would be dim or not light at all. The existing `CONFIG_WAND_LED_BACKEND_GPIO_PWM` backend can drive it with LEDC PWM (it still expects three pins, R/G/B).

Haptic motor:

```text
   Haptic motor (optional)

   VBAT ──┬───────────┐
          │          ─┴─  D flyback diode (cathode to VBAT), 1N4148WS / BAT54
         (M) motor    ▲
          │           │
          └─────┬─────┘
              D │
   IO7 ──[100 Ω]──┬── G  Q_H (AO3400A)
                  │    S ── GND
               [100 kΩ]
                  │
                 GND
```

Firmware: `CONFIG_WAND_HAPTIC_GPIO` = 7 (default); `-1` if no motor is fitted. The gate is driven with 20 kHz PWM, so each pattern step can be strong or soft ([main/haptic.h](../main/haptic.h)); Section 6.3 explains what this circuit can and can't do.

---

## 3. Prototype Step-by-Step Wiring & First Power-On

> **Electrical Safety:** Disconnect USB and the LiPo before wiring. Always power BNO085 **`VIN`** from OMGS3 **`3V3`** (never **`5V`**: the breakout pulls `SCL`/`SDA` up to its supply). Verify the rear **`PS0`** jumper is **open** before connecting **`P0`** to **`IO12`**.

Keep all SPI and control leads short (`< 8–10 cm`).

1. **Rear jumpers:** `PS0` open. Bridge `PS1` with solder (or wire `P1` to `3V3`). Check both jumpers before mounting the breakout, because they're hidden once it's soldered down. *Verify:* continuity from `P1` to `VIN` (the `PS1` jumper ties to `VIN`, not `3Vo`), and **no** continuity from `P0` to `VIN`. A bridged `PS0` shorts `IO12` to the 3.3 V rail whenever the firmware pulls WAKE low.
2. **Power (2 wires):** OMGS3 `GND` (end row, leftmost) → BNO `GND`; OMGS3 `3V3` (end row, rightmost) → BNO `VIN`. `3Vo` unconnected.
3. **Control (3 wires):** `IO12` → `P0`, `IO13` → `RST`, `IO14` → `INT`. `BT` unconnected.
4. **SPI (4 wires):** `IO4` → `SCL`, `IO5` → `SDA`, `IO6` → `DI`, `IO10` → `CS`. Swapping `DI`/`SDA` is the most common cause of `sh2_getProdIds() call failed`.
5. **Short check:** `3V3`–`GND` not shorted; `P0`–`3V3` not shorted; `BT`/`3Vo` clear.

### First Power-On Verification

```cmd
idf.py -p COM5 monitor
```

1. The **green `on` LED** on the BNO085 lights. *(Last time you need it: Mod M1 removes it.)*
2. After `gesture_task: Initializing BNO08x IMU...`, the log prints `gesture_task started on Core 1` (no `sh2_getProdIds() call failed`).
3. Within 1–2 s: `BNO08x quaternion valid (accuracy=...)`, then `Settled -> IDLE (armed)` after holding still for 180 ms.

---

## 4. Custom Wand PCB — Complete Schematic

### 4.1 Block Diagram

```text
                       ┌──────────────────────── VBAT ─────────────────────────────┐
  LiPo ─ J2 ─ R1 (0 Ω) ┤                                                           │
                       │        ┌───────────────┐   3V3     ┌──────────────────┐   │
  USB-C J1 ── U5 ESD ──┼─ VBUS ─┤ U1 OMGS3      ├──────────►│ U2 BNO086 (SPI)  │   │
            CC 5.1k×2  │        │ ESP32-S3-PICO │◄─ SPI ───►│ + 32.768 kHz Y1  │   │
                       │        │ MAX17048 FG   │◄─ INT/RST/WAKE/CS ────────────┘  │
                       ├───────►│ VBAT          │                                   │
                       │        │ IO8/IO9 I2C ──┼──────────┐                        │
                       │        │ IO1 ──────────┼── EN ──┐ │                        │
                       │        │ IO7 FB_EN ────┼──┬─────┼─┼── U6 DRV2605L ─ LRA M1 ◄┤
                       │        │ IO2/43/44 I2S ┼──┼─────┼─┼── U7 MAX98357A ─ LS1 ◄─┤ (optional)
                       │        └───────────────┘  └ SD_MODE ┘ (U6 also on I2C)     │
                       │                          ┌──────┴─┴────────┐               │
                       └─────────────────────────►│ U3 LP5813 + L1  │ OUT0..3 ──► J3 shaft flex
                                                  │ boost + 4×3 TCM │             (D1–D4 RGB LEDs)
                                                  └─────────────────┘
```

### 4.2 Power Nets

| Net | Source | Loads | Notes |
| :--- | :--- | :--- | :--- |
| `VBAT` | LiPo via J2 → R1 (0 Ω, lift to measure current) | U1 `VBAT` pad, U3 `VIN`, U6 `VDD`, U7 `VDD` | 3.0–4.2 V |
| `VBUS` | J1 USB-C VBUS → U5 | U1 `5V` pad (feeds the OMGS3 charger + power path) | 5 V only when USB is connected |
| `3V3` | U1 `3V3` pad (OMGS3 NCP167 LDO, 700 mA) | U2 `VDD` + `VDDIO`, all 3.3 V pull-ups | Always on (`3V3 EN` is left unconnected) |
| `VLED` | U3 `VOUT` (boost, 4.5 V default) | Shaft LED anodes via U3's internal scan switches only | Do not load with anything else |
| `GND` | — | Everything; solid pour on one layer | |

### 4.3 U1 — Unexpected Maker OMGS3 (castellated module + bottom GND pad)

Use Unexpected Maker's official OMGS3 footprint and 3D model; don't guess the pad pitch. Solder the bottom thermal pad to `GND`.

| OMGS3 pad | Net | Connects to |
| :--- | :--- | :--- |
| `GND` (end row) | `GND` | Ground pour |
| `RESET` (end row) | `ESP_RST` | TP_RST; optional SW2 to `GND` |
| `5V` (end row) | `VBUS` | J1 VBUS (via U5) |
| `IO0` (end row) | `ESP_BOOT` | TP_BOOT; optional SW1 to `GND` |
| `D-` (end row) | `USB_DN` | J1 D− (A7 + B7), U5 |
| `D+` (end row) | `USB_DP` | J1 D+ (A6 + B6), U5 |
| `3V3` (end row) | `3V3` | U2 and pull-ups |
| `3V3 EN` (left) | — | No connection (pulled up onboard) |
| `IO6` (left) | `IMU_MOSI` | U2 pin 17 |
| `IO5` (left) | `IMU_MISO` | U2 pin 20 |
| `IO4` (left) | `IMU_SCK` | U2 pin 19 |
| `IO3` (left) | — | No connection (strapping pin) |
| `IO2` (left) | `I2S_DIN` | U7 `DIN`; TP_IO2 |
| `IO1` (left) | `LED_EN` | U3 pin 11 `EN`; R10 100 kΩ to `GND` |
| `IO44` (left) | `I2S_LRCLK` | U7 `LRCLK`; TP_IO44 |
| `IO43` (left) | `I2S_BCLK` | U7 `BCLK`; TP_IO43 |
| `VBAT` (right) | `VBAT` | Battery net |
| `IO14` (right) | `IMU_INT` | U2 pin 14; R5 10 kΩ to `3V3` |
| `IO13` (right) | `IMU_RST` | U2 pin 11; R4 10 kΩ to `3V3` |
| `IO12` (right) | `IMU_WAKE` | U2 pin 6; R3 10 kΩ to `3V3` |
| `IO11` (right) | `IMU_BOOTN_IO` | SJ1 (default open) → U2 pin 4 |
| `IO10` (right) | `IMU_CS` | U2 pin 18; R6 10 kΩ to `3V3` |
| `IO9` (right) | `I2C_SCL` | U3 pin 5, U6 `SCL` (OMGS3 has an onboard 10 kΩ pull-up) |
| `IO8` (right) | `I2C_SDA` | U3 pin 6, U6 `SDA` (OMGS3 has an onboard 10 kΩ pull-up) |
| `IO7` (right) | `FB_EN` | U6 `EN`; R12 → U7 `SD_MODE`; R13 100 kΩ to `GND` |
| Bottom thermal pad | `GND` | Ground pour |

### 4.4 U2 — BNO086 (or BNO085) IMU, LGA-28 (CEVA datasheet 1000-3927 §1.2)

| Pin | Name | Net / connection |
| :---: | :--- | :--- |
| 1 | RESV_NC | No connection |
| 2 | GND | `GND` |
| 3 | VDD | `3V3`; C1 100 nF to `GND` at the pin |
| 4 | BOOTN | R7 10 kΩ to `3V3`; SJ1 to `IO11` (open by default) |
| 5 | PS1 | `3V3` directly |
| 6 | PS0/WAKE | `IMU_WAKE` (`IO12`); R3 10 kΩ to `3V3` (keeps SPI mode selected at power-on before the ESP32 drives it) |
| 7, 8 | RESV_NC | No connection |
| 9 | CAP | C3 100 nF to `GND` |
| 10 | CLKSEL0 | `GND` (selects the external 32.768 kHz crystal) |
| 11 | NRST | `IMU_RST` (`IO13`); R4 10 kΩ to `3V3` |
| 12, 13 | RESV_NC | No connection |
| 14 | H_INTN | `IMU_INT` (`IO14`); R5 10 kΩ to `3V3` |
| 15 | ENV_SCL | R8 10 kΩ to `3V3` (**required** even with no environmental sensor, datasheet §1.2.4 note 7) |
| 16 | ENV_SDA | R9 10 kΩ to `3V3` (same) |
| 17 | SA0/H_MOSI | `IMU_MOSI` (`IO6`) |
| 18 | H_CSN | `IMU_CS` (`IO10`); R6 10 kΩ to `3V3` |
| 19 | H_SCL/SCK/RX | `IMU_SCK` (`IO4`) |
| 20 | H_SDA/H_MISO/TX | `IMU_MISO` (`IO5`) |
| 21–24 | RESV_NC | No connection |
| 25 | GND | `GND` |
| 26 | XOUT32/CLKSEL1 | Y1 pin; C5 load capacitor to `GND` |
| 27 | XIN32 | Y1 pin; C6 load capacitor to `GND` |
| 28 | VDDIO | `3V3`; C2 100 nF to `GND` at the pin; C4 1 µF bulk shared by VDD/VDDIO |

* **Y1:** 32.768 kHz crystal, ±20–50 ppm, **12.5 pF load** (CEVA recommendation), e.g. Abracon ABS07-32.768KHZ-T (3.2 × 1.5 mm). **C5/C6** ≈ 2 × (C_L − C_stray) ≈ **18 pF** C0G each; use the value from the chosen crystal's datasheet.
* **No pull-ups** on the host SPI lines (`IO4`/`IO5`/`IO6`): firmware holds them at defined levels in deep sleep (Mod M4).
* The R3–R6 pull-ups draw no current at rest: the ESP32-S3 holds those lines HIGH in deep sleep.
* **Orientation:** firmware assumes the BNO's **+X axis points toward the pommel** (`WAND_SHAFT_AXIS = (-1, 0, 0)` in `main/gesture_normalize.h`). Rotate U2 per the datasheet axis drawing (Fig. 4-1, relative to pin 1), and silkscreen a +X arrow.

### 4.5 U3 — TI LP5813 LED Driver, WSON-12 `DRR` (TI datasheet SNVSC74)

| Pin | Name | Net / connection |
| :---: | :--- | :--- |
| 1 | SW | L1 → `VBAT` |
| 2 | VOUT | `VLED`; C8 22 µF to `GND` at the pin |
| 3 | GND | `GND` |
| 4 | SYNC | `GND` (unused; grounding saves power per datasheet) |
| 5 | SCL | `I2C_SCL` (`IO9`) |
| 6 | SDA | `I2C_SDA` (`IO8`) |
| 7 | OUT3 | `LED_OUT3` → J3 |
| 8 | OUT2 | `LED_OUT2` → J3 |
| 9 | OUT1 | `LED_OUT1` → J3 |
| 10 | OUT0 | `LED_OUT0` → J3 |
| 11 | EN | `LED_EN` (`IO1`); R10 100 kΩ to `GND` |
| 12 | VIN | `VBAT`; C7 10 µF to `GND` at the pin |
| EP (13) | Thermal pad | `GND` (must be soldered) |

* **L1:** 1 µH, saturation current ≥ 1.8 A (above the 1.6 A valley current limit plus ripple), DCR ≤ 100 mΩ, 2016 or 2520 size (e.g. Murata DFE201610E-1R0M).
* **I2C address:** variant A (`LP5813ADRRR`) responds at 7-bit `0x50`–`0x53` (`0x50 | register bits 9:8`); no clash with the MAX17048 at `0x36`.
* **EN behavior:** EN LOW = 0.1 µA shutdown with VOUT disconnected from VIN; EN HIGH with `chip_en = 0` = 26 µA standby. R10 keeps it LOW whenever the ESP32-S3 isn't driving it (boot and reset).
* Unused OUTx pins (if you fit fewer than 4 LEDs) still act as cathode sinks for the populated LEDs. Leave **all four** connected to the flex.

### 4.6 D1–D4 — Shaft RGB LEDs on the Flex Strip (J3)

The LP5813's four OUT pins are each a high-side scan switch *and* a constant-current sink. Every LED shares the same four traces:

| LED | Position | Common anode | Red cathode | Green cathode | Blue cathode |
| :---: | :--- | :---: | :---: | :---: | :---: |
| D1 (`LED_A`) | Tip | `OUT0` | `OUT1` | `OUT2` | `OUT3` |
| D2 (`LED_B`) | Shaft, upper | `OUT1` | `OUT2` | `OUT3` | `OUT0` |
| D3 (`LED_C`) | Shaft, middle | `OUT2` | `OUT3` | `OUT0` | `OUT1` |
| D4 (`LED_D`) | Shaft, lower | `OUT3` | `OUT0` | `OUT1` | `OUT2` |

* Rule: LED *k* has its anode on `OUTk` and its R/G/B cathodes on `OUT(k+1)`/`OUT(k+2)`/`OUT(k+3)` mod 4. This matches datasheet Table 7-1 with dot index 0/1/2 = R/G/B, which the firmware assumes.
* **Fewer LEDs:** populate in order D1, D2, D3, D4 and set `CONFIG_WAND_LP5813_LED_COUNT` to match. D1 is first, so a one-LED build lights the tip.
* **No series resistors and no ground wire**: the flex carries only `LED_OUT0`–`LED_OUT3`.
* **J3:** four solder pads (or a 4-pin 0.5 mm FPC connector) on the main board edge; the flex is 2-layer polyimide, ≈ 3 mm wide, LEDs facing outward behind the shaft's frosted windows.
* **Light-pipe variant:** fit only D1 on the main board end instead of the flex, pointing up a translucent shaft (`LED_COUNT = 1`).

#### RGB LED Part & Plain vs. Addressable

* **Search:** *"LED RGB, common anode, SMD, 1.6 × 1.6 mm (1616 / 0606), 4-pad"*, filter **Configuration = Common Anode**. Example: **Kingbright `APTF1616SEEZGKQBKC`** (1.6 × 1.6 × 0.7 mm, water-clear; Vf at 20 mA: red 2.0 V typ / 2.5 V max, green 3.3 / 4.1 V, blue 3.3 / 4.0 V). **Confirm common-anode pinout in its package drawing before ordering**; the LP5813 matrix *requires* common-anode LEDs.
* **Avoid** *"addressable", "WS2812", "SK6812", "APA102", "integrated IC", "smart LED"*. Those draw ≈ 0.5–1 mA each even when dark.

| | Plain RGB LED + LP5813 (chosen) | Addressable WS2812B / SK6812 |
| :--- | :--- | :--- |
| **Current when dark** | **0.1 µA** (LP5813 `EN` LOW) | ~0.5–1 mA *per pixel*, even at `RGB(0,0,0)` |
| **Supply** | LP5813 boost | WS2812B specifies 3.5–5.3 V; a 3.3 V data line is marginal at 4.2 V |
| **Conductors to the shaft LEDs** | 4 for 1–4 RGB LEDs | 3 |

### 4.7 U6 — TI DRV2605L Haptic Driver + LRA (TI datasheet SLOS854)

Why this part, and not the prototype's MOSFET, is in Section 6.3. Wire it as the datasheet's typical LRA application; take pin numbers from the datasheet for the package chosen.

| Ref | Part | Connection |
| :--- | :--- | :--- |
| U6 | TI DRV2605L (VSSOP-10 `DGS`, or the smaller DSBGA) | `VDD` ← `VBAT` with its datasheet decoupling; `SCL`/`SDA` → `I2C_SCL`/`I2C_SDA` (7-bit address `0x5A`; no clash with the MAX17048 `0x36` or the LP5813 `0x50`–`0x53`); `EN` ← `FB_EN` (`IO7`); `IN/TRIG` → `GND` (unused: patterns are written over I2C); `REG` → its datasheet capacitor; `OUT+`/`OUT−` → M1 |
| M1 | LRA (linear resonant actuator), coin or bar type | `OUT+`/`OUT−`. Choose one with a resonance the DRV2605L's auto-resonance covers and a rated voltage inside its range; enter both in the calibration (Section 4.12) |
| R13 | 100 kΩ | `FB_EN` → `GND`: U6 and U7 stay shut down during boot, reset and deep sleep |

* **No flyback diode, no MOSFET:** the DRV2605L drives the LRA with its own H-bridge and senses the back-EMF on the same pins.
* **Mount the LRA firmly** to the shell, not to the PCB near the IMU. Its vibration still reaches the IMU; the firmware ignores motion while a spell's effect plays (Section 6.1).
* **Until an LRA is chosen,** an early board can have a coin ERM on `OUT+`/`OUT−`: the DRV2605L drives ERMs too (its ERM mode and effect libraries).

### 4.8 U7 — Speaker Amplifier and Speaker (optional)

| Ref | Part | Connection |
| :--- | :--- | :--- |
| U7 | Analog Devices (Maxim) **MAX98357A**: I2S in, class-D out, no MCLK needed; 2.5–5.5 V; up to 3.2 W into 4 Ω at 5 V | `VDD` ← `VBAT` with its datasheet decoupling; `BCLK` ← `IO43`; `LRCLK` ← `IO44`; `DIN` ← `IO2`; `SD_MODE` ← `FB_EN` through R12 (value from the datasheet's table for a mono "(left + right) / 2" mix at a 3.3 V logic HIGH); `GAIN` per the datasheet (start at the lowest gain: the speaker is small and the wand is held near the ear); `OUT+`/`OUT−` → LS1. WLP 1.345 × 1.435 mm or TQFN 3 × 3 mm |
| LS1 | Phone-style microspeaker, ≈ 11 × 15 × 3 mm rectangular (e.g. Bestar BMS1511F class) or 8–15 mm round, 8 Ω, ≈ 0.5–1 W | `OUT+`/`OUT−` (no capacitor: the class-D outputs are bridged) |
| R12 | Per the MAX98357A `SD_MODE` table | `FB_EN` → U7 `SD_MODE` |

* **Acoustics:** like a phone, the speaker needs a **sound port** (holes or a slot at the pommel, facing the user) and a **sealed back volume** behind it; the handle bore can be that volume. In ≈ 1 cc a microspeaker this size resonates around 800 Hz: chimes, sparkles and whooshes work, deep bass doesn't.
* **Leave the speaker parts unfitted** until the firmware has a sound backend; the footprint costs nothing. `FB_EN` LOW keeps U7 in shutdown.
* **Magnets and the IMU:** the speaker's magnet would upset a compass, but the wand's orientation (game rotation vector) doesn't use the magnetometer. Keep LS1 a few centimetres from U2 anyway; its vibration, like the LRA's, is covered by the pause during effects.

### 4.9 USB-C, Battery, Buttons & Test Points

| Ref | Part | Connection |
| :--- | :--- | :--- |
| J1 | USB 2.0 Type-C receptacle, 16-pin SMD (e.g. GCT USB4105-GF-A or equivalent) | VBUS (A4/B4/A9/B9) → U5 pin 5 → `VBUS`; GND (A1/B1/A12/B12) → `GND`; D+ (A6, B6) → `USB_DP`; D− (A7, B7) → `USB_DN`; SBU NC; shell → `GND` |
| R14, R15 | 5.1 kΩ 1 % | CC1 (A5) → `GND`, CC2 (B5) → `GND` (required for USB-C chargers to supply 5 V) |
| U5 | USBLC6-2SC6 (SOT-23-6) ESD | Pin 1/6 `USB_DP`, pin 3/4 `USB_DN`, pin 5 `VBUS`, pin 2 `GND` |
| J2 | JST-PH 2-pin SMD (or 2 solder pads) | Pin 1 `BAT+` → R1 → `VBAT`; pin 2 → `GND`. Check your battery's lead polarity, as it isn't standardized |
| R1 | 0 Ω 0805 (or 2-pin 2.54 mm jumper footprint) | `BAT+` → `VBAT`; lift to insert a meter (Mod M0) |
| SW1, SW2 (optional) | Tiny tactile switches | SW1 `IO0` → `GND` (BOOT), SW2 `RESET` → `GND` |
| TP1–TP10 | Test pads | `3V3`, `VBAT`, `GND`, `VBUS`, `IO43`, `IO44`, `ESP_BOOT`, `ESP_RST`, `IMU_INT`, `IO2` |

### 4.10 Bill of Materials

| Ref | Qty | Value / part | Package | Notes |
| :--- | :---: | :--- | :--- | :--- |
| U1 | 1 | Unexpected Maker OMGS3 | Castellated module | |
| U2 | 1 | CEVA BNO086 (or BNO085) | LGA-28, 5.2 × 3.8 mm | BNO086 halves wake-on-motion current; verify driver first |
| U3 | 1 | TI LP5813ADRRR | WSON-12, 3 × 3 mm | Or `LP5813AYBHR` DSBGA-12 |
| U5 | 1 | ST USBLC6-2SC6 | SOT-23-6 | |
| U6 | 1 | TI DRV2605L | VSSOP-10 or DSBGA | Haptic driver; decoupling per datasheet |
| U7 | 0–1 | Analog Devices MAX98357A | WLP or TQFN 3 × 3 mm | Optional speaker amplifier; decoupling per datasheet |
| D1–D4 | 1–4 | Common-anode RGB LED, e.g. Kingbright APTF1616SEEZGKQBKC | 1.6 × 1.6 mm | On the flex strip; verify common anode |
| Y1 | 1 | 32.768 kHz, 12.5 pF, ±20 ppm | 3.2 × 1.5 mm | e.g. Abracon ABS07 |
| L1 | 1 | 1 µH, Isat ≥ 1.8 A | 2016 / 2520 | e.g. Murata DFE201610E-1R0M |
| C1, C2, C3 | 3 | 100 nF X7R 10 V | 0402 | |
| C4 | 1 | 1 µF X5R 10 V | 0402 | |
| C5, C6 | 2 | 18 pF C0G (match Y1) | 0402 | |
| C7 | 1 | 10 µF X5R 10 V | 0603 | LP5813 VIN |
| C8 | 1 | 22 µF X5R 10 V | 0805 | LP5813 VOUT (0805 for DC-bias derating) |
| R1 | 1 | 0 Ω | 0805 | Current-measurement link |
| R3–R9 | 7 | 10 kΩ 1 % | 0402 | BNO pull-ups |
| R10, R13 | 2 | 100 kΩ | 0402 | LP5813 `EN` and `FB_EN` pull-downs |
| R12 | 0–1 | Per MAX98357A `SD_MODE` table | 0402 | Only with U7 |
| R14, R15 | 2 | 5.1 kΩ 1 % | 0402 | USB-C CC |
| SJ1 | 1 | Solder jumper (open) | — | `IO11` ↔ BNO `BOOTN` |
| J1 | 1 | USB-C 16-pin receptacle | SMD | |
| J2 | 1 | JST-PH 2-pin or pads | SMD | |
| J3 | 1 | 4 pads or 4-pin 0.5 mm FPC | — | Shaft flex |
| SW1, SW2 | 0–2 | Tactile switch | SMD | Optional |
| M1 | 1 | LRA, coin or bar | — | Resonance and rated voltage go into the DRV2605L calibration |
| LS1 | 0–1 | Microspeaker, ≈ 11 × 15 × 3 mm, 8 Ω | — | Optional; needs a sound port and a sealed back volume |
| Flex | 1 | 2-layer polyimide strip, 4 traces | ≈ 3 mm wide | Carries D1–D4 |

### 4.11 Layout & Mechanical Rules

* **Board shape:** long and narrow to fit the handle bore (≈ 12–14 mm wide, set by the 10 mm OMGS3 plus routing). Order along the board from pommel to shaft: **J1 USB-C → LS1/U7 speaker (if fitted) → J2 battery → U3/L1 LED driver + U6 haptic driver → U2 IMU → U1 OMGS3 → antenna end (toward the shaft)**.
* **Antenna:** no copper, components or ground pour under or within ≈ 10 mm around the OMGS3 antenna end (ideally the antenna overhangs the board end). Run the shaft flex (J3) out along one side, ≥ 5 mm laterally from the antenna.
* **IMU:** near the mechanical center of a rigid section, away from the board edge, the LRA, the speaker and L1. No vias or traces under the LGA. +X arrow on the silkscreen pointing toward the pommel.
* **LP5813:** short `SW`–L1–`VIN` loop; C7/C8 right at their pins; thermal pad stitched to the ground plane; keep the switching node away from the IMU and crystal (datasheet §9.4).
* **Crystal:** Y1 and C5/C6 within a few mm of BNO pins 26/27, guarded by ground, no other traces between.
* **USB:** D+/D− as a short, roughly matched pair; U5 right next to J1.
* **Haptic and speaker outputs:** short, wide `OUT+`/`OUT−` pairs from U6 and U7 to their pads, away from the IMU and the crystal (class-D and H-bridge switching edges).
* **Ground:** one solid ground layer (2-layer: bottom pour; 4-layer preferred if the fab cost is acceptable).
* **Test access:** R1 and TP pads reachable with the board installed if possible.

### 4.12 Bring-Up Checklist

1. Before fitting the battery: VBUS → `5V` pad works (OMGS3 charge LED behavior), `3V3` present, no shorts.
2. Flash firmware over USB-C (SW1/SW2 or TP_BOOT/TP_RST if auto-download fails).
3. Log shows `MAX17048 initialized`, `LP5813 ready (addr 0x50, 4 RGB LED(s), VOUT 4500 mV, ...)`, and the BNO08x init lines.
4. LED colors: with the status lights on (`CONFIG_WAND_STATUS_LIGHTS`), check each state (Section 6.2) on every LED; then cast a spell and check its effect runs from D4 up to D1 (Section 6.1). A wrong color on one LED means a swapped cathode on the flex.
5. Tune `CONFIG_WAND_LP5813_DC_{RED,GREEN,BLUE}` so the recording white looks white.
6. Haptics: run the DRV2605L's auto-calibration with the chosen LRA's rated voltage, overdrive clamp and resonance (datasheet "Auto Calibration"), and keep the results it reports for the firmware's driver.
7. Deep-sleep current with a meter in place of R1 (Mod M0): target ≈ 80–90 µA (BNO086). `FB_EN` must read LOW.
8. Wake on motion: lay the wand down anywhere for > 15 s, then pick it up; it wakes to `SETTLING` → `IDLE`.

---

## 5. Physical Wand Construction

1. **IMU rigidly near the upper handle / balance point**, never loose or out near a flexible tip. Align the BNO's +X axis toward the pommel (`WAND_SHAFT_AXIS = (-1, 0, 0)`); keep skew under 2–3° or update `WAND_SHAFT_AXIS_*` in `main/gesture_normalize.h`.
2. **Grip:** a clear bolster or pommel so users hold the same region. Roll is canceled by the 2D tip normalizer.
3. **RF:** ≥ 10 mm of non-conductive material around the OMGS3 antenna end; no foil, metal trim or conductive paint. Battery in the lower handle, OMGS3 antenna end toward the shaft.
4. **LEDs (custom PCB):** shaft flex along one side of a hollow channel, LEDs behind frosted windows; a frosted tip diffuser over D1. A light-pipe shaft (D1 in the handle, translucent shaft) needs no wires in the shaft.
5. **Service:** USB-C exposed through a removable pommel cap for charging, logs and calibration.

---

## 6. Feedback: Light, Vibration & Sound

Like a wand in the films, a cast has one of three outcomes, and in everyday use the wand is otherwise dark ([main/spell_feedback.h](../main/spell_feedback.h); the reasons are in [spell_detection_design.md §9](spell_detection_design.md#9-feedback-what-a-cast-looks-and-feels-like)):

* **Effect:** a recognized spell plays a short animation and vibration of its own. The spell acts on the house (Home Assistant), not on the wand, so the effect is the spell *leaving* the wand: it runs from the hand (D4) up to the tip (D1).
* **Fizzle:** a deliberate cast the wand couldn't read (the model's best guess is a spell, but not surely enough) gives dim sputtering sparks at the tip and a weak buzz, so the user knows to try again (`WAND_FIZZLE`).
* **Nothing:** anything that wasn't a cast: moving into position, handling, motions the model calls "not a spell", or captures too short or too small.

While an effect or vibration plays the detector doesn't arm: the motor shakes the IMU, and the user is watching.

### 6.1 Effects and Signals (everyday use)

| What happened | Light | Vibration |
| :--- | :--- | :--- |
| **Expecto Patronum** | Silver light gathers up the shaft, swells at the tip, fades (1.8 s) | Rising |
| **Avada Kedavra** | One hard green flash down the whole shaft, fading from the hand first (0.6 s) | One strong jolt |
| **Arresto Momentum** | Blue pulses from the tip, further and further apart (1.35 s) | Pulses that slow down and weaken |
| **Alohomora** | A gold glow climbs to the tip (0.9 s) | Two clicks as the lock opens |
| **Petrificus Totalus** | Icy light snaps on along the whole shaft, holds rigid, cuts off (0.75 s) | One firm buzz |
| **Specialis Revelio** | Violet and gold sparkles climb the shaft and settle into a gold tip (1.3 s) | Two light ticks |
| **Fizzle** | A few dim orange sparks sputter at the tip and die (0.7 s) | Weak sputter |
| **Couldn't reach the house** (Home Assistant offline or the send failed) | Two slow blue blinks at the tip, after the spell's effect | None |
| **Battery low** | Blinking yellow while the wand settles after a pickup | — |
| **Battery empty** | A few red blinks on wake, then dark (Section 7, Tier 3) | — |
| **Setup: Wi-Fi portal open** | Slow blue breathing | — |
| **Setup: IMU calibration** | Purple pulse; a green flash and a tick per pose; steady purple = lay it flat | Tick per pose, long buzz at the end |

Effects are drawn for four positions along the shaft. Builds with fewer LEDs fold the lower positions onto their last LED, so a one-LED build (the prototype's onboard LED, or the light-pipe variant) shows each effect at the tip. The effects and their vibration patterns are tables in [main/spell_feedback.cpp](../main/spell_feedback.cpp).

### 6.2 Status Lights (data collection and debugging)

Capture builds (`WAND_CAPTURE_MODE 1`) and builds with `WAND_STATUS_LIGHTS` show the detector's state, in traffic-light colors: **yellow = wait, green = ready or it worked, red = it didn't work**, plus white while recording. Success and failure also differ in pattern (one long flash, two quick blinks), so they can be told apart without seeing red and green.

| Wand State | LED Pattern | Meaning |
| :--- | :--- | :--- |
| **Off (deep sleep, or on a table)** | Off (`0 µA` asleep) | Asleep; wakes when picked up |
| **Not ready (`SETTLING`, `COOLDOWN`)** | Dim steady yellow | Wait: hold it still (~180 ms), pointing forward (within the aiming cone, −45° to +65°). Also after a spell that ended pointing outside the cone until the wand is brought back, after one that hit the 3 s limit, and while an effect plays |
| **Not ready, battery low ($\le$ `WAND_BATTERY_LOW_PCT`, 15 %)** | Blinking yellow | Wait, and charge the wand soon (shown with the status lights off too) |
| **Ready (`IDLE`)** | Dim steady green (~8 % duty) | Cast a spell |
| **Recording (`ACTIVE`)** | Steady bright white | Recording; hold still to finish the spell |
| **Caught** (capture builds) | One bright green flash | The capture reached the PC or the data-collection server |
| **Not caught** | Two quick red blinks | Too short, too small, cut off by the 3 s limit, or couldn't be sent |

### 6.3 Haptics: Why a DRV2605L and an LRA on the Custom PCB

The prototype drives a coin **ERM** (a motor spinning an off-centre weight) from a MOSFET with PWM (Section 2.3). That's enough to try the patterns, but an ERM takes tens of milliseconds to spin up and as long to coast down, so crisp clicks and ticks smear into buzzes. The firmware starts soft steps with a short full-strength kick; it can't stop the motor any faster than coasting, because braking needs the motor driven backwards, which a single MOSFET can't do.

The custom PCB uses an **LRA** (a mass on a spring, driven back and forth at its resonance, as in phones) with a **TI DRV2605L** driver (Section 4.7). An LRA starts and stops in a few milliseconds, but only if it's driven well:

* It must be driven with AC **at its resonant frequency**, which varies from part to part and with mounting and temperature. The DRV2605L measures the actuator's back-EMF and tracks the resonance continuously (*auto-resonance*).
* For crisp effects the drive must **overdrive** at the start and **brake** at the end by driving against the motion until it stops, judged from the back-EMF. TI calls this closed loop *Smart-Loop*.

Driving an LRA from the ESP32-S3 directly would need an H-bridge plus an analog front end to sense the back-EMF between drive pulses, and a control loop timed to the resonance cycle. Open loop (a fixed frequency and fixed-length braking) is possible with an H-bridge and the MCPWM peripheral, but a fixed frequency loses strength as soon as the resonance drifts, and fixed braking leaves a buzz or kicks back. That's a driver chip's whole job, so it isn't worth rebuilding. Alternatives with the same closed loop exist (other LRA drivers with auto-resonance and braking); the DRV2605L is the common, well-documented choice, and it can drive an ERM too.

**Firmware fit.** A pattern is a list of (strength, duration) steps ([main/haptic.h](../main/haptic.h)). The DRV2605L can't store waveforms of its own design: its only waveforms are a ROM library of 123 effects licensed from Immersion (one library for LRAs). TI's DRV2604L is the variant with RAM for custom waveforms instead of the library. The DRV2605L offers two ways to play a pattern:

* **Library effects in its sequencer:** up to eight slots, each an effect ID or a wait (in 10 ms steps, up to 1.27 s), started with one I2C write. The effects come with their overdrive and braking already tuned, so clicks and ticks are as crisp as the actuator allows, and the ESP32 does nothing while they play.
* **Real-time playback (RTP):** the ESP32 writes a strength to register `0x02` and the chip holds it, driving the LRA at resonance in closed loop, until the next write. This is how custom shapes are made, and it is what `haptic.cpp` already does for the ERM (a timer moves through the steps).

Every pattern except Expecto Patronum's has a close library match:

| Pattern | Steps today | DRV2605L sequence |
| :--- | :--- | :--- |
| Expecto Patronum | Rising 27 % → 100 % over 1.15 s | No match of that length (the ramp-ups are shorter): **RTP** |
| Avada Kedavra | 100 % for 130 ms | Strong Click 100 % (1), or Strong Buzz (14) |
| Arresto Momentum | 4 pulses at 100/78/59/43 %, gaps 170, 270, 420 ms | Transition Click 1–4 (58–61: 100/80/60/40 %) with waits 170, 270, 420 ms (7 slots) |
| Alohomora | Wait 450 ms, click, 110 ms, click | Wait 450, Sharp Click (4), wait 110, Sharp Click (4) |
| Petrificus Totalus | 100 % for 150 ms | Strong Buzz (14) or Buzz 1 (47) |
| Specialis Revelio | Wait 650 ms, light tick, 150 ms, light tick | Wait 650, Sharp Tick 3 (26), wait 150, Sharp Tick 3 (26) |
| Fizzle | Weak sputter (35/27/24 %) | Transition Click 4 (61), wait 60, Transition Click 5 (62), wait 80, Transition Click 5 (62) |
| Calibration | Tick per pose, long buzz at the end | Sharp Tick 1 (24); 750 ms Alert (15) |

**Recommendation:** use the library for the clicks, ticks and jolts, where TI's tuned braking is the reason for the chip, and RTP for Expecto Patronum's swell. The datasheet gives no lengths for most effects, so check each sequence against its light animation on the bench. Each pattern in [main/spell_feedback.cpp](../main/spell_feedback.cpp) would then carry both forms: its steps for the prototype's ERM, and its sequence for the DRV2605L, with no sequence meaning "play the steps by RTP". The DRV2605L backend will be written when the LRA is chosen and can be felt.

### 6.4 Sound: Optional Speaker

The wand can carry a small speaker for spell sounds (Section 4.8): a **phone-style microspeaker** (≈ 11 × 15 × 3 mm, or 8–15 mm round) and a **MAX98357A** I2S class-D amplifier, which needs no audio codec or master clock and runs straight from the battery.

* **What it can play:** in a ≈ 1 cc back volume a microspeaker this size resonates around 800 Hz, so chimes, sparkles, whooshes and voices work; deep booms don't.
* **Power:** ≈ 150 mA while playing at a moderate volume (estimate), only during effects; `FB_EN` LOW shuts the amplifier down otherwise.
* **The IMU:** the game rotation vector ignores the magnetometer, so the speaker's magnet doesn't matter; its vibration does, and is covered by the pause during effects.
* **Sounds:** make them or license them; don't take them from the films.
* **Instead:** Home Assistant can play a spell's sound on the room's speakers (an automation on the spell event), which needs no hardware but arrives later than the wand's own effect.

The firmware has no sound backend yet; the footprint is on the PCB so it can be added.

### `menuconfig` → Magic Wand Hardware

| Option | Default | Meaning |
| :--- | :--- | :--- |
| `WAND_LED_BACKEND` | `LP5813` | `OMGS3_ONBOARD` (prototype), `NONE`, `GPIO_PWM` (plain LEDs on GPIOs via LEDC PWM; see Section 2.3) or `LP5813` (custom PCB). If the LP5813 doesn't answer on I2C, the firmware logs a warning, drives EN LOW and continues |
| `WAND_ONBOARD_LED_BRIGHTNESS` | 50 | `OMGS3_ONBOARD` brightness, percent of each state color |
| `WAND_ONBOARD_LED_ORDER` | GRB | `OMGS3_ONBOARD` color byte order (GRB or RGB) |
| `WAND_LED_R/G/B_GPIO` | 1 / 2 / 11 | `GPIO_PWM` pins |
| `WAND_LED_ACTIVE_LOW` | n | `GPIO_PWM` polarity (n = pin HIGH lights the LED) |
| `WAND_LP5813_EN_GPIO` | 1 | Must be an RTC GPIO (held LOW in deep sleep) |
| `WAND_LP5813_I2C_ADDR` | `0x50` | `0x50`/`0x54`/`0x58`/`0x5C` for variants A/B/C/D |
| `WAND_LP5813_LED_COUNT` | 4 | Populated RGB LEDs (= TCM scans); each is lit 1/N of the time |
| `WAND_LP5813_BOOST_MV` | 4500 | LED supply; green/blue need up to ≈ 4.0 V at 20 mA plus ≈ 0.2 V headroom |
| `WAND_BATTERY_LOW_PCT` | 15 | On battery at or below this charge, the yellow "not ready" light blinks instead of glowing steadily |
| `WAND_BATTERY_SHUTDOWN_PCT` | 5 | Low-battery shutdown at or below this charge, on battery only (Section 7, Tier 3) |
| `WAND_BATTERY_SHUTDOWN_MV` | 3300 | Also shut down below this cell voltage, in case the fuel gauge's estimate is off for the cell |
| `WAND_BATTERY_CHECK_INTERVAL_MIN` | 60 | How often a sleeping wand wakes to check the battery; also the longest wait before a shut-down wand on USB power comes back on |
| `WAND_LP5813_MAX_CURRENT_51MA` | n | Sink range 25.5 mA (n) or 51 mA (y) |
| `WAND_LP5813_DC_RED/GREEN/BLUE` | 200 / 160 / 200 | Peak current per color (value/255 × range); average = peak / N. Also the white balance |
| `WAND_HAPTIC_GPIO` | 7 | Prototype ERM MOSFET gate (PWM); `-1` if no motor is fitted |
| `WAND_HAPTIC_PULSE_MS` | 40 | Calibration tick length; spell vibrations are patterns in `spell_feedback.cpp` |

### `menuconfig` → Magic Wand Feedback

| Option | Default | Meaning |
| :--- | :--- | :--- |
| `WAND_FIZZLE` | y | A cast the recognizer thinks is probably a spell, but not surely enough, fizzles |
| `WAND_STATUS_LIGHTS` | n | Show the status lights (Section 6.2) in recognize builds too; capture builds always show them |

**Implementation notes (`main/led_status.cpp`, `main/haptic.cpp`):**
* **Layers:** an effect animation over a flash notification over a long-running mode (portal, calibration) over the base state. Status states light every LED the same; effects set each LED.
* **LP5813:** EN HIGH → wait 2 ms → `chip_en = 1` → `Dev_Config_0` (boost VOUT code `(mV − 3000)/100` in bits 5:1, max-current bit 0) → `Dev_Config_1` (`led_mode` = N scans in bits 6:4) → `Dev_Config_12 = 0x0B` → update command `0x55` → read `config_err_status` (`0x300`) → enable the 3N dots (`led_en_1/2`) → per-dot current (`0x034`…) → PWM (`0x044`…) per state. Registers `0x1xx`–`0x3xx` use I2C address base+1…+3. Before deep sleep: PWM 0, `chip_en = 0`, EN LOW + `gpio_hold_en()`. EN is exempt from light-sleep pad isolation (otherwise the pull-down would shut the chip off and wipe its registers).
* **`GPIO_PWM`:** three LEDC channels on the RC_FAST clock with `LEDC_SLEEP_MODE_KEEP_ALIVE`, so glows stay steady through Auto Light-Sleep; pins driven LOW and held before deep sleep.
* **`OMGS3_ONBOARD`:** RMT bytes encoder on `IO35` (0.1 µs ticks, WS2812B timings, 300 µs latch gap). The channel is enabled only for each ≈ 30 µs frame, because an enabled RMT channel holds a PM lock that blocks Auto Light-Sleep. `IO34` (drive strength 3) goes HIGH, then 1 ms later the color is sent; dark states drop `IO34` instead of sending black, and unchanged colors aren't resent.
* With any other backend the onboard WS2812B (`IO34`/`IO35`) is driven and held LOW. Before deep sleep both pins are driven LOW and held in every case.
* **Haptic (ERM):** LEDC timer 1 / channel 3 (timer 0 and channels 0–2 are the `GPIO_PWM` LEDs'), 20 kHz on the RC_FAST clock, 8-bit. Pattern steps run from an `esp_timer`; a step below full strength that starts the motor begins with a 15 ms full-strength kick. Light sleep is blocked only while a pattern plays; before deep sleep the gate is driven LOW and held.

---

## 7. Wi-Fi-Only Power Management

### Tier 1: Awake & In-Hand
* **IMU at 100 Hz:** `rv_game`, `linear_accelerometer`, `cal_gyro` at 100 Hz plus `stability_classifier` on-change (≈ 300 reports/s) over 3 MHz SPI on Core 1. The gyro-based fusion draws ≈ 10–11 mA in the BNO085 itself (datasheet Fig. 6-17), the largest awake load besides Wi-Fi.
* **Core 1 is for the IMU and the spell detector; all networking runs on core 0** with Wi-Fi: the lwIP stack (`CONFIG_LWIP_TCPIP_TASK_AFFINITY_CPU0`), the MQTT client (`CONFIG_MQTT_USE_CORE_0`) and the collector link (pinned in `collector_link.cpp`). Unpinned, they could run on core 1 at or above the BNO08x driver (priority 5) and `gesture_task` (4). Up to 2.4.5 they were, and while the collector link's TLS handshake ran after a wake (about a second of CPU), the wand lost every IMU reading for 1.2–1.3 s (see *Wake to armed* below).
* **DFS + `VBUS`-gated Auto Light-Sleep:** `CONFIG_PM_ENABLE`, `CONFIG_PM_DFS_INIT_AUTO`, tickless idle, `CONFIG_ESP_WIFI_SLP_IRAM_OPT`, `CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION`. `main/main.cpp` initializes peripherals, exempts the active BNO085 (`IO4/5/6/10/12/13/14`), I2C (`IO8/9`), LED (`IO34/35` + LP5813 EN or `GPIO_PWM` pins; a lit onboard LED stays lit) and haptic (`IO7`) pins from light-sleep isolation, then calls `esp_pm_configure(160/40 MHz, light_sleep = !VBUS)`.
* **Wi-Fi:** `WIFI_PS_MAX_MODEM`, `listen_interval = 3` (≈ 1 mA idle associated).
* **LED task** sleeps on `portMAX_DELAY` during static states.
* **Telemetry:** battery + RSSI on wake, on spell casts, and at most every 5 minutes; MQTT keepalive 120 s.

### Tier 2: Lying Still Anywhere → Wake-on-Motion Deep Sleep
There's no stand or off switch: the wand can be laid down in any position, and this is its "off".

Target: **≈ 150–170 µA** (prototype after Mods M1/M3), **≈ 80–90 µA** (custom PCB with BNO086).

1. **Trigger:** 15 s of continuous `ON_TABLE`, in either mode. It doesn't sleep while the setup portal is open, an update is arriving, it is on USB power with "Web access on USB power" on, or it is streaming to the collector. It was 45 s until 2.4.8, and that wait was most of each pickup: the power log showed a typical pickup awake 50–60 s, 45 s of it lying on the table, ≈ 10 mAh a day at 15 pickups. On the final board, asleep at ≈ 0.1 mA, that would be most of the daily drain. In hand the wand never sleeps, and once put down it usually stays down for minutes to hours, so the shorter wait costs little. Firmware flushes queued events and final telemetry, caches BSSID/channel in RTC memory, stops Wi-Fi, then:
   * `led_status_power_off()`: LP5813 PWM 0, `chip_en = 0`, EN LOW (0.1 µA) and held, or `GPIO_PWM` pins LOW and held; OMGS3 WS2812B pins LOW and held.
   * `haptic_power_off()`: gate LOW and held.
   * `battery_fg_prepare_deep_sleep()`: MAX17048 `HIBRT = 0xFFFF` (forced hibernate, 3 µA). `battery_fg_init()` restores `0x8030` on wake.
2. **BNO wake source (≈ 0.13 mA BNO085 / 0.06 mA BNO086):** `enter_wake_on_motion_sleep()` disables the 100 Hz reports, enables the accel-only stability detector with `wakeupEnabled`/`alwaysOnEnabled`, puts the hub in SH-2 sleep, and drains SHTP until `HINTN` stays HIGH for 50 ms.
3. **Pins latched:** `CS`/`RST`/`WAKE` HIGH, **`SCLK`/`MOSI` HIGH and `MISO` pulled up** (Mod M4), all with `gpio_hold_en()`; `gpio_deep_sleep_hold_en()`; EXT0 wake on `IO14` LOW with the RTC pull-up; `esp_deep_sleep_start()`.
4. **Wake:** `HINTN` LOW → boot → `gpio_deep_sleep_hold_dis()`, `release_bno_deep_sleep_holds()` → re-init. Static IP + RTC-cached BSSID fast scan hides reconnect behind the 180 ms settle and the cast.

**Wake to armed.** In December 2026, after a night on the table, the wand took 3 s or more from being picked up to turning green. A video of a pickup and the boot records ([Measuring Wake Time](build_and_test.md#measuring-wake-time)) split that time into three parts. How long the wand had slept made no difference: timer wakes after 3 s and after 1 h both reached "could arm" at 330 ms.

| Cause | Cost | What was done (firmware) |
| :--- | :--- | :--- |
| The BNO085's wake-on-motion detector notices the lift and wakes the chip | ≈ 0.7 s (from the video) | Nothing yet. Its configuration record (FRS `0xED85`) has never been written, so the factory defaults apply; a smooth straight lift doesn't wake it at all. A more sensitive setting would cost false wakes (battery), so it is left until there's a reason |
| IMU readings lost for 1.2–1.3 s, starting just after the broker connected: networking ran on core 1 (above) | Hid the stability class and the stillness until ≈ 2.1 s | Networking pinned to core 0 (2.4.6). The wake traces have no gaps since |
| The BNO085's gravity estimate restarts at the wake and takes 2.5–3.5 s to catch up with the pickup, so the linear acceleration reads 1–4 m/s² with the hand still (the rotation is right) | Arming waited for it: 2.3–3.6 s | Until the linear acceleration has once settled, the spell detector judges motion by rotation alone (2.4.6, [Spell Detection §7](spell_detection_design.md#7-positioning-moves)) |

Picked up the same way, the wand now arms 0.8–1.3 s after the wake instead of 2.3–3.6 s. A wake trace (`tools/wake_trace.py`) of each pickup shows the IMU's readings for the first 5 s.

Also found on the way: after a restart the BNO085 reports no stability class for the first ≈ 1.4 s, and the wand used to treat "unknown" as "in hand", so it could arm lying on the table. Since 2.4.3 it arms only once the BNO085 classes it as in hand (stationary, stable or motion).

**Internal RAM.** The wake trace cost more than it showed. In 2.4.5–2.4.6 its two buffers (≈ 12.5 KB of readings, ≈ 17 KB of message) sat in internal RAM all the time, and that left ≈ 10 KB free, 2.8 KB at the lowest. Wi-Fi, the encrypted links and the task stacks need internal RAM; PSRAM doesn't count for them. So in the next recording session the link to the collector dropped 17–63 ms after every reconnect, as soon as the readings started streaming, and every capture failed to send (two red blinks). 2.4.0 had run at 23.5 KB lowest. In 2.4.7 the trace takes PSRAM, only after a pickup, and gives it back once sent. The big fixed buffers live in PSRAM too (`CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY` with `EXT_RAM_BSS_ATTR`: the IMU ring, 25 KB, and the gesture windows, 52 KB; the same setting moves Wi-Fi's and lwIP's fixed data, ≈ 12 KB). Internal RAM now has ≈ 140 KB free, 113 KB at the lowest, while streaming. The collector warns when the wand reports less than 15 KB at its lowest (`LOW_RAM_BYTES` in `collector/hub.py`), so the next squeeze shows up as a warning, not as lost captures.
5. **Battery check:** a timer also wakes the wand every `WAND_BATTERY_CHECK_INTERVAL_MIN` (60 min). `battery_guard_early_boot()` reads the fuel gauge before anything else starts or any pin hold is released and, if the battery is fine, goes straight back to sleep with the IMU untouched. Each check is a short boot with no Wi-Fi, ≈ 2–3 µA averaged over the hour (estimate). If the battery is low, the wand shuts down (Tier 3).

### Tier 3: Low-Battery Shutdown
On battery, when the fuel gauge reads **≤ `WAND_BATTERY_SHUTDOWN_PCT` (5 %)** or the cell is **below `WAND_BATTERY_SHUTDOWN_MV` (3.3 V)**, the wand shuts down instead of running the cell flat. It is checked at every boot or wake (before Wi-Fi starts), on every battery-check wake, and once a minute while awake (two low readings in a row, never mid-spell or during a firmware update).

1. The LED blinks red for 1 s, then goes dark; Wi-Fi stops and the LED, haptic motor and fuel gauge are powered down as in Tier 2.
2. The BNO goes into SH-2 sleep with **every sensor off**, including the wake sensor, so moving the wand doesn't wake it. Its pins are latched as in Tier 2.
3. Only the battery-check timer wakes the ESP32-S3. The USB sense pin (`IO33`) is not an RTC GPIO and can't wake it, so each timer wake looks for USB power: none → straight back to sleep; USB connected → normal boot. Charging itself starts as soon as USB is connected, but the wand may take up to one check interval to come back on.

Remaining drain: the ESP32-S3 in deep sleep (8 µA), the fuel gauge (3 µA), the BNO asleep, the battery checks and, on the prototype, the Adafruit board's LED and LDO unless removed (M1/M3). Measure it with M0. The cell's own protection circuit remains the last line of defense.

---

## 8. Low-Power Modifications & Measurements

Do **M0** first. M1–M3 apply to the **Adafruit breakout prototype**; the custom PCB simply leaves those parts out.

### Deep-Sleep Current Budget

| Source | Adafruit as-is | Adafruit + M1/M3 | Custom PCB + BNO086 | Reference |
| :--- | ---: | ---: | ---: | :--- |
| IMU stability detector | 130 µA | 130 µA | **60 µA** | Datasheet Fig. 6-17 / 6-18 |
| Adafruit green `on` LED | **≈ 300–1500 µA** | 0 | — | M1 |
| Adafruit AP2112K LDO | **≈ 55 µA** | 0 | — | M3 |
| `P0`/`P1` pull-downs | 0 (none, measured) | 0 | — | M2 |
| ESP32-S3 deep sleep (EXT0) | 8 µA | 8 µA | 8 µA | ESP32-S3 datasheet Table 5-10 |
| OMGS3 NCP167 LDO | low µA | low µA | low µA | |
| MAX17048 (forced hibernate) | 3 µA | 3 µA | 3 µA | M5 |
| LED driver | 0 (none) | 0 (none) | 0.1 µA | LP5813 shutdown |
| **Total** | **≈ 0.5–1.8 mA** | **≈ 150–170 µA** | **≈ 80–90 µA** | |
| **Table time on 500 mAh** | **≈ 1.5–5 weeks** | **≈ 100 days** | **≈ 6 months** | |

### M0. Measure Deep-Sleep Current (prerequisite)
1. USB **disconnected**. Meter in series with the battery: `BAT+` → `A`/`mA` jack → `COM` → `VBAT` (on the custom PCB, lift R1 and clip across its pads).
2. **Jumper the meter while booting**: boot/Wi-Fi peaks of 100–400 mA blow the µA fuse and brown out through the burden resistance.
3. Leave the wand still for > 15 s (inference mode) until it sleeps, remove the jumper, read mA → µA.
4. Re-fit the jumper before picking it up.

### M1. Remove the Adafruit Green `on` LED (≈ 0.3–1.5 mA) — prototype
The `on` LED (top-left, next to the STEMMA QT connector) is lit whenever the board has power, and this revision has no cut jumper. After First Power-On Verification, remove the 0603 LED (or its resistor) with an iron and a large solder blob, two irons, hot air (300–330 °C, shield the BNO085), or flush cutters as a last resort. Verify it stays dark, the IMU still initializes, and M0 drops.

### M2. `P0`/`P1` Pull-Down Check — the breakout has none
Red probe on `GND` / black on `P0` or `P1` → 6.7 kΩ; reversed → `0L` (open). A resistor reads the same both ways; a one-way reading is the BNO085's ESD diode being forward-biased. Continuity/beep mode can't detect a 10 kΩ resistor at all (it beeps only below ≈ 30–50 Ω), so always use Ω or diode mode.

### M3. Remove the Adafruit AP2112K LDO and Bridge `VIN` ↔ `3Vo` (≈ 55 µA) — prototype, optional
The SOT-23-5 marked `G3P` (AP2112K-3.3) draws ≈ 55 µA (80 µA max) around the clock; back-feeding `3Vo` doesn't stop that. Remove it (hot air, low-melt alloy, or snip the legs), bridge the adjacent `VIN` and `3Vo` header pins, and label the breakout **3.3 V ONLY**.

### M4. Hold the BNO SPI Lines in Deep Sleep — firmware
`latch_bno_pins_for_deep_sleep()` drives `SCLK` (`IO4`) and `MOSI` (`IO6`) HIGH and enables a pull-up on `MISO` (`IO5`), all with `gpio_hold_en()`, so no BNO input floats mid-rail. This matters on the custom PCB, which has no breakout pull-ups. `release_bno_deep_sleep_holds()` releases them before the SPI bus is re-initialized.

### M5. Force MAX17048 Hibernate Before Deep Sleep — firmware
`battery_fg_prepare_deep_sleep()` writes `HIBRT (0x0A) = 0xFFFF` (3 µA, still gauging); `battery_fg_init()` restores `0x8030`. Never use the MAX17048 `SLEEP` mode (it stops gauging).

### M6. EXT1 Instead of EXT0 — not worth it
Only 8 µA → 7 µA (ESP32-S3 Table 5-10), and you lose the RTC pull-up on `IO14`.

### Changes That Look Useful but Aren't

| Idea | Why not |
| :--- | :--- |
| Move SPI to IO MUX pins `IO10–13` | No speed or sleep-current difference at 3 MHz; costs pins |
| Remove OMGS3 red/yellow LEDs or the `VBUS` divider | All powered from USB `5V`, never from the battery |
| Power-gate the IMU | It must stay powered for wake-on-motion |
| Addressable LEDs with a power switch | More parts and current; plain RGB + LP5813 does the same for 0.1 µA |

---

## 9. BNO085 Calibration Architecture (CEVA / Hillcrest Doc 1000-4044)

Dynamic calibration is intentionally **disabled during normal runtime** (`bno08x_set_cal_config(0)` and `bno08x_set_dcd_autosave(false)`; the driver sends both again if the BNO085 ever resets) so mid-spell step corrections never distort gestures. Stationary gyroscope zero-rate bias still updates automatically whenever the wand rests, and Game Rotation Vector ignores the magnetometer so household magnetic interference has no effect.

Calibrate the assembled wand with the guided procedure in [Setup & Configuration §3](setup_and_configuration.md#3-bno085-imu-calibration-guided). It starts automatically on the first pickup until it has succeeded, or from the **Calibrate IMU** button in Home Assistant.
