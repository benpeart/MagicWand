# Magic Wand — Hardware, Wiring, LED & Power Management Design Guide

This document is the hardware source of truth for two builds:

* **Prototype (hand-wired):** Unexpected Maker OMGS3 + Adafruit BNO085 breakout + one RGB LED driven by three MOSFETs. Sections 2–3 and 5.
* **Custom wand PCB (final):** OMGS3 module soldered to a carrier board with a BNO086 (or BNO085), a TI LP5813 LED driver for up to four RGB LEDs on a shaft flex strip, USB-C, haptic driver and a Hall-effect "stand" switch. **Section 4 is the complete schematic and netlist.** [pcb_design_prompt.md](pcb_design_prompt.md) is the prompt for laying it out.

Firmware hardware options live in `idf.py menuconfig` → **Magic Wand Hardware** ([main/Kconfig.projbuild](../main/Kconfig.projbuild)); defaults are in [sdkconfig.defaults](../sdkconfig.defaults).

---

## 1. System Summary & Pin Allocation

| Subsystem | Prototype | Custom PCB |
| :--- | :--- | :--- |
| **MCU** | Unexpected Maker OMGS3 (`ESP32-S3-PICO-1-N8R2`): 25 × 10 mm castellated module with 8 MB flash, 2 MB PSRAM, MAX17048 fuel gauge (`IO8`/`IO9`, `0x36`), LP4055A charger (≈ 330 mA), NCP167 low-Iq 3.3 V LDO, onboard WS2812B powered from `IO34` | Same module, soldered to the carrier board |
| **IMU** | Adafruit BNO085 breakout, SPI at 3 MHz | BNO086 (or BNO085) LGA-28 directly on the PCB, SPI at 3 MHz |
| **Status LEDs** | 1 plain common-anode RGB LED, 3 low-side N-MOSFETs on `IO1`/`IO2`/`IO11` (LEDC PWM) | TI **LP5813** boost + 4×3 time-multiplexed driver on the OMGS3 I2C bus, `EN` on `IO1`; 1–4 common-anode RGB LEDs on 4 shared traces, no MOSFETs or resistors |
| **Haptic (optional)** | 3 V coin motor, N-MOSFET on `IO7` | Same, on the PCB |
| **Stand switch** | Reed switch from `3V3 EN` to `GND` | DRV5032FC Hall switch (omnipolar, open-drain) on `3V3 EN` |
| **USB** | OMGUSB / "POGO YO" adapter or a USB-C breakout on the `5V`/`D-`/`D+`/`GND` pads | USB-C receptacle on the PCB with CC resistors and ESD protection |
| **Battery** | 1S LiPo, 350–600 mAh (≥ 330 mAh so the 330 mA charge current stays ≤ 1C), with its own protection circuit | Same, via JST-PH or solder pads and a removable 0 Ω current-measurement link |
| **Firmware LED backend** | `CONFIG_WAND_LED_BACKEND_GPIO_PWM` | `CONFIG_WAND_LED_BACKEND_LP5813` (default) |

### Pin Allocation (Final)

| OMGS3 pad | Location | Prototype | Custom PCB | Notes |
| :---: | :--- | :--- | :--- | :--- |
| `IO4` | Left edge (`CLK`) | BNO085 `SCL` (SPI SCLK) | BNO pin 19 `H_SCL/SCK` | Held HIGH in deep sleep |
| `IO5` | Left edge (`MI`) | BNO085 `SDA` (SPI MISO) | BNO pin 20 `H_SDA/H_MISO` | Pull-up held in deep sleep |
| `IO6` | Left edge (`MO`) | BNO085 `DI` (SPI MOSI) | BNO pin 17 `SA0/H_MOSI` | Held HIGH in deep sleep |
| `IO10` | Right edge | BNO085 `CS` | BNO pin 18 `H_CSN` | Held HIGH in deep sleep |
| `IO12` | Right edge | BNO085 `P0` | BNO pin 6 `PS0/WAKE` | Held HIGH in deep sleep |
| `IO13` | Right edge | BNO085 `RST` | BNO pin 11 `NRST` | Held HIGH in deep sleep |
| `IO14` | Right edge | BNO085 `INT` | BNO pin 14 `H_INTN` | EXT0 deep-sleep wake (active LOW) |
| `IO1` | Left edge | RGB **red** MOSFET gate | **LP5813 `EN`** (100 kΩ pull-down) | Held LOW in deep sleep |
| `IO2` | Left edge | RGB **green** MOSFET gate | Spare (test pad) | |
| `IO11` | Right edge | RGB **blue** MOSFET gate | BNO pin 4 `BOOTN` via solder jumper SJ1 (default **open**) | Optional BNO firmware update |
| `IO7` | Right edge (bottom) | Haptic MOSFET gate | Haptic MOSFET gate | Held LOW in deep sleep |
| `IO8` / `IO9` | Right edge | — (fuel gauge only) | I2C `SDA` / `SCL` to LP5813 (shared with onboard MAX17048) | OMGS3 has 10 kΩ pull-ups onboard |
| `IO3` | Left edge | Spare (strapping pin) | Spare (strapping pin), no connection | Avoid |
| `IO43` / `IO44` | Left edge (bottom) | UART0 `TX` / `RX` (unused; the console is native USB) | Test pads | Free for debugging if the console is moved back to UART |
| `IO0` | End-pad row | — | BOOT test pad / optional button | Strapping pin |
| `RESET` | End-pad row | — | RESET test pad / optional button | |
| `3V3 EN` | Left edge (top) | Reed switch to `GND` | DRV5032FC `OUT` | Pulled up onboard (100 kΩ to the battery side) |
| `IO21` / `IO33` / `IO34` / `IO35` | Internal | Fuel-gauge `ALERT` / `VBUS` sense / WS2812B `VDD` / WS2812B `DATA` | same | Onboard; `IO34`/`IO35` driven and held LOW |

### Why the BNO085 Uses `IO4/5/6` and Not the ESP32-S3 "Dedicated" SPI Pins

The ESP32-S3's SPI2 (FSPI) peripheral has fixed **IO MUX** pins: `IO10` = CS, `IO11` = MOSI, `IO12` = CLK, `IO13` = MISO (ESP32-S3 datasheet, Table 2-4). Any other pin reaches SPI2 through the **GPIO matrix**. The `CLK`/`MI`/`MO` labels on `IO4/5/6` are only the Arduino defaults, and those pins also go through the GPIO matrix.

* **Speed:** The IO MUX path only matters at SPI clocks of tens of MHz. The BNO085's SPI maximum is **3 MHz**.
* **Low-power states:** No difference. `IO0`–`IO21` are all RTC GPIOs, so every pin used here can be latched with `gpio_hold_en()` through deep sleep.
* **Pin budget:** Moving SPI to `IO10–13` would leave only `IO7` and `IO14` free on the right edge for `WAKE`, `RST` and `INT`, so nothing would be gained.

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
 │ IO10  right edge         ●─────── WHITE ───── CS ──────●  CS     top row,    pin 6     │
 │                          │                             │                               │
 │ IO12  right edge         ●─────── ORANGE ──── WAKE ────●  P0     top row,    pin 2     │
 │ IO13  right edge         ●─────── GREY ────── RST ─────●  RST    top row,    pin 4     │
 │ IO14  right edge         ●─────── PURPLE ──── INT ─────●  INT    bottom row, pin 6     │
 │                          │                             │                               │
 │                          │        rear "PS1" jumper ───●  P1     top row,    pin 3     │
 │                          │        BRIDGED with solder  │         (= HIGH via 3Vo)      │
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
    3V3 EN  [■]│── reed switch to GND                        │[■] VBAT ── LiPo (+), LED anode, motor (+)
       IO6  [■]│── BNO DI   (MOSI)               (BNO INT) ──│[■] IO14
       IO5  [■]│── BNO SDA  (MISO)               (BNO RST) ──│[■] IO13
       IO4  [■]│── BNO SCL  (SCLK)          (BNO P0/WAKE)  ──│[■] IO12
       IO3  [ ]│   spare (strap pin, avoid)  (RGB blue FET) ──│[■] IO11
       IO2  [■]│── RGB green FET gate               (BNO CS) ──│[■] IO10
       IO1  [■]│── RGB red FET gate          (fuel gauge SCL)  │[x] IO9
      IO44  [ ]│   UART RX                (fuel gauge SDA)   │[x] IO8
      IO43  [ ]│   UART TX                (haptic FET gate) ─│[■] IO7
               │              ESP32-S3-PICO-1                │
               │            [ antenna — keep clear ]         │
               └─────────────────────────────────────────────┘
   [■] used   [ ] free   [x] onboard, do not use
```

### 2.3 Prototype RGB LED (3 MOSFETs) & Haptic Motor

A **plain RGB LED** is three LED dies in one package (one common anode, one cathode per color) with **no controller inside**, so it draws **0 µA when dark**. The green and blue dies need ≈ 3.0–4.0 V, more than a 3.3 V GPIO can supply, so the common anode goes to `VBAT` and each cathode is switched by a low-side N-MOSFET. *(Don't connect the cathodes straight to GPIOs with the anode on `VBAT`: when the stand switch powers the ESP32-S3 off, battery current would flow through the LED into the unpowered chip's protection diodes.)*

```text
   VBAT ──────────────────────────────┬──────────────── common anode
                                      │
                           RGB LED  ┌─┴─────────┐
                                    │ ▼R  ▼G  ▼B│
                                    └─┬───┬───┬─┘
                                     [Rr][Rg][Rb]   series resistors
                                      │   │   │
                                      │   │   └──────────── D ┐
                                      │   └────── D ┐         Q_B
                                      └─ D ┐        Q_G       │
                                           Q_R      │         │
   IO1  ──[100 Ω]──┬── G ──────────────────┘        │         │
   IO2  ──[100 Ω]──┼───┬── G ───────────────────────┘         │
   IO11 ──[100 Ω]──┼───┼───┬── G ─────────────────────────────┘
                [100k][100k][100k]       all MOSFET sources → GND
                   │   │   │
                  GND GND GND

   Q_R/Q_G/Q_B: AO3400A (SOT-23) or any logic-level N-MOSFET.
   Rr ≈ 330 Ω (red, Vf ≈ 2.0 V)   Rg, Rb ≈ 100–150 Ω (green/blue, Vf ≈ 3.0–3.3 V)  → a few mA per color.
   Brightness changes with battery voltage (the custom PCB's LP5813 fixes that).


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

Firmware: select **`CONFIG_WAND_LED_BACKEND_GPIO_PWM`** (pins default to R=`IO1`, G=`IO2`, B=`IO11`). The LEDC runs from the RC_FAST clock in `LEDC_SLEEP_MODE_KEEP_ALIVE`, so glows stay steady through Auto Light-Sleep.

### 2.4 RGB LED Part & Plain vs. Addressable

* **Search:** *"LED RGB, common anode, SMD, 1.6 × 1.6 mm (1616 / 0606), 4-pad"*, filter **Configuration = Common Anode**. Example: **Kingbright `APTF1616SEEZGKQBKC`** (1.6 × 1.6 × 0.7 mm, water-clear; Vf at 20 mA: red 2.0 V typ / 2.5 V max, green 3.3 / 4.1 V, blue 3.3 / 4.0 V). **Confirm common-anode pinout in its package drawing before ordering**; the LP5813 matrix *requires* common-anode LEDs.
* **Avoid** *"addressable", "WS2812", "SK6812", "APA102", "integrated IC", "smart LED"*. Those draw ≈ 0.5–1 mA each even when dark.

| | Plain RGB LED (chosen) | Addressable WS2812B / SK6812 |
| :--- | :--- | :--- |
| **Current when dark** | **0 µA** (MOSFETs off) / 0.1 µA (LP5813 `EN` LOW) | ~0.5–1 mA *per pixel*, even at `RGB(0,0,0)` |
| **Supply** | `VBAT` (prototype) / LP5813 boost (PCB) | WS2812B specifies 3.5–5.3 V; a 3.3 V data line is marginal at 4.2 V |
| **Conductors to the shaft LEDs** | 4 for 1–4 RGB LEDs with the LP5813 | 3 |

---

## 3. Prototype Step-by-Step Wiring & First Power-On

> **Electrical Safety:** Disconnect USB and the LiPo before wiring. Always power BNO085 **`VIN`** from OMGS3 **`3V3`** (never **`5V`**: the breakout pulls `SCL`/`SDA` up to its supply). Verify the rear **`PS0`** jumper is **open** before connecting **`P0`** to **`IO12`**.

Keep all SPI and control leads short (`< 8–10 cm`).

1. **Rear jumpers:** `PS0` open. Bridge `PS1` with solder (or wire `P1` to `3V3`). *Verify:* continuity from `P1` to `3Vo`.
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
3. Within 1–2 s: `BNO08x quaternion valid (accuracy=...)`, then `Settled -> IDLE (armed)` after holding still for 250 ms.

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
                       │        │ 3V3 EN ◄──────┼── U4 DRV5032FC (Hall, VCC=VBAT) ◄─┤
                       │        │ IO8/IO9 I2C ──┼──────────┐                        │
                       │        │ IO1 ──────────┼── EN ──┐ │                        │
                       │        │ IO7 ──────────┼─ Q1 ─ haptic motor M1 ◄───────────┤
                       │        └───────────────┘        │ │                        │
                       │                          ┌──────┴─┴────────┐               │
                       └─────────────────────────►│ U3 LP5813 + L1  │ OUT0..3 ──► J3 shaft flex
                                                  │ boost + 4×3 TCM │             (D1–D4 RGB LEDs)
                                                  └─────────────────┘
```

### 4.2 Power Nets

| Net | Source | Loads | Notes |
| :--- | :--- | :--- | :--- |
| `VBAT` | LiPo via J2 → R1 (0 Ω, lift to measure current) | U1 `VBAT` pad, U3 `VIN`, motor M1 (+), U4 `VCC` | 3.0–4.2 V |
| `VBUS` | J1 USB-C VBUS → U5 | U1 `5V` pad (feeds the OMGS3 charger + power path) | 5 V only when USB is connected |
| `3V3` | U1 `3V3` pad (OMGS3 NCP167 LDO, 700 mA) | U2 `VDD` + `VDDIO`, all 3.3 V pull-ups | Off when the stand switch pulls `3V3 EN` LOW |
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
| `3V3 EN` (left) | `EN_3V3` | U4 `OUT`; optional reed-switch pads to `GND` |
| `IO6` (left) | `IMU_MOSI` | U2 pin 17 |
| `IO5` (left) | `IMU_MISO` | U2 pin 20 |
| `IO4` (left) | `IMU_SCK` | U2 pin 19 |
| `IO3` (left) | — | No connection (strapping pin) |
| `IO2` (left) | `SPARE_IO2` | TP_IO2 |
| `IO1` (left) | `LED_EN` | U3 pin 11 `EN`; R10 100 kΩ to `GND` |
| `IO44` / RX (left) | `UART_RX` | TP_RX |
| `IO43` / TX (left) | `UART_TX` | TP_TX |
| `VBAT` (right) | `VBAT` | Battery net |
| `IO14` (right) | `IMU_INT` | U2 pin 14; R5 10 kΩ to `3V3` |
| `IO13` (right) | `IMU_RST` | U2 pin 11; R4 10 kΩ to `3V3` |
| `IO12` (right) | `IMU_WAKE` | U2 pin 6; R3 10 kΩ to `3V3` |
| `IO11` (right) | `IMU_BOOTN_IO` | SJ1 (default open) → U2 pin 4 |
| `IO10` (right) | `IMU_CS` | U2 pin 18; R6 10 kΩ to `3V3` |
| `IO9` (right) | `I2C_SCL` | U3 pin 5 (OMGS3 has an onboard 10 kΩ pull-up) |
| `IO8` (right) | `I2C_SDA` | U3 pin 6 (OMGS3 has an onboard 10 kΩ pull-up) |
| `IO7` (right) | `HAPTIC_G` | R12 100 Ω → Q1 gate; R13 100 kΩ gate → `GND` |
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
* **EN behavior:** EN LOW = 0.1 µA shutdown with VOUT disconnected from VIN; EN HIGH with `chip_en = 0` = 26 µA standby. R10 keeps it LOW whenever the ESP32-S3 isn't driving it (boot, stand switch off).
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

### 4.7 Haptic Motor Driver

| Ref | Part | Connection |
| :--- | :--- | :--- |
| Q1 | AO3400A N-MOSFET (SOT-23) | G ← R12 ← `IO7`; S → `GND`; D → `MOTOR−` |
| R12 | 100 Ω | `IO7` → Q1 gate |
| R13 | 100 kΩ | Q1 gate → `GND` (motor off during boot/sleep/unpowered) |
| D5 | 1N4148WS or BAT54 (SOD-323) | Anode `MOTOR−`, cathode `VBAT` (flyback) |
| C11 | 100 nF (optional) | Across the motor pads (noise) |
| M1 | 3 V coin vibration motor | Pads `MOTOR+` (= `VBAT`) and `MOTOR−` |

### 4.8 Stand Switch (Magnet in the Display Stand)

| Ref | Part | Connection |
| :--- | :--- | :--- |
| U4 | **TI DRV5032FC** (SOT-23: pin 1 VCC, pin 2 OUT, pin 3 GND) — omnipolar, open-drain, 20 Hz, ≈ 1.3 µA | VCC → **`VBAT`** (must stay powered when 3V3 is off); OUT → `EN_3V3`; GND → `GND` |
| C10 | 100 nF | U4 VCC → `GND`, at the pin |
| SW3 (DNP option) | 2 pads for a glass reed switch | `EN_3V3` ↔ `GND` (alternative to U4) |

* Magnet present → OUT pulls `3V3 EN` LOW → OMGS3 regulator off → wand fully off (≈ 45 µA, mostly the OMGS3's 100 kΩ EN pull-up). The OMGS3's onboard pull-up is the open-drain pull-up, so no extra resistor is needed. See Mod M7.
* Variant choice (DRV5032 datasheet Table 4-1): FC, AJ and ZE are omnipolar open-drain; **FC** has the most sensitive threshold (4.8 mT max) and 20 Hz sampling.

### 4.9 USB-C, Battery, Buttons & Test Points

| Ref | Part | Connection |
| :--- | :--- | :--- |
| J1 | USB 2.0 Type-C receptacle, 16-pin SMD (e.g. GCT USB4105-GF-A or equivalent) | VBUS (A4/B4/A9/B9) → U5 pin 5 → `VBUS`; GND (A1/B1/A12/B12) → `GND`; D+ (A6, B6) → `USB_DP`; D− (A7, B7) → `USB_DN`; SBU NC; shell → `GND` |
| R14, R15 | 5.1 kΩ 1 % | CC1 (A5) → `GND`, CC2 (B5) → `GND` (required for USB-C chargers to supply 5 V) |
| U5 | USBLC6-2SC6 (SOT-23-6) ESD | Pin 1/6 `USB_DP`, pin 3/4 `USB_DN`, pin 5 `VBUS`, pin 2 `GND` |
| J2 | JST-PH 2-pin SMD (or 2 solder pads) | Pin 1 `BAT+` → R1 → `VBAT`; pin 2 → `GND`. Check your battery's lead polarity, as it isn't standardized |
| R1 | 0 Ω 0805 (or 2-pin 2.54 mm jumper footprint) | `BAT+` → `VBAT`; lift to insert a meter (Mod M0) |
| SW1, SW2 (optional) | Tiny tactile switches | SW1 `IO0` → `GND` (BOOT), SW2 `RESET` → `GND` |
| TP1–TP10 | Test pads | `3V3`, `VBAT`, `GND`, `VBUS`, `UART_TX`, `UART_RX`, `ESP_BOOT`, `ESP_RST`, `IMU_INT`, `SPARE_IO2` |

### 4.10 Bill of Materials

| Ref | Qty | Value / part | Package | Notes |
| :--- | :---: | :--- | :--- | :--- |
| U1 | 1 | Unexpected Maker OMGS3 | Castellated module | |
| U2 | 1 | CEVA BNO086 (or BNO085) | LGA-28, 5.2 × 3.8 mm | BNO086 halves wake-on-motion current; verify driver first |
| U3 | 1 | TI LP5813ADRRR | WSON-12, 3 × 3 mm | Or `LP5813AYBHR` DSBGA-12 |
| U4 | 1 | TI DRV5032FCDBZR | SOT-23 | |
| U5 | 1 | ST USBLC6-2SC6 | SOT-23-6 | |
| Q1 | 1 | AO3400A | SOT-23 | |
| D1–D4 | 1–4 | Common-anode RGB LED, e.g. Kingbright APTF1616SEEZGKQBKC | 1.6 × 1.6 mm | On the flex strip; verify common anode |
| D5 | 1 | 1N4148WS / BAT54 | SOD-323 | Motor flyback |
| Y1 | 1 | 32.768 kHz, 12.5 pF, ±20 ppm | 3.2 × 1.5 mm | e.g. Abracon ABS07 |
| L1 | 1 | 1 µH, Isat ≥ 1.8 A | 2016 / 2520 | e.g. Murata DFE201610E-1R0M |
| C1, C2, C3, C10, C11 | 5 | 100 nF X7R 10 V | 0402 | |
| C4 | 1 | 1 µF X5R 10 V | 0402 | |
| C5, C6 | 2 | 18 pF C0G (match Y1) | 0402 | |
| C7 | 1 | 10 µF X5R 10 V | 0603 | LP5813 VIN |
| C8 | 1 | 22 µF X5R 10 V | 0805 | LP5813 VOUT (0805 for DC-bias derating) |
| R1 | 1 | 0 Ω | 0805 | Current-measurement link |
| R3–R9 | 7 | 10 kΩ 1 % | 0402 | BNO pull-ups |
| R10, R13 | 2 | 100 kΩ | 0402 | LP5813 EN and Q1 gate pull-downs |
| R12 | 1 | 100 Ω | 0402 | Q1 gate |
| R14, R15 | 2 | 5.1 kΩ 1 % | 0402 | USB-C CC |
| SJ1 | 1 | Solder jumper (open) | — | `IO11` ↔ BNO `BOOTN` |
| J1 | 1 | USB-C 16-pin receptacle | SMD | |
| J2 | 1 | JST-PH 2-pin or pads | SMD | |
| J3 | 1 | 4 pads or 4-pin 0.5 mm FPC | — | Shaft flex |
| SW1, SW2 | 0–2 | Tactile switch | SMD | Optional |
| SW3 | 0 | Reed switch pads | — | DNP alternative to U4 |
| M1 | 0–1 | 3 V coin vibration motor | — | Optional |
| Flex | 1 | 2-layer polyimide strip, 4 traces | ≈ 3 mm wide | Carries D1–D4 |

### 4.11 Layout & Mechanical Rules

* **Board shape:** long and narrow to fit the handle bore (≈ 12–14 mm wide, set by the 10 mm OMGS3 plus routing). Order along the board from pommel to shaft: **J1 USB-C → J2 battery → U4 Hall → U3/L1 LED driver + Q1 haptic → U2 IMU → U1 OMGS3 → antenna end (toward the shaft)**.
* **Antenna:** no copper, components or ground pour under or within ≈ 10 mm around the OMGS3 antenna end (ideally the antenna overhangs the board end). Run the shaft flex (J3) out along one side, ≥ 5 mm laterally from the antenna.
* **IMU:** near the mechanical center of a rigid section, away from the board edge, the motor, L1 and the stand magnet location. No vias or traces under the LGA. +X arrow on the silkscreen pointing toward the pommel.
* **LP5813:** short `SW`–L1–`VIN` loop; C7/C8 right at their pins; thermal pad stitched to the ground plane; keep the switching node away from the IMU and crystal (datasheet §9.4).
* **Crystal:** Y1 and C5/C6 within a few mm of BNO pins 26/27, guarded by ground, no other traces between.
* **USB:** D+/D− as a short, roughly matched pair; U5 right next to J1.
* **Ground:** one solid ground layer (2-layer: bottom pour; 4-layer preferred if the fab cost is acceptable).
* **Hall sensor:** against the board edge or face closest to where the stand magnet sits.
* **Test access:** R1 and TP pads reachable with the board installed if possible.

### 4.12 Bring-Up Checklist

1. Before fitting the battery: VBUS → `5V` pad works (OMGS3 charge LED behavior), `3V3` present, no shorts.
2. Flash firmware over USB-C (SW1/SW2 or TP_BOOT/TP_RST if auto-download fails).
3. Log shows `MAX17048 initialized`, `LP5813 ready (addr 0x50, 4 RGB LED(s), VOUT 4500 mV, ...)`, and the BNO08x init lines.
4. LED colors: check each state (Section 5) on every LED. A wrong color on one LED means a swapped cathode on the flex.
5. Tune `CONFIG_WAND_LP5813_DC_{RED,GREEN,BLUE}` so `SPELL_OK` white looks white.
6. Deep-sleep current with a meter in place of R1 (Mod M0): target ≈ 80–90 µA (BNO086).
7. Stand: magnet present → ≈ 45 µA and the wand is off; removed → it boots.

---

## 5. Physical Wand Construction

1. **IMU rigidly near the upper handle / balance point**, never loose or out near a flexible tip. Align the BNO's +X axis toward the pommel (`WAND_SHAFT_AXIS = (-1, 0, 0)`); keep skew under 2–3° or update `WAND_SHAFT_AXIS_*` in `main/gesture_normalize.h`.
2. **Grip:** a clear bolster or pommel so users hold the same region. Roll is canceled by the 2D tip normalizer.
3. **RF:** ≥ 10 mm of non-conductive material around the OMGS3 antenna end; no foil, metal trim or conductive paint. Battery in the lower handle, OMGS3 antenna end toward the shaft.
4. **LEDs:** shaft flex (or 4 enamelled wires for the prototype) along one side of a hollow channel, LEDs behind frosted windows; a frosted tip diffuser over D1. A light-pipe shaft (D1 in the handle, translucent shaft) needs no wires in the shaft.
5. **Stand magnet:** a small neodymium disc in the stand where the handle's Hall sensor (or reed switch) rests. Test the switching distance before gluing.
6. **Service:** USB-C exposed through a removable pommel cap for charging, logs and calibration.

---

## 6. LED Feedback & Firmware Configuration

| Wand State | LED Pattern | User Meaning |
| :--- | :--- | :--- |
| **Off (on stand / deep sleep)** | Off (`0 µA`) | Sleeping or switched off |
| **Waking / `SETTLING`** | Soft brief warm fade-in | Felt pickup; hold steady ~250 ms |
| **Armed & Ready (`IDLE`)** | Dim steady warm-white (~8 % duty) | Ready to cast a spell |
| **Casting (`ACTIVE`)** | Brightening cyan-white pulse | Actively recording spell motion |
| **Spell Accepted & Sent** | Crisp bright cyan-white flash (500 ms) + haptic pulse | Home Assistant event dispatched |
| **Rejected / Unknown** | Two quick dim amber blinks | Spell unrecognized; try again |
| **Wi-Fi Provisioning AP** | Slow blue breathing | SoftAP captive portal active |
| **BNO085 Calibration** | Magenta pulse | One-time accel + gyro DCD calibration |
| **Low Battery ($\le 15\%$)** | Brief red double-flash on wake | Time to recharge |

All LEDs show the same color (`led_status_set()` writes every populated LED).

### `menuconfig` → Magic Wand Hardware

| Option | Default | Meaning |
| :--- | :--- | :--- |
| `WAND_LED_BACKEND` | `LP5813` | `NONE`, `GPIO_PWM` (prototype) or `LP5813` (custom PCB). If the LP5813 doesn't answer on I2C, the firmware logs a warning, drives EN LOW and continues |
| `WAND_LED_R/G/B_GPIO` | 1 / 2 / 11 | Prototype MOSFET gates |
| `WAND_LED_ACTIVE_LOW` | n | Prototype PWM polarity |
| `WAND_LP5813_EN_GPIO` | 1 | Must be an RTC GPIO (held LOW in deep sleep) |
| `WAND_LP5813_I2C_ADDR` | `0x50` | `0x50`/`0x54`/`0x58`/`0x5C` for variants A/B/C/D |
| `WAND_LP5813_LED_COUNT` | 4 | Populated RGB LEDs (= TCM scans); each is lit 1/N of the time |
| `WAND_LP5813_BOOST_MV` | 4500 | LED supply; green/blue need up to ≈ 4.0 V at 20 mA plus ≈ 0.2 V headroom |
| `WAND_LP5813_MAX_CURRENT_51MA` | n | Sink range 25.5 mA (n) or 51 mA (y) |
| `WAND_LP5813_DC_RED/GREEN/BLUE` | 200 / 160 / 200 | Peak current per color (value/255 × range); average = peak / N. Also the white balance |
| `WAND_HAPTIC_GPIO` | 7 | `-1` if no motor is fitted |
| `WAND_HAPTIC_PULSE_MS` | 40 | Pulse on accepted spell |

**Implementation notes (`main/led_status.cpp`):**
* **LP5813:** EN HIGH → wait 2 ms → `chip_en = 1` → `Dev_Config_0` (boost VOUT code `(mV − 3000)/100` in bits 5:1, max-current bit 0) → `Dev_Config_1` (`led_mode` = N scans in bits 6:4) → `Dev_Config_12 = 0x0B` → update command `0x55` → read `config_err_status` (`0x300`) → enable the 3N dots (`led_en_1/2`) → per-dot current (`0x034`…) → PWM (`0x044`…) per state. Registers `0x1xx`–`0x3xx` use I2C address base+1…+3. Before deep sleep: PWM 0, `chip_en = 0`, EN LOW + `gpio_hold_en()`. EN is exempt from light-sleep pad isolation (otherwise the pull-down would shut the chip off and wipe its registers).
* **Prototype:** three LEDC channels on the RC_FAST clock with `LEDC_SLEEP_MODE_KEEP_ALIVE`; gates driven LOW and held before deep sleep.
* The onboard OMGS3 WS2812B (`IO34`/`IO35`) is always driven and held LOW.

---

## 7. Wi-Fi-Only Power Management

### Tier 1: Awake & In-Hand
* **IMU at 100 Hz:** `rv_game`, `linear_accelerometer`, `cal_gyro` at 100 Hz plus `stability_classifier` on-change (≈ 300 reports/s) over 3 MHz SPI on Core 1. The gyro-based fusion draws ≈ 10–11 mA in the BNO085 itself (datasheet Fig. 6-17), the largest awake load besides Wi-Fi.
* **DFS + `VBUS`-gated Auto Light-Sleep:** `CONFIG_PM_ENABLE`, `CONFIG_PM_DFS_INIT_AUTO`, tickless idle, `CONFIG_ESP_WIFI_SLP_IRAM_OPT`, `CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION`. `main/main.cpp` initializes peripherals, exempts the active BNO085 (`IO4/5/6/10/12/13/14`), I2C (`IO8/9`), LED (`IO34/35` + LP5813 EN or prototype gates) and haptic (`IO7`) pins from light-sleep isolation, then calls `esp_pm_configure(160/40 MHz, light_sleep = !VBUS)`.
* **Wi-Fi:** `WIFI_PS_MAX_MODEM`, `listen_interval = 3` (≈ 1 mA idle associated).
* **LED task** sleeps on `portMAX_DELAY` during static states.
* **Telemetry:** battery + RSSI on wake, on spell casts, and at most every 5 minutes; MQTT keepalive 120 s.

### Tier 2: On Table → Wake-on-Motion Deep Sleep
Target: **≈ 150–170 µA** (prototype after Mods M1/M3), **≈ 80–90 µA** (custom PCB with BNO086).

1. **Trigger:** 45 s of continuous `ON_TABLE` (inference mode only). Firmware flushes queued events and final telemetry, caches BSSID/channel in RTC memory, stops Wi-Fi, then:
   * `led_status_power_off()`: LP5813 PWM 0, `chip_en = 0`, EN LOW (0.1 µA) and held, or prototype gates LOW and held; OMGS3 WS2812B pins LOW and held.
   * `haptic_power_off()`: gate LOW and held.
   * `battery_fg_prepare_deep_sleep()`: MAX17048 `HIBRT = 0xFFFF` (forced hibernate, 3 µA). `battery_fg_init()` restores `0x8030` on wake.
2. **BNO wake source (≈ 0.13 mA BNO085 / 0.06 mA BNO086):** `enter_wake_on_motion_sleep()` disables the 100 Hz reports, enables the accel-only stability detector with `wakeupEnabled`/`alwaysOnEnabled`, puts the hub in SH-2 sleep, and drains SHTP until `HINTN` stays HIGH for 50 ms.
3. **Pins latched:** `CS`/`RST`/`WAKE` HIGH, **`SCLK`/`MOSI` HIGH and `MISO` pulled up** (Mod M4), all with `gpio_hold_en()`; `gpio_deep_sleep_hold_en()`; EXT0 wake on `IO14` LOW with the RTC pull-up; `esp_deep_sleep_start()`.
4. **Wake:** `HINTN` LOW → boot → `gpio_deep_sleep_hold_dis()`, `release_bno_deep_sleep_holds()` → re-init. Static IP + RTC-cached BSSID fast scan hides reconnect behind the 250 ms settle and the cast.

### Tier 3: On the Stand → Fully Off
The stand magnet trips the Hall switch (or reed), pulling `3V3 EN` LOW: ESP32-S3, IMU and LED driver lose power. Remaining ≈ **45 µA** (≈ 40 µA through the OMGS3's 100 kΩ EN pull-up + ≈ 3 µA fuel gauge + ≈ 1.3 µA Hall): about 9–12 months on 500 mAh. Lifting the wand cold-boots in ≈ 0.5–1 s.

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
| MAX17048 (forced hibernate) | 3 µA | 3 µA | 3 µA | M5 (implemented) |
| LED driver / MOSFETs | 0 | 0 | 0.1 µA | LP5813 shutdown |
| Hall switch | — | — | ≈ 1.3 µA | DRV5032FC |
| **Total** | **≈ 0.5–1.8 mA** | **≈ 150–170 µA** | **≈ 80–90 µA** | |
| **Table time on 500 mAh** | **≈ 1.5–5 weeks** | **≈ 100 days** | **≈ 6 months** | |

### M0. Measure Deep-Sleep Current (prerequisite)
1. USB **disconnected**. Meter in series with the battery: `BAT+` → `A`/`mA` jack → `COM` → `VBAT` (on the custom PCB, lift R1 and clip across its pads).
2. **Jumper the meter while booting**: boot/Wi-Fi peaks of 100–400 mA blow the µA fuse and brown out through the burden resistance.
3. Leave the wand still for > 45 s (inference mode) until it sleeps, remove the jumper, read mA → µA.
4. Re-fit the jumper before picking it up.

### M1. Remove the Adafruit Green `on` LED (≈ 0.3–1.5 mA) — prototype
The `on` LED (top-left, next to the STEMMA QT connector) is lit whenever the board has power, and this revision has no cut jumper. After First Power-On Verification, remove the 0603 LED (or its resistor) with an iron and a large solder blob, two irons, hot air (300–330 °C, shield the BNO085), or flush cutters as a last resort. Verify it stays dark, the IMU still initializes, and M0 drops.

### M2. `P0`/`P1` Pull-Down Check — ✅ Done, no pull-downs
Red probe on `GND` / black on `P0` or `P1` → 6.7 kΩ; reversed → `0L` (open). A resistor reads the same both ways; a one-way reading is the BNO085's ESD diode being forward-biased. Continuity/beep mode can't detect a 10 kΩ resistor at all (it beeps only below ≈ 30–50 Ω), so always use Ω or diode mode.

### M3. Remove the Adafruit AP2112K LDO and Bridge `VIN` ↔ `3Vo` (≈ 55 µA) — prototype, optional
The SOT-23-5 marked `G3P` (AP2112K-3.3) draws ≈ 55 µA (80 µA max) around the clock; back-feeding `3Vo` doesn't stop that. Remove it (hot air, low-melt alloy, or snip the legs), bridge the adjacent `VIN` and `3Vo` header pins, and label the breakout **3.3 V ONLY**.

### M4. Hold the BNO SPI Lines in Deep Sleep — ✅ Implemented
`latch_bno_pins_for_deep_sleep()` now drives `SCLK` (`IO4`) and `MOSI` (`IO6`) HIGH and enables a pull-up on `MISO` (`IO5`), all with `gpio_hold_en()`, so no BNO input floats mid-rail. This matters on the custom PCB, which has no breakout pull-ups. `release_bno_deep_sleep_holds()` releases them before the SPI bus is re-initialized.

### M5. Force MAX17048 Hibernate Before Deep Sleep — ✅ Implemented
`battery_fg_prepare_deep_sleep()` writes `HIBRT (0x0A) = 0xFFFF` (3 µA, still gauging); `battery_fg_init()` restores `0x8030`. Never use the MAX17048 `SLEEP` mode (it stops gauging).

### M6. EXT1 Instead of EXT0 — not worth it
Only 8 µA → 7 µA (ESP32-S3 Table 5-10), and you lose the RTC pull-up on `IO14`.

### M7. Stand "Off" Switch on `3V3 EN` (≈ 80–170 µA → ≈ 45 µA on the stand)
* **What remains when off:** the OMGS3 schematic pulls `EN` up through **100 kΩ to the battery side**, so holding it LOW draws ≈ 37–42 µA, plus ≈ 3 µA fuel gauge and ≈ 1.3 µA Hall. *(Replacing that 0402 resistor on the OMGS3 with 1–4.7 MΩ would cut this to a few µA, but it's fine rework on a tiny module.)*
* **Trade-off:** lifting off the stand is a cold boot (≈ 0.5–1 s plus a full Wi-Fi reconnect; RTC-cached BSSID is lost). BNO calibration lives in its own flash, so nothing else is lost. USB charging still works with EN LOW.
* **Prototype:** glass reed switch across `3V3 EN`–`GND` (sleeve in heat-shrink; glass can crack if dropped).
* **Custom PCB:** DRV5032FC (Section 4.8): `VCC` → **`VBAT`**, `OUT` → `3V3 EN`, 100 nF at VCC.
* **Verify:** on the stand → ≈ 40–50 µA; off the stand → boots to `SETTLING` → `IDLE`.

### Changes That Look Useful but Aren't

| Idea | Why not |
| :--- | :--- |
| Move SPI to IO MUX pins `IO10–13` | No speed or sleep-current difference at 3 MHz; costs pins |
| Remove OMGS3 red/yellow LEDs or the `VBUS` divider | All powered from USB `5V`, never from the battery |
| Power-gate the IMU | It must stay powered for wake-on-motion; the stand switch covers "fully off" |
| Addressable LEDs with a power switch | More parts and current; plain RGB + LP5813 does the same for 0.1 µA |

---

## 9. BNO085 Calibration Architecture (CEVA / Hillcrest Doc 1000-4044)

Dynamic calibration is intentionally **disabled during normal runtime** (`imu.dynamic_calibration_disable(BNO08xCalSel::all)` and `imu.dynamic_calibration_autosave_disable()`) so mid-spell step corrections never distort gestures. Stationary gyroscope zero-rate bias still updates automatically whenever the wand rests, and Game Rotation Vector ignores the magnetometer so household magnetic interference has no effect.

Calibrate the assembled wand with the guided procedure in [Setup & Configuration §3](setup_and_configuration.md#3-bno085-imu-calibration-guided). It starts automatically on the first pickup until it has succeeded, or from the **Calibrate IMU** button in Home Assistant.
