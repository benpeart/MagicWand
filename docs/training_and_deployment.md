# Training & Home Assistant Deployment Guide

This guide covers the complete lifecycle: capturing a clean dataset, training and exporting the INT8 TensorFlow Lite model, flashing live inference mode, and wiring up Home Assistant automations.

---

## Part A: Capturing Training Data

### 1. Prepare the Wand & Capture Server
1. Flash the wand in capture mode (`#define WAND_CAPTURE_MODE 1` in `main/main.cpp`). Capture mode only redirects spells to your PC; Home Assistant diagnostics and deep sleep keep working. On USB power the wand stays awake; on battery it deep-sleeps after 45 s on the table and wakes when picked up, so pick it up a moment before casting.
2. Verify TCP port `5000` is allowed through your PC firewall (and any inter-VLAN firewall rule if the wand sits on a separate IoT subnet).
3. Activate your Python venv and start the capture server:
   ```bash
   python data/wifi_capture_gestures.py --host 0.0.0.0 --port 5000
   ```
4. Enter a subject identifier (e.g., `01`) and your first spell label (must match the lowercase names in `CLASS_ORDER`, e.g., `lumos`, `nox`, `avada_kedavra`, `arresto_momentum`, `aparecium`, `expecto_patronum`, `wingardium_leviosa`, `expelliarmus`, or `negative`).

### 2. Recording & Visual Quality Control
After each cast, the 2D spell shape plots immediately. Inspect it before accepting:
* Press **`y`** (or `Enter`) to save to `data/raw/subjectXX/gesture_<label>/recNNNN.csv`.
* Press **`n`** to discard messy, clipped, or accidental casts.
* Press **`l`** to switch to the next spell label without restarting the script.
* Press **`q`** to quit.

### 3. Dataset Collection Protocol (Minimizing Capture Effort)
Because the 64×4 arc-length normalizer removes roll, yaw, speed, and vigor variance, you need far fewer captures than raw-IMU models—**quality and diversity matter more than sheer volume**:

* **Per spell:** Capture **30–50 clean reps** per spell across **2–3 subjects** (or across 3+ separate sessions if training solo, using different `subject01`, `subject02`, `subject03` IDs so validation splits cleanly by session).
* **Deliberate variation:** Between every 5 reps, rotate the wand in your hand, face a different wall, sit vs. stand, and alternate between brisk wrist flicks and larger arm sweeps.
* **Critical — the `negative` class:** Record **2×–3× more `negative` samples** (~80–120 total) than any single spell. Include:
  * Picking the wand up off a table and setting it down
  * Walking across the room with the wand in hand
  * Handing the wand to another person
  * Fidgeting, tapping, and aborted half-spells

---

## Part B: Training & Exporting the INT8 Model

1. Run the training script from the repository root:
   ```bash
   python training/training_script.py \
       --data-dir data/raw \
       --aug-factor 8 \
       --epochs 60
   ```
   What this script does automatically:
   * Loads all `64 × 4` CSVs and maps folder names to the exact `GestureType` enum indices in `main/data_types.h`.
   * Performs a **subject-disjoint train/validation split** (preventing personal-cadence leakage).
   * Applies physics-valid 2D augmentations ($\pm 15^\circ$ rotation, $0.8\text{x}\text{--}1.25\text{x}$ X/Z aspect stretch, endpoint trim jitter, light noise)—**never** mirroring X or Z.
   * Trains a compact `[1, 64, 1, 4]` Depthwise-Separable Conv2D network for ESP-NN SIMD.
   * Prints validation accuracy and the **confusion matrix** on unaugmented real captures.
   * Exports a full-integer INT8 `.tflite` file (`training/magic_wand_int8.tflite`) and **overwrites `main/model.cpp`** with the updated `g_model[]` C++ array.

2. **Check the Confusion Matrix Before Deploying:**
   * Target **>95% validation accuracy** across your active spells.
   * If two spells confuse each other, inspect their saved 2D plots to verify your recorded strokes were consistent, or drop the weaker spell.
   * Ensure `negative` samples are almost never misclassified as a real spell (false positives are much more disruptive than an occasional missed cast).

---

## Part C: Deploying for Live Home Assistant Use

### 1. Switch Firmware to Inference Mode & Flash
1. Open `main/main.cpp` and set:
   ```cpp
   #define WAND_CAPTURE_MODE 0
   ```
2. Verify your MQTT broker URI and credentials are configured in the wand's setup portal (`MagicWand-Setup-XXXX`, [Setup §2A](setup_and_configuration.md#a-wi-fi-setup-portal-magicwand-setup-xxxx)) (stored in NVS; persists across flashes unless you run `idf.py erase-flash` or erase the `nvs` partition).
3. Rebuild and flash:
   ```bash
   idf.py build
   idf.py -p COMx flash monitor
   ```
4. Confirm in the serial log:
   * `inference_task: TFLM ready: input [1 x 64 x 1 x 4], type=int8`
   * `ha_task: MQTT connected` and discovery published.

### 2. Verify Home Assistant Auto-Discovery
In Home Assistant, go to **Settings → Devices & Services → MQTT → Devices → Magic Wand**. You should see:
* **`event.magic_wand_spell`** (MQTT `event` entity listing all spell `event_types`)
* **`sensor.magic_wand_battery`** (battery %)
* **`sensor.magic_wand_wifi_rssi`** (Wi-Fi signal strength in dBm)

Because spells are published as an **MQTT `event` entity**, casting *Lumos* twice in a row fires your automation both times.

### 3. Example Home Assistant Automations (`automations.yaml`)

```yaml
alias: "Wand — Lumos (Living Room Lights On / Brighten)"
triggers:
  - trigger: state
    entity_id: event.magic_wand_spell
conditions:
  - condition: template
    value_template: "{{ trigger.to_state.attributes.event_type == 'lumos' }}"
actions:
  - action: light.turn_on
    target:
      area_id: living_room
    data:
      brightness_step_pct: 25
mode: single
```

```yaml
alias: "Wand — Nox (Living Room Lights Off)"
triggers:
  - trigger: state
    entity_id: event.magic_wand_spell
conditions:
  - condition: template
    value_template: "{{ trigger.to_state.attributes.event_type == 'nox' }}"
actions:
  - action: light.turn_off
    target:
      area_id: living_room
mode: single
```

### 4. Tuning Live Recognition & Power Behavior
* **Too many false triggers:** Raise `CONFIDENCE_THRESHOLD` (default `0.85f`) or `MARGIN_THRESHOLD` (default `0.30f`) in `main/inference_task.cpp`, and add more real-world `negative` captures.
* **Crisp spells rejected:** Lower `MIN_GESTURE_ARC_RAD` slightly in `main/gesture_normalize.h` (default `0.35f` rad / ~20°) or check the LED to ensure you paused ~250 ms after pickup so the wand entered `IDLE` (armed) before casting.
* **Light & Deep Sleep verification:** Unplug USB-C so the wand runs on battery (`VBUS=0`, enabling Auto Light-Sleep), then leave the wand stationary on a table for 45 seconds in inference mode (`WAND_CAPTURE_MODE 0`) to verify it enters Deep Sleep (`LED off`) and wakes cleanly when picked up.
