# Training & Home Assistant Deployment Guide

This guide covers the path from captures to a wand in daily use: capturing data, training and exporting the INT8 TensorFlow Lite model, flashing it, and wiring up Home Assistant automations.

There are two ways to capture data:
* **The data-collection app** ([data_collection.md](data_collection.md)) for many people over several sessions. It records the whole IMU stream with a labelled timeline, from which training data will be extracted (§10 there, still to build). This is the main source.
* **The capture server** on a PC on the same network ([capture_server.py](../tools/capture_server.md)), for quick captures by one person. Part A describes it; its output is the folder layout the training script reads today.

The spells are defined once, in [collector/static/spells.json](../collector/static/spells.json): Expecto Patronum, Avada Kedavra, Arresto Momentum, Alohomora, Petrificus Totalus and Specialis Revelio. Why these six is in [spell_detection_design.md §8](spell_detection_design.md#8-spell-vocabulary).

---

## Part A: Capturing Training Data

### What a Capture Holds (and Why)
Training data is expensive to collect, so each capture keeps everything needed to reuse it after the firmware changes. A capture is one JSON file (format 2):

* **Raw IMU readings** from 1 s before the trigger to the end of the spell, at 100 Hz: the BNO08x's sample time, linear acceleration, calibrated gyro, game rotation vector, its accuracy, the stability class and the report sequence number (a gap means a lost report).
* **The wand's result:** `status` (`ok`, `too_short`, `arc_too_small`), `cut_off` (the spell hit the 3 s limit, so its end may be missing), the 64×4 normalized spell, duration, arc and scale, and which raw readings the normalizer was given (`norm_start`, `norm_count`, `onset_idx`).
* **Identity and settings:** firmware version and ELF SHA-256, device ID, the IMU's part number, firmware version and calibration result, and every segmentation and normalizer setting.
* **Added by the capture server:** label, subject, casting hand, session, notes, time and the repository's git revision.

Training recomputes the features from the raw readings with the PC build of the wand's own normalizer ([main/gesture_normalize.cpp](../main/gesture_normalize.cpp) compiled into `build-host/wand_normalize.dll` by `test/run_host_tests.ps1`; [training/wand_capture.py](../training/wand_capture.py) loads it). A change to the normalizer or its settings only means rerunning training, not capturing again. Segmentation can also be redone offline within the raw window.

### A.1 Prepare the Wand & Capture Server
1. Build the PC normalizer once (and after any change to `main/gesture_normalize.cpp`): `.\test\run_host_tests.ps1`. The capture server uses it to check every capture.
2. Run the guided IMU calibration (Home Assistant **Calibrate IMU** button, [Setup §3](setup_and_configuration.md#3-bno085-imu-calibration-guided)). Its result is recorded in each capture.
3. Flash the wand in capture mode (`#define WAND_CAPTURE_MODE 1` in `main/main.cpp`), and enter the PC's address as the **Training Capture Server IP** in the wand's setup portal. Capture mode sends spells to your PC instead of Home Assistant and turns on the status lights; Home Assistant diagnostics and deep sleep keep working. On USB power the wand stays awake; on battery it deep-sleeps after 15 s on the table and wakes when picked up, so pick it up a moment before casting.
4. Allow TCP port `5000` through your PC firewall (and any inter-VLAN firewall rule if the wand sits on a separate IoT subnet).
5. Activate your Python venv and start the capture server:
   ```bash
   python tools/capture_server.py
   ```
6. Enter a subject identifier (e.g., `01`), the casting hand, optional session notes, and the first label: a spell's id from `spells.json` (`expecto_patronum`, `avada_kedavra`, `arresto_momentum`, `alohomora`, `petrificus_totalus`, `specialis_revelio`) or `negative`.

### A.2 Recording & Visual Quality Control
After each cast the capture plots immediately: the normalized 2D spell, its 4 model input channels, and the raw motion energy with the trigger marked and the part given to the normalizer shaded. Check that the shaded part covers the whole stroke. Each cast also prints a check line:
* **`PC normalizer: matches`**: the PC computes the same features from the raw readings as the wand did. A `MISMATCH` means the PC library is out of date (rebuild it) or the wand and PC code differ; stop and fix it before capturing more.
* **`timing 100 Hz, worst gap 10 ms`**: the raw readings are evenly spaced. `LOST REPORTS` or a `GAP` means readings were dropped.

Inspect the spell before accepting:
* Press **`y`** (or `Enter`) to save to `data/raw/subjectXX/gesture_<label>/recNNNN.json`.
* Press **`n`** to discard messy, clipped, or accidental casts.
* Press **`l`** to switch to the next label without restarting the script.
* Press **`q`** to quit.

Casts the wand rejected (too short, or too little tip movement) plot too and are saved without asking to `data/raw/subjectXX/rejected/`, so threshold changes can later be checked against real casts. Training never uses them. More options are in [the capture server's page](../tools/capture_server.md).

### A.3 Dataset Collection Protocol
Because the 64×4 arc-length normalizer removes roll, yaw, speed, and vigor variance, you need far fewer captures than raw-IMU models: **quality and diversity matter more than sheer volume**.

* **Per spell:** capture **30–50 clean reps** per spell across **2–3 subjects** (or across 3+ separate sessions if training solo, using different `subject01`, `subject02`, `subject03` IDs so validation splits cleanly by session).
* **Deliberate variation:** between every 5 reps, rotate the wand in your hand, face a different wall, sit vs. stand, and alternate between brisk wrist flicks and larger arm sweeps.
* **Critical: the `negative` class.** Record **2–3× more `negative` samples** (~80–120 total) than any single spell. Include:
  * picking the wand up off a table and setting it down;
  * moving into position before a spell and lowering the wand after one (the commonest false trigger, [spell_detection_design.md §7](spell_detection_design.md#7-positioning-moves));
  * walking across the room with the wand in hand, and handing it to another person;
  * fidgeting, tapping and aborted half-spells;
  * deliberate shapes that aren't spells, such as a heart, a figure 8 or a house.
* **Retired spells:** folders of spells dropped from the list (`gesture_lumos`, `gesture_nox`, `gesture_expelliarmus`, `gesture_wingardium_leviosa`) train as `negative`. Keep them.
* **Reshaped spells:** spell list 3 (December 2026) changed the shapes of Avada Kedavra, Alohomora and Petrificus Totalus so every spell starts at the bottom ([spell_detection_design.md §8](spell_detection_design.md#8-spell-vocabulary)). Captures in `data/raw` don't record which list they were cast from, so move any `gesture_avada_kedavra`, `gesture_alohomora` or `gesture_petrificus_totalus` captures made before then into `gesture_negative`, or delete them; otherwise the old shapes train as the new spells. Sessions from the data-collection app do record the list, and extraction handles them ([data_collection.md §10](data_collection.md#10-extraction-recordings-to-training-and-tuning-data)).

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
   * Loads every capture under `gesture_*` folders and recomputes its `64 × 4` features from the raw readings with the PC build of the wand's normalizer (`--wand-features` uses the ones the wand computed instead).
   * Maps each folder's label to its class with [training/spells.py](../training/spells.py): `negative` is class 0, the spells follow in the order of `spells.json`, which is the firmware's `GestureType` order ([main/data_types.h](../main/data_types.h); a host test checks they match). Retired spells map to class 0; unknown labels are skipped with a message.
   * Performs a **subject-disjoint train/validation split** (preventing personal-cadence leakage).
   * Applies physics-valid 2D augmentations ($\pm 15^\circ$ rotation, $0.8\text{x}\text{--}1.25\text{x}$ X/Z aspect stretch, endpoint trim jitter, light noise), and **never** mirrors X or Z.
   * Trains a compact `[1, 64, 1, 4]` depthwise-separable Conv2D network for ESP-NN SIMD.
   * Prints validation accuracy and the **confusion matrix** on unaugmented real captures.
   * Exports a full-integer INT8 `.tflite` file (`training/magic_wand_int8.tflite`) and **overwrites `main/model.cpp`** with the updated `g_model[]` C++ array.

2. **Check the confusion matrix before deploying:**
   * Target **>95% validation accuracy** across the spells.
   * If two spells confuse each other, inspect their saved 2D plots to check the recorded strokes were consistent. If they still confuse each other, replace the weaker spell, after screening the replacement with [spell_vocabulary.py](../tools/spell_vocabulary.md).
   * Make sure `negative` samples are almost never classified as a spell: a false spell is much more disruptive than an occasional missed cast.

---

## Part C: Deploying for Live Home Assistant Use

### C.1 Switch Firmware to Inference Mode & Flash
1. Open `main/main.cpp` and set:
   ```cpp
   #define WAND_CAPTURE_MODE 0
   ```
2. Verify your MQTT broker URI and credentials are configured in the wand's setup portal (`MagicWand-Setup-XXXX`, [Setup §2A](setup_and_configuration.md#a-wi-fi-setup-portal-magicwand-setup-xxxx)). They are stored in NVS and persist across flashes unless you run `idf.py erase-flash` or erase the `nvs` partition.
3. Rebuild and flash:
   ```bash
   idf.py build
   idf.py -p COMx flash monitor
   ```
   For a wand you give away, build the retail image instead ([build_retail.ps1](../tools/build_retail.md)).
4. Confirm in the serial log:
   * `inference_task: TFLM ready: input [1 x 64 x 1 x 4], type=int8`
   * `ha_task: MQTT connected` and discovery published.

### C.2 Verify Home Assistant Auto-Discovery
In Home Assistant, go to **Settings → Devices & Services → MQTT → Devices → Magic Wand**. You should see:
* **`event.magic_wand_spell`** (MQTT `event` entity listing all spell `event_types`)
* **`sensor.magic_wand_battery`** (battery %)
* **`sensor.magic_wand_wifi_rssi`** (Wi-Fi signal strength in dBm)

Each recognized spell is published as an event whose `event_type` is the spell's id (`expecto_patronum`, `avada_kedavra`, ...). Because it is an **MQTT `event` entity**, casting the same spell twice in a row fires your automation both times.

### C.3 Example Home Assistant Automations

A spell acts on the house, not on the wand, and the wand can't know the house's state. So:
* **Set a state; never toggle one.** "Lights off", "music paused", "blinds open": then a repeated cast, or one the wand recognized by mistake, does no harm.
* **Keep costly actions behind a condition.** Unlocking a door or disarming an alarm should need more than a wave of the wand: a condition such as someone being home, or a confirmation on a phone.
* The wand plays the spell's effect as soon as it recognizes the spell. If it can't reach Home Assistant, it blinks blue twice afterwards.

In `automations.yaml`:

```yaml
alias: "Wand — Avada Kedavra (Living Room Lights Off)"
triggers:
  - trigger: state
    entity_id: event.magic_wand_spell
conditions:
  - condition: template
    value_template: "{{ trigger.to_state.attributes.event_type == 'avada_kedavra' }}"
actions:
  - action: light.turn_off
    target:
      area_id: living_room
mode: single
```

```yaml
alias: "Wand — Arresto Momentum (Pause the Music)"
triggers:
  - trigger: state
    entity_id: event.magic_wand_spell
conditions:
  - condition: template
    value_template: "{{ trigger.to_state.attributes.event_type == 'arresto_momentum' }}"
actions:
  - action: media_player.media_pause
    target:
      area_id: living_room
mode: single
```

```yaml
alias: "Wand — Alohomora (Open the Blinds)"
triggers:
  - trigger: state
    entity_id: event.magic_wand_spell
conditions:
  - condition: template
    value_template: "{{ trigger.to_state.attributes.event_type == 'alohomora' }}"
actions:
  - action: cover.open_cover
    target:
      area_id: living_room
mode: single
```

The `state` trigger also fires when the entity becomes unavailable and comes back; the `event_type` condition filters those out. Home Assistant can also play a spell's sound on the room's speakers from the same trigger.

### C.4 Tuning Live Recognition & Power Behavior
* **Too many false spells:** raise `CONFIDENCE_THRESHOLD` (default `0.85f`) or `MARGIN_THRESHOLD` (default `0.30f`) in `main/inference_task.cpp`, and add more real-world `negative` captures. Detector settings such as `STILL_MS` are tuned from recorded sessions with [tune_detection.py](../tools/tune_detection.md).
* **Too many fizzles:** a fizzle means the model's best guess was a spell, but not surely enough. More captures of that spell help most; `WAND_FIZZLE` (`menuconfig` → Magic Wand Feedback) turns the fizzle off.
* **Crisp spells rejected:** lower `MIN_GESTURE_ARC_RAD` slightly in `main/gesture_normalize.h` (default `0.35f` rad, ~20°), and make sure you hold still ~180 ms after picking the wand up so it arms before casting. In everyday use the wand is dark; to see when it is armed, turn on `WAND_STATUS_LIGHTS` (`menuconfig` → Magic Wand Feedback).
* **Light & deep sleep:** unplug USB-C so the wand runs on battery (`VBUS=0`, enabling auto light-sleep), then leave it stationary on a table for 15 seconds to verify it enters deep sleep and wakes cleanly when picked up.
