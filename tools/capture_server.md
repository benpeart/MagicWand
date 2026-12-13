# capture_server.py — Capture Server

[tools/capture_server.py](capture_server.py) · [All tools](README.md)

Receives captures from a wand on the same network, plots each one, and saves the ones you accept as training data. Use it to check that spells draw cleanly before recording ([Build & Test §3](../docs/build_and_test.md#3-live-2d-visual-verification---verify-only)), and for quick captures by one person ([Training Part A](../docs/training_and_deployment.md#part-a-capturing-training-data)). For many people over several sessions, use the [data-collection app](../docs/data_collection.md) instead.

## Setup

* **Wand:** capture-mode firmware (`#define WAND_CAPTURE_MODE 1` in `main/main.cpp`), with this PC's address as the **Training Capture Server IP** in its setup portal and no data-collection server URL (a wand with one sends its captures there instead).
* **PC:** TCP port 5000 open in the firewall, and the PC build of the wand's normalizer (`.\test\run_host_tests.ps1` builds it into `build-host/`). Without it the server still runs, but can't check the captures.
* **Python:** `numpy` and `matplotlib`.

## Usage

```bash
python tools/capture_server.py                 # training capture
python tools/capture_server.py --verify-only   # plot every cast, save nothing
```

| Option | Default | Meaning |
| :--- | :--- | :--- |
| `--verify-only` | off | Plot every cast; ask nothing and save nothing |
| `--host` | `0.0.0.0` | Address to listen on |
| `--port` | `5000` | TCP port (must match the wand's setting) |

For training capture it asks for a subject (e.g. `01`), the casting hand, optional session notes and the first label: a spell's id from [spells.json](../collector/static/spells.json) or `negative`.

## What it shows

Each cast plots at once: the normalized 2D spell (green at the start to red at the end, with direction arrows), its 4 model input channels, and the raw motion energy with the trigger marked and the part given to the normalizer shaded. A check line follows:
* **`PC normalizer: matches`** (or `MISMATCH`): the PC computes the same features from the raw readings as the wand did. A mismatch means the PC library is out of date or the code differs; fix it before capturing more.
* **`timing 100 Hz, worst gap 10 ms`**: the readings are evenly spaced. `LOST REPORTS` or a `GAP` means readings were dropped.

## Keys and output

| Key | Action |
| :--- | :--- |
| `y` or `Enter` | Save to `data/raw/subjectXX/gesture_<label>/recNNNN.json` |
| `n` | Discard |
| `l` | Change the label |
| `q` | Quit |

Casts the wand rejected (too short, or too little tip movement) plot too, and are saved without asking to `data/raw/subjectXX/rejected/`, so threshold changes can be checked against real casts later. Training never uses them.

Each saved capture is format 2 ([what it holds](../docs/training_and_deployment.md#what-a-capture-holds-and-why)), with the label, subject, hand, session, notes, time and git revision added.
