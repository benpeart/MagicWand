# Tools

Developer scripts in this folder, one page each. Run them from the repository root. The Python tools need the venv from [Setup §1C](../docs/setup_and_configuration.md#c-python-environment-live-2d-visualizer-capture--ml-training); the PowerShell tools run in any PowerShell.

| Tool | What it's for | Used in |
| :--- | :--- | :--- |
| [capture_server.py](capture_server.md) | Receives captures from a wand on the same network, plots each cast and saves training captures | [Build & Test §3](../docs/build_and_test.md#3-live-2d-visual-verification---verify-only), [Training Part A](../docs/training_and_deployment.md#part-a-capturing-training-data) |
| [tune_detection.py](tune_detection.md) (with `detector.py`) | Replays recorded sessions through the spell detector and searches for better settings | [Spell Detection §7](../docs/spell_detection_design.md#7-positioning-moves) |
| [spell_vocabulary.py](spell_vocabulary.md) (with `spell_candidates.json`) | Screens spell shapes against each other and against recorded handling | [Spell Detection §8](../docs/spell_detection_design.md#8-spell-vocabulary) |
| [upload_firmware.ps1](upload_firmware.md) | Uploads a build to a wand over Wi-Fi and reports what it ends up running | [Firmware Updates](../docs/ota_updates.md) |
| [build_retail.ps1](build_retail.md) | Builds the retail firmware into `build-retail/` | [Build & Test §2](../docs/build_and_test.md#retail-build) |
| [deploy_collector.ps1](deploy_collector.md) | Copies the data-collection server to the home server and restarts it | [collector/README.md](../collector/README.md) |
| [boot_timing.py](boot_timing.md) | Measures how long the wand takes to wake, over many sleep cycles | [Build & Test §2](../docs/build_and_test.md#measuring-wake-time) |
| [wake_trace.py](boot_timing.md) | Shows the IMU readings of the first 5 s after a pickup | [Build & Test §2](../docs/build_and_test.md#measuring-wake-time) |
| [power_log.py](power_log.md) | Works out the battery drain in each state from the fuel gauge | [Build & Test §2](../docs/build_and_test.md#measuring-battery-drain) |

Training itself is in [training/](../training/) ([Training & Deployment Part B](../docs/training_and_deployment.md#part-b-training--exporting-the-int8-model)).
