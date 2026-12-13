# build_retail.ps1 — Building the Retail Firmware

[tools/build_retail.ps1](build_retail.ps1) · [All tools](README.md)

Builds the firmware for wands that are handed over: `sdkconfig.defaults` plus `sdkconfig.retail`, in `build-retail/` with its own `sdkconfig`, so the development build is left alone. What the retail build changes (no logging, no development features, every safety check kept) is in [Build & Test: Retail Build](../docs/build_and_test.md#retail-build).

```powershell
.\tools\build_retail.ps1           # build
.\tools\build_retail.ps1 -Clean    # discard the previous retail build first
```

VS Code task: **Build retail firmware**.

**Why a script:** the retail build needs three `idf.py` options that are easy to get wrong by hand, and a mix-up would silently build with the development settings. It also deletes `build-retail/sdkconfig` before each build, because ESP-IDF only reads the defaults files when it creates `sdkconfig`, so a kept one would drift from them. If `idf.py` isn't on the path, it loads ESP-IDF from `IDF_PATH` (default `~\esp\v5.5.1\esp-idf`).

**Then install it** over Wi-Fi with [upload_firmware.ps1](upload_firmware.md):

```powershell
.\tools\upload_firmware.ps1 -Wand <IP> -Bin build-retail\magic_wand.bin
```

or over USB, which is needed once for the silent retail bootloader:

```powershell
idf.py -B build-retail -D SDKCONFIG=build-retail/sdkconfig -p COMx flash
```

Keep `build-retail\magic_wand.elf` for every build you hand over: it decodes that build's crash reports ([Crash Reports](../docs/build_and_test.md#crash-reports)).
