# Firmware Updates over Wi-Fi (OTA)

The wand is sealed in its handle, so firmware updates come over Wi-Fi. USB is needed once, to install the partition layout that makes updates possible, and after that only for recovery.

An update is one file upload to the wand's own web server: `build/magic_wand.bin` sent to `http://<wand>/update`. You can send it two ways:

* **From a browser:** the **Firmware** section of the settings page (pick the file, press **Upload & Install**).
* **From the PC:** [`tools/upload_firmware.ps1`](../tools/upload_firmware.md), the VS Code task **Upload firmware to wand (Wi-Fi)**, or a single `curl` command.

The wand needs no extra server, manifest, router rule or Home Assistant setup. The PC (or the phone or laptop on the setup network) opens the connection, so updates work from anywhere that can already open the settings page.

The code is in `main/ota_update.cpp` (receiving, checking and flashing an image, and the first-boot check). The web server that hosts `/update` is in `main/wifi_mgr.cpp`.

## 1. How it stays safe

* **Two firmware slots.** `partitions.csv` splits the 8 MB flash into two 3 MB app slots (`ota_0`, `ota_1`). An upload is written into the slot that isn't running, so a failed or interrupted upload leaves the current firmware untouched. Today's image is about 1.2 MB, so each slot has room for more than twice that.
* **Signed images only.** Every build is signed with `secure_boot_signing_key.pem`. The wand refuses any image that isn't signed with the same key, and any image built for a different project. It checks the file type and project before erasing anything, and the signature before switching slots.
* **Password.** On the home network every page, including `/update`, needs the setup-portal password (HTTP Basic authentication; any user name). On the wand's own setup network (`MagicWand-Setup-XXXX`) no password is asked, because joining that network already needed the portal password.
* **Automatic rollback.** A new firmware starts "unconfirmed". It confirms itself only after it reconnects to Wi-Fi and (in live mode) the MQTT broker, within 2 minutes. If it can't, it switches back to the previous firmware and restarts. If it crashes or hangs, the next reset boots the previous firmware. The wand won't deep-sleep while unconfirmed, because a sleep is also a reset.
* **Power.** On the home network the web server runs only on USB power, so a flat battery can't cut a flash short, and the wand doesn't sleep on battery to wait for uploads.

Without hardware Secure Boot, the wand can always be reflashed over USB, with or without the key. Signing protects against the network, not against someone holding the wand with a cable.

## 2. One-time setup

### 2.1 Signing key

The build signs images with `secure_boot_signing_key.pem` in the project root. It is listed in `.gitignore`: **never commit it, and keep a backup** (for example in your password manager). Generate it once:

```powershell
$env:IDF_PATH="$HOME\esp\v5.5.1\esp-idf"; . "$env:IDF_PATH\export.ps1"
espsecure.py generate_signing_key --version 2 --scheme rsa3072 secure_boot_signing_key.pem
```

If the key is lost, generate a new one and flash each wand once over USB. A wand only accepts updates signed with the key of the firmware it's running.

### 2.2 Partition layout (one USB flash)

The flash holds two OTA app slots and a `coredump` partition for crash reports ([Build and Test](build_and_test.md#crash-reports)), as defined in `partitions.csv`. Only a USB flash writes the partition table, so install the firmware over USB once:

```powershell
idf.py -p COMx flash
```

`nvs` sits at ESP-IDF's default offset and size, so Wi-Fi, Home Assistant and portal settings, known access points and statistics survive the USB flash. Every later update can go over Wi-Fi. A wand whose partition table has no `coredump` partition runs normally, but *Last crash* reads `not saved (needs one USB flash)` until it gets this USB flash.

### 2.3 Wand settings

| Setting (setup portal) | Default | Meaning |
| :--- | :--- | :--- |
| Portal password | `magicwand` | Protects the settings page and uploads on the home network. **Change it.** |
| Web access on USB power | On | Keeps the web server (settings page and `/update`) running on the home network while on USB power. Off: it runs only while the setup portal is open. |

The menuconfig default is *Magic Wand Settings (defaults) → Setup portal → Web access on USB power* (`CONFIG_WAND_WEB_ON_USB`). While the web server is running on USB power, the wand doesn't deep-sleep. On battery it sleeps as usual.

## 3. Uploading a build

1. Bump the version in `version.txt` (for example `2.3.1` → `2.3.2`). It is optional, but it lets you, the script and Home Assistant (*sw_version* on the device page) tell builds apart. An upload installs whatever you send, whether it's newer, older or the same version.
2. Build: `idf.py build`.
3. Put the wand on USB power.
4. Upload it in one of these ways:

   **Browser:** open `http://<wand>/` (for example `http://192.168.2.71/` or `http://magic-wand/` if your router resolves host names), enter the portal password, expand **Firmware**, choose `build\magic_wand.bin` and press **Upload & Install**. The page shows the progress, and reloads after the restart to show the running version.

   **Script:** shows what the wand runs, uploads, waits for the restart, then reports whether the new version confirmed itself or rolled back:

   ```powershell
   .\tools\upload_firmware.ps1 -Wand 192.168.2.71
   ```

   It asks for the portal password (or pass `-Password`). Use `-Bin` to send a different file. The VS Code task **Upload firmware to wand (Wi-Fi)** runs the same script.

   **curl:**

   ```powershell
   curl.exe -u wand:<portal password> --data-binary "@build/magic_wand.bin" http://192.168.2.71/update
   ```

The upload takes 10–20 s on a good link. The wand restarts 1 s after replying.

`GET http://<wand>/version` (password required on the home network) returns what is running:

```json
{"project":"magic_wand","version":"2.3.2","partition":"ota_1","confirmed":true,"rolled_back":""}
```

`confirmed` is false during the first 2 minutes of a new firmware. `rolled_back` names the last version that failed its check, if any.

### Replies from `/update`

| Reply | Meaning |
| :--- | :--- |
| 200 "Installed x.y.z; the wand is restarting" | Success |
| 401 | Wrong or missing password |
| 409 | An upload is already in progress |
| 400 "Not an ESP32 firmware image" | Wrong file (send `build/magic_wand.bin`) |
| 400 "Image is for project ..." | A different project's firmware |
| 400 "Image size ... doesn't fit" | Empty file, or larger than a slot |
| 400 "Image rejected ..." | Corrupt, or signed with a different key |
| 400 "Upload interrupted" | The connection dropped; the running firmware is untouched |
| No connection | Not on USB power, offline, or **Web access on USB power** is off |

## 4. Troubleshooting

| Symptom | Check |
| :--- | :--- |
| Can't open the page or connect | The wand must be on USB power and online, with **Web access on USB power** on. Or open the setup portal (Home Assistant **Start WiFi setup** button) and upload over the setup network at `http://192.168.4.1/`. |
| Installs, then the old version is back | The new firmware didn't reconnect within 2 minutes, or it crashed. `/version` shows it under `rolled_back`, and the serial log shows `ota: ... rolling back`. |
| Build fails: signing key not found | Create `secure_boot_signing_key.pem` (§2.1) or restore your backup. |
