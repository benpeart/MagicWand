# upload_firmware.ps1 — Uploading Firmware Over Wi-Fi

[tools/upload_firmware.ps1](upload_firmware.ps1) · [All tools](README.md)

Uploads a build to a wand over Wi-Fi and reports what it ends up running. It's quicker than USB and works with the wand sealed. How updates work (signing, the two slots, rollback) is in [Firmware Updates](../docs/ota_updates.md).

```powershell
.\tools\upload_firmware.ps1 -Wand 192.168.2.71
.\tools\upload_firmware.ps1 -Wand magic-wand -Bin build-retail\magic_wand.bin
```

| Parameter | Default | Meaning |
| :--- | :--- | :--- |
| `-Wand` | (required) | The wand's IP address or host name |
| `-Bin` | `build\magic_wand.bin` | The image to upload |
| `-Password` | asked for | The wand's setup-portal password |

VS Code task: **Upload firmware to wand (Wi-Fi)**.

**The wand must be on USB power and online, with "Web access on USB power" on** (the default). The wand only installs images built for this project and signed with your key.

What it does:
1. Reads the version inside the image, and asks the wand (`/version`) what it runs now.
2. Sends the image in one HTTP POST to `http://<wand>/update`.
3. Waits for the wand to restart, come back online and confirm the new firmware, then reports one of: done, rolled back (the new firmware couldn't get back online within 2 minutes, so the wand returned to the previous one), or didn't take over.

Errors say what to fix: a wrong password, an unreachable wand, an image the wand refused, or a wand busy with another upload. `test/test_upload_firmware.ps1` runs the script against a mock wand for each of these.

The same upload with curl, without the checks:

```powershell
curl.exe -u wand:<password> --data-binary "@build/magic_wand.bin" http://192.168.2.71/update
```
