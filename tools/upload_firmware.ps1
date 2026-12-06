# Uploads a firmware build to a wand over Wi-Fi.
#
# Why: quicker than USB, and works with the wand sealed. It is one HTTP POST of
# build/magic_wand.bin to http://<wand>/update with the setup-portal password;
# the script adds a before/after check so you see what ends up running. The
# wand must be on USB power and online ("Web access on USB power" on). It only
# installs images built for this project and signed with your key, and returns
# to the previous firmware by itself if the new one can't get back online
# within 2 minutes. See docs/ota_updates.md.
#
# Usage:  .\tools\upload_firmware.ps1 -Wand 192.168.2.71
#         .\tools\upload_firmware.ps1 -Wand magic-wand -Bin build\magic_wand.bin
# The password is asked for unless given with -Password.
# Same upload with curl:
#   curl.exe -u wand:<password> --data-binary "@build/magic_wand.bin" http://192.168.2.71/update
param(
    [Parameter(Mandatory = $true)][string]$Wand,
    [string]$Bin = (Join-Path (Split-Path -Parent $PSScriptRoot) 'build\magic_wand.bin'),
    [string]$Password
)
$ErrorActionPreference = 'Stop'
if (-not (Test-Path $Bin)) { throw "Firmware image not found: $Bin (run idf.py build first)" }
if (-not $Password) {
    $secure = Read-Host -AsSecureString "Setup-portal password for $Wand"
    $Password = [System.Net.NetworkCredential]::new('', $secure).Password
}
$headers = @{ Authorization = 'Basic ' + [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes("wand:$Password")) }

# The version is inside the image (esp_app_desc_t.version, 48 bytes in), so the
# script can tell afterwards whether the wand runs it or rolled back.
$bytes = [IO.File]::ReadAllBytes($Bin)
$newVersion = [Text.Encoding]::ASCII.GetString($bytes, 48, 32).TrimEnd([char]0)

function Get-WandVersion([int]$Timeout) {
    Invoke-RestMethod "http://$Wand/version" -Headers $headers -TimeoutSec $Timeout
}

try {
    $before = Get-WandVersion 5
} catch {
    $code = $_.Exception.Response.StatusCode.value__
    if ($code -eq 401) { throw 'Wrong password (use the setup-portal password).' }
    throw "Can't reach http://$Wand/. The wand must be on USB power and online, with 'Web access on USB power' on."
}
Write-Host "Wand runs $($before.version) from $($before.partition); uploading $newVersion ($([math]::Round($bytes.Length / 1KB)) KB)..."

try {
    $r = Invoke-WebRequest "http://$Wand/update" -Method Post -InFile $Bin -ContentType 'application/octet-stream' `
        -Headers $headers -TimeoutSec 180
    Write-Host $r.Content.Trim()
} catch {
    $msg = if ($_.ErrorDetails.Message) { $_.ErrorDetails.Message.Trim() } else { $_.Exception.Message }
    throw "Upload failed: $msg"
}

# The new firmware must reconnect and confirm itself (or it rolls back after 2 min).
# It is always installed in the other slot, so the slot, not the version, says
# which firmware answers: rebuilding the same version is common, and the old
# firmware may still answer for a moment before it restarts.
Write-Host 'Waiting for the new firmware to come back online and confirm itself...'
Start-Sleep -Seconds 5
$deadline = (Get-Date).AddSeconds(180)
$restarted = $false
$last = $null
while ((Get-Date) -lt $deadline) {
    # Only the request goes in the try: anything thrown inside it is swallowed
    # (the wand is offline while it restarts).
    $v = $null
    try { $v = Get-WandVersion 3 } catch { $restarted = $true }
    if ($v) {
        $last = $v
        if ($v.partition -ne $before.partition -and $v.version -eq $newVersion -and $v.confirmed) {
            Write-Host "Done: the wand runs $($v.version) from $($v.partition)."
            exit 0
        }
        # A rollback note left over from an earlier attempt only counts once the
        # wand has restarted.
        if ($v.partition -eq $before.partition -and $v.rolled_back -eq $newVersion -and
            ($restarted -or $before.rolled_back -ne $newVersion)) {
            Write-Host "$newVersion couldn't get back online and was rolled back; the wand runs $($v.version) from $($v.partition)." -ForegroundColor Red
            exit 1
        }
    }
    Start-Sleep -Seconds 2
}
if ($last -and $last.partition -eq $before.partition) {
    Write-Host "The new firmware didn't take over: the wand still runs $($last.version) from $($last.partition)." -ForegroundColor Red
} else {
    Write-Warning 'The wand did not report back in time (off USB power, or still reconnecting).'
}
exit 1
