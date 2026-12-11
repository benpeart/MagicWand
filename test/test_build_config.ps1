# Checks the build configuration that firmware updates depend on.
#
# Why: these settings are easy to lose in a menuconfig session or a merge,
# and the damage only shows later, on a sealed wand:
#   * nvs moved or resized  -> the next USB flash wipes every wand's settings
#   * one app slot, or slots too small -> no updates over Wi-Fi
#   * rollback off          -> a bad upload can't recover without a cable
#   * signing off           -> the wand accepts any image from the network
#   * signing key committed -> anyone can sign firmware for your wands
#
# Usage:  pwsh -NoProfile -File test\test_build_config.ps1   (exit code 0 = pass)
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$failures = 0
function Test-Case([string]$Name, [bool]$Ok, [string]$Detail = '') {
    if ($Ok) { Write-Host "  ok    $Name" }
    else { Write-Host "  FAIL  $Name $Detail" -ForegroundColor Red; $script:failures++ }
}

Write-Host 'partitions.csv'
$rows = @{}
foreach ($line in Get-Content (Join-Path $repo 'partitions.csv')) {
    $l = ($line -replace '#.*$', '').Trim()
    if (-not $l) { continue }
    $f = $l -split '\s*,\s*'
    $rows[$f[0]] = [pscustomobject]@{ Type = $f[1]; SubType = $f[2]; Offset = [Convert]::ToInt64($f[3], 16); Size = [Convert]::ToInt64($f[4], 16) }
}
$flash = 8MB
Test-Case 'nvs keeps offset 0x9000 and size 0x6000 (settings survive reflashing)' `
    ($rows.nvs -and $rows.nvs.Offset -eq 0x9000 -and $rows.nvs.Size -eq 0x6000)
Test-Case 'otadata present (0x2000)' ($rows.otadata -and $rows.otadata.SubType -eq 'ota' -and $rows.otadata.Size -eq 0x2000)
Test-Case 'coredump partition, at least 64 KB (crashes are saved for Home Assistant)' `
    ($rows.coredump -and $rows.coredump.Type -eq 'data' -and $rows.coredump.SubType -eq 'coredump' -and $rows.coredump.Size -ge 64KB)
Test-Case 'two app slots, ota_0 and ota_1' ($rows.ota_0 -and $rows.ota_1 -and $rows.ota_0.Type -eq 'app' -and $rows.ota_1.Type -eq 'app')
if ($rows.ota_0 -and $rows.ota_1) {
    Test-Case 'slots are the same size' ($rows.ota_0.Size -eq $rows.ota_1.Size)
    Test-Case 'slots are 64 KB aligned' ((($rows.ota_0.Offset % 0x10000) -eq 0) -and (($rows.ota_1.Offset % 0x10000) -eq 0))
    Test-Case 'each slot is at least 2 MB' ($rows.ota_0.Size -ge 2MB)
}
$sorted = $rows.Values | Sort-Object Offset
$overlap = $false
for ($i = 1; $i -lt $sorted.Count; $i++) {
    if ($sorted[$i].Offset -lt $sorted[$i - 1].Offset + $sorted[$i - 1].Size) { $overlap = $true }
}
Test-Case 'no partitions overlap' (-not $overlap)
Test-Case 'everything fits in 8 MB of flash' (($sorted | ForEach-Object { $_.Offset + $_.Size } | Measure-Object -Maximum).Maximum -le $flash)

$bin = Join-Path $repo 'build\magic_wand.bin'
if ((Test-Path $bin) -and $rows.ota_0) {
    $len = (Get-Item $bin).Length
    Test-Case "current build fits a slot with 25% to spare ($([math]::Round($len / 1KB)) KB)" ($len -le $rows.ota_0.Size * 0.75)
}

Write-Host 'sdkconfig.defaults'
$defaults = Get-Content (Join-Path $repo 'sdkconfig.defaults')
foreach ($opt in 'CONFIG_PARTITION_TABLE_CUSTOM=y',
                 'CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"',
                 'CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y',
                 'CONFIG_SECURE_SIGNED_APPS_NO_SECURE_BOOT=y',
                 'CONFIG_SECURE_SIGNED_ON_UPDATE_NO_SECURE_BOOT=y',
                 'CONFIG_SECURE_BOOT_BUILD_SIGNED_BINARIES=y',
                 'CONFIG_SECURE_BOOT_SIGNING_KEY="secure_boot_signing_key.pem"') {
    Test-Case $opt ($defaults -contains $opt)
}
Test-Case 'no Wi-Fi or MQTT password in sdkconfig.defaults' `
    (-not ($defaults | Where-Object { $_ -match '^CONFIG_WAND_(WIFI|MQTT)_PASSWORD="[^"]+"' }))
foreach ($opt in 'CONFIG_ESP_TASK_WDT_PANIC=y', 'CONFIG_FREERTOS_CHECK_STACKOVERFLOW_CANARY=y') {
    Test-Case "$opt (a hang or overflow reboots the wand)" ($defaults -contains $opt)
}
foreach ($opt in 'CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH=y', 'CONFIG_ESP_COREDUMP_DATA_FORMAT_ELF=y') {
    Test-Case "$opt (crashes are saved and summarised)" ($defaults -contains $opt)
}

# The retail overlay may drop logging, never safety: a sealed wand has to
# recover by itself. The console itself stays, so a crash report still
# prints when a cable is plugged in.
$retailPath = Join-Path $repo 'sdkconfig.retail'
if (Test-Path $retailPath) {
    Write-Host 'sdkconfig.retail'
    $retail = Get-Content $retailPath | Where-Object { $_ -match '^\s*CONFIG_|is not set' }
    $unsafe = '^(# )?CONFIG_(FREERTOS_CHECK_STACKOVERFLOW|COMPILER_OPTIMIZATION_ASSERTIONS|ESP_INT_WDT|ESP_TASK_WDT|' +
              'ESP_SYSTEM_PANIC|BOOTLOADER_APP_ROLLBACK|SECURE_|PARTITION_TABLE|ESPTOOLPY_FLASH|SPIRAM_MODE|' +
              'ESP_CONSOLE_|ESP_COREDUMP)'
    $bad = $retail | Where-Object { $_ -match $unsafe }
    Test-Case 'leaves safety checks, watchdogs, crash dumps, rollback, signing, the console and the flash layout alone' (-not $bad) "($($bad -join '; '))"
    Test-Case 'sleep_test command off in retail' ($retail -contains '# CONFIG_WAND_SLEEP_TEST is not set')
    Test-Case 'raw_stream command off in retail' ($retail -contains '# CONFIG_WAND_RAW_STREAM is not set')
    Test-Case 'data-collection link off in retail' ($retail -contains '# CONFIG_WAND_COLLECTOR is not set')
    Test-Case 'no Wi-Fi or MQTT password in sdkconfig.retail' `
        (-not ($retail | Where-Object { $_ -match '^CONFIG_WAND_(WIFI|MQTT)_PASSWORD="[^"]+"' }))
}

# The local sdkconfig wins over the defaults, so check it too when present.
$local = Join-Path $repo 'sdkconfig'
if (Test-Path $local) {
    Write-Host 'sdkconfig (local)'
    $cfg = Get-Content $local
    foreach ($opt in 'CONFIG_PARTITION_TABLE_CUSTOM=y', 'CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y',
                     'CONFIG_SECURE_SIGNED_ON_UPDATE_NO_SECURE_BOOT=y') {
        Test-Case $opt ($cfg -contains $opt)
    }
}

Write-Host 'signing key'
$ignored = Get-Content (Join-Path $repo '.gitignore')
Test-Case '.gitignore lists secure_boot_signing_key.pem' ($ignored -contains 'secure_boot_signing_key.pem')
if (Get-Command git -ErrorAction SilentlyContinue) {
    $tracked = git -C $repo ls-files -- '*.pem'
    Test-Case 'no .pem file is tracked by git' (-not $tracked) "($tracked)"
}

Write-Host 'version.txt'
$ver = (Get-Content (Join-Path $repo 'version.txt') -Raw).Trim()
Test-Case "version '$ver' is MAJOR.MINOR.PATCH and fits esp_app_desc_t (31 chars)" ($ver -match '^\d+\.\d+\.\d+$' -and $ver.Length -le 31)

if ($failures) { Write-Host "$failures failure(s)" -ForegroundColor Red; exit 1 }
Write-Host 'all passed'
exit 0
