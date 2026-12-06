# Builds the retail firmware: sdkconfig.defaults plus sdkconfig.retail, in
# build-retail\ with its own sdkconfig, so the development build and its
# sdkconfig are left alone.
#
# Why a script: the retail build needs three idf.py options that are easy to
# get wrong by hand, and a mix-up would silently build with the development
# settings.
#
# Usage:  .\tools\build_retail.ps1            # build
#         .\tools\build_retail.ps1 -Clean     # also discard the previous retail build
# Then:   .\tools\upload_firmware.ps1 -Wand <IP> -Bin build-retail\magic_wand.bin
#   or:   idf.py -B build-retail -D SDKCONFIG=build-retail/sdkconfig -p COMx flash
#         (a USB flash is needed once, for the silent retail bootloader)
param([switch]$Clean)
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$build = Join-Path $repo 'build-retail'

if (-not (Get-Command idf.py -ErrorAction SilentlyContinue)) {
    if (-not $env:IDF_PATH) { $env:IDF_PATH = Join-Path $HOME 'esp\v5.5.1\esp-idf' }
    $export = Join-Path $env:IDF_PATH 'export.ps1'
    if (-not (Test-Path $export)) { throw "ESP-IDF not found at $env:IDF_PATH (set IDF_PATH)" }
    . $export | Out-Null
}

if ($Clean -and (Test-Path $build)) { Remove-Item -Recurse -Force $build }
# Regenerate the retail sdkconfig every time: ESP-IDF only reads the defaults
# files when it creates sdkconfig, so a kept one would drift from them.
Remove-Item (Join-Path $build 'sdkconfig') -ErrorAction SilentlyContinue

Push-Location $repo
try {
    idf.py -B $build -D "SDKCONFIG=$build/sdkconfig" -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.retail" build
    if ($LASTEXITCODE) { throw 'Retail build failed' }
} finally {
    Pop-Location
}
Write-Host "Retail firmware: $build\magic_wand.bin"
