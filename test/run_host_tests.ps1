# Builds and runs every host (PC) unit test with MSVC from Visual Studio 2022
# Build Tools, then exits non-zero if any test fails. Run before flashing after
# changing wifi_policy.c, imu_cal_guide.c, settings_rules.c, gesture_normalize.cpp
# or ota_image.c, tools/upload_firmware.ps1, partitions.csv or sdkconfig.defaults.
#
# Usage (any PowerShell, from anywhere):  .\test\run_host_tests.ps1
# Why a script: MSVC only works inside a "Developer" environment, which this
# script sets up itself, so no special terminal is needed.
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot

# Find Visual Studio / Build Tools with the C++ workload.
$installer = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer'
$vswhere = Join-Path $installer 'vswhere.exe'
if (-not (Test-Path $vswhere)) { throw 'Visual Studio Installer not found; install Build Tools for Visual Studio 2022.' }
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'No Visual Studio install with the "Desktop development with C++" workload found.' }

# Enter the x64 Developer environment (cl, cmake, ninja, ctest on PATH).
# vsdevcmd looks for vswhere on PATH, so add the installer folder first.
if (-not (Get-Command cl.exe -ErrorAction SilentlyContinue)) {
    $env:PATH = "$installer;$env:PATH"
    Import-Module (Join-Path $vs 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
    Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64' | Out-Null
}

$build = Join-Path $repo 'build-host'
cmake -S (Join-Path $repo 'test') -B $build -G Ninja -DCMAKE_BUILD_TYPE=Debug | Out-Null
if ($LASTEXITCODE) { throw 'CMake configure failed' }
cmake --build $build
if ($LASTEXITCODE) { throw 'Build failed' }
ctest --test-dir $build --output-on-failure
exit $LASTEXITCODE
