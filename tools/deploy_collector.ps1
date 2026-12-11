<#
.SYNOPSIS
Copies the data-collection server (collector/) to the home server, and optionally restarts it.

.DESCRIPTION
Copies the server's code (not .env, not data/) into the server folder over ssh,
with a VERSION file from "git describe", so each session records the code that
recorded it. With -Restart it then runs "docker compose up -d --build" there;
sessions in progress are ended and saved. See collector/README.md.

.EXAMPLE
.\tools\deploy_collector.ps1 -Restart
#>
param(
    [string]$Server = 'ben@MediaCenter',
    [string]$Folder = 'docker/magicwand',   # Relative to the home folder
    [switch]$Restart
)
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$src = Join-Path $repo 'collector'

$version = (git -C $repo describe --always --dirty --tags 2>$null)
if (-not $version) { $version = 'unknown' }

$stage = Join-Path ([System.IO.Path]::GetTempPath()) ("collector-" + [guid]::NewGuid())
$archive = "$stage.tar"
New-Item -ItemType Directory $stage | Out-Null
try {
    foreach ($item in 'Dockerfile', 'docker-compose.yml', 'requirements.txt', '.dockerignore', '.env.example',
                      'README.md', 'auth.py', 'hub.py', 'server.py', 'store.py', 'static') {
        Copy-Item -Recurse (Join-Path $src $item) $stage
    }
    # The power-log service (docker-compose.yml) runs these from the same image
    foreach ($tool in 'power_log.py', 'boot_timing.py') {
        Copy-Item (Join-Path $PSScriptRoot $tool) $stage
    }
    Set-Content -Path (Join-Path $stage 'VERSION') -Value $version -NoNewline
    tar -cf $archive -C $stage .
    if ($LASTEXITCODE) { throw 'tar failed' }

    # Everything stays inside the server folder, the upload included
    ssh $Server "mkdir -p $Folder/data"
    if ($LASTEXITCODE) { throw "can't reach $Server" }
    scp -q $archive "${Server}:$Folder/.deploy.tar"
    if ($LASTEXITCODE) { throw 'scp failed' }
    ssh $Server "cd $Folder && tar -xf .deploy.tar && rm .deploy.tar"
    if ($LASTEXITCODE) { throw 'unpacking on the server failed' }
    Write-Host "Copied collector $version to ${Server}:$Folder"

    if ($Restart) {
        ssh $Server "cd $Folder && test -f .env && docker compose up -d --build"
        if ($LASTEXITCODE) { throw "docker compose failed (is $Folder/.env there?)" }
        Write-Host 'Restarted'
    }
}
finally {
    Remove-Item -Recurse -Force $stage, $archive -ErrorAction SilentlyContinue
}
