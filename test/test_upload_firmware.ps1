# Tests tools/upload_firmware.ps1 against a mock wand on localhost.
#
# Why: the script's job is to report the truth about an update: confirmed,
# rolled back, refused, or unreachable. Those outcomes are slow to provoke on
# hardware (a rollback takes 2 minutes), and the rollback report has already
# regressed once (an exception swallowed while the wand was restarting). The
# mock answers /version and /update the way the firmware does, including a
# restart gap where requests fail.
#
# Usage:  pwsh -NoProfile -File test\test_upload_firmware.ps1
# Exit code 0 when every case passes. Takes about 30 s (the script's own waits).
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$script = Join-Path $repo 'tools\upload_firmware.ps1'
$failures = 0

# A firmware-shaped file: version at byte 48, as in esp_app_desc_t.
function New-FakeImage([string]$Version) {
    $bytes = New-Object byte[] 4096
    $bytes[0] = 0xE9
    $v = [Text.Encoding]::ASCII.GetBytes($Version)
    [Array]::Copy($v, 0, $bytes, 48, $v.Length)
    for ($i = 200; $i -lt $bytes.Length; $i++) { $bytes[$i] = [byte]($i % 251) }
    $path = Join-Path ([IO.Path]::GetTempPath()) "wand_test_$Version.bin"
    [IO.File]::WriteAllBytes($path, $bytes)
    return $path
}

function Get-FreePort {
    $l = [Net.Sockets.TcpListener]::new([Net.IPAddress]::Loopback, 0)
    $l.Start(); $port = $l.LocalEndpoint.Port; $l.Stop()
    return $port
}

# The mock wand. Scenario:
#   confirm  - installs, is offline briefly, boots unconfirmed, then confirms
#   rollback - installs, is offline briefly, boots unconfirmed, then rolls back
#   reject   - refuses the image (400, like a wrong signature)
#   busy     - another upload is in progress (409)
#   late-*   - as confirm/rollback, but the old firmware answers once more
#              before it restarts (it did on a real wand)
function Start-MockWand([int]$Port, [string]$Scenario, [string]$Password) {
    Start-ThreadJob -ArgumentList $Port, $Scenario, $Password -ScriptBlock {
        param($Port, $Scenario, $Password)
        $expected = 'Basic ' + [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes("wand:$Password"))
        $state = @{ project = 'magic_wand'; version = '1.0.0'; partition = 'ota_0'; confirmed = $true; rolled_back = '' }
        $after = [Collections.Generic.List[object]]::new() # /version replies after an install ($null = offline)
        $log = [Collections.Generic.List[string]]::new()
        $http = [Net.HttpListener]::new()
        $http.Prefixes.Add("http://localhost:$Port/")
        $http.Start()
        try {
            $deadline = (Get-Date).AddSeconds(60)
            while ((Get-Date) -lt $deadline) {
                $task = $http.GetContextAsync()
                while (-not $task.Wait(200)) { if ((Get-Date) -ge $deadline) { break } }
                if (-not $task.IsCompleted) { break }
                $ctx = $task.Result
                $req = $ctx.Request; $res = $ctx.Response
                $path = $req.Url.AbsolutePath
                $body = ''; $status = 200
                if ($path -eq '/quit') { $res.Close(); break }
                if ($req.Headers['Authorization'] -ne $expected) {
                    $status = 401
                    $res.AddHeader('WWW-Authenticate', 'Basic realm="MagicWand"')
                    $body = "Password required`n"
                } elseif ($path -eq '/version' -and $req.HttpMethod -eq 'GET') {
                    if ($after.Count) {
                        $next = $after[0]; $after.RemoveAt(0)
                        if ($null -eq $next) { $status = 503; $body = "restarting`n" } else { $state = $next }
                    }
                    if ($status -eq 200) { $body = ($state | ConvertTo-Json -Compress) + "`n" }
                } elseif ($path -eq '/update' -and $req.HttpMethod -eq 'POST') {
                    $ms = [IO.MemoryStream]::new()
                    $req.InputStream.CopyTo($ms)
                    $data = $ms.ToArray()
                    $log.Add("upload $($data.Length) $($req.ContentType)")
                    $newVer = [Text.Encoding]::ASCII.GetString($data, 48, 32).TrimEnd([char]0)
                    $old = $state.Clone()
                    switch ($Scenario -replace '^late-', '') {
                        'confirm' {
                            $body = "Installed $newVer; the wand is restarting`n"
                            $pending = @{ project = 'magic_wand'; version = $newVer; partition = 'ota_1'; confirmed = $false; rolled_back = '' }
                            $done = @{ project = 'magic_wand'; version = $newVer; partition = 'ota_1'; confirmed = $true; rolled_back = '' }
                            $after.AddRange([object[]]@($null, $pending, $done))
                        }
                        'rollback' {
                            $body = "Installed $newVer; the wand is restarting`n"
                            $pending = @{ project = 'magic_wand'; version = $newVer; partition = 'ota_1'; confirmed = $false; rolled_back = '' }
                            $back = @{ project = 'magic_wand'; version = '1.0.0'; partition = 'ota_0'; confirmed = $true; rolled_back = $newVer }
                            $after.AddRange([object[]]@($null, $pending, $null, $back))
                        }
                        'reject' { $status = 400; $body = "Image rejected: corrupt, or not signed with this project's key`n" }
                        'busy' { $status = 409; $body = "An upload is already in progress`n" }
                    }
                    if ($Scenario -like 'late-*') { $after.Insert(0, $old) }
                } else {
                    $status = 404; $body = "Not found`n"
                }
                $res.StatusCode = $status
                $res.ContentType = if ($path -eq '/version' -and $status -eq 200) { 'application/json' } else { 'text/plain' }
                $out = [Text.Encoding]::UTF8.GetBytes($body)
                $res.OutputStream.Write($out, 0, $out.Length)
                $res.Close()
            }
        } finally {
            $http.Stop()
        }
        $log
    }
}

function Wait-MockReady([int]$Port) {
    for ($i = 0; $i -lt 50; $i++) {
        try { Invoke-WebRequest "http://localhost:$Port/ping" -TimeoutSec 1 -SkipHttpErrorCheck | Out-Null; return } catch { Start-Sleep -Milliseconds 100 }
    }
    throw "Mock wand didn't start on port $Port"
}

function Stop-MockWand($Job, [int]$Port) {
    try { Invoke-WebRequest "http://localhost:$Port/quit" -TimeoutSec 2 -SkipHttpErrorCheck | Out-Null } catch { }
    # Not Receive-Job -AutoRemoveJob: it can race with a job that just ended.
    Wait-Job $Job -Timeout 30 | Out-Null
    $log = Receive-Job $Job
    Remove-Job $Job -Force -ErrorAction SilentlyContinue
    return $log
}

function Invoke-Upload([string]$Wand, [string]$Password, [string]$Bin) {
    $out = & pwsh -NoProfile -NonInteractive -File $script -Wand $Wand -Password $Password -Bin $Bin 2>&1 | Out-String
    return @{ Code = $LASTEXITCODE; Out = $out }
}

function Test-Case([string]$Name, [bool]$Ok, [string]$Detail) {
    if ($Ok) { Write-Host "  ok    $Name" }
    else { Write-Host "  FAIL  $Name`n$Detail" -ForegroundColor Red; $script:failures++ }
}

$bin = New-FakeImage '9.9.9'
$size = (Get-Item $bin).Length

function Invoke-Scenario([string]$Scenario, [string]$WandPassword, [string]$SentPassword, [string]$Image = $bin) {
    $port = Get-FreePort
    $job = Start-MockWand $port $Scenario $WandPassword
    Wait-MockReady $port
    $r = Invoke-Upload "localhost:$port" $SentPassword $Image
    $r.Log = @(Stop-MockWand $job $port)
    return $r
}

Write-Host 'upload_firmware.ps1'

$r = Invoke-Scenario 'confirm' 'secret123' 'secret123'
Test-Case 'confirmed update exits 0' ($r.Code -eq 0) $r.Out
Test-Case 'reports the running version' ($r.Out -match 'Done: the wand runs 9\.9\.9 from ota_1') $r.Out
Test-Case 'shows the version before and the one sent' ($r.Out -match 'Wand runs 1\.0\.0 from ota_0; uploading 9\.9\.9') $r.Out
Test-Case 'posts the raw file, unchanged, as octet-stream' `
    ($r.Log -contains "upload $size application/octet-stream") ($r.Log -join "`n")

$r = Invoke-Scenario 'rollback' 'secret123' 'secret123'
Test-Case 'rollback exits 1' ($r.Code -eq 1) $r.Out
Test-Case 'rollback is reported, not a timeout' `
    (($r.Out -match "9\.9\.9 couldn't get back online and was rolled back; the wand runs 1\.0\.0") -and
     ($r.Out -notmatch 'did not report back')) $r.Out

# Same version as the wand already runs (a rebuild): only the slot tells the
# new firmware from the old one, which still answers right after the upload.
$same = New-FakeImage '1.0.0'
$r = Invoke-Scenario 'late-confirm' 'secret123' 'secret123' $same
Test-Case 'same-version update waits for the new slot' `
    (($r.Code -eq 0) -and ($r.Out -match 'Done: the wand runs 1\.0\.0 from ota_1')) $r.Out
$r = Invoke-Scenario 'late-rollback' 'secret123' 'secret123' $same
Test-Case 'same-version rollback is reported' `
    (($r.Code -eq 1) -and ($r.Out -match "1\.0\.0 couldn't get back online and was rolled back; the wand runs 1\.0\.0 from ota_0")) $r.Out
Remove-Item $same -ErrorAction SilentlyContinue

$r = Invoke-Scenario 'confirm' 'secret123' 'wrong-pass'
Test-Case 'wrong password fails' ($r.Code -ne 0) $r.Out
Test-Case 'wrong password is named' ($r.Out -match 'Wrong password') $r.Out
Test-Case 'nothing is uploaded with a wrong password' ($r.Log.Count -eq 0) ($r.Log -join "`n")

$r = Invoke-Scenario 'reject' 'secret123' 'secret123'
Test-Case 'refused image fails' ($r.Code -ne 0) $r.Out
Test-Case "shows the wand's reason" ($r.Out -match 'Upload failed: Image rejected') $r.Out

$r = Invoke-Scenario 'busy' 'secret123' 'secret123'
Test-Case 'busy wand fails' ($r.Code -ne 0) $r.Out
Test-Case 'says an upload is in progress' ($r.Out -match 'already in progress') $r.Out

$r = Invoke-Upload "localhost:$(Get-FreePort)" 'secret123' $bin
Test-Case 'unreachable wand fails' ($r.Code -ne 0) $r.Out
Test-Case 'unreachable wand is explained' ($r.Out -match "Can't reach") $r.Out

$r = Invoke-Upload 'localhost:1' 'secret123' (Join-Path $repo 'no_such_file.bin')
Test-Case 'missing file fails before any network access' (($r.Code -ne 0) -and ($r.Out -match 'Firmware image not found')) $r.Out

Remove-Item $bin -ErrorAction SilentlyContinue
if ($failures) { Write-Host "$failures failure(s)" -ForegroundColor Red; exit 1 }
Write-Host 'all passed'
exit 0
