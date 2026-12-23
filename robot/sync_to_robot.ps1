param(
    [string]$RobotHost = "wheeltec@192.168.0.100",
    [string]$RemoteDir = "/home/wheeltec/WHEELTEC",
    [string]$IdentityFile = ""
)
$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
# Pure-ASCII temp file path avoids Windows OpenSSH scp.exe non-ASCII directory upload bug
$Archive = "C:\Windows\Temp\wheeltec_v2_sync.tar.gz"
if (-not (Test-Path "C:\Windows\Temp")) {
    $Archive = Join-Path $env:TEMP "wheeltec_v2_sync.tar.gz"
}

$SshArgs = @()
if ($IdentityFile -and (Test-Path $IdentityFile)) {
    $SshArgs += @("-i", $IdentityFile)
} else {
    $AutoKey = Get-ChildItem "$HOME\.ssh\wheeltec_robot_*" -File -ErrorAction SilentlyContinue |
        Where-Object { $_.Extension -ne ".pub" } | Select-Object -First 1
    if ($AutoKey) {
        $SshArgs += @("-i", $AutoKey.FullName)
    }
}

Write-Host "[1/3] Packing tracked repo files (excludes node_modules, includes built web/frontend/dist)..."
git -C $RepoRoot archive --format=tar.gz -o $Archive HEAD
if ($LASTEXITCODE -ne 0) { throw "git archive failed" }

$SizeKB = [math]::Round((Get-Item $Archive).Length / 1KB, 1)
Write-Host "[2/3] Uploading $SizeKB KB single archive to ${RobotHost}:/tmp/wheeltec_v2_sync.tar.gz ..."
& scp @SshArgs $Archive "${RobotHost}:/tmp/wheeltec_v2_sync.tar.gz"
if ($LASTEXITCODE -ne 0) { throw "scp upload failed" }

Write-Host "[3/3] Extracting into ${RemoteDir} ..."
$UtcNow = (Get-Date).ToUniversalTime().ToString("yyyy-MM-dd HH:mm:ss")
& ssh @SshArgs $RobotHost "mkdir -p $RemoteDir && tar -xmzf /tmp/wheeltec_v2_sync.tar.gz -C $RemoteDir && rm -f /tmp/wheeltec_v2_sync.tar.gz && echo '$UtcNow' > $RemoteDir/.sync_utc_time && chmod +x $RemoteDir/robot/*.sh $RemoteDir/robot/scripts/*.sh $RemoteDir/robot/scripts/*.py"
if ($LASTEXITCODE -ne 0) { throw "Remote extract failed" }

Remove-Item $Archive -Force -ErrorAction SilentlyContinue
Write-Host "[OK] Synced cleanly to ${RobotHost}:${RemoteDir}"
