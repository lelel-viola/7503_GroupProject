# One-click bench/mission launcher for the DASE7503 car.
#
#   .\go.ps1                 teleop: bring the robot up, drive it from this keyboard
#   .\go.ps1 -Mode mission   full mission: fake odometry + fake QR + real wheels/servo
#   .\go.ps1 -Mode stop      bring everything down on the Pi
#
# Needs: ssh key at C:\Workplace\.ai-ssh\rsi-bd-11_ed25519, the Pi on 192.168.43.51.
param(
    [ValidateSet('teleop', 'mission', 'stop')]
    [string]$Mode = 'teleop',
    [switch]$NoBrowser
)

$ErrorActionPreference = 'Stop'
$Key = 'C:\Workplace\.ai-ssh\rsi-bd-11_ed25519'
$Pi = 'rsi-bd-11@192.168.43.51'
$Sim = 'C:\Workplace\HKU_sem1\DASE7503\_sim\p0500'
$Page = 'http://127.0.0.1:8790/'
$env:PYTHONIOENCODING = 'utf-8'

function Send-Remote([string]$script) {
    Write-Host "==> $script  -> $Pi"
    $body = [IO.File]::ReadAllText((Join-Path $Sim $script)).Replace("`r", '')
    $body | & ssh -i $Key -o IdentitiesOnly=yes -o ConnectTimeout=15 $Pi "tr -d '\r' | bash -s" 2>&1 |
        Select-Object -Last 12
}

if ($Mode -eq 'stop') {
    & ssh -i $Key -o IdentitiesOnly=yes $Pi @'
for p in robot_bringup lidar_ros_ws/install/lib camera_ws/install3/lib camera_ros oradar \
         slam_toolbox real_feed.py mission_supervisor.py game_manager fake_base live_stream.py; do
  pkill -9 -f "$p" 2>/dev/null
done
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
echo "robot stopped"
'@
    Write-Host 'robot stopped'
    return
}

if ($Mode -eq 'mission') {
    Send-Remote 'remote_table3.sh'
} else {
    Send-Remote 'remote_teleop.sh'
}

# wait for the telemetry bridge to answer
for ($i = 0; $i -lt 30; $i++) {
    try {
        $null = Invoke-WebRequest -UseBasicParsing -TimeoutSec 3 'http://192.168.43.51:8097/telemetry.json'
        break
    } catch { Start-Sleep -Seconds 2 }
}

$listening = Get-NetTCPConnection -LocalPort 8790 -State Listen -ErrorAction SilentlyContinue
if (-not $listening) {
    Write-Host '==> starting the page on 8790'
    Start-Process -WindowStyle Hidden python -ArgumentList @(
        (Join-Path $Sim 'pi_stack\tools\live_stream.py'),
        '--port', '8790', '--real', '192.168.43.51:8097', '--fps', '8'
    )
    Start-Sleep -Seconds 3
} else {
    Write-Host '==> page already running on 8790'
}

if (-not $NoBrowser) { Start-Process $Page }

Write-Host ''
if ($Mode -eq 'mission') {
    Write-Host 'mission started: watch the page, the run ends by itself at the END QR'
} else {
    Write-Host 'TELEOP: click the page, press T to arm, then'
    Write-Host '        W/S forward-back   A/D strafe   Q/E turn   R/F lift up-down   space stop'
}
