#Requires -RunAsAdministrator
<#
Install WSL2 + Ubuntu 24.04 for the PARABOLA Gazebo SITL package.
Run from an elevated PowerShell. A reboot is usually required after first install.
#>

$ErrorActionPreference = "Stop"
Write-Host "=== PARABOLA: WSL2 / Ubuntu 24.04 setup ===" -ForegroundColor Cyan

try {
    wsl --install -d Ubuntu-24.04
} catch {
    Write-Warning "wsl --install returned an error; it may already be installed: $_"
}

try { wsl --set-default-version 2 } catch { Write-Warning "could not set WSL default version: $_" }
try { wsl --update } catch { Write-Warning "wsl --update failed: $_" }

$wslConfig = Join-Path $env:USERPROFILE ".wslconfig"
if (Test-Path $wslConfig) {
    Copy-Item $wslConfig "$wslConfig.bak.$(Get-Date -Format yyyyMMdd_HHmmss)" -Force
}
@"
[wsl2]
memory=16GB
processors=16
swap=8GB
networkingMode=mirrored
guiApplications=true

[experimental]
autoMemoryReclaim=gradual
"@ | Set-Content -Encoding ASCII $wslConfig
Write-Host "Wrote $wslConfig (16GB RAM, 16 CPUs, mirrored network, WSLg)." -ForegroundColor Green

# QGC video / MAVLink ports (safe to run repeatedly).
$rules = @(
    @{Name="Parabola QGC Video"; Port="5600-5602"},
    @{Name="Parabola PX4 MAVLink"; Port=14550}
)
foreach ($r in $rules) {
    if (-not (Get-NetFirewallRule -DisplayName $r.Name -ErrorAction SilentlyContinue)) {
        New-NetFirewallRule -DisplayName $r.Name -Direction Inbound -Protocol UDP -LocalPort $r.Port -Action Allow | Out-Null
        Write-Host "Firewall allow UDP $($r.Port) ($($r.Name))." -ForegroundColor Green
    }
}

Write-Host ""
Write-Host "Next:" -ForegroundColor Yellow
Write-Host "  1. Reboot Windows if WSL asks."
Write-Host "  2. Open 'Ubuntu 24.04' from the Start menu and create a Linux user."
Write-Host "  3. In Ubuntu:"
Write-Host "     cd /mnt/d/parabola/gazebo_sitl_ros2"
Write-Host "     bash scripts/setup_ubuntu.sh"
Write-Host ""
Write-Host "QGC: install Windows QGC, Video = UDP h.264, 0.0.0.0:5602." -ForegroundColor Cyan
