#Requires -RunAsAdministrator
<#
Allow QGC video (UDP 5600-5602) and PX4 MAVLink (UDP 14550) through Windows firewall.
#>
New-NetFirewallRule -DisplayName "Parabola QGC Video" -Direction Inbound -Protocol UDP -LocalPort 5600-5602 -Action Allow -ErrorAction SilentlyContinue | Out-Null
New-NetFirewallRule -DisplayName "Parabola PX4 MAVLink" -Direction Inbound -Protocol UDP -LocalPort 14550 -Action Allow -ErrorAction SilentlyContinue | Out-Null
Write-Host "Firewall rules for UDP 5600-5602 (QGC video) and 14550 (MAVLink) are present." -ForegroundColor Green
