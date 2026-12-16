# Launch QGroundControl from a per-user or machine-wide install.
# Set QGC_EXE to override the detected path.
$ErrorActionPreference = "Stop"

$candidates = @(
    $env:QGC_EXE,
    (Join-Path $env:USERPROFILE "QGroundControl\bin\QGroundControl.exe"),
    "C:\Program Files\QGroundControl\QGroundControl.exe",
    "C:\Program Files (x86)\QGroundControl\QGroundControl.exe"
) | Where-Object { $_ -and (Test-Path $_) }

if (-not $candidates) {
    Write-Error "QGroundControl.exe not found. Install QGC or set QGC_EXE."
    exit 1
}

$exe = @($candidates)[0]
# Use QGC's default renderer; forcing QSG_RHI_BACKEND=opengl caused video
# initialization failures on some Windows machines in this project.
Start-Process -FilePath $exe -WorkingDirectory (Split-Path $exe)
Write-Host "Started QGC: $exe"
Write-Host "Set Application Settings -> Video: UDP h.264 Video Stream, 0.0.0.0:5602."
