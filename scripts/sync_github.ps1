param(
    [string]$Message = "Update PARABOLA project",
    [string]$Proxy = ""
)

$ErrorActionPreference = "Stop"
$repo = Split-Path -Parent $PSScriptRoot

Write-Host "Repository: $repo"
git -C $repo add -A

$pending = git -C $repo diff --cached --name-only
if (-not $pending) {
    Write-Host "No changes to commit."
    exit 0
}

git -C $repo commit -m $Message

if ($Proxy) {
    git -C $repo -c "http.proxy=$Proxy" -c "https.proxy=$Proxy" push
} else {
    git -C $repo push
}

Write-Host "Pushed to GitHub."
