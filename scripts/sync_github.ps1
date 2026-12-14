param(
    [string]$Message = "Update PARABOLA project",
    [string]$Proxy = ""
)

$ErrorActionPreference = "Continue"
$repo = Split-Path -Parent $PSScriptRoot

Write-Host "Repository: $repo"

git -C $repo add -A 2>&1 | Out-Host
if ($LASTEXITCODE -ne 0) { throw "git add failed" }

$pending = git -C $repo diff --cached --name-only 2>$null
if (-not $pending) {
    Write-Host "No changes to commit."
    exit 0
}

git -C $repo commit -m $Message 2>&1 | Out-Host
if ($LASTEXITCODE -ne 0) { throw "git commit failed" }

if ($Proxy) {
    git -C $repo -c "http.proxy=$Proxy" -c "https.proxy=$Proxy" push 2>&1 | Out-Host
} else {
    git -C $repo push 2>&1 | Out-Host
}
if ($LASTEXITCODE -ne 0) { throw "git push failed" }

Write-Host "Pushed to GitHub."
