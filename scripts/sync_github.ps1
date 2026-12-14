param(
    [string]$Message = "Update PARABOLA project",
    [string]$Proxy = ""
)

$ErrorActionPreference = "Continue"
$repo = Split-Path -Parent $PSScriptRoot

Write-Host "Repository: $repo"

git -C $repo add -A 2>$null
if ($LASTEXITCODE -ne 0) { throw "git add failed" }

$pending = git -C $repo diff --cached --name-only 2>$null
if (-not $pending) {
    Write-Host "No changes to commit."
    exit 0
}

git -C $repo commit -m $Message --quiet 2>$null
if ($LASTEXITCODE -ne 0) { throw "git commit failed" }
git -C $repo log -1 --oneline | Out-Host

if ($Proxy) {
    git -C $repo -c "http.proxy=$Proxy" -c "https.proxy=$Proxy" push --quiet 2>$null
} else {
    git -C $repo push --quiet 2>$null
}
if ($LASTEXITCODE -ne 0) { throw "git push failed" }

Write-Host "Pushed to GitHub."
exit 0
