param([string]$Message = "update robot code")

Set-Location $PSScriptRoot

$GITEE_REPO = "https://gitee.com/slflvlf/bingda_ros1_noetic_of_mine.git"

$existing = git remote get-url gitee 2>$null
if ($LASTEXITCODE -eq 0 -and $existing) {
    git remote set-url gitee $GITEE_REPO
} else {
    git remote add gitee $GITEE_REPO
}

$branch = git branch --show-current

git add -A
git commit -m $Message
if ($LASTEXITCODE -ne 0) {
    Write-Host "(no new changes to commit)"
}

git -c http.proxy= -c https.proxy= push origin $branch
if ($LASTEXITCODE -ne 0) { exit 1 }

git -c http.proxy= -c https.proxy= push gitee $branch
if ($LASTEXITCODE -ne 0) { exit 1 }

Write-Host "Done. Branch $branch synced to GitHub and Gitee."
