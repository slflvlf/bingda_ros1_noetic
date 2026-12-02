param(
    [string]$SourceRoot = "D:\IIIIIIIIIIIII\WORKPLACE\20260224_ROSandROBOT\from_robot",
    [string[]]$PackageNames = @("ncnn_ros", "object_information_msgs")
)

Set-Location $PSScriptRoot

Write-Host "源目录: $SourceRoot"
Write-Host "目标仓库: $((Get-Location).Path)"
Write-Host ""

foreach ($name in $PackageNames) {
    $src = Join-Path $SourceRoot $name
    if (-not (Test-Path -Path $src -PathType Container)) {
        Write-Error "找不到源文件夹: $src"
        exit 1
    }

    $target = Join-Path (Get-Location).Path $name
    if (Test-Path -Path $target) {
        Write-Host "目标已存在，将合并覆盖: $target"
    }
    Copy-Item -Path $src -Destination $target -Recurse -Force

    Get-ChildItem -Path $target -Recurse -Directory -Force -ErrorAction SilentlyContinue |
        Where-Object { $_.Name -in @("__pycache__", "build", "devel", ".catkin_tools") } |
        Remove-Item -Recurse -Force -Confirm:$false

    Get-ChildItem -Path $target -Recurse -File -Force -ErrorAction SilentlyContinue |
        Where-Object { $_.Extension -in @(".pyc", ".pyo", ".o") } |
        Remove-Item -Force -Confirm:$false

    Write-Host "已导入: $name"
}

Write-Host ""
Write-Host "=== 大文件检查（GitHub 单文件上限 100 MB）==="
Get-ChildItem -Path (Get-Location).Path -Recurse -File -Force -ErrorAction SilentlyContinue |
    Where-Object { $_.Length -gt 50MB -and $_.FullName -match "ncnn_ros|object_information_msgs" } |
    ForEach-Object { Write-Warning ("{0:N1} MB  {1}" -f ($_.Length / 1MB), $_.FullName) }

Write-Host ""
Write-Host "=== 包结构确认 ==="
foreach ($name in $PackageNames) {
    $pkg = Join-Path (Get-Location).Path (Join-Path $name "package.xml")
    if (Test-Path $pkg) { Write-Host "OK  $name/package.xml" } else { Write-Warning "缺失 $name/package.xml" }
}

Write-Host ""
Write-Host "下一步："
Write-Host '  powershell -ExecutionPolicy Bypass -File .\sync_to_github_gitee.ps1 "纳入ncnn_ros与object_information_msgs"'
