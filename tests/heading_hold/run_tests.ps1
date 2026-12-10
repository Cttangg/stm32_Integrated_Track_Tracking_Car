$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$testBuild = Join-Path $repoRoot 'build\tests\heading_hold'
New-Item -ItemType Directory -Path $testBuild -Force | Out-Null
$testExe = Join-Path $testBuild 'test_heading_hold.exe'
& gcc -std=c11 -O2 -Wall -Wextra -Werror `
  -I (Join-Path $PSScriptRoot 'stubs') `
  -I (Join-Path $repoRoot 'Core\Lib\chassis') `
  -I (Join-Path $repoRoot 'Core\Lib\heading_hold') `
  -I (Join-Path $repoRoot 'Core\Lib\imu') `
  -I (Join-Path $repoRoot 'Core\Lib\motor') `
  (Join-Path $PSScriptRoot 'test_heading_hold.c') `
  (Join-Path $repoRoot 'Core\Lib\chassis\chassis.c') `
  (Join-Path $repoRoot 'Core\Lib\heading_hold\heading_hold.c') `
  -o $testExe
if ($LASTEXITCODE -ne 0) { throw 'heading_hold 主机测试编译失败' }
& $testExe
if ($LASTEXITCODE -ne 0) { throw 'heading_hold 主机测试失败' }
