$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$testBuild = Join-Path $repoRoot 'build\tests\line_track'
New-Item -ItemType Directory -Path $testBuild -Force | Out-Null
$testExe = Join-Path $testBuild 'test_line_track.exe'
& gcc -std=c11 -O2 -Wall -Wextra -Werror `
  -I (Join-Path $PSScriptRoot 'stubs') `
  -I (Join-Path $repoRoot 'Core\Lib\chassis') `
  -I (Join-Path $repoRoot 'Core\Lib\line_track') `
  -I (Join-Path $repoRoot 'Core\Lib\grayscale') `
  -I (Join-Path $repoRoot 'Core\Lib\motor') `
  (Join-Path $PSScriptRoot 'test_line_track.c') `
  (Join-Path $repoRoot 'Core\Lib\chassis\chassis.c') `
  (Join-Path $repoRoot 'Core\Lib\line_track\line_track.c') `
  -o $testExe
if ($LASTEXITCODE -ne 0) { throw 'line_track 主机测试编译失败' }
& $testExe
if ($LASTEXITCODE -ne 0) { throw 'line_track 主机测试失败' }
