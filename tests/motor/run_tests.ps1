$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$testBuild = Join-Path $repoRoot 'build\tests\motor'
New-Item -ItemType Directory -Path $testBuild -Force | Out-Null
$testExe = Join-Path $testBuild 'test_motor.exe'
& gcc -std=c11 -O2 -Wall -Wextra -Werror -I (Join-Path $PSScriptRoot 'stubs') -I (Join-Path $repoRoot 'Core\Lib\motor') (Join-Path $PSScriptRoot 'test_motor.c') (Join-Path $repoRoot 'Core\Lib\motor\motor.c') -o $testExe
if ($LASTEXITCODE -ne 0) { throw '电机主机测试编译失败' }
& $testExe
if ($LASTEXITCODE -ne 0) { throw '电机主机测试失败' }
