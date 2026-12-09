$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$testBuild = Join-Path $repoRoot 'build\tests\uart'
New-Item -ItemType Directory -Path $testBuild -Force | Out-Null
$testExe = Join-Path $testBuild 'test_uart.exe'
& gcc -std=c11 -O2 -Wall -Wextra -Werror -I (Join-Path $PSScriptRoot 'stubs') -I (Join-Path $repoRoot 'Core\Lib') (Join-Path $PSScriptRoot 'test_uart.c') (Join-Path $repoRoot 'Core\Lib\uart.c') -o $testExe
if ($LASTEXITCODE -ne 0) { throw 'UART 主机测试编译失败' }
& $testExe
if ($LASTEXITCODE -ne 0) { throw 'UART 主机测试失败' }
