$ErrorActionPreference = 'Stop'
$attitudeRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$attitudeBuild = Join-Path $attitudeRoot 'build\tests\attitude'
New-Item -ItemType Directory -Path $attitudeBuild -Force | Out-Null
$attitudeExe = Join-Path $attitudeBuild 'test_attitude.exe'
& gcc -std=c11 -O2 -Wall -Wextra -Werror `
  -I (Join-Path $attitudeRoot 'tests\imu\stubs') `
  -I (Join-Path $attitudeRoot 'Core\Lib\imu') `
  -I (Join-Path $attitudeRoot 'Core\Lib\motor') `
  (Join-Path $PSScriptRoot 'test_attitude.c') `
  (Join-Path $attitudeRoot 'Core\Lib\imu\imu_attitude.c') `
  -lm -o $attitudeExe
if ($LASTEXITCODE -ne 0) { throw '姿态解算主机测试编译失败' }
& $attitudeExe
if ($LASTEXITCODE -ne 0) { throw '姿态解算主机测试失败' }
