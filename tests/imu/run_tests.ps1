$ErrorActionPreference = 'Stop'
$imuRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$imuBuild = Join-Path $imuRoot 'build\tests\imu'
New-Item -ItemType Directory -Path $imuBuild -Force | Out-Null
$imuVendor = Join-Path $imuRoot 'Core\Lib\imu\vendor\ICM45686_SPI\ICM45686'
$imuLib = Join-Path $imuRoot 'Core\Lib\imu'
$imuExe = Join-Path $imuBuild 'test_imu.exe'
& gcc -std=c11 -Wall -Wextra -Werror `
  -I (Join-Path $PSScriptRoot 'stubs') -I $imuLib -I $imuVendor `
  (Join-Path $PSScriptRoot 'test_imu.c') (Join-Path $imuLib 'icm45686.c') `
  (Join-Path $imuVendor 'inv_imu_driver.c') (Join-Path $imuVendor 'inv_imu_transport.c') `
  -o $imuExe
if ($LASTEXITCODE -ne 0) { throw 'IMU 主机测试编译失败' }
& $imuExe
if ($LASTEXITCODE -ne 0) { throw 'IMU 主机测试失败' }
