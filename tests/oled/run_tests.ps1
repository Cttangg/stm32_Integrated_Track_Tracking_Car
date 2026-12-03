$ErrorActionPreference = 'Stop'
$oledRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$oledBuild = Join-Path $oledRoot 'build\tests\oled'
New-Item -ItemType Directory -Path $oledBuild -Force | Out-Null
$oledLib = Join-Path $oledRoot 'Core\Lib\oled'
$oledExe = Join-Path $oledBuild 'test_oled.exe'
& gcc -std=c11 -Wall -Wextra -Werror -I (Join-Path $PSScriptRoot 'stubs') -I $oledLib `
  (Join-Path $PSScriptRoot 'test_oled.c') (Join-Path $oledLib 'oled.c') `
  (Join-Path $oledLib 'oled_port.c') -o $oledExe
if ($LASTEXITCODE -ne 0) { throw 'OLED host build failed' }
& $oledExe
if ($LASTEXITCODE -ne 0) { throw 'OLED host tests failed' }
