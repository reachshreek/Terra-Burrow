$ErrorActionPreference = 'Stop'
$picoRoot = Join-Path $env:USERPROFILE '.pico-sdk'
$cmake = Join-Path $picoRoot 'cmake/v4.3.4/bin/cmake.exe'
$ninja = Join-Path $picoRoot 'ninja/v1.13.2/ninja.exe'
$env:PICO_SDK_PATH = Join-Path $picoRoot 'sdk/2.3.1'
$env:PICO_TOOLCHAIN_PATH = Join-Path $picoRoot 'toolchain/15_2_Rel1'
$env:Path = "$env:PICO_TOOLCHAIN_PATH/bin;$env:Path"
if (!(Test-Path $cmake) -or !(Test-Path $ninja)) {
    throw 'Pico build tools are missing. Install the project SDK through the Raspberry Pi Pico VS Code extension.'
}
& $cmake -S $PSScriptRoot -B "$PSScriptRoot/build" -G Ninja "-DCMAKE_MAKE_PROGRAM=$ninja" -DPICO_BOARD=pico -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw 'Firmware configuration failed.' }
& $cmake --build "$PSScriptRoot/build" --target rabbit-firmware rabbit-calibrate rabbit-imu-test rabbit-imu-servo rabbit-servo-test rabbit-ear-test rabbit-imu-level-test --parallel 4
if ($LASTEXITCODE -ne 0) { throw 'Firmware build failed.' }
Write-Output "Firmware ready: $PSScriptRoot/build/rabbit-firmware.uf2"
Write-Output "IMU test ready: $PSScriptRoot/build/rabbit-imu-test.uf2"
Write-Output "IMU servo ready: $PSScriptRoot/build/rabbit-imu-servo.uf2"
Write-Output "IMU level test ready: $PSScriptRoot/build/rabbit-imu-level-test.uf2"
