param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('rabbit-firmware', 'rabbit-imu-test', 'rabbit-imu-servo', 'rabbit-servo-test', 'rabbit-calibrate', 'rabbit-ear-test', 'rabbit-imu-level-test')]
    [string]$Target,
    [switch]$SkipBuild
)
$ErrorActionPreference = 'Stop'
$picotool = Join-Path $env:USERPROFILE '.pico-sdk/picotool/2.3.1/picotool/picotool.exe'
if (!(Test-Path -LiteralPath $picotool)) { throw 'picotool is not installed at the expected location.' }
if (!$SkipBuild) { & "$PSScriptRoot/build.ps1" }
$firmware = Join-Path $PSScriptRoot "build/$Target.uf2"
if (!(Test-Path -LiteralPath $firmware)) { throw "Firmware missing: $firmware" }
Write-Host "Flashing $Target over USB. Close serial terminals and keep servo power off."
& $picotool load -f -v -x $firmware
if ($LASTEXITCODE -ne 0) {
    throw 'USB flashing failed. Close serial terminals and retry. If the Pico is unresponsive or its firmware lacks USB reset support, reconnect while holding BOOTSEL and rerun this command.'
}
Write-Host "$Target verified and restarted. Reopen your serial terminal to connect."
