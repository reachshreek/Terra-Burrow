param([string]$Port = 'COM7')
$ErrorActionPreference = 'Stop'
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200)
$serial.DtrEnable = $true
$serial.WriteTimeout = 1000
try {
    $serial.Open()
    Write-Host "Connected to $Port. Requires rabbit-imu-servo firmware."
    Write-Host 'Keep the servo unloaded. Hold the IMU flat and still before arming.'
    Write-Host 'a: arm/set center | x: stop/disarm | r: reverse while disarmed | Escape: stop and exit'
    Write-Host 'Press keys directly, without Enter. Tilt around the sensor X axis to control speed.'
    while ($serial.IsOpen) {
        $received = $serial.ReadExisting()
        if ($received) { Write-Host -NoNewline $received }
        if ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq [ConsoleKey]::Escape) { break }
            $character = [string]$key.KeyChar
            if ($character -cmatch '^[axr]$') { $serial.Write($character) }
        }
        Start-Sleep -Milliseconds 20
    }
}
finally {
    if ($serial.IsOpen) {
        try { $serial.Write('x') } catch { Write-Warning 'Could not send stop; turn servo power off.' }
        $serial.Close()
    }
    $serial.Dispose()
}
