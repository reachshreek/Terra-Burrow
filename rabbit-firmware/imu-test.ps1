param([string]$Port = 'COM7')
$ErrorActionPreference = 'Stop'
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200)
$serial.DtrEnable = $true
try {
    $serial.Open()
    Write-Host "Reading IMU test on $Port. Press Escape to close."
    Write-Host 'Requires build/rabbit-imu-test.uf2 flashed onto the Pico.'
    Write-Host 'At rest: acceleration magnitude should be near 1 g; gyro near zero (some bias is normal).'
    while ($serial.IsOpen) {
        $received = $serial.ReadExisting()
        if ($received) { Write-Host -NoNewline $received }
        if ([Console]::KeyAvailable -and [Console]::ReadKey($true).Key -eq [ConsoleKey]::Escape) { break }
        Start-Sleep -Milliseconds 30
    }
}
finally {
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
}
