param(
    [Parameter(Mandatory = $true)][string]$Port,
    [switch]$Raw
)
$ErrorActionPreference = 'Stop'
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200)
$serial.DtrEnable = $true
$serial.RtsEnable = $true
$serial.WriteTimeout = 1000
if ($Raw) { $previousControlCMode = [Console]::TreatControlCAsInput }
try {
    $serial.Open()
    if ($Raw) {
        [Console]::TreatControlCAsInput = $true
        Write-Host "Connected to $Port. Keystrokes go directly to the Pico. Escape closes the terminal."
    } else {
        Write-Host "Connected to $Port. Keys send immediately; do not press Enter."
        Write-Host 'w: wind | x: stop while moving | r: reverse while stopped | 1-9: speed'
        Write-Host 'Escape: send stop and close. Keep servo power off until wiring is ready.'
    }
    while ($serial.IsOpen) {
        $received = $serial.ReadExisting()
        if ($received) { Write-Host -NoNewline $received }
        if ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq [ConsoleKey]::Escape) { break }
            $character = [string]$key.KeyChar
            if ($Raw) {
                if ($key.Key -eq [ConsoleKey]::Enter) {
                    $serial.Write("`r`n")
                } elseif ($key.KeyChar -ne [char]0) {
                    $serial.Write($character)
                }
            } elseif ($character -cmatch '^[wxr1-9]$') {
                $serial.Write($character)
            }
        }
        Start-Sleep -Milliseconds 20
    }
}
finally {
    if ($serial.IsOpen) {
        if (!$Raw) {
            try { $serial.Write('x') } catch { Write-Warning 'Could not send stop. Turn servo power off.' }
        }
        $serial.Close()
    }
    $serial.Dispose()
    if ($Raw) { [Console]::TreatControlCAsInput = $previousControlCMode }
}
