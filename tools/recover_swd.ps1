#requires -Version 5.1
<#
    Try to catch the CW32L012 SWD port during its boot window.

    Run this, then power-cycle the board (or hold/release NRST). A successful
    connection prints the chip ID word (little-endian "CW32").
#>
$ErrorActionPreference = 'Continue'
$projectDir = Split-Path -Parent $PSScriptRoot
$pack = Join-Path $projectDir 'pack\WHXY.CW32L012_DFP.1.0.2.pack'

Push-Location $projectDir
try {
    for ($i = 1; $i -le 80; $i++) {
        Write-Host "attempt $i ..."
        $out = & pyocd cmd -t cw32l012c8 --pack $pack -O connect_mode=halt -f 100k `
            -c "read32 0x001007E0" 2>&1 | Out-String
        if ($out -match '001007e0') {
            Write-Host $out
            Write-Host "SWD recovered. Now flash:"
            Write-Host "  pyocd flash -t cw32l012c8 --pack $pack -O connect_mode=halt -f 1M build\gcc\foc_test.elf"
            exit 0
        }
        Start-Sleep -Milliseconds 150
    }
    Write-Host "No SWD response. Use the NRST pin/test point, or the UART ISP path."
    exit 1
}
finally {
    Pop-Location
}
