#requires -Version 5.1
<#
    Build the CW32L012 sensorless FOC firmware with arm-none-eabi-gcc.
    Usage:
        powershell -ExecutionPolicy Bypass -File .\build.ps1
        powershell -ExecutionPolicy Bypass -File .\build.ps1 -Rebuild
#>
param(
    [switch]$Rebuild,
    [switch]$Safe,
    [switch]$Bridge,
    [switch]$Hfi
)

$ErrorActionPreference = 'Stop'
$projectDir = $PSScriptRoot
$toolchain  = 'C:\tools\xpack-arm-none-eabi-gcc-15.2.1-1.1'
$gcc        = Join-Path $toolchain 'bin\arm-none-eabi-gcc.exe'
$objcopy    = Join-Path $toolchain 'bin\arm-none-eabi-objcopy.exe'
$size       = Join-Path $toolchain 'bin\arm-none-eabi-size.exe'

if (-not (Test-Path $gcc)) {
    throw "arm-none-eabi-gcc not found: $gcc"
}

if ($Bridge -and $Hfi) { throw '-Bridge is passive and cannot be combined with -Hfi' }
$name = if ($Bridge) { 'bridge_test' } elseif ($Hfi) { 'foc_test_hfi' } elseif ($Safe) { 'foc_test_safe' } else { 'foc_test' }
$outDir = Join-Path $projectDir 'build\gcc'
if ($Rebuild -and (Test-Path $outDir)) {
    Remove-Item $outDir -Recurse -Force
}
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

$sources = @(
    Get-ChildItem (Join-Path $projectDir 'lib\src\*.c') | ForEach-Object FullName
    Get-ChildItem (Join-Path $projectDir 'user\src\*.c') | ForEach-Object FullName
    (Resolve-Path (Join-Path $projectDir 'user\startup_cw32l012.s')).Path
)

$defineArgs = @()
if ($Safe)   { $defineArgs += '-DAPP_AUTO_START=0' }
if ($Bridge) { $defineArgs += '-DBRIDGE_TEST' }
if ($Hfi)    { $defineArgs += '-DHFI_ENABLE=1' }

$gccArgs = @(
    '-mcpu=cortex-m0plus', '-mthumb', '-O2', '-g3',
    '-Wall', '-Wextra', '-Wno-unused-parameter',
    '-ffunction-sections', '-fdata-sections', '-std=gnu11',
    '-I.', '-Icmsis/include', '-Ilib/inc', '-Iuser/inc', '-Iuser',
    '-T', 'link/CW32L012_FLASH.ld',
    '--specs=nosys.specs', '--specs=nano.specs',
    '-Wl,--gc-sections',
    "-Wl,-Map=$outDir\$name.map",
    '-o', "$outDir\$name.elf"
) + $defineArgs + $sources + @('-lm')

Push-Location $projectDir
try {
    Write-Host "Building CW32L012 sensorless FOC ($name) ..."
    $ErrorActionPreference = 'Continue'
    & $gcc @gccArgs 2>&1 | ForEach-Object { Write-Host $_ }
    $code = $LASTEXITCODE
    $ErrorActionPreference = 'Stop'
    if ($code -ne 0) {
        throw "gcc failed with exit code $code"
    }

    & $size "$outDir\$name.elf"
    if ($LASTEXITCODE -ne 0) { throw 'arm-none-eabi-size failed' }

    & $objcopy -O ihex   "$outDir\$name.elf" "$outDir\$name.hex"
    if ($LASTEXITCODE -ne 0) { throw 'HEX conversion failed' }
    & $objcopy -O binary "$outDir\$name.elf" "$outDir\$name.bin"
    if ($LASTEXITCODE -ne 0) { throw 'BIN conversion failed' }

    Write-Host "OK -> $outDir\$name.elf"
}
finally {
    Pop-Location
}
