# BlueConnect.ai BCAI-RVFT - Single-Source-of-Truth Register Map Generator (PowerShell 5.1)
# Regenerates VHDL-2008 RTL, C headers (sw/include/regs/ + compatibility shims),
# Python register maps (tb/cocotb/regs/ + sdk/python/bcai_soc_hal/regs/), and
# Markdown documentation (docs/regs/) from regs/*.cheby using CERN cheby.

$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$VenvCheby = Join-Path $RepoRoot ".venv\Scripts\cheby.exe"

if (Test-Path $VenvCheby) {
    $ChebyCmd = $VenvCheby
} else {
    $ChebyCmd = "cheby"
}

$RegsDir     = Join-Path $RepoRoot "regs"
$RtlOutDir   = Join-Path $RepoRoot "rtl\regs"
$COutDir     = Join-Path $RepoRoot "sw\include\regs"
$CCompatDir  = Join-Path $RepoRoot "sw\include"
$PyTbDir     = Join-Path $RepoRoot "tb\cocotb\regs"
$PySdkDir    = Join-Path $RepoRoot "sdk\python\bcai_soc_hal\regs"
$DocOutDir   = Join-Path $RepoRoot "docs\regs"

foreach ($dir in @($RtlOutDir, $COutDir, $CCompatDir, $PyTbDir, $PySdkDir, $DocOutDir)) {
    if (-not (Test-Path $dir)) {
        New-Item -ItemType Directory -Path $dir -Force | Out-Null
    }
}

foreach ($pyDir in @($PyTbDir, $PySdkDir)) {
    $pyInit = Join-Path $pyDir "__init__.py"
    if (-not (Test-Path $pyInit)) {
        Set-Content -Path $pyInit -Value "# Auto-generated cheby register map package" -Encoding ASCII
    }
}

$ChebyFiles = Get-ChildItem -Path $RegsDir -Filter "*.cheby" | Sort-Object Name
if ($ChebyFiles.Count -eq 0) {
    Write-Error "No .cheby files found in $RegsDir"
    exit 1
}

foreach ($file in $ChebyFiles) {
    $baseName = $file.BaseName
    $vhdlOut  = Join-Path $RtlOutDir  "${baseName}_regs.vhd"
    $cOut     = Join-Path $COutDir    "${baseName}_regs.h"
    $cCompat  = Join-Path $CCompatDir "${baseName}_regs.h"
    $pyTbOut  = Join-Path $PyTbDir    "${baseName}_regs.py"
    $pySdkOut = Join-Path $PySdkDir   "${baseName}_regs.py"
    $docOut   = Join-Path $DocOutDir  "${baseName}_regs.md"

    Write-Host "[gen_regs] Processing $($file.Name) using $ChebyCmd ..."

    & $ChebyCmd --header args --input $file.FullName --hdl vhdl --gen-hdl $vhdlOut
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    & $ChebyCmd --header args --input $file.FullName --gen-c $cOut
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    Copy-Item -Path $cOut -Destination $cCompat -Force

    & $ChebyCmd --header args --input $file.FullName --consts-style python --gen-consts $pyTbOut
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    Copy-Item -Path $pyTbOut -Destination $pySdkOut -Force

    & $ChebyCmd --header args --input $file.FullName --doc md --gen-doc $docOut
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "  -> $vhdlOut"
    Write-Host "  -> $cOut (compat: $cCompat)"
    Write-Host "  -> $pyTbOut + $pySdkOut"
    Write-Host "  -> $docOut"
}

Write-Host "[gen_regs] Done."
