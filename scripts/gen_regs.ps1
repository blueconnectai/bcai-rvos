# BlueConnect.ai BCAI-RVFT - Register Map Generator (Windows PowerShell 5.1)
# Regenerates VHDL-2008 RTL, C headers, Python constants, and Markdown docs
# from regs/*.cheby using CERN cheby.

$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$VenvCheby = Join-Path $RepoRoot ".venv\Scripts\cheby.exe"

if (Test-Path $VenvCheby) {
    $ChebyCmd = $VenvCheby
} else {
    $ChebyCmd = "cheby"
}

$RegsDir   = Join-Path $RepoRoot "regs"
$RtlOutDir = Join-Path $RepoRoot "rtl\regs"
$COutDir   = Join-Path $RepoRoot "sw\include"
$PyOutDir  = Join-Path $RepoRoot "tb\cocotb\regs"
$DocOutDir = Join-Path $RepoRoot "docs\regs"

foreach ($dir in @($RtlOutDir, $COutDir, $PyOutDir, $DocOutDir)) {
    if (-not (Test-Path $dir)) {
        New-Item -ItemType Directory -Path $dir -Force | Out-Null
    }
}

$PyInit = Join-Path $PyOutDir "__init__.py"
if (-not (Test-Path $PyInit)) {
    Set-Content -Path $PyInit -Value "# Auto-generated cheby register map package" -Encoding ASCII
}

$ChebyFiles = Get-ChildItem -Path $RegsDir -Filter "*.cheby" | Sort-Object Name
if ($ChebyFiles.Count -eq 0) {
    Write-Error "No .cheby files found in $RegsDir"
    exit 1
}

foreach ($file in $ChebyFiles) {
    $baseName = $file.BaseName
    $vhdlOut  = Join-Path $RtlOutDir "${baseName}_regs.vhd"
    $cOut     = Join-Path $COutDir   "${baseName}_regs.h"
    $pyOut    = Join-Path $PyOutDir  "${baseName}_regs.py"
    $docOut   = Join-Path $DocOutDir "${baseName}_regs.md"

    Write-Host "[gen_regs] Processing $($file.Name) using $ChebyCmd ..."

    & $ChebyCmd --header args --input $file.FullName --hdl vhdl --gen-hdl $vhdlOut
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    & $ChebyCmd --header args --input $file.FullName --gen-c $cOut
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    & $ChebyCmd --header args --input $file.FullName --consts-style python --gen-consts $pyOut
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    & $ChebyCmd --header args --input $file.FullName --doc md --gen-doc $docOut
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Write-Host "  -> $vhdlOut"
    Write-Host "  -> $cOut"
    Write-Host "  -> $pyOut"
    Write-Host "  -> $docOut"
}

Write-Host "[gen_regs] Done."
