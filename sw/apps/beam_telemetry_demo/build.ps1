<#
.SYNOPSIS
    Builds the bare-metal RV32I beam_telemetry_demo firmware for BCAI-RVFT.
.DESCRIPTION
    Auto-detects riscv64-unknown-elf-gcc, riscv32-unknown-elf-gcc, or
    riscv-none-elf-gcc on PATH or common Windows install locations, compiles
    crt0.S and main.c against link.ld, and emits beam_telemetry_demo.bin.
#>
[CmdletBinding()]
param(
    [string]$OutDir = ""
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$AppDir = $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $OutDir = $AppDir
}
$Prefixes = @(
    "riscv64-unknown-elf",
    "riscv32-unknown-elf",
    "riscv-none-elf"
)

function Find-RiscvToolchain {
    # 1. Search current PATH first
    foreach ($prefix in $Prefixes) {
        $gccCmd = Get-Command "$prefix-gcc" -ErrorAction SilentlyContinue
        if ($gccCmd) {
            $binDir = Split-Path -Parent $gccCmd.Source
            return @{
                Prefix  = $prefix
                Gcc     = $gccCmd.Source
                Objcopy = Join-Path $binDir "$prefix-objcopy.exe"
                Objdump = Join-Path $binDir "$prefix-objdump.exe"
                Size    = Join-Path $binDir "$prefix-size.exe"
            }
        }
    }

    # 2. Check AMD Vivado/Vitis bundled RISC-V GCC (e.g. C:\AMDDesignTools\2025.2\gnu\riscv\nt\bin)
    $amdMatches = @(Get-Item -Path "C:\AMDDesignTools\*\gnu\riscv\nt\bin\riscv64-unknown-elf-gcc.exe" -ErrorAction SilentlyContinue | Sort-Object FullName -Descending)
    if ($amdMatches.Count -gt 0) {
        $gccPath = $amdMatches[0].FullName
        $binDir  = Split-Path -Parent $gccPath
        return @{
            Prefix  = "riscv64-unknown-elf"
            Gcc     = $gccPath
            Objcopy = Join-Path $binDir "riscv64-unknown-elf-objcopy.exe"
            Objdump = Join-Path $binDir "riscv64-unknown-elf-objdump.exe"
            Size    = Join-Path $binDir "riscv64-unknown-elf-size.exe"
        }
    }

    # 3. Search common Windows toolchain directories
    $searchRoots = @(
        "C:\xpack*",
        "C:\Program Files\xpack*",
        "C:\Program Files\riscv*",
        "C:\riscv*",
        "C:\tools\xpack*",
        "C:\tools\riscv*",
        (Join-Path $env:LOCALAPPDATA "xPacks"),
        (Join-Path $env:USERPROFILE "Downloads\xpack*"),
        (Join-Path $env:USERPROFILE "xpack*")
    )

    foreach ($rootPattern in $searchRoots) {
        $roots = @(Get-Item -Path $rootPattern -ErrorAction SilentlyContinue)
        foreach ($root in $roots) {
            foreach ($prefix in $Prefixes) {
                $matches = @(Get-ChildItem -Path $root.FullName -Recurse -Filter "$prefix-gcc.exe" -File -ErrorAction SilentlyContinue)
                if ($matches.Count -gt 0) {
                    $gccPath = $matches[0].FullName
                    $binDir  = Split-Path -Parent $gccPath
                    return @{
                        Prefix  = $prefix
                        Gcc     = $gccPath
                        Objcopy = Join-Path $binDir "$prefix-objcopy.exe"
                        Objdump = Join-Path $binDir "$prefix-objdump.exe"
                        Size    = Join-Path $binDir "$prefix-size.exe"
                    }
                }
            }
        }
    }

    return $null
}

$tc = Find-RiscvToolchain
if (-not $tc) {
    Write-Host ""
    Write-Host "[ERROR] No RISC-V bare-metal GCC toolchain found on PATH or common Windows install folders." -ForegroundColor Red
    Write-Host "        Searched prefixes: $($Prefixes -join ', ')" -ForegroundColor Yellow
    Write-Host ""
    Write-Host "Install hint (xPack GNU RISC-V Embedded GCC for Windows x64):" -ForegroundColor Cyan
    Write-Host "  1. Download the latest win32-x64 .zip from:"
    Write-Host "     https://github.com/xpack-dev-tools/riscv-none-elf-gcc-xpack/releases"
    Write-Host "  2. Extract to C:\xpack-riscv-none-elf-gcc"
    Write-Host "  3. Add C:\xpack-riscv-none-elf-gcc\bin to your PATH (or re-run this script; it auto-detects C:\xpack*)."
    Write-Host ""
    exit 1
}

Write-Host "[INFO] Using RISC-V toolchain: $($tc.Gcc)" -ForegroundColor Green

if (-not (Test-Path $OutDir)) {
    New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
}

$ElfPath   = Join-Path $OutDir "beam_telemetry_demo.elf"
$BinPath   = Join-Path $OutDir "beam_telemetry_demo.bin"
$LdPath    = Join-Path $AppDir "link.ld"
$Crt0      = Join-Path $AppDir "crt0.S"
$MainC     = Join-Path $AppDir "main.c"
$SwInclude = Resolve-Path (Join-Path $AppDir "..\..\include")

$CFlags = @(
    "-march=rv32i_zicsr",
    "-mabi=ilp32",
    "-O2",
    "-Wall",
    "-Wextra",
    "-I$SwInclude",
    "-ffreestanding",
    "-nostdlib",
    "-nostartfiles",
    "-ffunction-sections",
    "-fdata-sections",
    "-Wl,-T,$LdPath",
    "-Wl,--gc-sections"
)

& $tc.Gcc @CFlags $Crt0 $MainC -o $ElfPath
if ($LASTEXITCODE -ne 0) {
    throw "Compilation/linking failed with exit code $LASTEXITCODE"
}

& $tc.Objcopy -O binary $ElfPath $BinPath
if ($LASTEXITCODE -ne 0) {
    throw "objcopy failed with exit code $LASTEXITCODE"
}

# Pad binary to 4-byte word alignment for 32-bit ECC IMEM upload
$rawBytes = [System.IO.File]::ReadAllBytes($BinPath)
$rem = $rawBytes.Length % 4
if ($rem -ne 0) {
    $padLen = 4 - $rem
    $padded = New-Object byte[] ($rawBytes.Length + $padLen)
    [System.Array]::Copy($rawBytes, $padded, $rawBytes.Length)
    [System.IO.File]::WriteAllBytes($BinPath, $padded)
    $rawBytes = $padded
}

$ImemLimit = 16384
if ($rawBytes.Length -gt $ImemLimit) {
    throw "Firmware image ($($rawBytes.Length) bytes) exceeds 16 KiB IMEM limit ($ImemLimit bytes)"
}

if (Test-Path $tc.Size) {
    & $tc.Size $ElfPath
}

Write-Host "[OK] Built $BinPath ($($rawBytes.Length) bytes / $ImemLimit bytes IMEM)" -ForegroundColor Green
