# BlueConnect.ai BCAI-RVFT — Open-Tier RISC-V SoC

Vendor-independent, pure **VHDL-2008** single-core **NEORV32** RISC-V SoC with an
AXI4-Lite management/RMAP bootload bus, synchronous Block RAM IMEM/DMEM, and a
Cheby-generated `rvft_supervisor` CSR block.

Customer RV32I firmware images compiled for this Open-Tier SoC are **100% binary
drop-in compatible** with the commercial **BCAI-RVFT Fault-Tolerant Flight Tier**.

## Unified 32-Bit SoC Address Map

| Address Range | Region | Open-Tier Implementation | Commercial FT Upgrade (`G_ENABLE_FT=true`) |
| :--- | :--- | :--- | :--- |
| `0x0000_0000`–`0x0000_FFFF` | IMEM (16 KiB) | `axil_simple_bram` (unencoded BRAM) | Hsiao (39,32) SECDED `bram_scrubber` |
| `0x8000_0000`–`0x8000_FFFF` | DMEM (8 KiB) | `axil_simple_bram` (unencoded BRAM) | Hsiao (39,32) SECDED `bram_scrubber` |
| `0xF000_0000`–`0xF000_00FF` | `rvft_supervisor` | Cheby AXI4-Lite CSRs (`cpu_hold_reset`) | Live DCLS/ECC counters, `fault_pc`, `0xDEAD` fault injection |
| All other addresses | Expansion | `m_axil_ext_*` AXI4-Lite master | `m_axil_ext_*` + ECSS SpaceWire Router & RMAP IP |

## Quick Start (GHDL + cocotb + pytest)

```powershell
# 1. Run standalone open-tier simulation test
pytest -v

# 2. (Optional) Regenerate supervisor CSRs after editing regs/rvft_supervisor.cheby
.\scripts\gen_regs.ps1

# 3. Build bare-metal RV32I beam telemetry demo firmware
.\sw\apps\beam_telemetry_demo\build.ps1
```

## Commercial Upgrade Path: BCAI-RVFT Fault-Tolerant Flight Tier

Setting `G_ENABLE_FT => true` with the BlueConnect.ai commercial FT IP package
upgrades this exact SoC (same address map, same CSRs, same firmware binaries) with:

- **Dual-Core Lockstep (DCLS) NEORV32** (`neorv32_dcls_wrapper`) with temporal skew,
  RVFI trace comparison, fault PC capture, and autonomous hardware warm-reset rollback.
- **Hsiao (39,32) SECDED ECC BRAM + Background Scrubbers** (`bram_scrubber`) with
  pipelined syndrome/correction stages and zero-wait-state scrubber writeback.
- **ECSS-E-ST-50-12C / 50-52C SpaceWire Router + Verified RMAP Target** and
  **BCAI-UHSS** hardware-in-the-loop (HITL) bootloader/telemetry tooling.

Contact **BlueConnect.ai** (`https://www.blueconnect.ai`) for flight-tier licensing.