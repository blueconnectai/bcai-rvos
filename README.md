# BlueConnect.ai BCAI-RVOS — Open-Tier RISC-V SoC

Vendor-independent, pure **VHDL-2008** single-core **NEORV32** RISC-V SoC with an
open **AXI4-Lite** management/bootload bus (`s_axil_mgmt_*`), synchronous Block RAM
IMEM/DMEM, standard RISC-V **CLINT (`MTIME`/`MTIMECMP`)**, **UART0**, **8-bit GPIO**,
configurable ISA extension generics, and a Cheby-generated `rvft_supervisor` CSR block.

Customer RV32 firmware images compiled for **BCAI-RVOS** are **100% binary drop-in
compatible** with the commercial **BCAI-RVFT Fault-Tolerant Flight Tier** (`G_ENABLE_FT=true`).

## Booting & Testing via Open `s_axil_mgmt_*` (No SpaceWire/RMAP Required)

You do **not** need SpaceWire or RMAP IP to simulate, prototype, or deploy **BCAI-RVOS**:

1. Set `G_HOLD_CPU_ON_BOOT => true` and `G_BOOT_MODE_SELECT => 2` (default for remote bootload).
2. Connect any AXI4-Lite master (cocotb testbench, JTAG-to-AXI, UART-to-AXI, PCIe/DMA host, or
   microcontroller SPI bridge) to `s_axil_mgmt_*`.
3. Stream your compiled RV32 binary into IMEM starting at `0x0000_0000` (and optionally initialize
   DMEM at `0x8000_0000`).
4. Write `0x0000_0000` to `rvft_supervisor.CTRL` (`0xF000_0000`) to clear `cpu_hold_reset` and
   release the processor.

## Unified 32-Bit SoC Address Map & Peripherals

| Address Range | Region | Open-Tier Implementation (`BCAI-RVOS`) | Commercial FT Upgrade (`BCAI-RVFT`, `G_ENABLE_FT=true`) |
| :--- | :--- | :--- | :--- |
| `0x0000_0000`–`0x0000_FFFF` | IMEM (16 KiB) | `axil_simple_bram` (uncached BRAM) | Hsiao (39,32) SECDED `bram_scrubber` |
| `0x8000_0000`–`0x8000_FFFF` | DMEM (8 KiB) | `axil_simple_bram` (uncached BRAM) | Hsiao (39,32) SECDED `bram_scrubber` |
| `0xF000_0000`–`0xF000_00FF` | `rvft_supervisor` | Cheby AXI4-Lite CSRs (`cpu_hold_reset`) | Live DCLS/ECC counters, `fault_pc`, `0xDEAD` fault injection |
| `0xFFF4_0000`–`0xFFF4_FFFF` | RISC-V CLINT | 64-bit `MTIME` / `MTIMECMP` timer IRQ | Identical (cycle-exact across DCLS cores) |
| `0xFFF5_0000`–`0xFFF5_00FF` | UART0 | 16-deep RX/TX FIFO (`uart0_txd_o`/`rxd_i`) | Identical (2-FF synchronized before DCLS skew pipe) |
| `0xFFFC_0000`–`0xFFFC_00FF` | GPIO | 8-bit `gpio_o` / `gpio_i` | Identical (2-FF synchronized before DCLS skew pipe) |
| All other addresses | Expansion | `m_axil_ext_*` AXI4-Lite master | `m_axil_ext_*` + ECSS SpaceWire Router & RMAP IP |

## Configurable ISA Extensions & Deterministic Uncached Memory Policy

`bcai_rvft_top` exposes top-level generics to tailor compute performance (e.g., CoreMark or DSP/FPU workloads) without editing RTL:

- `G_RISCV_ISA_C` (`true`), `G_RISCV_ISA_M` (`true`), `G_RISCV_ISA_Zicntr` (`true`)
- `G_RISCV_ISA_Zfinx` (`false`), `G_RISCV_ISA_Zba` (`false`), `G_RISCV_ISA_Zbb` (`false`), `G_RISCV_ISA_Zbs` (`false`)

### Two-Tier Bus & Memory Architecture Roadmap

- **Tier-1 (Current Release — Deterministic Uncached Tightly-Coupled BRAM):**
  Both `ICACHE_EN` and `DCACHE_EN` are intentionally tied `false`. On-chip IMEM/DMEM BRAMs deliver
  single-cycle deterministic latency with zero unprotected cache-SRAM SEU surface.
- **Tier-2 (Planned High-Bandwidth Expansion — 64/128-Bit AXI4 & AXI4-Stream DMA):**
  The `rvft_supervisor` FDIR shell and AXI interconnect boundary are strictly decoupled from
  NEORV32-specific signals to support future off-chip **EDAC DDR3/SDRAM** (with coherent L1 caches),
  **Gigabit Ethernet**, **ECSS SpaceFibre**, **ML inference accelerators**, and **64-bit RISC-V (CVA6)**
  core integration over full burst AXI4 / AXI4-Stream DMA channels.

## Quick Start (GHDL + cocotb + pytest)

```powershell
# 1. Run standalone open-tier simulation tests (Bootload + UART0/GPIO/CLINT MTIME)
pytest -v

# 2. (Optional) Regenerate supervisor CSRs after editing regs/rvft_supervisor.cheby
.\scripts\gen_regs.ps1

# 3. Build bare-metal RV32I beam telemetry demo firmware
.\sw\apps\beam_telemetry_demo\build.ps1
```

## Artix-7 XC7A35T Footprint & Commercial Upgrade Path (`BCAI-RVFT`)

| Resource (`xc7a35tfgg484-2`, 16 KiB IMEM + 8 KiB DMEM, 100 MHz) | BCAI-RVOS (Open-Tier OOC) | BCAI-RVFT (AC7A035 Flight PR `v0.5.0`) |
| :--- | :--- | :--- |
| **Slice LUTs (LUT6)** | `2,709 / 20,800` (`13.02%`) | `12,943 / 20,800` (`62.23%`) |
| **Flip-Flops** | `1,678 / 41,600` (`4.03%`) | `10,654 / 41,600` (`25.61%`) |
| **Latches** | `0` | `0` |
| **BRAM36 Tiles** | `7 / 50` (`14.00%`) `[RAMB36=7, RAMB18=0]` | `19 / 50` (`38.00%`) `[RAMB36=17, RAMB18=4]` |
| **DSP48E1** | `0 / 90` (`0.00%`) | `1 / 90` (`1.11%`) |
| **Timing WNS (100 MHz)** | `+2.658 ns` (OOC post-synth) | `+0.573 ns` (`clk_100`) / `+0.154 ns` (`clk_200` post-route) |

### Verification Evidence Bundle (`docs/verification/`)
- [docs/verification/vivado_xc7a35t_summary.md](docs/verification/vivado_xc7a35t_summary.md) — Exact Vivado 2025.2 Artix-7 `xc7a35tfgg484-2` utilization & timing signoff for both `BCAI-RVOS` (OOC) and `BCAI-RVFT` (Post-Route).
- [docs/verification/ac7a035_fault_injection_log.md](docs/verification/ac7a035_fault_injection_log.md) — Verbatim 4-stage live ALINX `AC7A035` hardware fault-injection transcript over 60 Mbps SpaceWire RMAP plus Fault-Containment FMEA boundary table.

Setting `G_ENABLE_FT => true` with the BlueConnect.ai commercial **BCAI-RVFT** flight-tier package
upgrades this exact SoC (same address map, same CSRs, same firmware binaries) with:

- **Dual-Core Lockstep (DCLS) NEORV32** (`neorv32_dcls_wrapper`) with 2-cycle temporal skew,
  synchronized external peripherals, RVFI trace comparison, fault PC capture, `status.boot_cause`,
  cold-reset-only `mission_chkpt_0`/`1` checkpoint registers, and autonomous warm-reset rollback.
- **Hsiao (39,32) SECDED ECC BRAM + Background Scrubbers** (`bram_scrubber`) with pipelined syndrome/correction stages.
- **ECSS-E-ST-50-12C / 50-52C SpaceWire Router + Verified RMAP Target** and **BCAI-UHSS** HITL tooling.

Contact **BlueConnect.ai** (`https://www.blueconnect.ai`) for flight-tier licensing.