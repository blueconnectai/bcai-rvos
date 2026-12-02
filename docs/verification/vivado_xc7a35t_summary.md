# Vivado 2025.2 Artix-7 XC7A35T Utilization & Timing Signoff

All figures below were generated using **AMD Vivado v2025.2 (64-bit, Build 6299465)** targeting
**`xc7a35tfgg484-2`** (speed grade `-2`) with identical on-chip memory sizing (**16 KiB IMEM + 8 KiB DMEM**)
and a **100 MHz** SoC clock (`10.000 ns` period).

## Side-by-Side Resource & Timing Comparison

| Metric (`xc7a35tfgg484-2`, 16 KiB IMEM + 8 KiB DMEM) | `BCAI-RVOS` (Open-Tier OOC) | `BCAI-RVFT` (AC7A035 Flight Post-Route `v0.5.0`) |
| :--- | :--- | :--- |
| **Top Entity / Flow** | `bcai_rvft_top` (`G_ENABLE_FT=false`, OOC post-synth) | `ac7a035_top` (`G_ENABLE_FT=true`, full place & route) |
| **Slice LUTs (LUT6)** | `2,709 / 20,800` (`13.02%`) | `12,943 / 20,800` (`62.23%`)* |
| **Flip-Flops (Slice Registers)** | `1,678 / 41,600` (`4.03%`) | `10,654 / 41,600` (`25.61%`) |
| **Latches** | `0` | `0` |
| **Block RAM Tiles (`BRAM36`)** | `7 / 50` (`14.00%`) `[RAMB36=7, RAMB18=0]` | `19 / 50` (`38.00%`) `[RAMB36=17, RAMB18=4]` |
| **DSP48E1** | `0 / 90` (`0.00%`) | `1 / 90` (`1.11%`) |
| **Setup Slack — WNS (`clk_100`, 100 MHz)** | **`+2.658 ns`** (`TNS = 0.000 ns`, `0` failing endpoints) | **`+0.573 ns`** (`TNS = 0.000 ns`, `0 / 22,043` failing endpoints) |
| **Setup Slack — WNS (`clk_200`, 200 MHz SpW TX)** | *N/A (Open AXI4-Lite stub)* | **`+0.154 ns`** (`TNS = 0.000 ns`, `0 / 794` failing endpoints) |
| **Hold Slack — WHS** | *OOC post-synth* | **`+0.033 ns`** (`THS = 0.000 ns`, `0 / 27,984` failing endpoints) |
| **Pulse Width Slack — WPWS** | *OOC post-synth* | **`+1.100 ns`** (`TPWS = 0.000 ns`, `0 / 11,114` failing endpoints) |
| **Post-Route DRC / Critical Warnings** | `0` errors, `0` critical warnings | `0` DRC errors, `0` critical warnings |

*\*Note: `12,943` LUT6 / `10,654` FF reflects the latest `v0.5.0` live-silicon routed flight build (`2026-12-02 20:15`) with `status.boot_cause`, cold-reset-only `mission_chkpt_0`/`1` hardware checkpoint CSRs, pipelined Hsiao (39,32) SECDED BRAM scrubbers, live `0xDEAD`-guarded fault injection (`G_ENABLE_FAULT_INJ=true`), Dual-Core Lockstep NEORV32, 5-port ECSS SpaceWire Router, RMAP Target, MMCM, and AC7A035 board I/O. Earlier routed baselines measured `12,806` LUT6 / `10,426` FF (`v0.4.0`, `+0.379 ns clk_100` WNS) and `12,731` LUT6 / `9,970` FF (pre-fault-injection).*

## Architectural Notes
- **Zero-Latch Pure VHDL-2008:** All custom SoC RTL compiles cleanly in both GHDL and Vivado with `0` inferred latches.
- **True Dual-Port `RAMB36E1` Inference:** Both open-tier `axil_simple_bram` (`7` `RAMB36E1` total) and flight-tier Hsiao (39,32) SECDED `bram_scrubber` (`19` `BRAM36` total including SpaceWire FIFOs) map cleanly to dedicated Block RAM primitives with zero LUTRAM explosion.
- **Tightly-Coupled Uncached Policy:** `ICACHE_EN=false` and `DCACHE_EN=false` eliminate unprotected cache-SRAM SEU surface while delivering deterministic on-chip memory timing.