# BlueConnect.ai BCAI-RVFT Workspace Rules

## Shell & Environment (Windows PowerShell 5.1)
- When executing shell commands on Windows, always chain commands with `;` (semicolon) instead of `&&`.

## Architecture & RTL Constraints
- All custom RTL in `rtl/` MUST be written in pure, vendor-independent **VHDL-2008**.
- NEVER instantiate vendor-specific primitives (Xilinx UNISIM, Microchip SmartFusion/PolarFire, Lattice, NanoXplore) inside `rtl/`. Isolate all vendor-specific BRAM/ECC macros and PLLs inside `tech_map/<vendor>/`.
- Use standard **AXI4 / AXI4-Lite / AXI4-Stream** interfaces for all interconnect and SpaceWire/RMAP peripheral wrappers.
- All finite state machines in fault-tolerant domains must use safe state encoding with explicit `when others =>` recovery to `IDLE` and an SEU error flag pulse.

## Register Maps (Single Source of Truth)
- Never hand-edit generated register RTL, C headers, or Python register maps.
- Define all memory-mapped registers in `regs/*.cheby` and regenerate outputs via `scripts/gen_regs.ps1` (or `scripts/gen_regs.sh`) using CERN `cheby`.

## Verification & Simulation
- Primary simulation toolchain: **GHDL + cocotb + pytest** (`tb/cocotb/`).
- Every new RTL module or register block must include a runnable `pytest` / `cocotb` test before finishing a task.
