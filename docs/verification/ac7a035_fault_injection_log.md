# ALINX AC7A035 Live Hardware Fault-Injection Log & FMEA Boundary

## Verification Maturity Status

> **Important Distinction (Hardware Fault Injection vs. Particle Beam Testing):**
> - **Completed:** Deterministic RTL simulation (**GHDL + cocotb + pytest**, 12/12 passing) and **live physical FPGA silicon hardware fault injection** on an ALINX **AC7A035 (`xc7a35t_0`)** Artix-7 board over **60.0 Mbps SpaceWire RMAP** (`BCAI-UHSS` adapter `UHSS_BXRSE9`, `2026-12-02 UTC`).
> - **Scheduled (Not Yet Executed):** Heavy-ion / proton SEE irradiation testing at the **Paul Scherrer Institut Proton Irradiation Facility (PSI PIF)** is planned for upcoming radiation qualification; no beam-measured cross-section ($\sigma_{\text{SEU}}$) is claimed prior to PSI PIF execution.

---

## Verbatim 4-Stage Live AC7A035 Hardware Fault-Injection Transcript

Executed on physical ALINX `AC7A035` (`xc7a35tfgg484-2`) programmed with the routed `BCAI-RVFT` bitstream (`100 MHz` SoC, `60.0 Mbps` SpaceWire link on CON4 Port 0, reply path `(1,)`):

```text
[INIT] BCAI-RVFT RMAP Bootloader (LIVE BCAI-UHSS) | target_path=() target_la=0xFE reply_path=(1,) key=0x00
[UHSS] Opened UHSS_BXRSE9 (SDK 1.0.0-PRO-x64); bringing up SpaceWire link (requested 50 Mbps -> HW 60.0 Mbps)...
[UHSS] Link UP (state_raw=5, tx_credits=56, err_flags=0x00, rate=60.0 Mbps)
[BOOT] Asserting cpu_hold_reset + clear_counters (CTRL=0x0000010F)...
[BOOT] Verified cpu_in_reset=1 (STATUS=0x00000008, dcls_err_cnt=0)
[BOOT] Streaming 436 bytes (109 RV32I words) to ECC IMEM @ 0x00000000...
[BOOT] Reading back 436 bytes from ECC IMEM for bit-exact verification...
[BOOT] IMEM readback verification PASSED (100% match).
[BOOT] Releasing cpu_hold_reset (CTRL=0x00000007)...
[BOOT] DCLS NEORV32 cores running (STATUS=0x00000000).

Phase              |      Magic |  Heartbeat |  GoldenCRC | SRAM_Err |     Status | DCLS_Err | ECC_CE | ECC_UE |    FaultPC
---------------------------------------------------------------------------------------------------------------------------
baseline_1         | 0xCAFEBABE |         16 | 0x83B77D56 |        0 | 0x00000000 |        0 |      0 |      0 | 0x00000000
baseline_2         | 0xCAFEBABE |         58 | 0x228D421E |        0 | 0x00000000 |        0 |      0 |      0 | 0x00000000
[PASS][a] Baseline bootload healthy (magic=0xCAFEBABE, heartbeat advancing, 0 errors).
[INJ ][b] Writing 0xDEAD0102 to fault_inj @ 0xF0000018 (DMEM word 0x10 1-bit flip)...
dmem_1b_ce         | 0xCAFEBABE |         77 | 0x05278D36 |        0 | 0x00000000 |        0 |      1 |      0 | 0x00000000
[PASS][b] Hsiao SECDED scrubber repaired DMEM 1-bit flip (ecc_ce_cnt=1, sram_errors=0).
[INJ ][c] Writing 0xDEAD0004 to fault_inj @ 0xF0000018 (DCLS Core B 1-cycle glitch)...
dcls_glitch_post1  | 0xCAFEBABE |         96 | 0x8DDEEC61 |        0 | 0x00000001 |        1 |      1 |      0 | 0x00000110
dcls_glitch_post2  | 0xCAFEBABE |        142 | 0x35BA25C3 |        0 | 0x00000001 |        1 |      1 |      0 | 0x00000110
[PASS][c] DCLS detected mismatch & executed live warm-reset rollback (dcls_err_cnt=1, fault_pc=0x00000110, heartbeat 77 -> 96 -> 142).
[INJ ][d] Writing 0xDEAD0113 to fault_inj @ 0xF0000018 (DMEM word 0x11 2-bit flip)...
dmem_2b_ue         | 0xCAFEBABE |        156 | 0x3F52BC33 |        0 | 0x00000003 |        1 |      1 |      1 | 0x00000110
[PASS][d] Hsiao SECDED detected DMEM 2-bit UE (ecc_ue_cnt=1, status=0x00000003).
[CLR ][d] Clearing supervisor counters & latches (CTRL=0x00000107)...
post_clear         | 0xCAFEBABE |        175 | 0xFC5C02BF |        0 | 0x00000000 |        0 |      0 |      0 | 0x00000000

[OK] ALL 4 FAULT-INJECTION STAGES PASSED! Logged 7 snapshot(s) to build\vivado_ac7a035\fault_inj_bringup.csv
```

### Live Silicon Run 2 — `v0.5.0` Idempotent Recovery & `status.boot_cause` Verification (UTC `2026-12-02 19:23`)

Executed on physical ALINX `AC7A035` (`xc7a35t_0`) programmed with the `v0.5.0` bitstream (`status.boot_cause` at bit 4 + cold-reset-only `mission_chkpt_0`/`1` CSRs + `756 B` idempotent recovery `beam_telemetry_demo.bin`):

| Timestamp (UTC) | Phase | Magic | Heartbeat | GoldenCRC | SRAM_Err | Status | DCLS_Err | ECC_CE | ECC_UE | FaultPC |
| :--- | :--- | :--- | ---: | :--- | ---: | :--- | ---: | ---: | ---: | :--- |
| `19:23:17.139` | `baseline_1` | `0xCAFEBABE` | `16` | `0x83B77D56` | `0` | `0x00000000` | `0` | `0` | `0` | `0x00000000` |
| `19:23:17.420` | `baseline_2` | `0xCAFEBABE` | `58` | `0x228D421E` | `0` | `0x00000000` | `0` | `0` | `0` | `0x00000000` |
| `19:23:17.545` | `dmem_1b_ce` | `0xCAFEBABE` | `77` | `0x05278D36` | `0` | `0x00000000` | `0` | `1` | `0` | `0x00000000` |
| `19:23:17.669` | `dcls_glitch_post1` | `0xCAFEBABE` | `95` | `0x26752AAB` | `0` | **`0x00000011`** | `1` | `1` | `0` | `0x00000218` |
| `19:23:17.934` | `dcls_glitch_post2` | `0xCAFEBABE` | `136` | `0xBA3BEFCF` | `0` | **`0x00000011`** | `1` | `1` | `0` | `0x00000218` |
| `19:23:18.065` | `dmem_2b_ue` | `0xCAFEBABE` | `153` | `0xB8E3AAB5` | `0` | **`0x00000013`** | `1` | `1` | `1` | `0x00000218` |
| `19:23:18.198` | `post_clear` | `0xCAFEBABE` | `174` | `0x69309584` | `0` | **`0x00000010`** | `0` | `0` | `0` | `0x00000000` |

*Key Silicon Proof:* On DCLS Core B glitch injection (`0xDEAD_0004`), hardware latches `status.boot_cause = 1` alongside `dcls_mismatch_latched = 1` (`0x00000011`), captures `fault_pc = 0x00000218`, and executes warm-reset rollback while `heartbeat` continues monotonically (`77 -> 95 -> 136 -> 153 -> 174`, `sram_errors = 0`). After `clear_counters` (`CTRL = 0x00000107`), all error counters/latches return to `0` while `status.boot_cause` remains `1` (`0x00000010`), confirming hardware reset-provenance persistence until the next cold reset or RMAP `cpu_hold_reset` bootload.

### Live Silicon Run 1 — `v0.4.0` Baseline Archive (UTC `2026-12-02 04:26`)

| Timestamp (UTC) | Phase | Magic | Heartbeat | GoldenCRC | SRAM_Err | Status | DCLS_Err | ECC_CE | ECC_UE | FaultPC |
| :--- | :--- | :--- | ---: | :--- | ---: | :--- | ---: | ---: | ---: | :--- |
| `04:26:59.267` | `baseline_1` | `0xCAFEBABE` | `16` | `0x83B77D56` | `0` | `0x00000000` | `0` | `0` | `0` | `0x00000000` |
| `04:26:59.550` | `baseline_2` | `0xCAFEBABE` | `58` | `0x228D421E` | `0` | `0x00000000` | `0` | `0` | `0` | `0x00000000` |
| `04:26:59.673` | `dmem_1b_ce` | `0xCAFEBABE` | `77` | `0x05278D36` | `0` | `0x00000000` | `0` | `1` | `0` | `0x00000000` |
| `04:26:59.799` | `dcls_glitch_post1` | `0xCAFEBABE` | `96` | `0x8DDEEC61` | `0` | `0x00000001` | `1` | `1` | `0` | `0x00000110` |
| `04:27:00.085` | `dcls_glitch_post2` | `0xCAFEBABE` | `142` | `0x35BA25C3` | `0` | `0x00000001` | `1` | `1` | `0` | `0x00000110` |
| `04:27:00.203` | `dmem_2b_ue` | `0xCAFEBABE` | `156` | `0x3F52BC33` | `0` | `0x00000003` | `1` | `1` | `1` | `0x00000110` |
| `04:27:00.328` | `post_clear` | `0xCAFEBABE` | `175` | `0xFC5C02BF` | `0` | `0x00000000` | `0` | `0` | `0` | `0x00000000` |

---

## Fault-Containment FMEA Boundary Table

| Fault Domain | Failure Mode | Hardware Mitigation (`BCAI-RVFT`) | Detection & Recovery Semantics | Residual / Out-of-Scope Boundary |
| :--- | :--- | :--- | :--- | :--- |
| **CPU Pipeline / ALU / Register File** | Single-event upset or transient glitch in Core A or Core B | Dual-Core Lockstep (DCLS) with 2-cycle temporal skew & synchronized external inputs | Immediate comparator mismatch (`dcls_err_cnt++`, `fault_pc` latched, `status.boot_cause=1`), autonomous warm-reset rollback; firmware resumes idempotently using cold-reset-only `mission_chkpt_0/1` | Simultaneous identical multi-bit upset in both cores separated by exactly 2 cycles; non-idempotent external actuator side-effects if software omits checkpoint gating |
| **On-Chip IMEM / DMEM BRAM (1-bit)** | Single-bit cell upset in instruction or data memory | Hsiao (39,32) SECDED + autonomous background Port B scrubber | Transparent inline correction + background write-back healing (`ecc_ce_cnt++`, `sram_errors=0`, zero CPU stall) | None for isolated single-bit upsets within scrub interval |
| **On-Chip IMEM / DMEM BRAM (2-bit)** | Double-bit upset within one 39-bit codeword | Hsiao (39,32) DED syndrome detector | Uncorrectable error flagged (`ecc_ue_cnt++`, `status.ecc_ue_latched=1`, `ecc_ue_alert_o=1`, AXI `SLVERR` on host read) for FDIR/RMAP reload | Cannot auto-correct 2-bit or >=3-bit upsets in a single word; requires supervisor reload or system safe-mode |
| **Control & Bus FSMs** | Illegal state transition from control-flip-flop SEU | Safe one-hot encoding (`syn_encoding="safe,onehot"`) + explicit `when others =>` recovery | Automatic transition to `IDLE` + 1-cycle `fsm_seu_err_o` alert pulse | In-flight AXI transaction must be retried by RMAP initiator or recovered via DCLS rollback |
| **SRAM FPGA Configuration Memory (CRAM)** | Routing or LUT bit flip on SRAM-based FPGAs (e.g., Artix-7) | Architectural TMR/DCLS isolates logic upsets; flash/rad-hard targets (PolarFire/RTG4/NG-Medium) immune to CRAM SEU | On SRAM FPGAs, detected via DCLS mismatch or external configuration scrubber (SEM IP / SelectMAP) | **Not mitigated by RTL alone on SRAM FPGAs** — requires external/ICAP CRAM scrubbing or flash/antifuse/rad-hard FPGA fabric for flight |
| **Clock / Power / Common-Mode Reset** | Clock loss, brown-out, or SEL (latch-up) | Clean synchronous cold reset (`rst_n_i`) | External spacecraft power/watchdog supervisor must power-cycle & reload via RMAP | Out of SoC RTL scope; handled by board-level current-limiting/watchdog supervisor |