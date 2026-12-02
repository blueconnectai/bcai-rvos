"""
BlueConnect.ai BCAI-RVOS (Open-Tier) - Standalone Verification Suite (GHDL + cocotb + pytest)
Verifies that the exported open-tier SoC compiles and runs cleanly with zero
fault-tolerant RTL files present (G_ENABLE_FT defaults to false):
  1. test_open_tier_boot:
     - G_HOLD_CPU_ON_BOOT=true holds single-core NEORV32 in reset (`cpu_in_reset=1`, `scrub_active=0`).
     - Streams an RV32I machine-code image over open `s_axil_mgmt_*` into IMEM (`0x0000_0000`).
     - Releases `cpu_hold_reset` and verifies `0xCAFEBABE` written to DMEM (`0x8000_0000`).
  2. test_open_tier_uart_gpio_mtime:
     - Uploads an RV32I peripheral & interrupt program via `s_axil_mgmt_*`.
     - Verifies UART0 serial TX (`0x55` decoded at 8 cycles/bit on `uart0_txd_o`).
     - Verifies GPIO input sampling (`gpio_i=0xA5` -> `DMEM[0x8000_0004]`).
     - Verifies RISC-V CLINT `MTIME`/`MTIMECMP` Machine Timer Interrupts toggling `gpio_o`
       (`0x00 -> 0x5A -> 0x00`) and incrementing `DMEM[0x8000_0000]`.
"""

from __future__ import annotations

import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

TB_DIR = Path(__file__).resolve().parent
REPO_ROOT = TB_DIR.parents[1]
if str(TB_DIR) not in sys.path:
    sys.path.insert(0, str(TB_DIR))

from regs import rvft_supervisor_regs as sup_regs  # noqa: E402

IMEM_BASE_ADDR = 0x0000_0000
DMEM_BASE_ADDR = 0x8000_0000
SUPERVISOR_BASE_ADDR = 0xF000_0000

RV32I_BOOTLOAD_PROGRAM = [
    0x8000_00B7,  # lui  x1, 0x80000
    0xCAFE_C137,  # lui  x2, 0xCAFEC
    0xABE1_0113,  # addi x2, x2, -1346 (0xCAFE_BABE)
    0x0020_A023,  # sw   x2, 0(x1)
    0x1050_0073,  # wfi
    0xFFDF_F06F,  # jal  x0, -4
]

UART0_TEST_BYTE = 0x55
UART0_CLKS_PER_BIT = 8
GPIO_INPUT_PATTERN = 0xA5
GPIO_TOGGLE_MASK = 0x5A


def _rv_lui(rd: int, imm20: int) -> int:
    return ((imm20 & 0xFFFFF) << 12) | ((rd & 0x1F) << 7) | 0x37


def _rv_addi(rd: int, rs1: int, imm12: int) -> int:
    return ((imm12 & 0xFFF) << 20) | ((rs1 & 0x1F) << 15) | ((rd & 0x1F) << 7) | 0x13


def _rv_xori(rd: int, rs1: int, imm12: int) -> int:
    return ((imm12 & 0xFFF) << 20) | ((rs1 & 0x1F) << 15) | (4 << 12) | ((rd & 0x1F) << 7) | 0x13


def _rv_lw(rd: int, rs1: int, offset: int) -> int:
    return ((offset & 0xFFF) << 20) | ((rs1 & 0x1F) << 15) | (2 << 12) | ((rd & 0x1F) << 7) | 0x03


def _rv_sw(rs2: int, rs1: int, offset: int) -> int:
    imm = offset & 0xFFF
    return (((imm >> 5) & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | (2 << 12) | ((imm & 0x1F) << 7) | 0x23


def _rv_csrw(csr: int, rs1: int) -> int:
    return ((csr & 0xFFF) << 20) | ((rs1 & 0x1F) << 15) | (1 << 12) | 0x73


def _rv_jal(rd: int, offset: int) -> int:
    imm = offset & 0x1FFFFF
    return (
        (((imm >> 20) & 0x1) << 31)
        | (((imm >> 1) & 0x3FF) << 21)
        | (((imm >> 11) & 0x1) << 20)
        | (((imm >> 12) & 0xFF) << 12)
        | ((rd & 0x1F) << 7)
        | 0x6F
    )


def build_uart_gpio_mtime_program() -> list[int]:
    """Assemble RV32I bare-metal firmware exercising UART0 TX, GPIO I/O, and CLINT MTIME IRQ."""
    main_code = [
        _rv_lui(1, 0x80000),
        _rv_sw(0, 1, 0),
        _rv_lui(4, 0xFFFC0),
        _rv_sw(0, 4, 4),
        _rv_lw(10, 4, 0),
        _rv_sw(10, 1, 4),
        _rv_lui(3, 0xFFF50),
        _rv_addi(10, 0, 3),
        _rv_sw(10, 3, 4),
        _rv_addi(10, 0, 2),
        _rv_sw(10, 3, 0),
        _rv_addi(10, 0, UART0_TEST_BYTE),
        _rv_sw(10, 3, 8),
        _rv_addi(10, 0, 0x80),
        _rv_csrw(0x305, 10),
        _rv_lui(5, 0xFFF44),
        _rv_lui(6, 0xFFF4C),
        _rv_sw(0, 5, 4),
        _rv_lw(10, 6, -8),
        _rv_addi(10, 10, 80),
        _rv_sw(10, 5, 0),
        _rv_addi(10, 0, 0x80),
        _rv_csrw(0x304, 10),
        _rv_addi(10, 0, 0x08),
        _rv_csrw(0x300, 10),
        0x1050_0073,  # wfi
        _rv_jal(0, -4),
    ]
    prog = main_code + [_rv_addi(0, 0, 0)] * (32 - len(main_code))
    prog.extend([
        _rv_lw(12, 1, 0),
        _rv_addi(12, 12, 1),
        _rv_sw(12, 1, 0),
        _rv_lw(13, 4, 4),
        _rv_xori(13, 13, GPIO_TOGGLE_MASK),
        _rv_sw(13, 4, 4),
        _rv_lw(12, 6, -8),
        _rv_addi(12, 12, 120),
        _rv_sw(12, 5, 0),
        0x3020_0073,  # mret
    ])
    return prog


async def _reset_dut(dut, cycles: int = 6) -> None:
    dut.rst_n_i.value = 0
    dut.s_axil_mgmt_awvalid.value = 0
    dut.s_axil_mgmt_awaddr.value = 0
    dut.s_axil_mgmt_awprot.value = 0
    dut.s_axil_mgmt_wvalid.value = 0
    dut.s_axil_mgmt_wdata.value = 0
    dut.s_axil_mgmt_wstrb.value = 0
    dut.s_axil_mgmt_bready.value = 0
    dut.s_axil_mgmt_arvalid.value = 0
    dut.s_axil_mgmt_araddr.value = 0
    dut.s_axil_mgmt_arprot.value = 0
    dut.s_axil_mgmt_rready.value = 0
    dut.m_axil_ext_awready.value = 1
    dut.m_axil_ext_wready.value = 1
    dut.m_axil_ext_bvalid.value = 0
    dut.m_axil_ext_bresp.value = 0
    dut.m_axil_ext_arready.value = 1
    dut.m_axil_ext_rvalid.value = 0
    dut.m_axil_ext_rdata.value = 0
    dut.m_axil_ext_rresp.value = 0
    dut.uart0_rxd_i.value = 1
    dut.gpio_i.value = 0
    dut.irq_mei_i.value = 0
    dut.dcls_fault_inj_i.value = 0
    dut.bram_seu_inj_en_i.value = 0
    dut.bram_seu_inj_adr_i.value = 0
    dut.bram_seu_inj_msk_i.value = 0
    await ClockCycles(dut.clk_i, cycles)
    dut.rst_n_i.value = 1
    await RisingEdge(dut.clk_i)


async def axil_write(dut, addr: int, data: int, strb: int = 0xF) -> int:
    dut.s_axil_mgmt_awaddr.value = addr
    dut.s_axil_mgmt_awprot.value = 0
    dut.s_axil_mgmt_awvalid.value = 1
    dut.s_axil_mgmt_wdata.value = data
    dut.s_axil_mgmt_wstrb.value = strb
    dut.s_axil_mgmt_wvalid.value = 1
    dut.s_axil_mgmt_bready.value = 1

    aw_done = False
    w_done = False
    for _ in range(100):
        await RisingEdge(dut.clk_i)
        if not aw_done and int(dut.s_axil_mgmt_awready.value) == 1:
            aw_done = True
            dut.s_axil_mgmt_awvalid.value = 0
        if not w_done and int(dut.s_axil_mgmt_wready.value) == 1:
            w_done = True
            dut.s_axil_mgmt_wvalid.value = 0
        if aw_done and w_done:
            break
    else:
        raise AssertionError(f"AXI4-Lite write address/data timeout @ 0x{addr:08X}")

    for _ in range(100):
        if int(dut.s_axil_mgmt_bvalid.value) == 1:
            bresp = int(dut.s_axil_mgmt_bresp.value)
            await RisingEdge(dut.clk_i)
            dut.s_axil_mgmt_bready.value = 0
            return bresp
        await RisingEdge(dut.clk_i)
    raise AssertionError(f"AXI4-Lite BVALID timeout @ 0x{addr:08X}")


async def axil_read(dut, addr: int) -> tuple[int, int]:
    dut.s_axil_mgmt_araddr.value = addr
    dut.s_axil_mgmt_arprot.value = 0
    dut.s_axil_mgmt_arvalid.value = 1
    dut.s_axil_mgmt_rready.value = 1

    for _ in range(100):
        await RisingEdge(dut.clk_i)
        if int(dut.s_axil_mgmt_arready.value) == 1:
            dut.s_axil_mgmt_arvalid.value = 0
            break
    else:
        raise AssertionError(f"AXI4-Lite ARREADY timeout @ 0x{addr:08X}")

    for _ in range(100):
        if int(dut.s_axil_mgmt_rvalid.value) == 1:
            rdata = int(dut.s_axil_mgmt_rdata.value)
            rresp = int(dut.s_axil_mgmt_rresp.value)
            await RisingEdge(dut.clk_i)
            dut.s_axil_mgmt_rready.value = 0
            return rdata, rresp
        await RisingEdge(dut.clk_i)
    raise AssertionError(f"AXI4-Lite RVALID timeout @ 0x{addr:08X}")


def _neorv32_core_sources() -> list[Path]:
    file_list = REPO_ROOT / "vendor" / "neorv32" / "rtl" / "file_list_core.f"
    neorv_root = REPO_ROOT / "vendor" / "neorv32"
    sources: list[Path] = []
    for raw in file_list.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        sources.append(Path(line.replace("$NEORV32_HOME", str(neorv_root))))
    return sources


async def _capture_uart_byte(dut, clks_per_bit: int, max_wait_cycles: int = 2000) -> int:
    for _ in range(max_wait_cycles):
        await RisingEdge(dut.clk_i)
        if int(dut.uart0_txd_o.value) == 0:
            break
    else:
        raise AssertionError("Timed out waiting for UART0 start bit")
    await ClockCycles(dut.clk_i, clks_per_bit // 2)
    assert int(dut.uart0_txd_o.value) == 0
    rx_byte = 0
    for bit_idx in range(8):
        await ClockCycles(dut.clk_i, clks_per_bit)
        rx_byte |= int(dut.uart0_txd_o.value) << bit_idx
    await ClockCycles(dut.clk_i, clks_per_bit)
    assert int(dut.uart0_txd_o.value) == 1
    return rx_byte


@cocotb.test()
async def test_open_tier_boot(dut) -> None:
    """Standalone open-tier AXI4-Lite firmware upload and RV32I execution test."""
    cocotb.start_soon(Clock(dut.clk_i, 10, unit="ns").start())
    await _reset_dut(dut)
    await ClockCycles(dut.clk_i, 20)

    status_val, rresp = await axil_read(dut, SUPERVISOR_BASE_ADDR + sup_regs.ADDR_RVFT_SUPERVISOR_STATUS)
    assert rresp == 0
    assert (status_val & sup_regs.RVFT_SUPERVISOR_STATUS_CPU_IN_RESET) != 0
    assert (status_val & sup_regs.RVFT_SUPERVISOR_STATUS_SCRUB_ACTIVE) == 0

    assert await axil_write(dut, DMEM_BASE_ADDR, 0x0000_0000) == 0
    for idx, word in enumerate(RV32I_BOOTLOAD_PROGRAM):
        assert await axil_write(dut, IMEM_BASE_ADDR + idx * 4, word) == 0

    for idx, expected in enumerate(RV32I_BOOTLOAD_PROGRAM):
        rdata, rresp = await axil_read(dut, IMEM_BASE_ADDR + idx * 4)
        assert (rdata, rresp) == (expected, 0)

    assert await axil_write(dut, SUPERVISOR_BASE_ADDR + sup_regs.ADDR_RVFT_SUPERVISOR_CTRL, 0x0000_0000) == 0

    dmem_val = 0
    for _ in range(30):
        await ClockCycles(dut.clk_i, 15)
        dmem_val, rresp = await axil_read(dut, DMEM_BASE_ADDR)
        assert rresp == 0
        if dmem_val == 0xCAFE_BABE:
            break

    assert dmem_val == 0xCAFE_BABE, f"Expected 0xCAFEBABE at DMEM 0x80000000, got 0x{dmem_val:08X}"

    dcls_cnt, _ = await axil_read(dut, SUPERVISOR_BASE_ADDR + sup_regs.ADDR_RVFT_SUPERVISOR_DCLS_ERR_CNT)
    ce_cnt, _ = await axil_read(dut, SUPERVISOR_BASE_ADDR + sup_regs.ADDR_RVFT_SUPERVISOR_ECC_CE_CNT)
    ue_cnt, _ = await axil_read(dut, SUPERVISOR_BASE_ADDR + sup_regs.ADDR_RVFT_SUPERVISOR_ECC_UE_CNT)
    assert dcls_cnt == 0 and ce_cnt == 0 and ue_cnt == 0
    assert int(dut.dcls_locked_o.value) == 1
    assert int(dut.fsm_seu_err_o.value) == 0


@cocotb.test()
async def test_open_tier_uart_gpio_mtime(dut) -> None:
    """Standalone open-tier UART0 TX, GPIO I/O, and CLINT MTIME/MTIMECMP interrupt test."""
    cocotb.start_soon(Clock(dut.clk_i, 10, unit="ns").start())
    await _reset_dut(dut)
    dut.gpio_i.value = GPIO_INPUT_PATTERN
    await ClockCycles(dut.clk_i, 20)

    assert int(dut.uart0_txd_o.value) == 1
    prog = build_uart_gpio_mtime_program()
    assert await axil_write(dut, DMEM_BASE_ADDR, 0x0000_0000) == 0
    assert await axil_write(dut, DMEM_BASE_ADDR + 4, 0x0000_0000) == 0
    for idx, word in enumerate(prog):
        assert await axil_write(dut, IMEM_BASE_ADDR + idx * 4, word) == 0

    uart_task = cocotb.start_soon(_capture_uart_byte(dut, UART0_CLKS_PER_BIT))
    gpio_history: list[int] = [int(dut.gpio_o.value)]

    async def _watch_gpio() -> None:
        while len(gpio_history) < 4:
            await RisingEdge(dut.clk_i)
            val = int(dut.gpio_o.value)
            if val != gpio_history[-1]:
                gpio_history.append(val)

    gpio_task = cocotb.start_soon(_watch_gpio())
    assert await axil_write(dut, SUPERVISOR_BASE_ADDR + sup_regs.ADDR_RVFT_SUPERVISOR_CTRL, 0x0000_0000) == 0

    tx_byte = await uart_task
    assert tx_byte == UART0_TEST_BYTE

    irq_cnt = 0
    for _ in range(40):
        await ClockCycles(dut.clk_i, 30)
        irq_cnt, rresp = await axil_read(dut, DMEM_BASE_ADDR)
        assert rresp == 0
        if irq_cnt >= 2 and len(gpio_history) >= 3:
            break

    gpio_task.cancel()
    gpio_in_captured, _ = await axil_read(dut, DMEM_BASE_ADDR + 4)
    assert (gpio_in_captured & 0xFF) == GPIO_INPUT_PATTERN
    assert irq_cnt >= 2
    assert gpio_history[:3] == [0x00, GPIO_TOGGLE_MASK, 0x00]
    assert int(dut.dcls_locked_o.value) == 1
    assert int(dut.fsm_seu_err_o.value) == 0


def _build_open_tier_sim(build_dir: Path):
    from cocotb_tools.runner import get_runner
    from ghdl_env import configure_ghdl_cocotb_env

    configure_ghdl_cocotb_env(TB_DIR)
    runner = get_runner("ghdl")

    runner.build(
        hdl_library="neorv32",
        sources=_neorv32_core_sources(),
        hdl_toplevel=None,
        build_dir=build_dir,
        build_args=["--std=08", "-frelaxed"],
        always=True,
    )

    open_sources = [
        REPO_ROOT / "rtl" / "regs" / "axi4lite_pkg.vhd",
        REPO_ROOT / "rtl" / "regs" / "rvft_supervisor_regs.vhd",
        REPO_ROOT / "rtl" / "open_tier" / "neorv32_single_wrapper.vhd",
        REPO_ROOT / "rtl" / "open_tier" / "axil_simple_bram.vhd",
        REPO_ROOT / "rtl" / "spw_rmap" / "spw_rmap_axi_stub.vhd",
        REPO_ROOT / "rtl" / "top" / "bcai_rvft_top.vhd",
    ]
    runner.build(
        hdl_library="work",
        sources=open_sources,
        hdl_toplevel="bcai_rvft_top",
        build_dir=build_dir,
        build_args=["--std=08", "-frelaxed"],
        always=True,
    )
    return runner


def test_run_open_tier_boot(tmp_path: Path) -> None:
    """Pytest entry point: builds exported open-tier tree with default G_ENABLE_FT=false."""
    build_dir = tmp_path / "sim_open_tier_export"
    runner = _build_open_tier_sim(build_dir)
    runner.test(
        hdl_toplevel="bcai_rvft_top",
        hdl_toplevel_library="work",
        test_module="test_open_tier_boot",
        testcase="test_open_tier_boot",
        build_dir=build_dir,
        test_dir=build_dir,
        test_args=["--std=08", "-frelaxed"],
        parameters={
            "G_BOOT_MODE_SELECT": 2,
            "G_HOLD_CPU_ON_BOOT": True,
            "G_USE_PROPRIETARY_SPW": False,
            "G_ECC_ADDR_WIDTH": 6,
            "G_DMEM_ADDR_WIDTH": 6,
        },
    )


def test_run_open_tier_uart_gpio_mtime(tmp_path: Path) -> None:
    """Pytest entry point: verifies UART0 TX, GPIO I/O, and CLINT MTIME IRQ (default G_ENABLE_FT=false)."""
    build_dir = tmp_path / "sim_open_tier_periph"
    runner = _build_open_tier_sim(build_dir)
    runner.test(
        hdl_toplevel="bcai_rvft_top",
        hdl_toplevel_library="work",
        test_module="test_open_tier_boot",
        testcase="test_open_tier_uart_gpio_mtime",
        build_dir=build_dir,
        test_dir=build_dir,
        test_args=["--std=08", "-frelaxed"],
        parameters={
            "G_BOOT_MODE_SELECT": 2,
            "G_HOLD_CPU_ON_BOOT": True,
            "G_USE_PROPRIETARY_SPW": False,
            "G_ECC_ADDR_WIDTH": 6,
            "G_DMEM_ADDR_WIDTH": 6,
        },
    )