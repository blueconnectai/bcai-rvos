"""
BlueConnect.ai BCAI-RVFT (Open-Tier) - Standalone RMAP/AXI4-Lite Bootload Test
Verifies that the exported open-tier SoC compiles and runs cleanly with zero
fault-tolerant RTL files present (G_ENABLE_FT defaults to false):
  1. G_HOLD_CPU_ON_BOOT=true holds the single-core NEORV32 cleanly in reset
     with status.cpu_in_reset == 1 and status.scrub_active == 0.
  2. Streams an RV32I machine-code image over s_axil_mgmt_* into IMEM (0x0000_0000).
  3. Releases cpu_hold_reset and verifies 0xCAFEBABE written to DMEM (0x8000_0000)
     with zero supervisor errors.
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


@cocotb.test()
async def test_open_tier_boot(dut) -> None:
    """Standalone open-tier RMAP/AXI4-Lite firmware upload and RV32I execution test."""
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

    # Release cpu_hold_reset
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


def test_run_open_tier_boot(tmp_path: Path) -> None:
    """Pytest entry point: builds exported open-tier tree with default G_ENABLE_FT=false."""
    from cocotb_tools.runner import get_runner
    from ghdl_env import configure_ghdl_cocotb_env

    configure_ghdl_cocotb_env(TB_DIR)
    runner = get_runner("ghdl")
    build_dir = tmp_path / "sim_open_tier_export"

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

    # Note: G_ENABLE_FT is intentionally omitted to verify exported default (false)!
    runner.test(
        hdl_toplevel="bcai_rvft_top",
        hdl_toplevel_library="work",
        test_module="test_open_tier_boot",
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