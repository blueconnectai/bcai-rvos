-- =============================================================================
-- BlueConnect.ai BCAI-RVFT - Fault-Tolerant RISC-V SoC Top-Level
-- Pure VHDL-2008: Integrates Dual-Core Lockstep NEORV32, Hsiao (39,32) SECDED
-- ECC IMEM & ECC DMEM with autonomous scrubbers, Cheby AXI4-Lite Supervisor
-- CSRs (with cpu_hold_reset + G_HOLD_CPU_ON_BOOT), open/proprietary SpaceWire
-- RMAP AXI4-Lite master switch, and unified safe-FSM AXI4-Lite interconnect.
--
-- Unified 32-bit SoC AXI4-Lite Address Map (RMAP Master & DCLS CPU XBUS):
--   0x0000_0000 .. 0x0000_FFFF : ECC-Protected IMEM (u_imem_scrubber, Hsiao 39,32)
--   0x8000_0000 .. 0x8000_FFFF : ECC-Protected DMEM (u_dmem_scrubber, Hsiao 39,32)
--   0xF000_0000 .. 0xF000_00FF : rvft_supervisor CSRs (Cheby AXI4-Lite)
--   All other addresses        : External AXI4-Lite expansion master (m_axil_ext_*)
-- =============================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.axi4lite_pkg.all;

entity bcai_rvft_top is
  generic (
    G_CLOCK_FREQUENCY     : natural                := 100_000_000;
    G_BOOT_MODE_SELECT    : natural range 0 to 2   := 0; -- 0=Bootloader, 1=Custom, 2=External ECC IMEM @ 0x00000000
    G_HOLD_CPU_ON_BOOT    : boolean                := false;
    G_USE_PROPRIETARY_SPW : boolean                := false;
    G_ENABLE_FT           : boolean                := false; -- true=DCLS + Hsiao SECDED BRAM; false=Open-Tier single-core + simple BRAM
    G_ENABLE_FAULT_INJ    : boolean                := true; -- Enable live/BIST fault injection (pruned when false)
    G_IMEM_SIZE           : natural                := 16 * 1024;
    G_DMEM_SIZE           : natural                := 8 * 1024;
    G_ECC_ADDR_WIDTH      : positive               := 8;  -- ECC IMEM word address width (2**8 = 256 words)
    G_DMEM_ADDR_WIDTH     : positive               := 8;  -- ECC DMEM word address width (2**8 = 256 words)
    G_SCRUB_PERIOD        : natural                := 16; -- Background scrub cadence in cycles
    G_LOCKSTEP_DELAY      : natural range 0 to 4   := 2;
    G_ROLLBACK_CYCLES     : positive range 2 to 64 := 8;
    -- Configurable RISC-V ISA extensions (forwarded cleanly to CPU wrapper)
    G_RISCV_ISA_C         : boolean                := true;
    G_RISCV_ISA_M         : boolean                := true;
    G_RISCV_ISA_Zicntr    : boolean                := true;
    G_RISCV_ISA_Zfinx     : boolean                := false;
    G_RISCV_ISA_Zba       : boolean                := false;
    G_RISCV_ISA_Zbb       : boolean                := false;
    G_RISCV_ISA_Zbs       : boolean                := false
  );
  port (
    clk_i              : in  std_logic;
    rst_n_i            : in  std_logic;

    -- External AXI4-Lite Management / RMAP Injection Subordinate Port
    s_axil_mgmt_awvalid : in  std_logic := '0';
    s_axil_mgmt_awready : out std_logic;
    s_axil_mgmt_awaddr  : in  std_logic_vector(31 downto 0) := (others => '0');
    s_axil_mgmt_awprot  : in  std_logic_vector(2 downto 0)  := (others => '0');
    s_axil_mgmt_wvalid  : in  std_logic := '0';
    s_axil_mgmt_wready  : out std_logic;
    s_axil_mgmt_wdata   : in  std_logic_vector(31 downto 0) := (others => '0');
    s_axil_mgmt_wstrb   : in  std_logic_vector(3 downto 0)  := (others => '0');
    s_axil_mgmt_bvalid  : out std_logic;
    s_axil_mgmt_bready  : in  std_logic := '0';
    s_axil_mgmt_bresp   : out std_logic_vector(1 downto 0);
    s_axil_mgmt_arvalid : in  std_logic := '0';
    s_axil_mgmt_arready : out std_logic;
    s_axil_mgmt_araddr  : in  std_logic_vector(31 downto 0) := (others => '0');
    s_axil_mgmt_arprot  : in  std_logic_vector(2 downto 0)  := (others => '0');
    s_axil_mgmt_rvalid  : out std_logic;
    s_axil_mgmt_rready  : in  std_logic := '0';
    s_axil_mgmt_rdata   : out std_logic_vector(31 downto 0);
    s_axil_mgmt_rresp   : out std_logic_vector(1 downto 0);

    -- External AXI4-Lite Peripheral Expansion Master (DDR3 / SpaceWire CSRs / Peripherals)
    m_axil_ext_awvalid : out std_logic;
    m_axil_ext_awready : in  std_logic := '1';
    m_axil_ext_awaddr  : out std_logic_vector(31 downto 0);
    m_axil_ext_awprot  : out std_logic_vector(2 downto 0);
    m_axil_ext_wvalid  : out std_logic;
    m_axil_ext_wready  : in  std_logic := '1';
    m_axil_ext_wdata   : out std_logic_vector(31 downto 0);
    m_axil_ext_wstrb   : out std_logic_vector(3 downto 0);
    m_axil_ext_bvalid  : in  std_logic := '0';
    m_axil_ext_bready  : out std_logic;
    m_axil_ext_bresp   : in  std_logic_vector(1 downto 0) := "00";
    m_axil_ext_arvalid : out std_logic;
    m_axil_ext_arready : in  std_logic := '1';
    m_axil_ext_araddr  : out std_logic_vector(31 downto 0);
    m_axil_ext_arprot  : out std_logic_vector(2 downto 0);
    m_axil_ext_rvalid  : in  std_logic := '0';
    m_axil_ext_rready  : out std_logic;
    m_axil_ext_rdata   : in  std_logic_vector(31 downto 0) := (others => '0');
    m_axil_ext_rresp   : in  std_logic_vector(1 downto 0) := "00";

    -- Physical SpaceWire Data/Strobe Ports (active when G_USE_PROPRIETARY_SPW = true)
    spw_tx_clk_i       : in  std_logic := '0';
    spw_di_i           : in  std_logic_vector(3 downto 0) := (others => '0');
    spw_si_i           : in  std_logic_vector(3 downto 0) := (others => '0');
    spw_do_o           : out std_logic_vector(3 downto 0);
    spw_so_o           : out std_logic_vector(3 downto 0);
    spw_link_up_o      : out std_logic_vector(3 downto 0);

    -- Peripherals & Status
    uart0_txd_o        : out std_logic;
    uart0_rxd_i        : in  std_logic := '1';
    gpio_o             : out std_logic_vector(7 downto 0);
    gpio_i             : in  std_logic_vector(7 downto 0) := (others => '0');
    irq_mei_i          : in  std_logic := '0';

    -- Fault-Tolerance Status / Safety Alerts
    dcls_locked_o      : out std_logic;
    dcls_rollback_o    : out std_logic;
    dcls_mismatch_o    : out std_logic;
    ecc_ue_alert_o     : out std_logic;
    fsm_seu_err_o      : out std_logic;

    -- Verification / BIST Fault-Injection Ports (tie '0' in flight builds)
    dcls_fault_inj_i   : in  std_logic := '0';
    bram_seu_inj_en_i  : in  std_logic := '0';
    bram_seu_inj_adr_i : in  std_logic_vector(G_ECC_ADDR_WIDTH - 1 downto 0) := (others => '0');
    bram_seu_inj_msk_i : in  std_logic_vector(38 downto 0) := (others => '0')
  );
end entity bcai_rvft_top;

architecture rtl of bcai_rvft_top is

  -- Local Hsiao (39,32) codeword width constant (avoids compile-time dependency on hsiao_secded_pkg)
  constant C_ECC_CW_WIDTH : positive := 39;

  -- Fault-Tolerant DCLS NEORV32 wrapper component (excluded in open-tier customer exports)
  component neorv32_dcls_wrapper is
    generic (
      CLOCK_FREQUENCY    : natural                        := 100_000_000;
      G_BOOT_MODE_SELECT : natural range 0 to 2           := 0;
      BOOT_ADDR_CUSTOM   : std_ulogic_vector(31 downto 0) := x"00000000";
      IMEM_EN            : boolean                        := false;
      IMEM_SIZE          : natural                        := 16 * 1024;
      DMEM_EN            : boolean                        := false;
      DMEM_SIZE          : natural                        := 8 * 1024;
      RISCV_ISA_C        : boolean                        := true;
      RISCV_ISA_M        : boolean                        := true;
      RISCV_ISA_Zicntr   : boolean                        := true;
      RISCV_ISA_Zfinx    : boolean                        := false;
      RISCV_ISA_Zba      : boolean                        := false;
      RISCV_ISA_Zbb      : boolean                        := false;
      RISCV_ISA_Zbs      : boolean                        := false;
      XBUS_TIMEOUT       : natural                        := 2048;
      G_LOCKSTEP_DELAY   : natural range 0 to 4           := 2;
      G_ROLLBACK_CYCLES  : positive range 2 to 64         := 8
    );
    port (
      clk_i                 : in  std_logic;
      rst_n_i               : in  std_logic;
      dcls_en_i             : in  std_logic;
      auto_rollback_en_i    : in  std_logic;
      cpu_hold_reset_i      : in  std_logic := '0';
      dcls_mismatch_pulse_o : out std_logic;
      dcls_rollback_o       : out std_logic;
      dcls_locked_o         : out std_logic;
      fault_pc_o            : out std_logic_vector(31 downto 0);
      fsm_seu_err_o         : out std_logic;
      dcls_fault_inj_i      : in  std_logic := '0';
      xbus_adr_o            : out std_logic_vector(31 downto 0);
      xbus_dat_o            : out std_logic_vector(31 downto 0);
      xbus_cti_o            : out std_logic_vector(2 downto 0);
      xbus_tag_o            : out std_logic_vector(2 downto 0);
      xbus_we_o             : out std_logic;
      xbus_sel_o            : out std_logic_vector(3 downto 0);
      xbus_stb_o            : out std_logic;
      xbus_cyc_o            : out std_logic;
      xbus_dat_i            : in  std_logic_vector(31 downto 0) := (others => '0');
      xbus_ack_i            : in  std_logic := '0';
      xbus_err_i            : in  std_logic := '0';
      uart0_txd_o           : out std_logic;
      uart0_rxd_i           : in  std_logic := '1';
      gpio_o                : out std_logic_vector(7 downto 0);
      gpio_i                : in  std_logic_vector(7 downto 0) := (others => '0');
      irq_mei_i             : in  std_logic := '0'
    );
  end component neorv32_dcls_wrapper;

  -- Fault-Tolerant Hsiao SECDED BRAM scrubber component (excluded in open-tier customer exports)
  component bram_scrubber is
    generic (
      G_ADDR_WIDTH       : positive := 10;
      G_SCRUB_PERIOD     : natural  := 16;
      G_ENABLE_FAULT_INJ : boolean  := true
    );
    port (
      clk_i                : in  std_logic;
      rst_n_i              : in  std_logic;
      scrub_en_i           : in  std_logic;
      scrub_active_o       : out std_logic;
      ecc_ce_pulse_o       : out std_logic;
      ecc_ue_pulse_o       : out std_logic;
      fsm_seu_err_o        : out std_logic;
      host_en_i            : in  std_logic;
      host_we_i            : in  std_logic_vector(3 downto 0);
      host_addr_i          : in  std_logic_vector(G_ADDR_WIDTH - 1 downto 0);
      host_wdata_i         : in  std_logic_vector(31 downto 0);
      host_ready_o         : out std_logic;
      host_rdata_o         : out std_logic_vector(31 downto 0);
      host_rvalid_o        : out std_logic;
      host_ce_o            : out std_logic;
      host_ue_o            : out std_logic;
      seu_inj_en_i         : in  std_logic := '0';
      seu_inj_scrub_only_i : in  std_logic := '0';
      seu_inj_addr_i       : in  std_logic_vector(G_ADDR_WIDTH - 1 downto 0) := (others => '0');
      seu_inj_mask_i       : in  std_logic_vector(38 downto 0) := (others => '0')
    );
  end component bram_scrubber;

  -- Proprietary SpaceWire/RMAP wrapper component (lives in git-ignored rtl/spw_rmap/proprietary/)
  component spw_rmap_proprietary_top is
    generic (
      G_SYS_CLK_MHZ   : positive := 100;
      G_NUM_SPW_PORTS : positive := 4
    );
    port (
      sys_clk_i       : in  std_logic;
      spw_tx_clk_i    : in  std_logic := '0';
      areset_n_i      : in  std_logic;
      spw_di_i        : in  std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0);
      spw_si_i        : in  std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0);
      spw_do_o        : out std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0);
      spw_so_o        : out std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0);
      s_axil_mgmt_i   : in  t_axi4lite_subordinate_in;
      s_axil_mgmt_o   : out t_axi4lite_subordinate_out;
      m_axil_rmap_o   : out t_axi4lite_manager_out;
      m_axil_rmap_i   : in  t_axi4lite_manager_in;
      rmap_busy_o     : out std_logic;
      spw_link_up_o   : out std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0)
    );
  end component spw_rmap_proprietary_top;

  constant C_SYS_CLK_MHZ : positive := G_CLOCK_FREQUENCY / 1_000_000;

  -- Management / RMAP AXI4-Lite records
  signal mgmt_s_axil_i : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal mgmt_s_axil_o : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;
  signal rmap_m_axil_o : t_axi4lite_manager_out     := c_axi4lite_subordinate_in_zero;
  signal rmap_m_axil_i : t_axi4lite_manager_in      := c_axi4lite_subordinate_out_zero;
  signal rmap_busy_s   : std_logic;

  -- CPU XBUS-to-AXI4-Lite master record
  signal cpu_m_axil_o  : t_axi4lite_manager_out     := c_axi4lite_subordinate_in_zero;
  signal cpu_m_axil_i  : t_axi4lite_manager_in      := c_axi4lite_subordinate_out_zero;

  -- Unified arbitrated AXI4-Lite bus
  signal sys_axil_i    : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal sys_axil_o    : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;

  -- Subordinate AXI4-Lite channels
  signal imem_axil_i   : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal imem_axil_o   : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;
  signal dmem_axil_i   : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal dmem_axil_o   : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;
  signal sup_axil_i    : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal sup_axil_o    : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;
  signal sup_axil_o_eff: t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;
  signal ext_axil_o    : t_axi4lite_manager_out     := c_axi4lite_subordinate_in_zero;
  signal ext_axil_i    : t_axi4lite_manager_in      := c_axi4lite_subordinate_out_zero;

  -- Supervisor control & status signals
  signal ctrl_dcls_en          : std_logic;
  signal ctrl_scrub_en         : std_logic;
  signal ctrl_auto_rollback    : std_logic;
  signal ctrl_cpu_hold_reset   : std_logic;
  signal ctrl_clear_cnts       : std_logic;

  -- Key-protected hardware fault-injection CSR (0x18, magic_key == 0xDEAD)
  signal fault_inj_target      : std_logic_vector(2 downto 0);
  signal fault_inj_word_addr   : std_logic_vector(11 downto 0);
  signal fault_inj_magic_key   : std_logic_vector(15 downto 0);
  signal fault_inj_wr          : std_logic;

  signal csr_dcls_fault_inj_r  : std_logic := '0';
  signal csr_imem_inj_en_r     : std_logic := '0';
  signal csr_imem_inj_addr_r   : std_logic_vector(G_ECC_ADDR_WIDTH - 1 downto 0) := (others => '0');
  signal csr_imem_inj_mask_r   : std_logic_vector(C_ECC_CW_WIDTH - 1 downto 0) := (others => '0');
  signal csr_dmem_inj_en_r     : std_logic := '0';
  signal csr_dmem_inj_addr_r   : std_logic_vector(G_DMEM_ADDR_WIDTH - 1 downto 0) := (others => '0');
  signal csr_dmem_inj_mask_r   : std_logic_vector(C_ECC_CW_WIDTH - 1 downto 0) := (others => '0');

  signal eff_dcls_fault_inj    : std_logic;
  signal eff_imem_inj_en       : std_logic;
  signal eff_imem_inj_addr     : std_logic_vector(G_ECC_ADDR_WIDTH - 1 downto 0);
  signal eff_imem_inj_mask     : std_logic_vector(C_ECC_CW_WIDTH - 1 downto 0);

  -- G_HOLD_CPU_ON_BOOT override latch (active until first write to rvft_supervisor.ctrl)
  signal boot_hold_override_r  : std_logic := '0';
  signal sup_wr_ctrl_r         : std_logic := '0';
  signal sup_rd_ctrl_r         : std_logic := '0';
  signal eff_cpu_hold_reset    : std_logic;
  signal status_cpu_in_reset   : std_logic;
  signal boot_cause_r          : std_logic := '0';
  signal mission_chkpt_0_s     : std_logic_vector(31 downto 0);
  signal mission_chkpt_1_s     : std_logic_vector(31 downto 0);

  signal dcls_mismatch_latched : std_logic := '0';
  signal ecc_ue_latched        : std_logic := '0';
  signal imem_scrub_active     : std_logic;
  signal dmem_scrub_active     : std_logic;
  signal scrub_active          : std_logic;

  signal dcls_err_cnt_u : unsigned(31 downto 0) := (others => '0');
  signal ecc_ce_cnt_u   : unsigned(31 downto 0) := (others => '0');
  signal ecc_ue_cnt_u   : unsigned(31 downto 0) := (others => '0');
  signal fault_pc_reg   : std_logic_vector(31 downto 0) := (others => '0');

  -- DCLS wrapper signals
  signal dcls_mismatch_pulse : std_logic;
  signal dcls_rollback       : std_logic;
  signal dcls_locked         : std_logic;
  signal dcls_fault_pc       : std_logic_vector(31 downto 0);
  signal dcls_fsm_seu_err    : std_logic;

  -- CPU XBUS signals
  signal cpu_xbus_adr  : std_logic_vector(31 downto 0);
  signal cpu_xbus_dat  : std_logic_vector(31 downto 0);
  signal cpu_xbus_cti  : std_logic_vector(2 downto 0);
  signal cpu_xbus_tag  : std_logic_vector(2 downto 0);
  signal cpu_xbus_we   : std_logic;
  signal cpu_xbus_sel  : std_logic_vector(3 downto 0);
  signal cpu_xbus_stb  : std_logic;
  signal cpu_xbus_cyc  : std_logic;
  signal cpu_xbus_rdat : std_logic_vector(31 downto 0) := (others => '0');
  signal cpu_xbus_ack  : std_logic := '0';
  signal cpu_xbus_err  : std_logic := '0';

  -- IMEM BRAM scrubber signals
  signal imem_ce_pulse      : std_logic;
  signal imem_ue_pulse      : std_logic;
  signal imem_fsm_seu_err   : std_logic;
  signal imem_host_en       : std_logic := '0';
  signal imem_host_we       : std_logic_vector(3 downto 0) := (others => '0');
  signal imem_host_addr     : std_logic_vector(G_ECC_ADDR_WIDTH - 1 downto 0) := (others => '0');
  signal imem_host_wdata    : std_logic_vector(31 downto 0) := (others => '0');
  signal imem_host_ready    : std_logic;
  signal imem_host_rdata    : std_logic_vector(31 downto 0);
  signal imem_host_rvalid   : std_logic;
  signal imem_host_ce       : std_logic;
  signal imem_host_ue       : std_logic;

  -- DMEM BRAM scrubber signals
  signal dmem_ce_pulse      : std_logic;
  signal dmem_ue_pulse      : std_logic;
  signal dmem_fsm_seu_err   : std_logic;
  signal dmem_host_en       : std_logic := '0';
  signal dmem_host_we       : std_logic_vector(3 downto 0) := (others => '0');
  signal dmem_host_addr     : std_logic_vector(G_DMEM_ADDR_WIDTH - 1 downto 0) := (others => '0');
  signal dmem_host_wdata    : std_logic_vector(31 downto 0) := (others => '0');
  signal dmem_host_ready    : std_logic;
  signal dmem_host_rdata    : std_logic_vector(31 downto 0);
  signal dmem_host_rvalid   : std_logic;
  signal dmem_host_ce       : std_logic;
  signal dmem_host_ue       : std_logic;

  -- Safe one-hot 2-to-1 AXI4-Lite Arbiter FSM
  subtype t_arb_state is std_logic_vector(4 downto 0);
  constant ARB_IDLE  : t_arb_state := "00001";
  constant ARB_M0_WR : t_arb_state := "00010"; -- RMAP write
  constant ARB_M0_RD : t_arb_state := "00100"; -- RMAP read
  constant ARB_M1_WR : t_arb_state := "01000"; -- CPU write
  constant ARB_M1_RD : t_arb_state := "10000"; -- CPU read

  signal arb_state     : t_arb_state := ARB_IDLE;
  signal arb_last_m1_r : std_logic := '0';
  signal arb_tgt_r     : std_logic_vector(1 downto 0) := "00"; -- 00=IMEM, 01=DMEM, 10=SUP, 11=EXT
  signal arb_seu_err_r : std_logic := '0';

  constant TGT_IMEM : std_logic_vector(1 downto 0) := "00";
  constant TGT_DMEM : std_logic_vector(1 downto 0) := "01";
  constant TGT_SUP  : std_logic_vector(1 downto 0) := "10";
  constant TGT_EXT  : std_logic_vector(1 downto 0) := "11";

  -- Safe one-hot BRAM AXI4-Lite adapter state type
  subtype t_baxil_state is std_logic_vector(3 downto 0);
  constant BAX_IDLE : t_baxil_state := "0001";
  constant BAX_WR   : t_baxil_state := "0010";
  constant BAX_RD   : t_baxil_state := "0100";
  constant BAX_RESP : t_baxil_state := "1000";

  -- IMEM AXI4-Lite adapter registers
  signal imem_bax_state   : t_baxil_state := BAX_IDLE;
  signal imem_bax_is_wr   : std_logic := '0';
  signal imem_bax_aw_seen : std_logic := '0';
  signal imem_bax_w_seen  : std_logic := '0';
  signal imem_bax_addr_r  : std_logic_vector(G_ECC_ADDR_WIDTH - 1 downto 0) := (others => '0');
  signal imem_bax_wdata_r : std_logic_vector(31 downto 0) := (others => '0');
  signal imem_bax_wstrb_r : std_logic_vector(3 downto 0)  := (others => '0');
  signal imem_bax_rdata_r : std_logic_vector(31 downto 0) := (others => '0');
  signal imem_bax_rresp_r : std_logic_vector(1 downto 0)  := c_axi4lite_resp_okay;
  signal imem_bax_seu_r   : std_logic := '0';

  -- DMEM AXI4-Lite adapter registers
  signal dmem_bax_state   : t_baxil_state := BAX_IDLE;
  signal dmem_bax_is_wr   : std_logic := '0';
  signal dmem_bax_aw_seen : std_logic := '0';
  signal dmem_bax_w_seen  : std_logic := '0';
  signal dmem_bax_addr_r  : std_logic_vector(G_DMEM_ADDR_WIDTH - 1 downto 0) := (others => '0');
  signal dmem_bax_wdata_r : std_logic_vector(31 downto 0) := (others => '0');
  signal dmem_bax_wstrb_r : std_logic_vector(3 downto 0)  := (others => '0');
  signal dmem_bax_rdata_r : std_logic_vector(31 downto 0) := (others => '0');
  signal dmem_bax_rresp_r : std_logic_vector(1 downto 0)  := c_axi4lite_resp_okay;
  signal dmem_bax_seu_r   : std_logic := '0';

  -- CPU XBUS -> AXI4-Lite bridge state (safe one-hot, latches XBUS request on stb)
  subtype t_x2a_state is std_logic_vector(3 downto 0);
  constant X2A_IDLE   : t_x2a_state := "0001";
  constant X2A_WR_REQ : t_x2a_state := "0010";
  constant X2A_WR_RSP : t_x2a_state := "0100";
  constant X2A_RD_RSP : t_x2a_state := "1000";

  signal x2a_state     : t_x2a_state := X2A_IDLE;
  signal x2a_aw_done   : std_logic := '0';
  signal x2a_w_done    : std_logic := '0';
  signal x2a_ar_done   : std_logic := '0';
  signal x2a_adr_r     : std_logic_vector(31 downto 0) := (others => '0');
  signal x2a_dat_r     : std_logic_vector(31 downto 0) := (others => '0');
  signal x2a_sel_r     : std_logic_vector(3 downto 0)  := (others => '0');
  signal x2a_tag_r     : std_logic_vector(2 downto 0)  := (others => '0');
  signal x2a_seu_err_r : std_logic := '0';

  attribute syn_encoding   : string;
  attribute fsm_encoding   : string;
  attribute fsm_safe_state : string;
  attribute syn_encoding   of arb_state      : signal is "safe,onehot";
  attribute fsm_encoding   of arb_state      : signal is "one_hot";
  attribute fsm_safe_state of arb_state      : signal is "default_state";
  attribute syn_encoding   of imem_bax_state : signal is "safe,onehot";
  attribute fsm_encoding   of imem_bax_state : signal is "one_hot";
  attribute fsm_safe_state of imem_bax_state : signal is "default_state";
  attribute syn_encoding   of dmem_bax_state : signal is "safe,onehot";
  attribute fsm_encoding   of dmem_bax_state : signal is "one_hot";
  attribute fsm_safe_state of dmem_bax_state : signal is "default_state";
  attribute syn_encoding   of x2a_state      : signal is "safe,onehot";
  attribute fsm_encoding   of x2a_state      : signal is "one_hot";
  attribute fsm_safe_state of x2a_state      : signal is "default_state";

  function decode_target(addr : std_logic_vector(31 downto 0)) return std_logic_vector is
  begin
    if addr(31 downto 16) = x"0000" then
      return TGT_IMEM;
    elsif addr(31 downto 16) = x"8000" then
      return TGT_DMEM;
    elsif addr(31 downto 8) = x"F00000" then
      return TGT_SUP;
    else
      return TGT_EXT;
    end if;
  end function decode_target;

begin

  -- Pack flat management AXI4-Lite subordinate ports
  mgmt_s_axil_i <= (
    awvalid => s_axil_mgmt_awvalid,
    awaddr  => s_axil_mgmt_awaddr,
    awprot  => s_axil_mgmt_awprot,
    wvalid  => s_axil_mgmt_wvalid,
    wdata   => s_axil_mgmt_wdata,
    wstrb   => s_axil_mgmt_wstrb,
    bready  => s_axil_mgmt_bready,
    arvalid => s_axil_mgmt_arvalid,
    araddr  => s_axil_mgmt_araddr,
    arprot  => s_axil_mgmt_arprot,
    rready  => s_axil_mgmt_rready
  );

  s_axil_mgmt_awready <= mgmt_s_axil_o.awready;
  s_axil_mgmt_wready  <= mgmt_s_axil_o.wready;
  s_axil_mgmt_bvalid  <= mgmt_s_axil_o.bvalid;
  s_axil_mgmt_bresp   <= mgmt_s_axil_o.bresp;
  s_axil_mgmt_arready <= mgmt_s_axil_o.arready;
  s_axil_mgmt_rvalid  <= mgmt_s_axil_o.rvalid;
  s_axil_mgmt_rdata   <= mgmt_s_axil_o.rdata;
  s_axil_mgmt_rresp   <= mgmt_s_axil_o.rresp;

  -- Unpack flat external AXI4-Lite expansion master ports
  m_axil_ext_awvalid <= ext_axil_o.awvalid;
  m_axil_ext_awaddr  <= ext_axil_o.awaddr;
  m_axil_ext_awprot  <= ext_axil_o.awprot;
  m_axil_ext_wvalid  <= ext_axil_o.wvalid;
  m_axil_ext_wdata   <= ext_axil_o.wdata;
  m_axil_ext_wstrb   <= ext_axil_o.wstrb;
  m_axil_ext_bready  <= ext_axil_o.bready;
  m_axil_ext_arvalid <= ext_axil_o.arvalid;
  m_axil_ext_araddr  <= ext_axil_o.araddr;
  m_axil_ext_arprot  <= ext_axil_o.arprot;
  m_axil_ext_rready  <= ext_axil_o.rready;

  ext_axil_i <= (
    awready => m_axil_ext_awready,
    wready  => m_axil_ext_wready,
    bvalid  => m_axil_ext_bvalid,
    bresp   => m_axil_ext_bresp,
    arready => m_axil_ext_arready,
    rvalid  => m_axil_ext_rvalid,
    rdata   => m_axil_ext_rdata,
    rresp   => m_axil_ext_rresp
  );

  -- ---------------------------------------------------------------------------
  -- 1. SpaceWire / RMAP AXI4-Lite Master (Open-Tier Stub or Proprietary Flight IP)
  -- ---------------------------------------------------------------------------
  gen_spw_open_stub : if not G_USE_PROPRIETARY_SPW generate
    u_spw_rmap_stub : entity work.spw_rmap_axi_stub
      generic map (
        G_SYS_CLK_MHZ   => C_SYS_CLK_MHZ,
        G_NUM_SPW_PORTS => 4
      )
      port map (
        sys_clk_i     => clk_i,
        spw_tx_clk_i  => spw_tx_clk_i,
        areset_n_i    => rst_n_i,
        spw_di_i      => spw_di_i,
        spw_si_i      => spw_si_i,
        spw_do_o      => spw_do_o,
        spw_so_o      => spw_so_o,
        s_axil_mgmt_i => mgmt_s_axil_i,
        s_axil_mgmt_o => mgmt_s_axil_o,
        m_axil_rmap_o => rmap_m_axil_o,
        m_axil_rmap_i => rmap_m_axil_i,
        rmap_busy_o   => rmap_busy_s,
        spw_link_up_o => spw_link_up_o
      );
  end generate gen_spw_open_stub;

  gen_spw_proprietary : if G_USE_PROPRIETARY_SPW generate
    u_spw_rmap_prop : spw_rmap_proprietary_top
      generic map (
        G_SYS_CLK_MHZ   => C_SYS_CLK_MHZ,
        G_NUM_SPW_PORTS => 4
      )
      port map (
        sys_clk_i     => clk_i,
        spw_tx_clk_i  => spw_tx_clk_i,
        areset_n_i    => rst_n_i,
        spw_di_i      => spw_di_i,
        spw_si_i      => spw_si_i,
        spw_do_o      => spw_do_o,
        spw_so_o      => spw_so_o,
        s_axil_mgmt_i => mgmt_s_axil_i,
        s_axil_mgmt_o => mgmt_s_axil_o,
        m_axil_rmap_o => rmap_m_axil_o,
        m_axil_rmap_i => rmap_m_axil_i,
        rmap_busy_o   => rmap_busy_s,
        spw_link_up_o => spw_link_up_o
      );
  end generate gen_spw_proprietary;

  -- ---------------------------------------------------------------------------
  -- 2. Processor Subsystem: Dual-Core Lockstep (G_ENABLE_FT=true) or
  --    Open-Tier Single-Core NEORV32 (G_ENABLE_FT=false)
  -- ---------------------------------------------------------------------------
  eff_cpu_hold_reset  <= boot_hold_override_r or ctrl_cpu_hold_reset;
  status_cpu_in_reset <= eff_cpu_hold_reset or dcls_rollback;

  gen_cpu_ft : if G_ENABLE_FT generate
    u_dcls_cpu : neorv32_dcls_wrapper
      generic map (
        CLOCK_FREQUENCY    => G_CLOCK_FREQUENCY,
        G_BOOT_MODE_SELECT => G_BOOT_MODE_SELECT,
        IMEM_EN            => false,
        IMEM_SIZE          => G_IMEM_SIZE,
        DMEM_EN            => false,
        DMEM_SIZE          => G_DMEM_SIZE,
        RISCV_ISA_C        => G_RISCV_ISA_C,
        RISCV_ISA_M        => G_RISCV_ISA_M,
        RISCV_ISA_Zicntr   => G_RISCV_ISA_Zicntr,
        RISCV_ISA_Zfinx    => G_RISCV_ISA_Zfinx,
        RISCV_ISA_Zba      => G_RISCV_ISA_Zba,
        RISCV_ISA_Zbb      => G_RISCV_ISA_Zbb,
        RISCV_ISA_Zbs      => G_RISCV_ISA_Zbs,
        G_LOCKSTEP_DELAY   => G_LOCKSTEP_DELAY,
        G_ROLLBACK_CYCLES  => G_ROLLBACK_CYCLES
      )
      port map (
        clk_i                 => clk_i,
        rst_n_i               => rst_n_i,
        dcls_en_i             => ctrl_dcls_en,
        auto_rollback_en_i    => ctrl_auto_rollback,
        cpu_hold_reset_i      => eff_cpu_hold_reset,
        dcls_mismatch_pulse_o => dcls_mismatch_pulse,
        dcls_rollback_o       => dcls_rollback,
        dcls_locked_o         => dcls_locked,
        fault_pc_o            => dcls_fault_pc,
        fsm_seu_err_o         => dcls_fsm_seu_err,
        dcls_fault_inj_i      => eff_dcls_fault_inj,
        xbus_adr_o            => cpu_xbus_adr,
        xbus_dat_o            => cpu_xbus_dat,
        xbus_cti_o            => cpu_xbus_cti,
        xbus_tag_o            => cpu_xbus_tag,
        xbus_we_o             => cpu_xbus_we,
        xbus_sel_o            => cpu_xbus_sel,
        xbus_stb_o            => cpu_xbus_stb,
        xbus_cyc_o            => cpu_xbus_cyc,
        xbus_dat_i            => cpu_xbus_rdat,
        xbus_ack_i            => cpu_xbus_ack,
        xbus_err_i            => cpu_xbus_err,
        uart0_txd_o           => uart0_txd_o,
        uart0_rxd_i           => uart0_rxd_i,
        gpio_o                => gpio_o,
        gpio_i                => gpio_i,
        irq_mei_i             => irq_mei_i
      );
  end generate gen_cpu_ft;

  gen_cpu_open : if not G_ENABLE_FT generate
    u_single_cpu : entity work.neorv32_single_wrapper
      generic map (
        CLOCK_FREQUENCY    => G_CLOCK_FREQUENCY,
        G_BOOT_MODE_SELECT => G_BOOT_MODE_SELECT,
        IMEM_EN            => false,
        IMEM_SIZE          => G_IMEM_SIZE,
        DMEM_EN            => false,
        DMEM_SIZE          => G_DMEM_SIZE,
        RISCV_ISA_C        => G_RISCV_ISA_C,
        RISCV_ISA_M        => G_RISCV_ISA_M,
        RISCV_ISA_Zicntr   => G_RISCV_ISA_Zicntr,
        RISCV_ISA_Zfinx    => G_RISCV_ISA_Zfinx,
        RISCV_ISA_Zba      => G_RISCV_ISA_Zba,
        RISCV_ISA_Zbb      => G_RISCV_ISA_Zbb,
        RISCV_ISA_Zbs      => G_RISCV_ISA_Zbs,
        G_LOCKSTEP_DELAY   => G_LOCKSTEP_DELAY,
        G_ROLLBACK_CYCLES  => G_ROLLBACK_CYCLES
      )
      port map (
        clk_i                 => clk_i,
        rst_n_i               => rst_n_i,
        dcls_en_i             => ctrl_dcls_en,
        auto_rollback_en_i    => ctrl_auto_rollback,
        cpu_hold_reset_i      => eff_cpu_hold_reset,
        dcls_mismatch_pulse_o => dcls_mismatch_pulse,
        dcls_rollback_o       => dcls_rollback,
        dcls_locked_o         => dcls_locked,
        fault_pc_o            => dcls_fault_pc,
        fsm_seu_err_o         => dcls_fsm_seu_err,
        dcls_fault_inj_i      => eff_dcls_fault_inj,
        xbus_adr_o            => cpu_xbus_adr,
        xbus_dat_o            => cpu_xbus_dat,
        xbus_cti_o            => cpu_xbus_cti,
        xbus_tag_o            => cpu_xbus_tag,
        xbus_we_o             => cpu_xbus_we,
        xbus_sel_o            => cpu_xbus_sel,
        xbus_stb_o            => cpu_xbus_stb,
        xbus_cyc_o            => cpu_xbus_cyc,
        xbus_dat_i            => cpu_xbus_rdat,
        xbus_ack_i            => cpu_xbus_ack,
        xbus_err_i            => cpu_xbus_err,
        uart0_txd_o           => uart0_txd_o,
        uart0_rxd_i           => uart0_rxd_i,
        gpio_o                => gpio_o,
        gpio_i                => gpio_i,
        irq_mei_i             => irq_mei_i
      );
  end generate gen_cpu_open;

  -- ---------------------------------------------------------------------------
  -- 3. Cheby-Generated AXI4-Lite Supervisor CSR Block + G_HOLD_CPU_ON_BOOT Latch
  -- ---------------------------------------------------------------------------
  scrub_active <= imem_scrub_active or dmem_scrub_active;

  u_rvft_supervisor : entity work.rvft_supervisor
    port map (
      axi4l_i                        => sup_axil_i,
      axi4l_o                        => sup_axil_o,
      aclk                           => clk_i,
      areset_n                       => rst_n_i,
      ctrl_dcls_en_o                 => ctrl_dcls_en,
      ctrl_scrub_en_o                => ctrl_scrub_en,
      ctrl_auto_rollback_en_o        => ctrl_auto_rollback,
      ctrl_cpu_hold_reset_o          => ctrl_cpu_hold_reset,
      ctrl_clear_counters_o          => ctrl_clear_cnts,
      status_dcls_mismatch_latched_i => dcls_mismatch_latched,
      status_ecc_ue_latched_i        => ecc_ue_latched,
      status_scrub_active_i          => scrub_active,
      status_cpu_in_reset_i          => status_cpu_in_reset,
      status_boot_cause_i            => boot_cause_r,
      dcls_err_cnt_i                 => std_logic_vector(dcls_err_cnt_u),
      ecc_ce_cnt_i                   => std_logic_vector(ecc_ce_cnt_u),
      ecc_ue_cnt_i                   => std_logic_vector(ecc_ue_cnt_u),
      fault_pc_i                     => fault_pc_reg,
      fault_inj_target_o             => fault_inj_target,
      fault_inj_word_addr_o          => fault_inj_word_addr,
      fault_inj_magic_key_o          => fault_inj_magic_key,
      fault_inj_wr_o                 => fault_inj_wr,
      mission_chkpt_0_o              => mission_chkpt_0_s,
      mission_chkpt_1_o              => mission_chkpt_1_s
    );

  -- Latch most recent CPU reset cause: '0' on cold rst_n_i or RMAP cpu_hold_reset,
  -- '1' on autonomous DCLS warm-reset recovery (preserved across clear_counters).
  p_boot_cause : process(clk_i)
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        boot_cause_r <= '0';
      elsif eff_cpu_hold_reset = '1' then
        boot_cause_r <= '0';
      elsif dcls_rollback = '1' then
        boot_cause_r <= '1';
      end if;
    end if;
  end process p_boot_cause;

  -- Key-protected 1-cycle hardware fault-injection dispatcher (requires magic_key == 0xDEAD)
  p_fault_inj_dispatch : process(clk_i)
    constant C_MASK_1B : std_logic_vector(C_ECC_CW_WIDTH - 1 downto 0) :=
      std_logic_vector(to_unsigned(1, C_ECC_CW_WIDTH));
    constant C_MASK_2B : std_logic_vector(C_ECC_CW_WIDTH - 1 downto 0) :=
      std_logic_vector(to_unsigned(3, C_ECC_CW_WIDTH));
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        csr_dcls_fault_inj_r <= '0';
        csr_imem_inj_en_r    <= '0';
        csr_imem_inj_addr_r  <= (others => '0');
        csr_imem_inj_mask_r  <= (others => '0');
        csr_dmem_inj_en_r    <= '0';
        csr_dmem_inj_addr_r  <= (others => '0');
        csr_dmem_inj_mask_r  <= (others => '0');
      else
        csr_dcls_fault_inj_r <= '0';
        csr_imem_inj_en_r    <= '0';
        csr_dmem_inj_en_r    <= '0';

        if G_ENABLE_FAULT_INJ and (fault_inj_wr = '1') and (fault_inj_magic_key = x"DEAD") then
          case fault_inj_target is
            when "001" =>
              -- IMEM single-bit flip at word_addr
              csr_imem_inj_en_r   <= '1';
              csr_imem_inj_addr_r <= std_logic_vector(resize(unsigned(fault_inj_word_addr), G_ECC_ADDR_WIDTH));
              csr_imem_inj_mask_r <= C_MASK_1B;
            when "010" =>
              -- DMEM single-bit flip at word_addr
              csr_dmem_inj_en_r   <= '1';
              csr_dmem_inj_addr_r <= std_logic_vector(resize(unsigned(fault_inj_word_addr), G_DMEM_ADDR_WIDTH));
              csr_dmem_inj_mask_r <= C_MASK_1B;
            when "011" =>
              -- DMEM double-bit flip at word_addr
              csr_dmem_inj_en_r   <= '1';
              csr_dmem_inj_addr_r <= std_logic_vector(resize(unsigned(fault_inj_word_addr), G_DMEM_ADDR_WIDTH));
              csr_dmem_inj_mask_r <= C_MASK_2B;
            when "100" =>
              -- DCLS Core B 1-cycle output glitch
              csr_dcls_fault_inj_r <= '1';
            when others =>
              null;
          end case;
        end if;
      end if;
    end if;
  end process p_fault_inj_dispatch;

  eff_dcls_fault_inj <= dcls_fault_inj_i or csr_dcls_fault_inj_r;
  eff_imem_inj_en    <= bram_seu_inj_en_i or csr_imem_inj_en_r;
  eff_imem_inj_addr  <= csr_imem_inj_addr_r when csr_imem_inj_en_r = '1' else bram_seu_inj_adr_i;
  eff_imem_inj_mask  <= csr_imem_inj_mask_r when csr_imem_inj_en_r = '1' else bram_seu_inj_msk_i;

  p_boot_hold_override : process(clk_i)
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        if G_HOLD_CPU_ON_BOOT then
          boot_hold_override_r <= '1';
        else
          boot_hold_override_r <= '0';
        end if;
        sup_wr_ctrl_r <= '0';
        sup_rd_ctrl_r <= '0';
      else
        -- Track writes to CTRL (offset 0x00) to release G_HOLD_CPU_ON_BOOT override cleanly
        if sup_axil_i.awvalid = '1' and sup_axil_o.awready = '1' then
          if sup_axil_i.awaddr(7 downto 2) = "000000" then
            sup_wr_ctrl_r <= '1';
          else
            sup_wr_ctrl_r <= '0';
          end if;
        end if;

        if sup_axil_o.bvalid = '1' and sup_axil_i.bready = '1' then
          if sup_wr_ctrl_r = '1' then
            boot_hold_override_r <= '0';
          end if;
          sup_wr_ctrl_r <= '0';
        end if;

        -- Track reads of CTRL (offset 0x00) so bit 3 reflects active boot-hold override
        if sup_axil_i.arvalid = '1' and sup_axil_o.arready = '1' then
          if sup_axil_i.araddr(7 downto 2) = "000000" then
            sup_rd_ctrl_r <= '1';
          else
            sup_rd_ctrl_r <= '0';
          end if;
        elsif sup_axil_o.rvalid = '1' and sup_axil_i.rready = '1' then
          sup_rd_ctrl_r <= '0';
        end if;
      end if;
    end if;
  end process p_boot_hold_override;

  p_sup_rdata_override : process(sup_axil_o, sup_rd_ctrl_r, boot_hold_override_r)
  begin
    sup_axil_o_eff <= sup_axil_o;
    if sup_rd_ctrl_r = '1' then
      sup_axil_o_eff.rdata(3) <= sup_axil_o.rdata(3) or boot_hold_override_r;
    end if;
  end process p_sup_rdata_override;

  -- ---------------------------------------------------------------------------
  -- 4. IMEM (0x0000_0000) & DMEM (0x8000_0000):
  --    G_ENABLE_FT=true  -> Hsiao (39,32) SECDED BRAM + autonomous scrubbers
  --    G_ENABLE_FT=false -> Open-Tier unencoded synchronous AXI4-Lite BRAMs
  -- ---------------------------------------------------------------------------
  gen_mem_ft : if G_ENABLE_FT generate
    u_imem_scrubber : bram_scrubber
      generic map (
        G_ADDR_WIDTH       => G_ECC_ADDR_WIDTH,
        G_SCRUB_PERIOD     => G_SCRUB_PERIOD,
        G_ENABLE_FAULT_INJ => G_ENABLE_FAULT_INJ
      )
      port map (
        clk_i                => clk_i,
        rst_n_i              => rst_n_i,
        scrub_en_i           => ctrl_scrub_en,
        scrub_active_o       => imem_scrub_active,
        ecc_ce_pulse_o       => imem_ce_pulse,
        ecc_ue_pulse_o       => imem_ue_pulse,
        fsm_seu_err_o        => imem_fsm_seu_err,
        host_en_i            => imem_host_en,
        host_we_i            => imem_host_we,
        host_addr_i          => imem_host_addr,
        host_wdata_i         => imem_host_wdata,
        host_ready_o         => imem_host_ready,
        host_rdata_o         => imem_host_rdata,
        host_rvalid_o        => imem_host_rvalid,
        host_ce_o            => imem_host_ce,
        host_ue_o            => imem_host_ue,
        seu_inj_en_i         => eff_imem_inj_en,
        seu_inj_scrub_only_i => csr_imem_inj_en_r,
        seu_inj_addr_i       => eff_imem_inj_addr,
        seu_inj_mask_i       => eff_imem_inj_mask
      );

    u_dmem_scrubber : bram_scrubber
      generic map (
        G_ADDR_WIDTH       => G_DMEM_ADDR_WIDTH,
        G_SCRUB_PERIOD     => G_SCRUB_PERIOD,
        G_ENABLE_FAULT_INJ => G_ENABLE_FAULT_INJ
      )
      port map (
        clk_i                => clk_i,
        rst_n_i              => rst_n_i,
        scrub_en_i           => ctrl_scrub_en,
        scrub_active_o       => dmem_scrub_active,
        ecc_ce_pulse_o       => dmem_ce_pulse,
        ecc_ue_pulse_o       => dmem_ue_pulse,
        fsm_seu_err_o        => dmem_fsm_seu_err,
        host_en_i            => dmem_host_en,
        host_we_i            => dmem_host_we,
        host_addr_i          => dmem_host_addr,
        host_wdata_i         => dmem_host_wdata,
        host_ready_o         => dmem_host_ready,
        host_rdata_o         => dmem_host_rdata,
        host_rvalid_o        => dmem_host_rvalid,
        host_ce_o            => dmem_host_ce,
        host_ue_o            => dmem_host_ue,
        seu_inj_en_i         => csr_dmem_inj_en_r,
        seu_inj_scrub_only_i => '1',
        seu_inj_addr_i       => csr_dmem_inj_addr_r,
        seu_inj_mask_i       => csr_dmem_inj_mask_r
      );
  end generate gen_mem_ft;

  gen_mem_open : if not G_ENABLE_FT generate
    u_imem_simple : entity work.axil_simple_bram
      generic map (
        G_ADDR_WIDTH       => G_ECC_ADDR_WIDTH,
        G_SCRUB_PERIOD     => G_SCRUB_PERIOD,
        G_ENABLE_FAULT_INJ => false
      )
      port map (
        clk_i          => clk_i,
        rst_n_i        => rst_n_i,
        scrub_en_i     => ctrl_scrub_en,
        scrub_active_o => imem_scrub_active,
        ecc_ce_pulse_o => imem_ce_pulse,
        ecc_ue_pulse_o => imem_ue_pulse,
        fsm_seu_err_o  => imem_fsm_seu_err,
        s_axil_i       => imem_axil_i,
        s_axil_o       => imem_axil_o
      );

    u_dmem_simple : entity work.axil_simple_bram
      generic map (
        G_ADDR_WIDTH       => G_DMEM_ADDR_WIDTH,
        G_SCRUB_PERIOD     => G_SCRUB_PERIOD,
        G_ENABLE_FAULT_INJ => false
      )
      port map (
        clk_i          => clk_i,
        rst_n_i        => rst_n_i,
        scrub_en_i     => ctrl_scrub_en,
        scrub_active_o => dmem_scrub_active,
        ecc_ce_pulse_o => dmem_ce_pulse,
        ecc_ue_pulse_o => dmem_ue_pulse,
        fsm_seu_err_o  => dmem_fsm_seu_err,
        s_axil_i       => dmem_axil_i,
        s_axil_o       => dmem_axil_o
      );

    imem_bax_seu_r <= '0';
    dmem_bax_seu_r <= '0';
  end generate gen_mem_open;

  -- ---------------------------------------------------------------------------
  -- 5. Fault-Tolerance Error Counters & Latched Status Telemetry
  -- ---------------------------------------------------------------------------
  p_telemetry : process(clk_i)
    constant C_MAX_U32 : unsigned(31 downto 0) := (others => '1');
    variable v_ce_inc  : unsigned(1 downto 0);
    variable v_ue_inc  : unsigned(1 downto 0);
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        dcls_mismatch_latched <= '0';
        ecc_ue_latched        <= '0';
        dcls_err_cnt_u        <= (others => '0');
        ecc_ce_cnt_u          <= (others => '0');
        ecc_ue_cnt_u          <= (others => '0');
        fault_pc_reg          <= (others => '0');
      elsif ctrl_clear_cnts = '1' then
        dcls_mismatch_latched <= '0';
        ecc_ue_latched        <= '0';
        dcls_err_cnt_u        <= (others => '0');
        ecc_ce_cnt_u          <= (others => '0');
        ecc_ue_cnt_u          <= (others => '0');
        fault_pc_reg          <= (others => '0');
      else
        if dcls_mismatch_pulse = '1' then
          dcls_mismatch_latched <= '1';
          fault_pc_reg          <= dcls_fault_pc;
          if dcls_err_cnt_u /= C_MAX_U32 then
            dcls_err_cnt_u <= dcls_err_cnt_u + 1;
          end if;
        end if;

        v_ce_inc := "00";
        if imem_ce_pulse = '1' then
          v_ce_inc := v_ce_inc + 1;
        end if;
        if dmem_ce_pulse = '1' then
          v_ce_inc := v_ce_inc + 1;
        end if;
        if v_ce_inc /= "00" then
          if ecc_ce_cnt_u <= (C_MAX_U32 - resize(v_ce_inc, 32)) then
            ecc_ce_cnt_u <= ecc_ce_cnt_u + resize(v_ce_inc, 32);
          else
            ecc_ce_cnt_u <= C_MAX_U32;
          end if;
        end if;

        v_ue_inc := "00";
        if imem_ue_pulse = '1' then
          v_ue_inc := v_ue_inc + 1;
        end if;
        if dmem_ue_pulse = '1' then
          v_ue_inc := v_ue_inc + 1;
        end if;
        if v_ue_inc /= "00" then
          ecc_ue_latched <= '1';
          if ecc_ue_cnt_u <= (C_MAX_U32 - resize(v_ue_inc, 32)) then
            ecc_ue_cnt_u <= ecc_ue_cnt_u + resize(v_ue_inc, 32);
          else
            ecc_ue_cnt_u <= C_MAX_U32;
          end if;
        end if;
      end if;
    end if;
  end process p_telemetry;

  -- ---------------------------------------------------------------------------
  -- 6. Safe One-Hot Round-Robin 2-to-1 AXI4-Lite Arbiter (RMAP M0 + CPU M1)
  --    & Unified 4-Subordinate Address Decoder
  -- ---------------------------------------------------------------------------
  p_arbiter_fsm : process(clk_i)
    variable v_m0_wr : boolean;
    variable v_m0_rd : boolean;
    variable v_m1_wr : boolean;
    variable v_m1_rd : boolean;
    variable v_m0_any : boolean;
    variable v_m1_any : boolean;
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        arb_state     <= ARB_IDLE;
        arb_last_m1_r <= '0';
        arb_tgt_r     <= TGT_IMEM;
        arb_seu_err_r <= '0';
      else
        arb_seu_err_r <= '0';

        case arb_state is
          when ARB_IDLE =>
            v_m0_wr  := (rmap_m_axil_o.awvalid = '1');
            v_m0_rd  := (rmap_m_axil_o.arvalid = '1');
            v_m1_wr  := (cpu_m_axil_o.awvalid = '1');
            v_m1_rd  := (cpu_m_axil_o.arvalid = '1');
            v_m0_any := v_m0_wr or v_m0_rd;
            v_m1_any := v_m1_wr or v_m1_rd;

            if v_m0_any and ((not v_m1_any) or (arb_last_m1_r = '1')) then
              arb_last_m1_r <= '0';
              if v_m0_wr then
                arb_tgt_r <= decode_target(rmap_m_axil_o.awaddr);
                arb_state <= ARB_M0_WR;
              else
                arb_tgt_r <= decode_target(rmap_m_axil_o.araddr);
                arb_state <= ARB_M0_RD;
              end if;
            elsif v_m1_any then
              arb_last_m1_r <= '1';
              if v_m1_wr then
                arb_tgt_r <= decode_target(cpu_m_axil_o.awaddr);
                arb_state <= ARB_M1_WR;
              else
                arb_tgt_r <= decode_target(cpu_m_axil_o.araddr);
                arb_state <= ARB_M1_RD;
              end if;
            end if;

          when ARB_M0_WR =>
            if sys_axil_o.bvalid = '1' and rmap_m_axil_o.bready = '1' then
              arb_state <= ARB_IDLE;
            end if;

          when ARB_M0_RD =>
            if sys_axil_o.rvalid = '1' and rmap_m_axil_o.rready = '1' then
              arb_state <= ARB_IDLE;
            end if;

          when ARB_M1_WR =>
            if sys_axil_o.bvalid = '1' and cpu_m_axil_o.bready = '1' then
              arb_state <= ARB_IDLE;
            end if;

          when ARB_M1_RD =>
            if sys_axil_o.rvalid = '1' and cpu_m_axil_o.rready = '1' then
              arb_state <= ARB_IDLE;
            end if;

          when others =>
            arb_state     <= ARB_IDLE;
            arb_seu_err_r <= '1';
        end case;
      end if;
    end if;
  end process p_arbiter_fsm;

  -- Master mux & Subordinate demux (gated cleanly when ARB_IDLE)
  p_crossbar_comb : process(arb_state, arb_tgt_r, rmap_m_axil_o, cpu_m_axil_o,
                            imem_axil_o, dmem_axil_o, sup_axil_o_eff, ext_axil_i, sys_axil_o)
    variable v_bus_req : t_axi4lite_subordinate_in;
    variable v_bus_rsp : t_axi4lite_subordinate_out;
  begin
    -- Default idle outputs
    v_bus_req     := c_axi4lite_subordinate_in_zero;
    rmap_m_axil_i <= c_axi4lite_subordinate_out_zero;
    cpu_m_axil_i  <= c_axi4lite_subordinate_out_zero;

    case arb_state is
      when ARB_M0_WR =>
        v_bus_req.awvalid := rmap_m_axil_o.awvalid;
        v_bus_req.awaddr  := rmap_m_axil_o.awaddr;
        v_bus_req.awprot  := rmap_m_axil_o.awprot;
        v_bus_req.wvalid  := rmap_m_axil_o.wvalid;
        v_bus_req.wdata   := rmap_m_axil_o.wdata;
        v_bus_req.wstrb   := rmap_m_axil_o.wstrb;
        v_bus_req.bready  := rmap_m_axil_o.bready;
        rmap_m_axil_i.awready <= sys_axil_o.awready;
        rmap_m_axil_i.wready  <= sys_axil_o.wready;
        rmap_m_axil_i.bvalid  <= sys_axil_o.bvalid;
        rmap_m_axil_i.bresp   <= sys_axil_o.bresp;

      when ARB_M0_RD =>
        v_bus_req.arvalid := rmap_m_axil_o.arvalid;
        v_bus_req.araddr  := rmap_m_axil_o.araddr;
        v_bus_req.arprot  := rmap_m_axil_o.arprot;
        v_bus_req.rready  := rmap_m_axil_o.rready;
        rmap_m_axil_i.arready <= sys_axil_o.arready;
        rmap_m_axil_i.rvalid  <= sys_axil_o.rvalid;
        rmap_m_axil_i.rdata   <= sys_axil_o.rdata;
        rmap_m_axil_i.rresp   <= sys_axil_o.rresp;

      when ARB_M1_WR =>
        v_bus_req.awvalid := cpu_m_axil_o.awvalid;
        v_bus_req.awaddr  := cpu_m_axil_o.awaddr;
        v_bus_req.awprot  := cpu_m_axil_o.awprot;
        v_bus_req.wvalid  := cpu_m_axil_o.wvalid;
        v_bus_req.wdata   := cpu_m_axil_o.wdata;
        v_bus_req.wstrb   := cpu_m_axil_o.wstrb;
        v_bus_req.bready  := cpu_m_axil_o.bready;
        cpu_m_axil_i.awready <= sys_axil_o.awready;
        cpu_m_axil_i.wready  <= sys_axil_o.wready;
        cpu_m_axil_i.bvalid  <= sys_axil_o.bvalid;
        cpu_m_axil_i.bresp   <= sys_axil_o.bresp;

      when ARB_M1_RD =>
        v_bus_req.arvalid := cpu_m_axil_o.arvalid;
        v_bus_req.araddr  := cpu_m_axil_o.araddr;
        v_bus_req.arprot  := cpu_m_axil_o.arprot;
        v_bus_req.rready  := cpu_m_axil_o.rready;
        cpu_m_axil_i.arready <= sys_axil_o.arready;
        cpu_m_axil_i.rvalid  <= sys_axil_o.rvalid;
        cpu_m_axil_i.rdata   <= sys_axil_o.rdata;
        cpu_m_axil_i.rresp   <= sys_axil_o.rresp;

      when others =>
        null;
    end case;

    sys_axil_i <= v_bus_req;

    -- Subordinate demux
    imem_axil_i <= c_axi4lite_subordinate_in_zero;
    dmem_axil_i <= c_axi4lite_subordinate_in_zero;
    sup_axil_i  <= c_axi4lite_subordinate_in_zero;
    ext_axil_o  <= c_axi4lite_subordinate_in_zero;
    v_bus_rsp   := c_axi4lite_subordinate_out_zero;

    if arb_state /= ARB_IDLE then
      case arb_tgt_r is
        when TGT_IMEM =>
          imem_axil_i <= v_bus_req;
          v_bus_rsp   := imem_axil_o;
        when TGT_DMEM =>
          dmem_axil_i <= v_bus_req;
          v_bus_rsp   := dmem_axil_o;
        when TGT_SUP =>
          sup_axil_i  <= v_bus_req;
          v_bus_rsp   := sup_axil_o_eff;
        when others =>
          ext_axil_o  <= v_bus_req;
          v_bus_rsp   := ext_axil_i;
      end case;
    end if;

    sys_axil_o <= v_bus_rsp;
  end process p_crossbar_comb;

  -- ---------------------------------------------------------------------------
  -- 7 & 8. AXI4-Lite Subordinate Adapters for ECC IMEM & DMEM (G_ENABLE_FT=true)
  -- ---------------------------------------------------------------------------
  gen_mem_axil_ft : if G_ENABLE_FT generate

  imem_axil_o.awready <= '1' when (imem_bax_state = BAX_IDLE and imem_bax_aw_seen = '0') else '0';
  imem_axil_o.wready  <= '1' when (imem_bax_state = BAX_IDLE and imem_bax_w_seen  = '0') else '0';
  imem_axil_o.arready <= '1' when (imem_bax_state = BAX_IDLE and imem_host_ready = '1' and imem_bax_aw_seen = '0' and imem_bax_w_seen = '0' and imem_axil_i.awvalid = '0') else '0';
  imem_axil_o.bvalid  <= '1' when (imem_bax_state = BAX_RESP and imem_bax_is_wr = '1' and imem_host_en = '0' and imem_host_ready = '1') else '0';
  imem_axil_o.bresp   <= c_axi4lite_resp_okay;
  imem_axil_o.rvalid  <= '1' when (imem_bax_state = BAX_RESP and imem_bax_is_wr = '0') else '0';
  imem_axil_o.rdata   <= imem_bax_rdata_r;
  imem_axil_o.rresp   <= imem_bax_rresp_r;

  p_imem_axil_fsm : process(clk_i)
    variable v_aw_now : std_logic;
    variable v_w_now  : std_logic;
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        imem_bax_state   <= BAX_IDLE;
        imem_bax_is_wr   <= '0';
        imem_bax_aw_seen <= '0';
        imem_bax_w_seen  <= '0';
        imem_bax_addr_r  <= (others => '0');
        imem_bax_wdata_r <= (others => '0');
        imem_bax_wstrb_r <= (others => '0');
        imem_bax_rdata_r <= (others => '0');
        imem_bax_rresp_r <= c_axi4lite_resp_okay;
        imem_bax_seu_r   <= '0';
        imem_host_en     <= '0';
        imem_host_we     <= (others => '0');
        imem_host_addr   <= (others => '0');
        imem_host_wdata  <= (others => '0');
      else
        imem_bax_seu_r <= '0';
        imem_host_en   <= '0';

        case imem_bax_state is
          when BAX_IDLE =>
            v_aw_now := imem_bax_aw_seen;
            v_w_now  := imem_bax_w_seen;

            if imem_axil_i.awvalid = '1' and imem_bax_aw_seen = '0' then
              imem_bax_addr_r  <= imem_axil_i.awaddr(G_ECC_ADDR_WIDTH + 1 downto 2);
              imem_bax_aw_seen <= '1';
              v_aw_now         := '1';
            end if;

            if imem_axil_i.wvalid = '1' and imem_bax_w_seen = '0' then
              imem_bax_wdata_r <= imem_axil_i.wdata;
              imem_bax_wstrb_r <= imem_axil_i.wstrb;
              imem_bax_w_seen  <= '1';
              v_w_now          := '1';
            end if;

            if v_aw_now = '1' and v_w_now = '1' then
              imem_bax_aw_seen <= '0';
              imem_bax_w_seen  <= '0';
              imem_bax_is_wr   <= '1';
              imem_bax_state   <= BAX_WR;
            elsif imem_axil_i.arvalid = '1' and imem_host_ready = '1' and v_aw_now = '0' and v_w_now = '0' then
              imem_bax_addr_r <= imem_axil_i.araddr(G_ECC_ADDR_WIDTH + 1 downto 2);
              imem_bax_is_wr  <= '0';
              imem_host_en    <= '1';
              imem_host_we    <= "0000";
              imem_host_addr  <= imem_axil_i.araddr(G_ECC_ADDR_WIDTH + 1 downto 2);
              imem_bax_state  <= BAX_RD;
            end if;

          when BAX_WR =>
            if imem_host_ready = '1' then
              imem_host_en    <= '1';
              imem_host_we    <= imem_bax_wstrb_r;
              imem_host_addr  <= imem_bax_addr_r;
              imem_host_wdata <= imem_bax_wdata_r;
              imem_bax_state  <= BAX_RESP;
            end if;

          when BAX_RD =>
            if imem_host_rvalid = '1' then
              imem_bax_rdata_r <= imem_host_rdata;
              if imem_host_ue = '1' then
                imem_bax_rresp_r <= c_axi4lite_resp_slverr;
              else
                imem_bax_rresp_r <= c_axi4lite_resp_okay;
              end if;
              imem_bax_state <= BAX_RESP;
            end if;

          when BAX_RESP =>
            if imem_bax_is_wr = '1' then
              if imem_axil_i.bready = '1' and imem_host_en = '0' and imem_host_ready = '1' then
                imem_bax_state <= BAX_IDLE;
              end if;
            else
              if imem_axil_i.rready = '1' then
                imem_bax_state <= BAX_IDLE;
              end if;
            end if;

          when others =>
            imem_bax_state   <= BAX_IDLE;
            imem_bax_aw_seen <= '0';
            imem_bax_w_seen  <= '0';
            imem_bax_seu_r   <= '1';
        end case;
      end if;
    end if;
  end process p_imem_axil_fsm;

  -- ---------------------------------------------------------------------------
  -- 8. AXI4-Lite Subordinate Adapter for ECC DMEM (Safe One-Hot FSM)
  -- ---------------------------------------------------------------------------
  dmem_axil_o.awready <= '1' when (dmem_bax_state = BAX_IDLE and dmem_bax_aw_seen = '0') else '0';
  dmem_axil_o.wready  <= '1' when (dmem_bax_state = BAX_IDLE and dmem_bax_w_seen  = '0') else '0';
  dmem_axil_o.arready <= '1' when (dmem_bax_state = BAX_IDLE and dmem_host_ready = '1' and dmem_bax_aw_seen = '0' and dmem_bax_w_seen = '0' and dmem_axil_i.awvalid = '0') else '0';
  dmem_axil_o.bvalid  <= '1' when (dmem_bax_state = BAX_RESP and dmem_bax_is_wr = '1' and dmem_host_en = '0' and dmem_host_ready = '1') else '0';
  dmem_axil_o.bresp   <= c_axi4lite_resp_okay;
  dmem_axil_o.rvalid  <= '1' when (dmem_bax_state = BAX_RESP and dmem_bax_is_wr = '0') else '0';
  dmem_axil_o.rdata   <= dmem_bax_rdata_r;
  dmem_axil_o.rresp   <= dmem_bax_rresp_r;

  p_dmem_axil_fsm : process(clk_i)
    variable v_aw_now : std_logic;
    variable v_w_now  : std_logic;
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        dmem_bax_state   <= BAX_IDLE;
        dmem_bax_is_wr   <= '0';
        dmem_bax_aw_seen <= '0';
        dmem_bax_w_seen  <= '0';
        dmem_bax_addr_r  <= (others => '0');
        dmem_bax_wdata_r <= (others => '0');
        dmem_bax_wstrb_r <= (others => '0');
        dmem_bax_rdata_r <= (others => '0');
        dmem_bax_rresp_r <= c_axi4lite_resp_okay;
        dmem_bax_seu_r   <= '0';
        dmem_host_en     <= '0';
        dmem_host_we     <= (others => '0');
        dmem_host_addr   <= (others => '0');
        dmem_host_wdata  <= (others => '0');
      else
        dmem_bax_seu_r <= '0';
        dmem_host_en   <= '0';

        case dmem_bax_state is
          when BAX_IDLE =>
            v_aw_now := dmem_bax_aw_seen;
            v_w_now  := dmem_bax_w_seen;

            if dmem_axil_i.awvalid = '1' and dmem_bax_aw_seen = '0' then
              dmem_bax_addr_r  <= dmem_axil_i.awaddr(G_DMEM_ADDR_WIDTH + 1 downto 2);
              dmem_bax_aw_seen <= '1';
              v_aw_now         := '1';
            end if;

            if dmem_axil_i.wvalid = '1' and dmem_bax_w_seen = '0' then
              dmem_bax_wdata_r <= dmem_axil_i.wdata;
              dmem_bax_wstrb_r <= dmem_axil_i.wstrb;
              dmem_bax_w_seen  <= '1';
              v_w_now          := '1';
            end if;

            if v_aw_now = '1' and v_w_now = '1' then
              dmem_bax_aw_seen <= '0';
              dmem_bax_w_seen  <= '0';
              dmem_bax_is_wr   <= '1';
              dmem_bax_state   <= BAX_WR;
            elsif dmem_axil_i.arvalid = '1' and dmem_host_ready = '1' and v_aw_now = '0' and v_w_now = '0' then
              dmem_bax_addr_r <= dmem_axil_i.araddr(G_DMEM_ADDR_WIDTH + 1 downto 2);
              dmem_bax_is_wr  <= '0';
              dmem_host_en    <= '1';
              dmem_host_we    <= "0000";
              dmem_host_addr  <= dmem_axil_i.araddr(G_DMEM_ADDR_WIDTH + 1 downto 2);
              dmem_bax_state  <= BAX_RD;
            end if;

          when BAX_WR =>
            if dmem_host_ready = '1' then
              dmem_host_en    <= '1';
              dmem_host_we    <= dmem_bax_wstrb_r;
              dmem_host_addr  <= dmem_bax_addr_r;
              dmem_host_wdata <= dmem_bax_wdata_r;
              dmem_bax_state  <= BAX_RESP;
            end if;

          when BAX_RD =>
            if dmem_host_rvalid = '1' then
              dmem_bax_rdata_r <= dmem_host_rdata;
              if dmem_host_ue = '1' then
                dmem_bax_rresp_r <= c_axi4lite_resp_slverr;
              else
                dmem_bax_rresp_r <= c_axi4lite_resp_okay;
              end if;
              dmem_bax_state <= BAX_RESP;
            end if;

          when BAX_RESP =>
            if dmem_bax_is_wr = '1' then
              if dmem_axil_i.bready = '1' and dmem_host_en = '0' and dmem_host_ready = '1' then
                dmem_bax_state <= BAX_IDLE;
              end if;
            else
              if dmem_axil_i.rready = '1' then
                dmem_bax_state <= BAX_IDLE;
              end if;
            end if;

          when others =>
            dmem_bax_state   <= BAX_IDLE;
            dmem_bax_aw_seen <= '0';
            dmem_bax_w_seen  <= '0';
            dmem_bax_seu_r   <= '1';
        end case;
      end if;
    end if;
  end process p_dmem_axil_fsm;

  end generate gen_mem_axil_ft;

  -- ---------------------------------------------------------------------------
  -- 9. CPU XBUS -> Unified AXI4-Lite Master Bridge (Safe One-Hot FSM)
  --    Latches NEORV32 XBUS addr/data/sel/tag on the single-cycle xbus_stb pulse.
  -- ---------------------------------------------------------------------------
  cpu_m_axil_o.awaddr  <= x2a_adr_r;
  cpu_m_axil_o.awprot  <= x2a_tag_r;
  cpu_m_axil_o.awvalid <= '1' when (x2a_state = X2A_WR_REQ and x2a_aw_done = '0') else '0';
  cpu_m_axil_o.wdata   <= x2a_dat_r;
  cpu_m_axil_o.wstrb   <= x2a_sel_r;
  cpu_m_axil_o.wvalid  <= '1' when (x2a_state = X2A_WR_REQ and x2a_w_done = '0') else '0';
  cpu_m_axil_o.bready  <= '1' when (x2a_state = X2A_WR_RSP) else '0';
  cpu_m_axil_o.araddr  <= x2a_adr_r;
  cpu_m_axil_o.arprot  <= x2a_tag_r;
  cpu_m_axil_o.arvalid <= '1' when (x2a_state = X2A_RD_RSP and x2a_ar_done = '0') else '0';
  cpu_m_axil_o.rready  <= '1' when (x2a_state = X2A_RD_RSP and x2a_ar_done = '1') else '0';

  p_xbus_to_axil : process(clk_i)
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        x2a_state     <= X2A_IDLE;
        x2a_aw_done   <= '0';
        x2a_w_done    <= '0';
        x2a_ar_done   <= '0';
        x2a_adr_r     <= (others => '0');
        x2a_dat_r     <= (others => '0');
        x2a_sel_r     <= (others => '0');
        x2a_tag_r     <= (others => '0');
        x2a_seu_err_r <= '0';
        cpu_xbus_rdat <= (others => '0');
        cpu_xbus_ack  <= '0';
        cpu_xbus_err  <= '0';
      else
        x2a_seu_err_r <= '0';
        cpu_xbus_ack  <= '0';
        cpu_xbus_err  <= '0';

        case x2a_state is
          when X2A_IDLE =>
            x2a_aw_done <= '0';
            x2a_w_done  <= '0';
            x2a_ar_done <= '0';
            if cpu_xbus_cyc = '1' and cpu_xbus_stb = '1' then
              x2a_adr_r <= cpu_xbus_adr;
              x2a_dat_r <= cpu_xbus_dat;
              x2a_sel_r <= cpu_xbus_sel;
              x2a_tag_r <= cpu_xbus_tag;
              if cpu_xbus_we = '1' then
                x2a_state <= X2A_WR_REQ;
              else
                x2a_state <= X2A_RD_RSP;
              end if;
            end if;

          when X2A_WR_REQ =>
            if x2a_aw_done = '0' and cpu_m_axil_i.awready = '1' then
              x2a_aw_done <= '1';
            end if;
            if x2a_w_done = '0' and cpu_m_axil_i.wready = '1' then
              x2a_w_done <= '1';
            end if;
            if (x2a_aw_done = '1' or cpu_m_axil_i.awready = '1') and
               (x2a_w_done = '1' or cpu_m_axil_i.wready = '1') then
              x2a_state <= X2A_WR_RSP;
            end if;

          when X2A_WR_RSP =>
            if cpu_m_axil_i.bvalid = '1' then
              cpu_xbus_ack <= '1';
              if cpu_m_axil_i.bresp /= c_axi4lite_resp_okay then
                cpu_xbus_err <= '1';
              end if;
              x2a_state <= X2A_IDLE;
            end if;

          when X2A_RD_RSP =>
            if x2a_ar_done = '0' then
              if cpu_m_axil_i.arready = '1' then
                x2a_ar_done <= '1';
              end if;
            elsif cpu_m_axil_i.rvalid = '1' then
              cpu_xbus_rdat <= cpu_m_axil_i.rdata;
              cpu_xbus_ack  <= '1';
              if cpu_m_axil_i.rresp /= c_axi4lite_resp_okay then
                cpu_xbus_err <= '1';
              end if;
              x2a_state <= X2A_IDLE;
            end if;

          when others =>
            x2a_state     <= X2A_IDLE;
            x2a_seu_err_r <= '1';
        end case;
      end if;
    end if;
  end process p_xbus_to_axil;

  -- ---------------------------------------------------------------------------
  -- 10. Top-Level Safety Alerts
  -- ---------------------------------------------------------------------------
  dcls_locked_o   <= dcls_locked;
  dcls_rollback_o <= dcls_rollback;
  dcls_mismatch_o <= dcls_mismatch_latched;
  ecc_ue_alert_o  <= ecc_ue_latched;
  fsm_seu_err_o   <= dcls_fsm_seu_err or imem_fsm_seu_err or dmem_fsm_seu_err or
                     arb_seu_err_r or imem_bax_seu_r or dmem_bax_seu_r or x2a_seu_err_r;

end architecture rtl;
