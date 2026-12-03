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
    G_RISCV_ISA_Zbs       : boolean                := false;
    G_ENABLE_EXT_PERIPH     : boolean                := false; -- Optional UART1, SPI, TWI, PWM(4), GPTMR(2), WDT
    G_RS422_TX_HOLD_CYCLES  : positive               := 96;    -- RS-422 half-duplex TX_EN hold cycles after last '0' bit
    G_ENABLE_SPACEFIBRE     : boolean                := false; -- Optional ECSS-E-ST-50-11C Single-Lane 2-VC SpaceFibre Core
    G_NUM_SPACEFIBRE_LINKS  : positive range 1 to 2  := 1;     -- Number of SpaceFibre links (1 or 2) when G_ENABLE_SPACEFIBRE=true
    G_SPFI_CLEARLINE_CYCLES : positive               := 200;   -- SpaceFibre ClearLine duration (200 = 2 us @ 100 MHz)
    G_SPFI_INIT_GOOD_WORDS  : positive               := 1023;  -- SpaceFibre Started good-word threshold (ECSS Fig. 5-29)
    G_ENABLE_ETH_MAC        : boolean                := false; -- Optional Gigabit Ethernet MAC (GMII + AXI4-Stream)
    G_ETH_ENABLE_MII_MODE   : boolean                := false; -- Optional 10/100 Mbps MII nibble mode on Ethernet MAC
    G_ENABLE_CAN            : boolean                := false; -- Optional CAN 2.0B / CAN-FD Controller @ 0xF002_0000
    G_ENABLE_SG_DMA         : boolean                := false; -- Optional Scatter-Gather DMA Engine @ 0xF003_0000
    G_ENABLE_CRYPTO         : boolean                := false; -- Optional Configurable Crypto & Secure Boot @ 0xF004_0000
    G_CRYPTO_SHA256         : boolean                := true;  -- Enable SHA-256 when G_ENABLE_CRYPTO=true
    G_CRYPTO_AES_GCM        : boolean                := true;  -- Enable AES-128/256-GCM when G_ENABLE_CRYPTO=true
    G_CRYPTO_ASCON          : boolean                := false; -- Enable Ascon-AEAD128/Hash256 when G_ENABLE_CRYPTO=true
    G_BUS_TIMEOUT_CYCLES    : positive               := 256;   -- AXI4-Lite hardware bus-timeout trap cycles (G_ENABLE_FT=true)
    G_DMA_TIMEOUT_CYCLES    : positive               := 128;   -- SG-DMA per-burst bus-timeout abort cycles (G_ENABLE_FT=true)
    G_USE_EXT_WDT_CLK       : boolean                := false; -- true: rvft_window_wdt runs on independent clk_wdt_i
    G_WDT_CLK_RATIO_EXP     : positive               := 1;     -- Expected clk_i / clk_wdt_i ratio for dual-clock drift monitor
    G_ENABLE_TMR_CSRS       : boolean                := true;  -- Enable RTL rvft_tmr_reg voters (when G_ENABLE_FT=true; false for RTG4/Synplify-TMR)
    G_ENABLE_SEM_HOOK       : boolean                := false; -- Enable AMD SEM CRAM scrubber telemetry hook (when G_ENABLE_FT=true)
    G_ENABLE_SPW_CPTP       : boolean                := false; -- Enable SpaceWire CPTP (PID 0x02) PUS-C mailbox @ 0xF006_0000
    G_TIER_CLASS            : natural range 1 to 2   := 1      -- SOC_CAPS tier class (1=Class B Compact, 2=Class A Full)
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

    -- Optional SpaceWire CPTP (PID 0x02) PUS-C Byte-Stream & IRQ (G_ENABLE_SPW_CPTP = true)
    spw_cptp_rx_valid_i : in  std_logic := '0';
    spw_cptp_rx_ready_o : out std_logic;
    spw_cptp_rx_data_i  : in  std_logic_vector(7 downto 0) := (others => '0');
    spw_cptp_rx_eop_i   : in  std_logic := '0';
    spw_cptp_rx_eep_i   : in  std_logic := '0';
    spw_cptp_tx_valid_o : out std_logic;
    spw_cptp_tx_ready_i : in  std_logic := '1';
    spw_cptp_tx_data_o  : out std_logic_vector(7 downto 0);
    spw_cptp_tx_eop_o   : out std_logic;
    spw_cptp_tx_eep_o   : out std_logic;
    pus_rx_irq_o        : out std_logic;

    -- Peripherals & Status
    uart0_txd_o        : out std_logic;
    uart0_rxd_i        : in  std_logic := '1';
    uart0_rts_o        : out std_logic;
    uart0_cts_i        : in  std_logic := '1';
    gpio_o             : out std_logic_vector(7 downto 0);
    gpio_i             : in  std_logic_vector(7 downto 0) := (others => '0');
    irq_mei_i          : in  std_logic := '0';
    pps_i              : in  std_logic := '0'; -- External 1-PPS timing reference pulse

    -- Optional Avionics Peripherals (active when G_ENABLE_EXT_PERIPH = true)
    uart1_txd_o        : out std_logic;
    uart1_rxd_i        : in  std_logic := '1';
    uart1_rts_o        : out std_logic;
    uart1_cts_i        : in  std_logic := '1';
    rs422_tx_en_o      : out std_logic;
    spi_clk_o          : out std_logic;
    spi_dat_o          : out std_logic;
    spi_dat_i          : in  std_logic := '0';
    spi_csn_o          : out std_logic_vector(3 downto 0);
    twi_sda_o          : out std_logic;
    twi_sda_i          : in  std_logic := '1';
    twi_scl_o          : out std_logic;
    twi_scl_i          : in  std_logic := '1';
    pwm_o              : out std_logic_vector(3 downto 0);
    wdt_rstn_o         : out std_logic;

    -- Optional SpaceFibre Single-Lane 2-VC Ports (active when G_ENABLE_SPACEFIBRE = true)
    spfi_s_axis_vc0_tdata  : in  std_logic_vector(31 downto 0) := (others => '0');
    spfi_s_axis_vc0_tkeep  : in  std_logic_vector(3 downto 0)  := (others => '1');
    spfi_s_axis_vc0_tvalid : in  std_logic                     := '0';
    spfi_s_axis_vc0_tready : out std_logic;
    spfi_s_axis_vc0_tlast  : in  std_logic                     := '0';
    spfi_s_axis_vc0_tuser  : in  std_logic                     := '0';
    spfi_s_axis_vc1_tdata  : in  std_logic_vector(31 downto 0) := (others => '0');
    spfi_s_axis_vc1_tkeep  : in  std_logic_vector(3 downto 0)  := (others => '1');
    spfi_s_axis_vc1_tvalid : in  std_logic                     := '0';
    spfi_s_axis_vc1_tready : out std_logic;
    spfi_s_axis_vc1_tlast  : in  std_logic                     := '0';
    spfi_s_axis_vc1_tuser  : in  std_logic                     := '0';
    spfi_m_axis_vc0_tdata  : out std_logic_vector(31 downto 0);
    spfi_m_axis_vc0_tkeep  : out std_logic_vector(3 downto 0);
    spfi_m_axis_vc0_tvalid : out std_logic;
    spfi_m_axis_vc0_tready : in  std_logic                     := '1';
    spfi_m_axis_vc0_tlast  : out std_logic;
    spfi_m_axis_vc0_tuser  : out std_logic;
    spfi_m_axis_vc1_tdata  : out std_logic_vector(31 downto 0);
    spfi_m_axis_vc1_tkeep  : out std_logic_vector(3 downto 0);
    spfi_m_axis_vc1_tvalid : out std_logic;
    spfi_m_axis_vc1_tready : in  std_logic                     := '1';
    spfi_m_axis_vc1_tlast  : out std_logic;
    spfi_m_axis_vc1_tuser  : out std_logic;
    spfi_serdes_tx_10b_o   : out std_logic_vector(9 downto 0);
    spfi_serdes_tx_valid_o : out std_logic;
    spfi_serdes_rx_10b_i   : in  std_logic_vector(9 downto 0)  := (others => '0');
    spfi_serdes_rx_valid_i : in  std_logic                     := '0';
    spfi_lane_active_o     : out std_logic;
    spfi_lane_state_o      : out std_logic_vector(3 downto 0);
    spfi1_serdes_tx_10b_o   : out std_logic_vector(9 downto 0);
    spfi1_serdes_tx_valid_o : out std_logic;
    spfi1_serdes_rx_10b_i   : in  std_logic_vector(9 downto 0)  := (others => '0');
    spfi1_serdes_rx_valid_i : in  std_logic                     := '0';
    spfi1_lane_active_o     : out std_logic;
    spfi1_lane_state_o      : out std_logic_vector(3 downto 0);

    -- Optional Gigabit Ethernet MAC Ports (active when G_ENABLE_ETH_MAC = true)
    eth_mii_mode_i         : in  std_logic                    := '0';
    eth_s_axis_tx_tdata    : in  std_logic_vector(7 downto 0) := (others => '0');
    eth_s_axis_tx_tvalid   : in  std_logic                    := '0';
    eth_s_axis_tx_tready   : out std_logic;
    eth_s_axis_tx_tlast    : in  std_logic                    := '0';
    eth_s_axis_tx_tuser    : in  std_logic                    := '0';
    eth_m_axis_rx_tdata    : out std_logic_vector(7 downto 0);
    eth_m_axis_rx_tvalid   : out std_logic;
    eth_m_axis_rx_tready   : in  std_logic                    := '1';
    eth_m_axis_rx_tlast    : out std_logic;
    eth_m_axis_rx_tuser    : out std_logic;
    eth_gmii_txd_o         : out std_logic_vector(7 downto 0);
    eth_gmii_tx_en_o       : out std_logic;
    eth_gmii_tx_er_o       : out std_logic;
    eth_gmii_rxc_i         : in  std_logic                    := '0';
    eth_gmii_rxd_i         : in  std_logic_vector(7 downto 0) := (others => '0');
    eth_gmii_rx_dv_i       : in  std_logic                    := '0';
    eth_gmii_rx_er_i       : in  std_logic                    := '0';
    eth_mdc_o              : out std_logic;
    eth_mdio_i             : in  std_logic                    := '1';
    eth_mdio_o             : out std_logic;
    eth_mdio_t_o           : out std_logic;

    -- Optional CAN 2.0B / CAN-FD Transceiver Ports (active when G_ENABLE_CAN = true)
    can_tx_o               : out std_logic;
    can_rx_i               : in  std_logic                    := '1';

    -- Optional Scatter-Gather DMA AXI4-Stream Packet Offload Channels (G_ENABLE_SG_DMA = true)
    m_axis_dma_tx_tdata    : out std_logic_vector(31 downto 0);
    m_axis_dma_tx_tkeep    : out std_logic_vector(3 downto 0);
    m_axis_dma_tx_tvalid   : out std_logic;
    m_axis_dma_tx_tready   : in  std_logic                    := '0';
    m_axis_dma_tx_tlast    : out std_logic;
    m_axis_dma_tx_tuser    : out std_logic;
    s_axis_dma_rx_tdata    : in  std_logic_vector(31 downto 0) := (others => '0');
    s_axis_dma_rx_tkeep    : in  std_logic_vector(3 downto 0)  := (others => '1');
    s_axis_dma_rx_tvalid   : in  std_logic                    := '0';
    s_axis_dma_rx_tready   : out std_logic;
    s_axis_dma_rx_tlast    : in  std_logic                    := '0';
    s_axis_dma_rx_tuser    : in  std_logic                    := '0';
    dma_irq_o              : out std_logic;

    -- Fault-Tolerance Status / Safety Alerts
    clk_wdt_i          : in  std_logic := '0'; -- Independent windowed-WDT clock (used when G_USE_EXT_WDT_CLK=true)
    spw_tc_tick_i      : in  std_logic := '0'; -- Optional SpaceWire Time-Code tick for CUC time discipline
    sem_status_i       : in  std_logic_vector(7 downto 0) := (others => '0'); -- AMD SEM CRAM scrubber status
    sem_uncorr_i       : in  std_logic := '0'; -- AMD SEM uncorrectable CRAM alert
    wdt_alert_o        : out std_logic;
    clk_fail_alert_o   : out std_logic;
    safe_mode_o        : out std_logic;
    dcls_locked_o      : out std_logic;
    dcls_rollback_o    : out std_logic;
    dcls_mismatch_o    : out std_logic;
    ecc_ue_alert_o     : out std_logic;
    fsm_seu_err_o      : out std_logic;

    -- Verification / BIST Fault-Injection Ports (tie '0' in flight builds)
    dcls_fault_inj_i   : in  std_logic := '0';
    bus_parity_inj_i   : in  std_logic := '0';
    tmr_seu_inj_i      : in  std_logic := '0';
    crypto_fault_inj_i : in  std_logic := '0';
    can_fifo_par_inj_i : in  std_logic := '0';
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
      RISCV_ISA_Zbb       : boolean                        := false;
      RISCV_ISA_Zbs       : boolean                        := false;
      G_ENABLE_EXT_PERIPH    : boolean                        := false;
      G_RS422_TX_HOLD_CYCLES : positive                       := 96;
      XBUS_TIMEOUT           : natural                        := 2048;
      G_LOCKSTEP_DELAY    : natural range 0 to 4           := 2;
      G_ROLLBACK_CYCLES   : positive range 2 to 64         := 8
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
      uart0_rts_o           : out std_logic;
      uart0_cts_i           : in  std_logic := '1';
      gpio_o                : out std_logic_vector(7 downto 0);
      gpio_i                : in  std_logic_vector(7 downto 0) := (others => '0');
      uart1_txd_o           : out std_logic;
      uart1_rxd_i           : in  std_logic := '1';
      uart1_rts_o           : out std_logic;
      uart1_cts_i           : in  std_logic := '1';
      rs422_tx_en_o         : out std_logic;
      spi_clk_o             : out std_logic;
      spi_dat_o             : out std_logic;
      spi_dat_i             : in  std_logic := '0';
      spi_csn_o             : out std_logic_vector(3 downto 0);
      twi_sda_o             : out std_logic;
      twi_sda_i             : in  std_logic := '1';
      twi_scl_o             : out std_logic;
      twi_scl_i             : in  std_logic := '1';
      pwm_o                 : out std_logic_vector(3 downto 0);
      wdt_rstn_o            : out std_logic;
      can_rx_i              : in  std_logic := '1';
      can_rx_sync_o         : out std_logic;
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

  -- Optional ECSS-E-ST-50-11C Single-Lane 2-VC SpaceFibre Core (rtl/spacefibre/)
  component spfi_core_top is
    generic (
      G_CLEARLINE_CYCLES    : positive               := 200;
      G_INIT_GOOD_WORDS     : positive               := 1023;
      G_INIT_TIMEOUT_WORDS  : positive               := 4096;
      G_ENABLE_SCRAMBLING   : boolean                := true;
      G_MAX_FRAME_WORDS     : positive range 4 to 64 := 64;
      G_SKIP_INTERVAL_WORDS : natural                := 5000;
      G_BER_DEC_WORDS       : positive               := 16384;
      G_BER_THRESH          : positive               := 255
    );
    port (
      clk_i                : in  std_logic;
      rst_n_i              : in  std_logic;
      lane_start_i         : in  std_logic := '1';
      auto_start_i         : in  std_logic := '1';
      lane_reset_i         : in  std_logic := '0';
      standby_req_i        : in  std_logic := '0';
      no_signal_i          : in  std_logic := '0';
      near_end_loopback_i  : in  std_logic := '0';
      s_axis_vc0_tdata     : in  std_logic_vector(31 downto 0) := (others => '0');
      s_axis_vc0_tkeep     : in  std_logic_vector(3 downto 0)  := (others => '1');
      s_axis_vc0_tvalid    : in  std_logic                     := '0';
      s_axis_vc0_tready    : out std_logic;
      s_axis_vc0_tlast     : in  std_logic                     := '0';
      s_axis_vc0_tuser     : in  std_logic                     := '0';
      s_axis_vc1_tdata     : in  std_logic_vector(31 downto 0) := (others => '0');
      s_axis_vc1_tkeep     : in  std_logic_vector(3 downto 0)  := (others => '1');
      s_axis_vc1_tvalid    : in  std_logic                     := '0';
      s_axis_vc1_tready    : out std_logic;
      s_axis_vc1_tlast     : in  std_logic                     := '0';
      s_axis_vc1_tuser     : in  std_logic                     := '0';
      m_axis_vc0_tdata     : out std_logic_vector(31 downto 0);
      m_axis_vc0_tkeep     : out std_logic_vector(3 downto 0);
      m_axis_vc0_tvalid    : out std_logic;
      m_axis_vc0_tready    : in  std_logic                     := '1';
      m_axis_vc0_tlast     : out std_logic;
      m_axis_vc0_tuser     : out std_logic;
      m_axis_vc1_tdata     : out std_logic_vector(31 downto 0);
      m_axis_vc1_tkeep     : out std_logic_vector(3 downto 0);
      m_axis_vc1_tvalid    : out std_logic;
      m_axis_vc1_tready    : in  std_logic                     := '1';
      m_axis_vc1_tlast     : out std_logic;
      m_axis_vc1_tuser     : out std_logic;
      bc_tx_valid_i        : in  std_logic                     := '0';
      bc_tx_ready_o        : out std_logic;
      bc_tx_ch_i           : in  std_logic_vector(7 downto 0)  := (others => '0');
      bc_tx_type_i         : in  std_logic_vector(7 downto 0)  := (others => '0');
      bc_tx_data_i         : in  std_logic_vector(63 downto 0) := (others => '0');
      bc_rx_valid_o        : out std_logic;
      bc_rx_ch_o           : out std_logic_vector(7 downto 0);
      bc_rx_type_o         : out std_logic_vector(7 downto 0);
      bc_rx_data_o         : out std_logic_vector(63 downto 0);
      bc_rx_status_o       : out std_logic_vector(7 downto 0);
      serdes_tx_10b_o      : out std_logic_vector(9 downto 0);
      serdes_tx_valid_o    : out std_logic;
      serdes_rx_10b_i      : in  std_logic_vector(9 downto 0)  := (others => '0');
      serdes_rx_valid_i    : in  std_logic                     := '0';
      lane_active_o        : out std_logic;
      lane_state_o         : out std_logic_vector(3 downto 0);
      rx_word_sync_o       : out std_logic;
      tx_ack_pulse_o       : out std_logic;
      rx_ack_pulse_o       : out std_logic;
      tx_nack_pulse_o      : out std_logic;
      rx_nack_pulse_o      : out std_logic;
      tx_retry_pulse_o     : out std_logic;
      rx_retry_pulse_o     : out std_logic;
      tx_skip_pulse_o      : out std_logic;
      rx_skip_pulse_o      : out std_logic;
      rx_full_pulse_o      : out std_logic;
      rx_crc_err_pulse_o   : out std_logic;
      rx_8b10b_err_pulse_o : out std_logic;
      ber_err_cnt_o        : out std_logic_vector(7 downto 0);
      ber_trip_pulse_o     : out std_logic;
      vc0_tx_credits_o     : out std_logic_vector(7 downto 0);
      vc1_tx_credits_o     : out std_logic_vector(7 downto 0);
      fsm_seu_err_o        : out std_logic
    );
  end component spfi_core_top;

  component spfi_axil_bridge is
    generic (
      G_NUM_LINKS : positive range 1 to 2 := 1
    );
    port (
      clk_i              : in  std_logic;
      rst_n_i            : in  std_logic;
      s_axil_i           : in  t_axi4lite_subordinate_in;
      s_axil_o           : out t_axi4lite_subordinate_out;
      l0_lane_start_o    : out std_logic;
      l0_auto_start_o    : out std_logic;
      l0_lane_reset_o    : out std_logic;
      l0_standby_req_o   : out std_logic;
      l0_lb_mode_o       : out std_logic_vector(1 downto 0);
      l0_lane_active_i   : in  std_logic := '0';
      l0_lane_state_i    : in  std_logic_vector(3 downto 0) := (others => '0');
      l0_rx_word_sync_i  : in  std_logic := '0';
      l0_vc0_credits_i   : in  std_logic_vector(7 downto 0) := (others => '0');
      l0_vc1_credits_i   : in  std_logic_vector(7 downto 0) := (others => '0');
      l0_ber_cnt_i       : in  std_logic_vector(7 downto 0) := (others => '0');
      l0_crc_err_p_i     : in  std_logic := '0';
      l0_8b10b_err_p_i   : in  std_logic := '0';
      l0_nack_tx_p_i     : in  std_logic := '0';
      l0_retry_tx_p_i    : in  std_logic := '0';
      l0_tx_vc0_tdata_o  : out std_logic_vector(31 downto 0);
      l0_tx_vc0_tkeep_o  : out std_logic_vector(3 downto 0);
      l0_tx_vc0_tvalid_o : out std_logic;
      l0_tx_vc0_tready_i : in  std_logic := '0';
      l0_tx_vc0_tlast_o  : out std_logic;
      l0_tx_vc0_tuser_o  : out std_logic;
      l0_tx_vc1_tdata_o  : out std_logic_vector(31 downto 0);
      l0_tx_vc1_tkeep_o  : out std_logic_vector(3 downto 0);
      l0_tx_vc1_tvalid_o : out std_logic;
      l0_tx_vc1_tready_i : in  std_logic := '0';
      l0_tx_vc1_tlast_o  : out std_logic;
      l0_tx_vc1_tuser_o  : out std_logic;
      l0_rx_vc0_tdata_i  : in  std_logic_vector(31 downto 0) := (others => '0');
      l0_rx_vc0_tkeep_i  : in  std_logic_vector(3 downto 0)  := (others => '0');
      l0_rx_vc0_tvalid_i : in  std_logic := '0';
      l0_rx_vc0_tready_o : out std_logic;
      l0_rx_vc0_tlast_i  : in  std_logic := '0';
      l0_rx_vc0_tuser_i  : in  std_logic := '0';
      l0_rx_vc1_tdata_i  : in  std_logic_vector(31 downto 0) := (others => '0');
      l0_rx_vc1_tkeep_i  : in  std_logic_vector(3 downto 0)  := (others => '0');
      l0_rx_vc1_tvalid_i : in  std_logic := '0';
      l0_rx_vc1_tready_o : out std_logic;
      l0_rx_vc1_tlast_i  : in  std_logic := '0';
      l0_rx_vc1_tuser_i  : in  std_logic := '0';
      l1_lane_start_o    : out std_logic;
      l1_auto_start_o    : out std_logic;
      l1_lane_reset_o    : out std_logic;
      l1_standby_req_o   : out std_logic;
      l1_lb_mode_o       : out std_logic_vector(1 downto 0);
      l1_lane_active_i   : in  std_logic := '0';
      l1_lane_state_i    : in  std_logic_vector(3 downto 0) := (others => '0');
      l1_rx_word_sync_i  : in  std_logic := '0';
      l1_vc0_credits_i   : in  std_logic_vector(7 downto 0) := (others => '0');
      l1_vc1_credits_i   : in  std_logic_vector(7 downto 0) := (others => '0');
      l1_ber_cnt_i       : in  std_logic_vector(7 downto 0) := (others => '0');
      l1_crc_err_p_i     : in  std_logic := '0';
      l1_8b10b_err_p_i   : in  std_logic := '0';
      l1_nack_tx_p_i     : in  std_logic := '0';
      l1_retry_tx_p_i    : in  std_logic := '0';
      l1_tx_vc0_tdata_o  : out std_logic_vector(31 downto 0);
      l1_tx_vc0_tkeep_o  : out std_logic_vector(3 downto 0);
      l1_tx_vc0_tvalid_o : out std_logic;
      l1_tx_vc0_tready_i : in  std_logic := '0';
      l1_tx_vc0_tlast_o  : out std_logic;
      l1_tx_vc0_tuser_o  : out std_logic;
      l1_tx_vc1_tdata_o  : out std_logic_vector(31 downto 0);
      l1_tx_vc1_tkeep_o  : out std_logic_vector(3 downto 0);
      l1_tx_vc1_tvalid_o : out std_logic;
      l1_tx_vc1_tready_i : in  std_logic := '0';
      l1_tx_vc1_tlast_o  : out std_logic;
      l1_tx_vc1_tuser_o  : out std_logic;
      l1_rx_vc0_tdata_i  : in  std_logic_vector(31 downto 0) := (others => '0');
      l1_rx_vc0_tkeep_i  : in  std_logic_vector(3 downto 0)  := (others => '0');
      l1_rx_vc0_tvalid_i : in  std_logic := '0';
      l1_rx_vc0_tready_o : out std_logic;
      l1_rx_vc0_tlast_i  : in  std_logic := '0';
      l1_rx_vc0_tuser_i  : in  std_logic := '0';
      l1_rx_vc1_tdata_i  : in  std_logic_vector(31 downto 0) := (others => '0');
      l1_rx_vc1_tkeep_i  : in  std_logic_vector(3 downto 0)  := (others => '0');
      l1_rx_vc1_tvalid_i : in  std_logic := '0';
      l1_rx_vc1_tready_o : out std_logic;
      l1_rx_vc1_tlast_i  : in  std_logic := '0';
      l1_rx_vc1_tuser_i  : in  std_logic := '0'
    );
  end component spfi_axil_bridge;

  signal spfi_fsm_seu_err : std_logic := '0';
  signal spfi_axil_i      : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal spfi_axil_o      : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;

  -- Optional Gigabit Ethernet MAC Core (rtl/eth_mac/)
  component eth_mac_top is
    generic (
      G_USE_RX_ASYNC_FIFO : boolean  := true;
      G_ENABLE_MII_MODE   : boolean  := false;
      G_MDIO_CLK_DIV      : positive := 20
    );
    port (
      clk_i              : in  std_logic;
      rst_n_i            : in  std_logic;
      mii_mode_i         : in  std_logic                    := '0';
      s_axis_tx_tdata    : in  std_logic_vector(7 downto 0) := (others => '0');
      s_axis_tx_tvalid   : in  std_logic                    := '0';
      s_axis_tx_tready   : out std_logic;
      s_axis_tx_tlast    : in  std_logic                    := '0';
      s_axis_tx_tuser    : in  std_logic                    := '0';
      m_axis_rx_tdata    : out std_logic_vector(7 downto 0);
      m_axis_rx_tvalid   : out std_logic;
      m_axis_rx_tready   : in  std_logic                    := '1';
      m_axis_rx_tlast    : out std_logic;
      m_axis_rx_tuser    : out std_logic;
      gmii_txd_o         : out std_logic_vector(7 downto 0);
      gmii_tx_en_o       : out std_logic;
      gmii_tx_er_o       : out std_logic;
      gmii_rxc_i         : in  std_logic                    := '0';
      gmii_rxd_i         : in  std_logic_vector(7 downto 0) := (others => '0');
      gmii_rx_dv_i       : in  std_logic                    := '0';
      gmii_rx_er_i       : in  std_logic                    := '0';
      mdio_req_valid_i   : in  std_logic                    := '0';
      mdio_req_rw_i      : in  std_logic                    := '1';
      mdio_req_phy_i     : in  std_logic_vector(4 downto 0) := (others => '0');
      mdio_req_reg_i     : in  std_logic_vector(4 downto 0) := (others => '0');
      mdio_req_wdata_i   : in  std_logic_vector(15 downto 0) := (others => '0');
      mdio_req_ready_o   : out std_logic;
      mdio_rsp_valid_o   : out std_logic;
      mdio_rsp_rdata_o   : out std_logic_vector(15 downto 0);
      mdc_o              : out std_logic;
      mdio_i             : in  std_logic                    := '1';
      mdio_o             : out std_logic;
      mdio_t_o           : out std_logic;
      tx_done_pulse_o    : out std_logic;
      rx_fcs_ok_pulse_o  : out std_logic;
      rx_fcs_err_pulse_o : out std_logic;
      fsm_seu_err_o      : out std_logic
    );
  end component eth_mac_top;

  component eth_axis_bridge is
    generic (
      G_FIFO_DEPTH_WORDS : positive := 64
    );
    port (
      clk_i                : in  std_logic;
      rst_n_i              : in  std_logic;
      s_axil_i             : in  t_axi4lite_subordinate_in;
      s_axil_o             : out t_axi4lite_subordinate_out;
      ext_s_axis_tx_tdata  : in  std_logic_vector(7 downto 0) := (others => '0');
      ext_s_axis_tx_tvalid : in  std_logic                    := '0';
      ext_s_axis_tx_tready : out std_logic;
      ext_s_axis_tx_tlast  : in  std_logic                    := '0';
      ext_s_axis_tx_tuser  : in  std_logic                    := '0';
      ext_m_axis_rx_tdata  : out std_logic_vector(7 downto 0);
      ext_m_axis_rx_tvalid : out std_logic;
      ext_m_axis_rx_tready : in  std_logic                    := '1';
      ext_m_axis_rx_tlast  : out std_logic;
      ext_m_axis_rx_tuser  : out std_logic;
      mac_m_axis_tx_tdata  : out std_logic_vector(7 downto 0);
      mac_m_axis_tx_tvalid : out std_logic;
      mac_m_axis_tx_tready : in  std_logic                    := '1';
      mac_m_axis_tx_tlast  : out std_logic;
      mac_m_axis_tx_tuser  : out std_logic;
      mac_s_axis_rx_tdata  : in  std_logic_vector(7 downto 0) := (others => '0');
      mac_s_axis_rx_tvalid : in  std_logic                    := '0';
      mac_s_axis_rx_tready : out std_logic;
      mac_s_axis_rx_tlast  : in  std_logic                    := '0';
      mac_s_axis_rx_tuser  : in  std_logic                    := '0';
      mii_mode_ext_i       : in  std_logic := '0';
      mii_mode_eff_o       : out std_logic;
      tx_done_pulse_i      : in  std_logic := '0';
      rx_fcs_ok_pulse_i    : in  std_logic := '0';
      rx_fcs_err_pulse_i   : in  std_logic := '0';
      mdio_req_valid_o     : out std_logic;
      mdio_req_rw_o        : out std_logic;
      mdio_req_phy_o       : out std_logic_vector(4 downto 0);
      mdio_req_reg_o       : out std_logic_vector(4 downto 0);
      mdio_req_wdata_o     : out std_logic_vector(15 downto 0);
      mdio_req_ready_i     : in  std_logic := '1';
      mdio_rsp_valid_i     : in  std_logic := '0';
      mdio_rsp_rdata_i     : in  std_logic_vector(15 downto 0) := (others => '0');
      fsm_seu_err_o        : out std_logic
    );
  end component eth_axis_bridge;

  signal eth_fsm_seu_err : std_logic := '0';
  signal eth_axil_i      : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal eth_axil_o      : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;

  -- Optional CAN 2.0B / CAN-FD Controller (rtl/can_ctrl/, excluded from open-tier exports)
  component can_axil_top is
    generic (
      G_ENABLE_FT  : boolean               := false;
      G_FIFO_DEPTH : positive range 2 to 4 := 4
    );
    port (
      clk_i                : in  std_logic;
      rst_n_i              : in  std_logic;
      s_axil_i             : in  t_axi4lite_subordinate_in;
      s_axil_o             : out t_axi4lite_subordinate_out;
      can_tx_o             : out std_logic;
      can_rx_i             : in  std_logic := '1';
      fifo_par_inj_i       : in  std_logic := '0';
      irq_o                : out std_logic;
      fifo_par_err_pulse_o : out std_logic;
      fsm_seu_err_o        : out std_logic
    );
  end component can_axil_top;

  signal can_fsm_seu_err  : std_logic := '0';
  signal can_fifo_par_p_s : std_logic := '0';
  signal can_rx_sync_s    : std_logic := '1';
  signal can_axil_i      : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal can_axil_o      : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;

  -- Optional Scatter-Gather DMA Engine (rtl/dma/, excluded from open-tier exports)
  component sg_dma_engine is
    generic (
      G_ENABLE_FT          : boolean  := false;
      G_DMA_TIMEOUT_CYCLES : positive := 128
    );
    port (
      clk_i            : in  std_logic;
      rst_n_i          : in  std_logic;
      s_axil_csr_i     : in  t_axi4lite_subordinate_in;
      s_axil_csr_o     : out t_axi4lite_subordinate_out;
      m_axil_mem_o     : out t_axi4lite_manager_out;
      m_axil_mem_i     : in  t_axi4lite_manager_in;
      m_axis_tx_tdata  : out std_logic_vector(31 downto 0);
      m_axis_tx_tkeep  : out std_logic_vector(3 downto 0);
      m_axis_tx_tvalid : out std_logic;
      m_axis_tx_tready : in  std_logic := '0';
      m_axis_tx_tlast  : out std_logic;
      m_axis_tx_tuser  : out std_logic;
      s_axis_rx_tdata  : in  std_logic_vector(31 downto 0) := (others => '0');
      s_axis_rx_tkeep  : in  std_logic_vector(3 downto 0)  := (others => '1');
      s_axis_rx_tvalid : in  std_logic                     := '0';
      s_axis_rx_tready : out std_logic;
      s_axis_rx_tlast  : in  std_logic                     := '0';
      s_axis_rx_tuser  : in  std_logic                     := '0';
      irq_o            : out std_logic;
      dma_err_pulse_o  : out std_logic;
      fsm_seu_err_o    : out std_logic
    );
  end component sg_dma_engine;

  signal dma_fsm_seu_err : std_logic := '0';
  signal dma_csr_axil_i  : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal dma_csr_axil_o  : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;
  signal dma_m_axil_o    : t_axi4lite_manager_out     := c_axi4lite_subordinate_in_zero;
  signal dma_m_axil_i    : t_axi4lite_manager_in      := c_axi4lite_subordinate_out_zero;

  -- Optional Configurable Crypto & Secure Boot Subsystem (rtl/crypto/, excluded from open-tier exports)
  component crypto_top is
    generic (
      G_ENABLE_FT      : boolean := false;
      G_CRYPTO_SHA256  : boolean := true;
      G_CRYPTO_AES_GCM : boolean := true;
      G_CRYPTO_ASCON   : boolean := false
    );
    port (
      clk_i                : in  std_logic;
      rst_n_i              : in  std_logic;
      s_axil_i             : in  t_axi4lite_subordinate_in;
      s_axil_o             : out t_axi4lite_subordinate_out;
      dcls_mismatch_i      : in  std_logic := '0';
      ecc_ue_alert_i       : in  std_logic := '0';
      crypto_fault_inj_i   : in  std_logic := '0';
      crypto_fault_pulse_o : out std_logic;
      fsm_seu_err_o        : out std_logic
    );
  end component crypto_top;

  signal crypto_fsm_seu_err : std_logic := '0';
  signal crypto_axil_i      : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal crypto_axil_o      : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;

  -- Optional SpaceWire CPTP (PID 0x02) PUS-C Mailbox (@ 0xF006_0000, excluded from open-tier exports)
  component spw_cptp_demux is
    generic (
      G_MAX_PKT_BYTES : positive := 512
    );
    port (
      clk_i           : in  std_logic;
      rst_n_i         : in  std_logic;
      s_axil_i        : in  t_axi4lite_subordinate_in;
      s_axil_o        : out t_axi4lite_subordinate_out;
      spw_rx_valid_i  : in  std_logic := '0';
      spw_rx_ready_o  : out std_logic;
      spw_rx_data_i   : in  std_logic_vector(7 downto 0) := (others => '0');
      spw_rx_eop_i    : in  std_logic := '0';
      spw_rx_eep_i    : in  std_logic := '0';
      spw_tx_valid_o  : out std_logic;
      spw_tx_ready_i  : in  std_logic := '1';
      spw_tx_data_o   : out std_logic_vector(7 downto 0);
      spw_tx_eop_o    : out std_logic;
      spw_tx_eep_o    : out std_logic;
      rmap_rx_valid_o : out std_logic;
      rmap_rx_ready_i : in  std_logic := '1';
      rmap_rx_data_o  : out std_logic_vector(7 downto 0);
      rmap_rx_eop_o   : out std_logic;
      rmap_rx_eep_o   : out std_logic;
      rmap_tx_valid_i : in  std_logic := '0';
      rmap_tx_ready_o : out std_logic;
      rmap_tx_data_i  : in  std_logic_vector(7 downto 0) := (others => '0');
      rmap_tx_eop_i   : in  std_logic := '0';
      rmap_tx_eep_i   : in  std_logic := '0';
      rx_irq_o        : out std_logic;
      fsm_seu_err_o   : out std_logic
    );
  end component spw_cptp_demux;

  signal cptp_fsm_seu_err : std_logic := '0';
  signal cptp_axil_i      : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal cptp_axil_o      : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;

  -- Baseline FT Hardening Components (excluded in open-tier customer exports)
  component axil_integrity_guard is
    generic (
      G_TIMEOUT_CYCLES : positive := 256
    );
    port (
      clk_i              : in  std_logic;
      rst_n_i            : in  std_logic;
      clear_err_i        : in  std_logic := '0';
      parity_inj_i       : in  std_logic := '0';
      s_axil_i           : in  t_axi4lite_subordinate_in;
      s_axil_o           : out t_axi4lite_subordinate_out;
      m_axil_o           : out t_axi4lite_manager_out;
      m_axil_i           : in  t_axi4lite_manager_in;
      parity_err_pulse_o : out std_logic;
      timeout_pulse_o    : out std_logic;
      fail_addr_o        : out std_logic_vector(31 downto 0);
      fail_info_o        : out std_logic_vector(31 downto 0);
      fsm_seu_err_o      : out std_logic
    );
  end component axil_integrity_guard;

  component rvft_tmr_reg is
    generic (
      G_WIDTH : positive := 32
    );
    port (
      clk_i            : in  std_logic;
      rst_n_i          : in  std_logic;
      reset_val_i      : in  std_logic_vector(G_WIDTH - 1 downto 0) := (others => '0');
      we_i             : in  std_logic;
      d_i              : in  std_logic_vector(G_WIDTH - 1 downto 0);
      seu_inj_en_i     : in  std_logic := '0';
      seu_inj_mask_i   : in  std_logic_vector(G_WIDTH - 1 downto 0) := (others => '0');
      q_o              : out std_logic_vector(G_WIDTH - 1 downto 0);
      disagree_pulse_o : out std_logic
    );
  end component rvft_tmr_reg;

  component rvft_window_wdt is
    generic (
      G_USE_EXT_WDT_CLK  : boolean  := false;
      G_RST_PULSE_CYCLES : positive := 8;
      G_CLK_RATIO_EXP    : positive := 1;
      G_HB_WDT_TICKS     : positive := 16
    );
    port (
      clk_i              : in  std_logic;
      rst_n_i            : in  std_logic;
      clk_wdt_i          : in  std_logic := '0';
      en_i               : in  std_logic;
      warm_rst_en_i      : in  std_logic;
      win_min_i          : in  std_logic_vector(11 downto 0);
      win_max_i          : in  std_logic_vector(11 downto 0);
      kick_pulse_i       : in  std_logic;
      clear_faults_i     : in  std_logic;
      active_o           : out std_logic;
      early_fault_o      : out std_logic;
      late_fault_o       : out std_logic;
      warm_rst_latched_o : out std_logic;
      cnt_snap_o         : out std_logic_vector(11 downto 0);
      wdt_warm_rst_o     : out std_logic;
      wdt_alert_o        : out std_logic;
      clk_fail_alert_o   : out std_logic;
      sys_clk_stall_o    : out std_logic;
      wdt_clk_stall_o    : out std_logic;
      freq_drift_fault_o : out std_logic;
      ratio_meas_o       : out std_logic_vector(11 downto 0);
      ratio_exp_o        : out std_logic_vector(11 downto 0)
    );
  end component rvft_window_wdt;

  component rvft_fdir_escalator is
    generic (
      G_ENABLE_TMR_CSRS : boolean := true
    );
    port (
      clk_i             : in  std_logic;
      rst_n_i           : in  std_logic;
      en_i              : in  std_logic;
      clr_safe_mode_i   : in  std_logic;
      clear_counters_i  : in  std_logic;
      threshold_n_i     : in  std_logic_vector(3 downto 0);
      window_div16_i    : in  std_logic_vector(15 downto 0);
      dcls_rollback_p_i : in  std_logic;
      wdt_rst_p_i       : in  std_logic;
      ecc_ue_p_i        : in  std_logic;
      bus_par_err_p_i   : in  std_logic;
      tmr_seu_inj_i     : in  std_logic := '0';
      safe_mode_o       : out std_logic;
      cause_dcls_o      : out std_logic;
      cause_wdt_o       : out std_logic;
      cause_ecc_ue_o    : out std_logic;
      cause_bus_par_o   : out std_logic;
      win_fault_cnt_o   : out std_logic_vector(7 downto 0);
      escalation_cnt_o  : out std_logic_vector(15 downto 0);
      tmr_disagree_o    : out std_logic
    );
  end component rvft_fdir_escalator;

  -- Guarded internal AXI4-Lite bus signals (between bus guard and subordinate demux)
  signal guarded_axil_i     : t_axi4lite_subordinate_in  := c_axi4lite_subordinate_in_zero;
  signal guarded_axil_o     : t_axi4lite_subordinate_out := c_axi4lite_subordinate_out_zero;
  signal bus_parity_err_p   : std_logic := '0';
  signal bus_timeout_p      : std_logic := '0';
  signal bus_fail_addr_s    : std_logic_vector(31 downto 0) := (others => '0');
  signal bus_fail_info_s    : std_logic_vector(31 downto 0) := (others => '0');
  signal bus_guard_seu_err  : std_logic := '0';

  -- Windowed WDT signals
  signal wdt_ctrl_en_s      : std_logic := '0';
  signal wdt_ctrl_wrst_en_s : std_logic := '0';
  signal wdt_ctrl_win_min_s : std_logic_vector(11 downto 0) := (others => '0');
  signal wdt_ctrl_win_max_s : std_logic_vector(11 downto 0) := (others => '1');
  signal wdt_ctrl_kick_s    : std_logic := '0';
  signal wdt_st_active_s    : std_logic := '0';
  signal wdt_st_early_s     : std_logic := '0';
  signal wdt_st_late_s      : std_logic := '0';
  signal wdt_st_wrst_s      : std_logic := '0';
  signal wdt_st_cnt_s       : std_logic_vector(11 downto 0) := (others => '0');
  signal wdt_warm_rst_s     : std_logic := '0';
  signal wdt_warm_rst_prev_r: std_logic := '0';
  signal dcls_rb_prev_r     : std_logic := '0';
  signal clk_mon_alert_s    : std_logic := '0';
  signal clk_mon_sys_stl_s  : std_logic := '0';
  signal clk_mon_wdt_stl_s  : std_logic := '0';
  signal clk_mon_drift_s    : std_logic := '0';
  signal clk_mon_ratio_m_s  : std_logic_vector(11 downto 0) := (others => '0');
  signal clk_mon_ratio_e_s  : std_logic_vector(11 downto 0) := (others => '0');

  -- FDIR Escalator signals
  signal fdir_ctrl_en_s     : std_logic := '1';
  signal fdir_clr_safe_s    : std_logic := '0';
  signal fdir_thresh_n_s    : std_logic_vector(3 downto 0)  := "0100";
  signal fdir_win_div16_s   : std_logic_vector(15 downto 0) := x"1000";
  signal fdir_safe_mode_s   : std_logic := '0';
  signal fdir_cause_dcls_s  : std_logic := '0';
  signal fdir_cause_wdt_s   : std_logic := '0';
  signal fdir_cause_ecc_s   : std_logic := '0';
  signal fdir_cause_bus_s   : std_logic := '0';
  signal fdir_win_cnt_s     : std_logic_vector(7 downto 0)  := (others => '0');
  signal fdir_esc_cnt_s     : std_logic_vector(15 downto 0) := (others => '0');
  signal fdir_tmr_dis_s     : std_logic := '0';

  -- Hardware 64-bit CCSDS CUC Time (PFC 40) signals
  signal cuc_ctrl_en_s      : std_logic := '1';
  signal cuc_ctrl_load_s    : std_logic := '0';
  signal cuc_ctrl_sync_pps_s: std_logic := '1';
  signal cuc_ctrl_sync_spw_s: std_logic := '1';
  signal cuc_sec_rd_s       : std_logic := '0';
  signal cuc_load_sec_s     : std_logic_vector(31 downto 0) := (others => '0');
  signal cuc_load_subsec_s  : std_logic_vector(31 downto 0) := (others => '0');
  signal cuc_sec_u          : unsigned(31 downto 0) := (others => '0');
  signal cuc_subsec_u       : unsigned(31 downto 0) := (others => '0');
  signal cuc_subsec_snap_r  : std_logic_vector(31 downto 0) := (others => '0');
  signal cuc_subsec_eff_s   : std_logic_vector(31 downto 0) := (others => '0');
  signal cuc_snap_valid_r   : std_logic := '0';
  signal cuc_pps_snap_sec_r : std_logic_vector(31 downto 0) := (others => '0');
  signal cuc_pps_snap_sub_r : std_logic_vector(31 downto 0) := (others => '0');
  signal spw_tc_sync1_r     : std_logic := '0';
  signal spw_tc_sync2_r     : std_logic := '0';
  signal spw_tc_prev_r      : std_logic := '0';

  -- AMD SEM CRAM scrubber hook signals
  signal sem_uncorr_s1_r    : std_logic := '0';
  signal sem_uncorr_s2_r    : std_logic := '0';
  signal sem_uncorr_prev_r  : std_logic := '0';
  signal sem_uncorr_latch_r : std_logic := '0';
  signal sem_uncorr_cnt_u   : unsigned(15 downto 0) := (others => '0');
  signal sem_raw_eff_s      : std_logic_vector(7 downto 0) := (others => '0');

  -- Centralized FDIR counters (split IMEM/DMEM, bus, DMA, crypto, CAN FIFO parity, recovery)
  signal imem_ce_cnt_u      : unsigned(31 downto 0) := (others => '0');
  signal imem_ue_cnt_u      : unsigned(31 downto 0) := (others => '0');
  signal dmem_ce_cnt_u      : unsigned(31 downto 0) := (others => '0');
  signal dmem_ue_cnt_u      : unsigned(31 downto 0) := (others => '0');
  signal bus_par_cnt_u      : unsigned(31 downto 0) := (others => '0');
  signal bus_to_cnt_u       : unsigned(31 downto 0) := (others => '0');
  signal dma_err_cnt_u      : unsigned(31 downto 0) := (others => '0');
  signal crypto_flt_cnt_u   : unsigned(31 downto 0) := (others => '0');
  signal can_fifo_par_cnt_u : unsigned(31 downto 0) := (others => '0');
  signal dma_err_pulse_s    : std_logic := '0';
  signal crypto_flt_pulse_s : std_logic := '0';

  -- TMR-protected critical CSR signals
  signal tmr_boot_cause_s   : std_logic_vector(0 downto 0)  := "0";
  signal tmr_recovery_cnt_s : std_logic_vector(31 downto 0) := (others => '0');
  signal tmr_chkpt0_s       : std_logic_vector(31 downto 0) := (others => '0');
  signal tmr_chkpt1_s       : std_logic_vector(31 downto 0) := (others => '0');
  signal tmr_scrub_ctrl_s   : std_logic_vector(2 downto 0)  := "111";
  signal tmr_fault_latch_s  : std_logic_vector(1 downto 0)  := "00";
  signal tmr_disagree_s     : std_logic := '0';
  signal sup_wr_addr_r      : std_logic_vector(7 downto 2)  := (others => '0');
  signal sup_rd_addr_r      : std_logic_vector(7 downto 2)  := (others => '0');
  signal sup_rd_active_r    : std_logic := '0';
  signal sup_wr_b_done_s    : std_logic;
  signal chkpt0_we_s        : std_logic;
  signal chkpt1_we_s        : std_logic;
  signal scrub_ctrl_we_s    : std_logic;
  signal fault_latch_we_s   : std_logic;
  signal fault_latch_next_s : std_logic_vector(1 downto 0);
  signal eff_dcls_en_s      : std_logic;
  signal eff_scrub_en_s     : std_logic;
  signal eff_auto_rb_s      : std_logic;
  signal eff_dcls_latch_s   : std_logic;
  signal eff_ue_latch_s     : std_logic;
  signal eff_boot_cause_s   : std_logic;
  signal rec_inc_pulse_s    : std_logic;
  signal rec_we_s           : std_logic;
  signal rec_next_val_s     : std_logic_vector(31 downto 0);
  signal boot_cause_we_s    : std_logic;
  signal boot_cause_next_s  : std_logic_vector(0 downto 0);

  function bool_to_sl(b : boolean) return std_logic is
  begin
    if b then return '1'; else return '0'; end if;
  end function bool_to_sl;

  function spfi_links_cap(en : boolean; n : positive) return std_logic_vector is
  begin
    if en then
      return std_logic_vector(to_unsigned(n, 2));
    else
      return "00";
    end if;
  end function spfi_links_cap;

  -- SOC_CAPS compile-time constants
  constant C_CAPS_FT        : std_logic := bool_to_sl(G_ENABLE_FT);
  constant C_CAPS_EXT       : std_logic := bool_to_sl(G_ENABLE_EXT_PERIPH);
  constant C_CAPS_SPFI_LNK  : std_logic_vector(1 downto 0) := spfi_links_cap(G_ENABLE_SPACEFIBRE, G_NUM_SPACEFIBRE_LINKS);
  constant C_CAPS_CAN       : std_logic := bool_to_sl(G_ENABLE_CAN);
  constant C_CAPS_DMA       : std_logic := bool_to_sl(G_ENABLE_SG_DMA);
  constant C_CAPS_ETH       : std_logic := bool_to_sl(G_ENABLE_ETH_MAC);
  constant C_CAPS_CRYPTO    : std_logic := bool_to_sl(G_ENABLE_CRYPTO);
  constant C_CAPS_SHA256    : std_logic := bool_to_sl(G_ENABLE_CRYPTO and G_CRYPTO_SHA256);
  constant C_CAPS_AES_GCM   : std_logic := bool_to_sl(G_ENABLE_CRYPTO and G_CRYPTO_AES_GCM);
  constant C_CAPS_ASCON     : std_logic := bool_to_sl(G_ENABLE_CRYPTO and G_CRYPTO_ASCON);
  constant C_CAPS_TIER      : std_logic_vector(3 downto 0) := std_logic_vector(to_unsigned(G_TIER_CLASS, 4));
  constant C_CAPS_TMR       : std_logic := bool_to_sl(G_ENABLE_FT and G_ENABLE_TMR_CSRS);
  constant C_CAPS_SEM       : std_logic := bool_to_sl(G_ENABLE_FT and G_ENABLE_SEM_HOOK);
  constant C_CAPS_CPTP      : std_logic := bool_to_sl(G_ENABLE_SPW_CPTP);

  -- Nominal CUC sub-second increment per clk_i cycle = round(2^32 / G_CLOCK_FREQUENCY)
  function calc_cuc_inc(clk_hz : natural) return unsigned is
    variable v_khz : natural := clk_hz / 1000;
    variable v_inc : natural;
  begin
    if v_khz = 0 then
      return to_unsigned(43, 32);
    else
      v_inc := ((1073741824 / v_khz) * 4 + 500) / 1000;
      if v_inc = 0 then
        v_inc := 1;
      end if;
      return to_unsigned(v_inc, 32);
    end if;
  end function calc_cuc_inc;

  constant C_CUC_SUBSEC_INC : unsigned(31 downto 0) := calc_cuc_inc(G_CLOCK_FREQUENCY);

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

  -- 1-PPS 2-FF ASYNC_REG synchronizer, rising-edge capture timestamp & pulse counter
  signal pps_sync1_r           : std_logic := '0';
  signal pps_sync2_r           : std_logic := '0';
  signal pps_prev_r            : std_logic := '0';
  signal sys_tick_u            : unsigned(31 downto 0) := (others => '0');
  signal pps_timestamp_r       : std_logic_vector(31 downto 0) := (others => '0');
  signal pps_count_u           : unsigned(31 downto 0) := (others => '0');

  attribute ASYNC_REG : string;
  attribute ASYNC_REG of pps_sync1_r     : signal is "TRUE";
  attribute ASYNC_REG of pps_sync2_r     : signal is "TRUE";
  attribute ASYNC_REG of spw_tc_sync1_r  : signal is "TRUE";
  attribute ASYNC_REG of spw_tc_sync2_r  : signal is "TRUE";
  attribute ASYNC_REG of sem_uncorr_s1_r : signal is "TRUE";
  attribute ASYNC_REG of sem_uncorr_s2_r : signal is "TRUE";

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

  -- Safe one-hot 3-to-1 AXI4-Lite Arbiter FSM (M0=RMAP, M1=CPU, M2=SG-DMA)
  subtype t_arb_state is std_logic_vector(6 downto 0);
  constant ARB_IDLE  : t_arb_state := "0000001";
  constant ARB_M0_WR : t_arb_state := "0000010"; -- RMAP write
  constant ARB_M0_RD : t_arb_state := "0000100"; -- RMAP read
  constant ARB_M1_WR : t_arb_state := "0001000"; -- CPU write
  constant ARB_M1_RD : t_arb_state := "0010000"; -- CPU read
  constant ARB_M2_WR : t_arb_state := "0100000"; -- SG-DMA write
  constant ARB_M2_RD : t_arb_state := "1000000"; -- SG-DMA read

  signal arb_state     : t_arb_state := ARB_IDLE;
  signal arb_rr_ptr_r  : unsigned(1 downto 0) := (others => '0'); -- Fair 3-master round-robin pointer
  signal arb_tgt_r     : std_logic_vector(3 downto 0) := "0000";
  signal arb_seu_err_r : std_logic := '0';

  constant TGT_IMEM   : std_logic_vector(3 downto 0) := "0000";
  constant TGT_DMEM   : std_logic_vector(3 downto 0) := "0001";
  constant TGT_SUP    : std_logic_vector(3 downto 0) := "0010";
  constant TGT_EXT    : std_logic_vector(3 downto 0) := "0011";
  constant TGT_SPFI   : std_logic_vector(3 downto 0) := "0100";
  constant TGT_CAN    : std_logic_vector(3 downto 0) := "0101";
  constant TGT_DMA    : std_logic_vector(3 downto 0) := "0110";
  constant TGT_CRYPTO : std_logic_vector(3 downto 0) := "0111";
  constant TGT_ETH    : std_logic_vector(3 downto 0) := "1000";
  constant TGT_CPTP   : std_logic_vector(3 downto 0) := "1001";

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
    elsif G_ENABLE_SPACEFIBRE and addr(31 downto 12) = x"F0010" then
      return TGT_SPFI;
    elsif G_ENABLE_CAN and addr(31 downto 12) = x"F0020" then
      return TGT_CAN;
    elsif G_ENABLE_SG_DMA and addr(31 downto 12) = x"F0030" then
      return TGT_DMA;
    elsif G_ENABLE_CRYPTO and addr(31 downto 12) = x"F0040" then
      return TGT_CRYPTO;
    elsif G_ENABLE_ETH_MAC and addr(31 downto 12) = x"F0050" then
      return TGT_ETH;
    elsif G_ENABLE_SPW_CPTP and addr(31 downto 12) = x"F0060" then
      return TGT_CPTP;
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
  eff_cpu_hold_reset  <= boot_hold_override_r or ctrl_cpu_hold_reset or wdt_warm_rst_s;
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
        RISCV_ISA_Zbb       => G_RISCV_ISA_Zbb,
        RISCV_ISA_Zbs       => G_RISCV_ISA_Zbs,
        G_ENABLE_EXT_PERIPH    => G_ENABLE_EXT_PERIPH,
        G_RS422_TX_HOLD_CYCLES => G_RS422_TX_HOLD_CYCLES,
        G_LOCKSTEP_DELAY       => G_LOCKSTEP_DELAY,
        G_ROLLBACK_CYCLES      => G_ROLLBACK_CYCLES
      )
      port map (
        clk_i                 => clk_i,
        rst_n_i               => rst_n_i,
        dcls_en_i             => eff_dcls_en_s,
        auto_rollback_en_i    => eff_auto_rb_s,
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
        uart0_rts_o           => uart0_rts_o,
        uart0_cts_i           => uart0_cts_i,
        gpio_o                => gpio_o,
        gpio_i                => gpio_i,
        uart1_txd_o           => uart1_txd_o,
        uart1_rxd_i           => uart1_rxd_i,
        uart1_rts_o           => uart1_rts_o,
        uart1_cts_i           => uart1_cts_i,
        rs422_tx_en_o         => rs422_tx_en_o,
        spi_clk_o             => spi_clk_o,
        spi_dat_o             => spi_dat_o,
        spi_dat_i             => spi_dat_i,
        spi_csn_o             => spi_csn_o,
        twi_sda_o             => twi_sda_o,
        twi_sda_i             => twi_sda_i,
        twi_scl_o             => twi_scl_o,
        twi_scl_i             => twi_scl_i,
        pwm_o                 => pwm_o,
        wdt_rstn_o            => wdt_rstn_o,
        can_rx_i              => can_rx_i,
        can_rx_sync_o         => can_rx_sync_s,
        irq_mei_i             => irq_mei_i
      );
  end generate gen_cpu_ft;

  gen_cpu_open : if not G_ENABLE_FT generate
    u_single_cpu : entity work.neorv32_single_wrapper
      generic map (
        CLOCK_FREQUENCY        => G_CLOCK_FREQUENCY,
        G_BOOT_MODE_SELECT     => G_BOOT_MODE_SELECT,
        IMEM_EN                => false,
        IMEM_SIZE              => G_IMEM_SIZE,
        DMEM_EN                => false,
        DMEM_SIZE              => G_DMEM_SIZE,
        RISCV_ISA_C            => G_RISCV_ISA_C,
        RISCV_ISA_M            => G_RISCV_ISA_M,
        RISCV_ISA_Zicntr       => G_RISCV_ISA_Zicntr,
        RISCV_ISA_Zfinx        => G_RISCV_ISA_Zfinx,
        RISCV_ISA_Zba          => G_RISCV_ISA_Zba,
        RISCV_ISA_Zbb          => G_RISCV_ISA_Zbb,
        RISCV_ISA_Zbs          => G_RISCV_ISA_Zbs,
        G_ENABLE_EXT_PERIPH    => G_ENABLE_EXT_PERIPH,
        G_RS422_TX_HOLD_CYCLES => G_RS422_TX_HOLD_CYCLES,
        G_LOCKSTEP_DELAY       => G_LOCKSTEP_DELAY,
        G_ROLLBACK_CYCLES      => G_ROLLBACK_CYCLES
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
        uart0_rts_o           => uart0_rts_o,
        uart0_cts_i           => uart0_cts_i,
        gpio_o                => gpio_o,
        gpio_i                => gpio_i,
        uart1_txd_o           => uart1_txd_o,
        uart1_rxd_i           => uart1_rxd_i,
        uart1_rts_o           => uart1_rts_o,
        uart1_cts_i           => uart1_cts_i,
        rs422_tx_en_o         => rs422_tx_en_o,
        spi_clk_o             => spi_clk_o,
        spi_dat_o             => spi_dat_o,
        spi_dat_i             => spi_dat_i,
        spi_csn_o             => spi_csn_o,
        twi_sda_o             => twi_sda_o,
        twi_sda_i             => twi_sda_i,
        twi_scl_o             => twi_scl_o,
        twi_scl_i             => twi_scl_i,
        pwm_o                 => pwm_o,
        wdt_rstn_o            => wdt_rstn_o,
        can_rx_i              => can_rx_i,
        can_rx_sync_o         => can_rx_sync_s,
        irq_mei_i             => irq_mei_i
      );
  end generate gen_cpu_open;

  -- ---------------------------------------------------------------------------
  -- 3. Cheby-Generated AXI4-Lite Supervisor CSR Block + G_HOLD_CPU_ON_BOOT Latch
  -- ---------------------------------------------------------------------------
  scrub_active     <= imem_scrub_active or dmem_scrub_active;
  cuc_subsec_eff_s <= cuc_subsec_snap_r when cuc_snap_valid_r = '1' else std_logic_vector(cuc_subsec_u);
  sem_raw_eff_s    <= sem_status_i when (G_ENABLE_FT and G_ENABLE_SEM_HOOK) else (others => '0');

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
      status_dcls_mismatch_latched_i => eff_dcls_latch_s,
      status_ecc_ue_latched_i        => eff_ue_latch_s,
      status_scrub_active_i          => scrub_active,
      status_cpu_in_reset_i          => status_cpu_in_reset,
      status_boot_cause_i            => eff_boot_cause_s,
      dcls_err_cnt_i                 => std_logic_vector(dcls_err_cnt_u),
      ecc_ce_cnt_i                   => std_logic_vector(ecc_ce_cnt_u),
      ecc_ue_cnt_i                   => std_logic_vector(ecc_ue_cnt_u),
      fault_pc_i                     => fault_pc_reg,
      fault_inj_target_o             => fault_inj_target,
      fault_inj_word_addr_o          => fault_inj_word_addr,
      fault_inj_magic_key_o          => fault_inj_magic_key,
      fault_inj_wr_o                 => fault_inj_wr,
      mission_chkpt_0_o              => mission_chkpt_0_s,
      mission_chkpt_1_o              => mission_chkpt_1_s,
      pps_timestamp_i                => pps_timestamp_r,
      pps_count_i                    => std_logic_vector(pps_count_u),
      soc_caps_ft_en_i               => C_CAPS_FT,
      soc_caps_ext_periph_en_i       => C_CAPS_EXT,
      soc_caps_spfi_links_i          => C_CAPS_SPFI_LNK,
      soc_caps_can_en_i              => C_CAPS_CAN,
      soc_caps_dma_en_i              => C_CAPS_DMA,
      soc_caps_eth_en_i              => C_CAPS_ETH,
      soc_caps_crypto_en_i           => C_CAPS_CRYPTO,
      soc_caps_crypto_sha256_i       => C_CAPS_SHA256,
      soc_caps_crypto_aes_gcm_i      => C_CAPS_AES_GCM,
      soc_caps_crypto_ascon_i        => C_CAPS_ASCON,
      soc_caps_tier_class_i          => C_CAPS_TIER,
      soc_caps_tmr_en_i              => C_CAPS_TMR,
      soc_caps_sem_en_i              => C_CAPS_SEM,
      soc_caps_cptp_en_i             => C_CAPS_CPTP,
      soc_caps_vendor_id_i           => x"BC",
      imem_ce_cnt_i                  => std_logic_vector(imem_ce_cnt_u),
      imem_ue_cnt_i                  => std_logic_vector(imem_ue_cnt_u),
      dmem_ce_cnt_i                  => std_logic_vector(dmem_ce_cnt_u),
      dmem_ue_cnt_i                  => std_logic_vector(dmem_ue_cnt_u),
      bus_parity_err_cnt_i           => std_logic_vector(bus_par_cnt_u),
      bus_timeout_cnt_i              => std_logic_vector(bus_to_cnt_u),
      bus_fail_addr_i                => bus_fail_addr_s,
      bus_fail_info_i                => bus_fail_info_s,
      dma_err_cnt_i                  => std_logic_vector(dma_err_cnt_u),
      crypto_fault_cnt_i             => std_logic_vector(crypto_flt_cnt_u),
      recovery_cnt_i                 => tmr_recovery_cnt_s,
      wdt_ctrl_en_o                  => wdt_ctrl_en_s,
      wdt_ctrl_warm_rst_en_o         => wdt_ctrl_wrst_en_s,
      wdt_ctrl_win_min_o             => wdt_ctrl_win_min_s,
      wdt_ctrl_win_max_o             => wdt_ctrl_win_max_s,
      wdt_ctrl_kick_o                => wdt_ctrl_kick_s,
      wdt_status_active_i            => wdt_st_active_s,
      wdt_status_early_kick_fault_i  => wdt_st_early_s,
      wdt_status_late_timeout_fault_i => wdt_st_late_s,
      wdt_status_warm_rst_latched_i  => wdt_st_wrst_s,
      wdt_status_cnt_snap_i          => wdt_st_cnt_s,
      can_fifo_par_err_cnt_i         => std_logic_vector(can_fifo_par_cnt_u),
      fdir_ctrl_en_o                 => fdir_ctrl_en_s,
      fdir_ctrl_clr_safe_mode_o      => fdir_clr_safe_s,
      fdir_ctrl_threshold_n_o        => fdir_thresh_n_s,
      fdir_ctrl_window_div16_o       => fdir_win_div16_s,
      fdir_status_safe_mode_i        => fdir_safe_mode_s,
      fdir_status_cause_dcls_i       => fdir_cause_dcls_s,
      fdir_status_cause_wdt_i        => fdir_cause_wdt_s,
      fdir_status_cause_ecc_ue_i     => fdir_cause_ecc_s,
      fdir_status_cause_bus_par_i    => fdir_cause_bus_s,
      fdir_status_win_fault_cnt_i    => fdir_win_cnt_s,
      fdir_status_escalation_cnt_i   => fdir_esc_cnt_s,
      clk_mon_status_clk_fail_alert_i   => clk_mon_alert_s,
      clk_mon_status_sys_clk_stall_i    => clk_mon_sys_stl_s,
      clk_mon_status_wdt_clk_stall_i    => clk_mon_wdt_stl_s,
      clk_mon_status_freq_drift_fault_i => clk_mon_drift_s,
      clk_mon_status_ratio_meas_i       => clk_mon_ratio_m_s,
      clk_mon_status_ratio_exp_i        => clk_mon_ratio_e_s,
      cuc_ctrl_en_o                  => cuc_ctrl_en_s,
      cuc_ctrl_load_strobe_o         => cuc_ctrl_load_s,
      cuc_ctrl_sync_on_pps_o         => cuc_ctrl_sync_pps_s,
      cuc_ctrl_sync_on_spw_tc_o      => cuc_ctrl_sync_spw_s,
      cuc_sec_i                      => std_logic_vector(cuc_sec_u),
      cuc_sec_rd_o                   => cuc_sec_rd_s,
      cuc_subsec_i                   => cuc_subsec_eff_s,
      cuc_load_sec_o                 => cuc_load_sec_s,
      cuc_load_subsec_o              => cuc_load_subsec_s,
      cuc_pps_snap_sec_i             => cuc_pps_snap_sec_r,
      cuc_pps_snap_subsec_i          => cuc_pps_snap_sub_r,
      sem_status_sem_hook_en_i       => C_CAPS_SEM,
      sem_status_sem_uncorr_latched_i => sem_uncorr_latch_r,
      sem_status_sem_raw_status_i    => sem_raw_eff_s,
      sem_status_sem_uncorr_cnt_i    => std_logic_vector(sem_uncorr_cnt_u)
    );

  -- 2-FF synchronized 1-PPS & SpaceWire Time-Code capture + Hardware 64-bit CCSDS CUC (PFC 40) Time
  p_pps_capture : process(clk_i)
    variable v_pps_rise    : boolean;
    variable v_spw_tc_rise : boolean;
    variable v_cuc_sum     : unsigned(32 downto 0);
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        pps_sync1_r        <= '0';
        pps_sync2_r        <= '0';
        pps_prev_r         <= '0';
        spw_tc_sync1_r     <= '0';
        spw_tc_sync2_r     <= '0';
        spw_tc_prev_r      <= '0';
        sys_tick_u         <= (others => '0');
        pps_timestamp_r    <= (others => '0');
        pps_count_u        <= (others => '0');
        cuc_sec_u          <= (others => '0');
        cuc_subsec_u       <= (others => '0');
        cuc_subsec_snap_r  <= (others => '0');
        cuc_snap_valid_r   <= '0';
        cuc_pps_snap_sec_r <= (others => '0');
        cuc_pps_snap_sub_r <= (others => '0');
      else
        pps_sync1_r    <= pps_i;
        pps_sync2_r    <= pps_sync1_r;
        pps_prev_r     <= pps_sync2_r;
        spw_tc_sync1_r <= spw_tc_tick_i;
        spw_tc_sync2_r <= spw_tc_sync1_r;
        spw_tc_prev_r  <= spw_tc_sync2_r;

        v_pps_rise    := (pps_sync2_r = '1' and pps_prev_r = '0');
        v_spw_tc_rise := (spw_tc_sync2_r = '1' and spw_tc_prev_r = '0');

        sys_tick_u <= sys_tick_u + 1;
        if v_pps_rise then
          pps_timestamp_r <= std_logic_vector(sys_tick_u);
          pps_count_u     <= pps_count_u + 1;
        end if;

        -- Coherent 64-bit CUC read latch (reading cuc_sec captures cuc_subsec atomically)
        if cuc_sec_rd_s = '1' then
          cuc_subsec_snap_r <= std_logic_vector(cuc_subsec_u);
          cuc_snap_valid_r  <= '1';
        end if;

        -- CUC time update: software atomic load > PPS/SpW-TC discipline > free-run increment
        if cuc_ctrl_load_s = '1' then
          cuc_sec_u        <= unsigned(cuc_load_sec_s);
          cuc_subsec_u     <= unsigned(cuc_load_subsec_s);
          cuc_snap_valid_r <= '0';
        elsif (v_pps_rise and cuc_ctrl_sync_pps_s = '1') or
              (v_spw_tc_rise and cuc_ctrl_sync_spw_s = '1') then
          cuc_pps_snap_sec_r <= std_logic_vector(cuc_sec_u);
          cuc_pps_snap_sub_r <= std_logic_vector(cuc_subsec_u);
          -- Discipline fractional phase cleanly to 0 on external 1-PPS / SpW time-code edge
          if cuc_subsec_u(31) = '1' then
            cuc_sec_u <= cuc_sec_u + 1;
          end if;
          cuc_subsec_u <= (others => '0');
        elsif cuc_ctrl_en_s = '1' then
          v_cuc_sum    := ('0' & cuc_subsec_u) + ('0' & C_CUC_SUBSEC_INC);
          cuc_subsec_u <= v_cuc_sum(31 downto 0);
          if v_cuc_sum(32) = '1' then
            cuc_sec_u <= cuc_sec_u + 1;
          end if;
        end if;
      end if;
    end if;
  end process p_pps_capture;

  -- Latch most recent CPU reset cause: '0' on cold rst_n_i or RMAP cpu_hold_reset,
  -- '1' on autonomous DCLS/WDT warm-reset recovery (preserved across clear_counters).
  p_boot_cause : process(clk_i)
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        boot_cause_r <= '0';
      elsif boot_hold_override_r = '1' or ctrl_cpu_hold_reset = '1' then
        boot_cause_r <= '0';
      elsif dcls_rollback = '1' or wdt_warm_rst_s = '1' then
        boot_cause_r <= '1';
      end if;
    end if;
  end process p_boot_cause;

  boot_cause_we_s <= '1' when (boot_hold_override_r = '1' or ctrl_cpu_hold_reset = '1' or
                               dcls_rollback = '1' or wdt_warm_rst_s = '1') else '0';
  boot_cause_next_s <= "0" when (boot_hold_override_r = '1' or ctrl_cpu_hold_reset = '1') else "1";

  rec_inc_pulse_s <= '1' when ((dcls_rollback = '1' and dcls_rb_prev_r = '0') or
                               (wdt_warm_rst_s = '1' and wdt_warm_rst_prev_r = '0')) else '0';
  rec_we_s        <= ctrl_clear_cnts or rec_inc_pulse_s;
  rec_next_val_s  <= (others => '0') when ctrl_clear_cnts = '1' else
                     std_logic_vector(unsigned(tmr_recovery_cnt_s) + 1)
                       when tmr_recovery_cnt_s /= x"FFFFFFFF" else
                     x"FFFFFFFF";

  sup_wr_b_done_s <= '1' when (sup_axil_o.bvalid = '1' and sup_axil_i.bready = '1') else '0';
  scrub_ctrl_we_s <= '1' when (sup_wr_b_done_s = '1' and sup_wr_addr_r = "000000") else '0';
  chkpt0_we_s     <= '1' when (sup_wr_b_done_s = '1' and sup_wr_addr_r = "000111") else '0';
  chkpt1_we_s     <= '1' when (sup_wr_b_done_s = '1' and sup_wr_addr_r = "001000") else '0';

  fault_latch_we_s   <= ctrl_clear_cnts or dcls_mismatch_pulse or imem_ue_pulse or dmem_ue_pulse;
  fault_latch_next_s <= "00" when ctrl_clear_cnts = '1' else
                        (eff_ue_latch_s or imem_ue_pulse or dmem_ue_pulse) &
                        (eff_dcls_latch_s or dcls_mismatch_pulse);

  -- ---------------------------------------------------------------------------
  -- 3b. Baseline FT Hardening (G_ENABLE_FT=true):
  --     * AXI4-Lite Odd Byte-Parity & Bus-Timeout Integrity Guard (AHBSTAT-style)
  --     * Vendor-Configurable TMR Critical Supervisor CSRs (G_ENABLE_TMR_CSRS)
  --     * Dual-Clock Independent Windowed Watchdog + Clock Loss/Drift Monitor
  --     * Sliding-Window Hardware FDIR Escalation Ladder (rvft_fdir_escalator)
  -- ---------------------------------------------------------------------------
  gen_ft_baseline : if G_ENABLE_FT generate
    signal scrub_ctrl_in_s   : std_logic_vector(2 downto 0);
    signal dcls_rb_rise_p_s  : std_logic;
    signal wdt_rst_rise_p_s  : std_logic;
    signal ecc_ue_any_p_s    : std_logic;
  begin
    u_axil_guard : component axil_integrity_guard
      generic map (
        G_TIMEOUT_CYCLES => G_BUS_TIMEOUT_CYCLES
      )
      port map (
        clk_i              => clk_i,
        rst_n_i            => rst_n_i,
        clear_err_i        => ctrl_clear_cnts,
        parity_inj_i       => bus_parity_inj_i,
        s_axil_i           => sys_axil_i,
        s_axil_o           => sys_axil_o,
        m_axil_o           => guarded_axil_i,
        m_axil_i           => guarded_axil_o,
        parity_err_pulse_o => bus_parity_err_p,
        timeout_pulse_o    => bus_timeout_p,
        fail_addr_o        => bus_fail_addr_s,
        fail_info_o        => bus_fail_info_s,
        fsm_seu_err_o      => bus_guard_seu_err
      );

    scrub_ctrl_in_s <= ctrl_auto_rollback & ctrl_scrub_en & ctrl_dcls_en;

    -- Optional RTL TMR CSR voters (disable for Microchip RTG4 hardware STMR / Synplify-TMR)
    gen_tmr_csrs : if G_ENABLE_TMR_CSRS generate
      signal tmr_d0, tmr_d1, tmr_d2, tmr_d3, tmr_d4, tmr_d5 : std_logic;
    begin
      u_tmr_boot_cause : component rvft_tmr_reg
        generic map (G_WIDTH => 1)
        port map (
          clk_i            => clk_i,
          rst_n_i          => rst_n_i,
          reset_val_i      => "0",
          we_i             => boot_cause_we_s,
          d_i              => boot_cause_next_s,
          seu_inj_en_i     => tmr_seu_inj_i,
          seu_inj_mask_i   => "1",
          q_o              => tmr_boot_cause_s,
          disagree_pulse_o => tmr_d0
        );

      u_tmr_recovery_cnt : component rvft_tmr_reg
        generic map (G_WIDTH => 32)
        port map (
          clk_i            => clk_i,
          rst_n_i          => rst_n_i,
          reset_val_i      => (others => '0'),
          we_i             => rec_we_s,
          d_i              => rec_next_val_s,
          seu_inj_en_i     => tmr_seu_inj_i,
          seu_inj_mask_i   => x"00000001",
          q_o              => tmr_recovery_cnt_s,
          disagree_pulse_o => tmr_d1
        );

      u_tmr_chkpt0 : component rvft_tmr_reg
        generic map (G_WIDTH => 32)
        port map (
          clk_i            => clk_i,
          rst_n_i          => rst_n_i,
          reset_val_i      => (others => '0'),
          we_i             => chkpt0_we_s,
          d_i              => mission_chkpt_0_s,
          seu_inj_en_i     => tmr_seu_inj_i,
          seu_inj_mask_i   => x"00000001",
          q_o              => tmr_chkpt0_s,
          disagree_pulse_o => tmr_d2
        );

      u_tmr_chkpt1 : component rvft_tmr_reg
        generic map (G_WIDTH => 32)
        port map (
          clk_i            => clk_i,
          rst_n_i          => rst_n_i,
          reset_val_i      => (others => '0'),
          we_i             => chkpt1_we_s,
          d_i              => mission_chkpt_1_s,
          seu_inj_en_i     => tmr_seu_inj_i,
          seu_inj_mask_i   => x"00000001",
          q_o              => tmr_chkpt1_s,
          disagree_pulse_o => tmr_d3
        );

      u_tmr_scrub_ctrl : component rvft_tmr_reg
        generic map (G_WIDTH => 3)
        port map (
          clk_i            => clk_i,
          rst_n_i          => rst_n_i,
          reset_val_i      => "111",
          we_i             => scrub_ctrl_we_s,
          d_i              => scrub_ctrl_in_s,
          seu_inj_en_i     => tmr_seu_inj_i,
          seu_inj_mask_i   => "001",
          q_o              => tmr_scrub_ctrl_s,
          disagree_pulse_o => tmr_d4
        );

      u_tmr_fault_latch : component rvft_tmr_reg
        generic map (G_WIDTH => 2)
        port map (
          clk_i            => clk_i,
          rst_n_i          => rst_n_i,
          reset_val_i      => "00",
          we_i             => fault_latch_we_s,
          d_i              => fault_latch_next_s,
          seu_inj_en_i     => tmr_seu_inj_i,
          seu_inj_mask_i   => "01",
          q_o              => tmr_fault_latch_s,
          disagree_pulse_o => tmr_d5
        );

      tmr_disagree_s <= tmr_d0 or tmr_d1 or tmr_d2 or tmr_d3 or tmr_d4 or tmr_d5 or fdir_tmr_dis_s;
    end generate gen_tmr_csrs;

    gen_plain_csrs : if not G_ENABLE_TMR_CSRS generate
      signal plain_rec_cnt_r : std_logic_vector(31 downto 0) := (others => '0');
    begin
      p_plain_rec_cnt : process(clk_i)
      begin
        if rising_edge(clk_i) then
          if rst_n_i = '0' then
            plain_rec_cnt_r <= (others => '0');
          elsif rec_we_s = '1' then
            plain_rec_cnt_r <= rec_next_val_s;
          end if;
        end if;
      end process p_plain_rec_cnt;

      tmr_boot_cause_s   <= (0 => boot_cause_r);
      tmr_recovery_cnt_s <= plain_rec_cnt_r;
      tmr_chkpt0_s       <= mission_chkpt_0_s;
      tmr_chkpt1_s       <= mission_chkpt_1_s;
      tmr_scrub_ctrl_s   <= scrub_ctrl_in_s;
      tmr_fault_latch_s  <= ecc_ue_latched & dcls_mismatch_latched;
      tmr_disagree_s     <= '0';
    end generate gen_plain_csrs;

    eff_boot_cause_s <= tmr_boot_cause_s(0);
    eff_dcls_en_s    <= tmr_scrub_ctrl_s(0);
    eff_scrub_en_s   <= tmr_scrub_ctrl_s(1);
    eff_auto_rb_s    <= tmr_scrub_ctrl_s(2);
    eff_dcls_latch_s <= tmr_fault_latch_s(0);
    eff_ue_latch_s   <= tmr_fault_latch_s(1);

    u_window_wdt : component rvft_window_wdt
      generic map (
        G_USE_EXT_WDT_CLK  => G_USE_EXT_WDT_CLK,
        G_RST_PULSE_CYCLES => G_ROLLBACK_CYCLES,
        G_CLK_RATIO_EXP    => G_WDT_CLK_RATIO_EXP
      )
      port map (
        clk_i              => clk_i,
        rst_n_i            => rst_n_i,
        clk_wdt_i          => clk_wdt_i,
        en_i               => wdt_ctrl_en_s,
        warm_rst_en_i      => wdt_ctrl_wrst_en_s,
        win_min_i          => wdt_ctrl_win_min_s,
        win_max_i          => wdt_ctrl_win_max_s,
        kick_pulse_i       => wdt_ctrl_kick_s,
        clear_faults_i     => ctrl_clear_cnts,
        active_o           => wdt_st_active_s,
        early_fault_o      => wdt_st_early_s,
        late_fault_o       => wdt_st_late_s,
        warm_rst_latched_o => wdt_st_wrst_s,
        cnt_snap_o         => wdt_st_cnt_s,
        wdt_warm_rst_o     => wdt_warm_rst_s,
        wdt_alert_o        => wdt_alert_o,
        clk_fail_alert_o   => clk_mon_alert_s,
        sys_clk_stall_o    => clk_mon_sys_stl_s,
        wdt_clk_stall_o    => clk_mon_wdt_stl_s,
        freq_drift_fault_o => clk_mon_drift_s,
        ratio_meas_o       => clk_mon_ratio_m_s,
        ratio_exp_o        => clk_mon_ratio_e_s
      );

    dcls_rb_rise_p_s <= '1' when (dcls_rollback = '1' and dcls_rb_prev_r = '0') else '0';
    wdt_rst_rise_p_s <= '1' when (wdt_warm_rst_s = '1' and wdt_warm_rst_prev_r = '0') else '0';
    ecc_ue_any_p_s   <= imem_ue_pulse or dmem_ue_pulse;

    u_fdir_escalator : component rvft_fdir_escalator
      generic map (
        G_ENABLE_TMR_CSRS => G_ENABLE_TMR_CSRS
      )
      port map (
        clk_i             => clk_i,
        rst_n_i           => rst_n_i,
        en_i              => fdir_ctrl_en_s,
        clr_safe_mode_i   => fdir_clr_safe_s,
        clear_counters_i  => ctrl_clear_cnts,
        threshold_n_i     => fdir_thresh_n_s,
        window_div16_i    => fdir_win_div16_s,
        dcls_rollback_p_i => dcls_rb_rise_p_s,
        wdt_rst_p_i       => wdt_rst_rise_p_s,
        ecc_ue_p_i        => ecc_ue_any_p_s,
        bus_par_err_p_i   => bus_parity_err_p,
        tmr_seu_inj_i     => tmr_seu_inj_i,
        safe_mode_o       => fdir_safe_mode_s,
        cause_dcls_o      => fdir_cause_dcls_s,
        cause_wdt_o       => fdir_cause_wdt_s,
        cause_ecc_ue_o    => fdir_cause_ecc_s,
        cause_bus_par_o   => fdir_cause_bus_s,
        win_fault_cnt_o   => fdir_win_cnt_s,
        escalation_cnt_o  => fdir_esc_cnt_s,
        tmr_disagree_o    => fdir_tmr_dis_s
      );
  end generate gen_ft_baseline;

  gen_no_ft_baseline : if not G_ENABLE_FT generate
    guarded_axil_i     <= sys_axil_i;
    sys_axil_o         <= guarded_axil_o;
    bus_parity_err_p   <= '0';
    bus_timeout_p      <= '0';
    bus_fail_addr_s    <= (others => '0');
    bus_fail_info_s    <= (others => '0');
    bus_guard_seu_err  <= '0';

    tmr_boot_cause_s   <= (0 => boot_cause_r);
    tmr_recovery_cnt_s <= (others => '0');
    tmr_chkpt0_s       <= mission_chkpt_0_s;
    tmr_chkpt1_s       <= mission_chkpt_1_s;
    tmr_scrub_ctrl_s   <= ctrl_auto_rollback & ctrl_scrub_en & ctrl_dcls_en;
    tmr_fault_latch_s  <= ecc_ue_latched & dcls_mismatch_latched;
    tmr_disagree_s     <= '0';

    eff_boot_cause_s   <= boot_cause_r;
    eff_dcls_en_s      <= ctrl_dcls_en;
    eff_scrub_en_s     <= ctrl_scrub_en;
    eff_auto_rb_s      <= ctrl_auto_rollback;
    eff_dcls_latch_s   <= dcls_mismatch_latched;
    eff_ue_latch_s     <= ecc_ue_latched;

    wdt_st_active_s    <= '0';
    wdt_st_early_s     <= '0';
    wdt_st_late_s      <= '0';
    wdt_st_wrst_s      <= '0';
    wdt_st_cnt_s       <= (others => '0');
    wdt_warm_rst_s     <= '0';
    wdt_alert_o        <= '0';
    clk_mon_alert_s    <= '0';
    clk_mon_sys_stl_s  <= '0';
    clk_mon_wdt_stl_s  <= '0';
    clk_mon_drift_s    <= '0';
    clk_mon_ratio_m_s  <= (others => '0');
    clk_mon_ratio_e_s  <= (others => '0');
    fdir_safe_mode_s   <= '0';
    fdir_cause_dcls_s  <= '0';
    fdir_cause_wdt_s   <= '0';
    fdir_cause_ecc_s   <= '0';
    fdir_cause_bus_s   <= '0';
    fdir_win_cnt_s     <= (others => '0');
    fdir_esc_cnt_s     <= (others => '0');
    fdir_tmr_dis_s     <= '0';
  end generate gen_no_ft_baseline;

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
        sup_wr_ctrl_r   <= '0';
        sup_rd_ctrl_r   <= '0';
        sup_wr_addr_r   <= (others => '0');
        sup_rd_addr_r   <= (others => '0');
        sup_rd_active_r <= '0';
      else
        -- Track writes to supervisor registers (0x00 CTRL releases boot-hold; 0x00/0x1C/0x20 feed TMR)
        if sup_axil_i.awvalid = '1' and sup_axil_o.awready = '1' then
          sup_wr_addr_r <= sup_axil_i.awaddr(7 downto 2);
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

        -- Track reads of CTRL (0x00) and TMR checkpoints (0x1C, 0x20)
        if sup_axil_i.arvalid = '1' and sup_axil_o.arready = '1' then
          sup_rd_addr_r   <= sup_axil_i.araddr(7 downto 2);
          sup_rd_active_r <= '1';
          if sup_axil_i.araddr(7 downto 2) = "000000" then
            sup_rd_ctrl_r <= '1';
          else
            sup_rd_ctrl_r <= '0';
          end if;
        elsif sup_axil_o.rvalid = '1' and sup_axil_i.rready = '1' then
          sup_rd_ctrl_r   <= '0';
          sup_rd_active_r <= '0';
        end if;
      end if;
    end if;
  end process p_boot_hold_override;

  p_sup_rdata_override : process(sup_axil_o, sup_rd_ctrl_r, sup_rd_active_r, sup_rd_addr_r,
                                 boot_hold_override_r, tmr_scrub_ctrl_s, tmr_chkpt0_s, tmr_chkpt1_s)
  begin
    sup_axil_o_eff <= sup_axil_o;
    if sup_rd_ctrl_r = '1' then
      if G_ENABLE_FT and G_ENABLE_TMR_CSRS then
        sup_axil_o_eff.rdata(2 downto 0) <= tmr_scrub_ctrl_s;
      end if;
      sup_axil_o_eff.rdata(3) <= sup_axil_o.rdata(3) or boot_hold_override_r;
    elsif G_ENABLE_FT and G_ENABLE_TMR_CSRS and sup_rd_active_r = '1' and sup_rd_addr_r = "000111" then
      sup_axil_o_eff.rdata <= tmr_chkpt0_s;
    elsif G_ENABLE_FT and G_ENABLE_TMR_CSRS and sup_rd_active_r = '1' and sup_rd_addr_r = "001000" then
      sup_axil_o_eff.rdata <= tmr_chkpt1_s;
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
        scrub_en_i           => eff_scrub_en_s,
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
        scrub_en_i           => eff_scrub_en_s,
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
        imem_ce_cnt_u         <= (others => '0');
        imem_ue_cnt_u         <= (others => '0');
        dmem_ce_cnt_u         <= (others => '0');
        dmem_ue_cnt_u         <= (others => '0');
        bus_par_cnt_u         <= (others => '0');
        bus_to_cnt_u          <= (others => '0');
        dma_err_cnt_u         <= (others => '0');
        crypto_flt_cnt_u      <= (others => '0');
        can_fifo_par_cnt_u    <= (others => '0');
        sem_uncorr_s1_r       <= '0';
        sem_uncorr_s2_r       <= '0';
        sem_uncorr_prev_r     <= '0';
        sem_uncorr_latch_r    <= '0';
        sem_uncorr_cnt_u      <= (others => '0');
        fault_pc_reg          <= (others => '0');
        dcls_rb_prev_r        <= '0';
        wdt_warm_rst_prev_r   <= '0';
      elsif ctrl_clear_cnts = '1' then
        dcls_mismatch_latched <= '0';
        ecc_ue_latched        <= '0';
        dcls_err_cnt_u        <= (others => '0');
        ecc_ce_cnt_u          <= (others => '0');
        ecc_ue_cnt_u          <= (others => '0');
        imem_ce_cnt_u         <= (others => '0');
        imem_ue_cnt_u         <= (others => '0');
        dmem_ce_cnt_u         <= (others => '0');
        dmem_ue_cnt_u         <= (others => '0');
        bus_par_cnt_u         <= (others => '0');
        bus_to_cnt_u          <= (others => '0');
        dma_err_cnt_u         <= (others => '0');
        crypto_flt_cnt_u      <= (others => '0');
        can_fifo_par_cnt_u    <= (others => '0');
        sem_uncorr_latch_r    <= '0';
        sem_uncorr_cnt_u      <= (others => '0');
        fault_pc_reg          <= (others => '0');
        dcls_rb_prev_r        <= dcls_rollback;
        wdt_warm_rst_prev_r   <= wdt_warm_rst_s;
      else
        dcls_rb_prev_r      <= dcls_rollback;
        wdt_warm_rst_prev_r <= wdt_warm_rst_s;
        sem_uncorr_s1_r     <= sem_uncorr_i;
        sem_uncorr_s2_r     <= sem_uncorr_s1_r;
        sem_uncorr_prev_r   <= sem_uncorr_s2_r;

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
          if imem_ce_cnt_u /= C_MAX_U32 then
            imem_ce_cnt_u <= imem_ce_cnt_u + 1;
          end if;
        end if;
        if dmem_ce_pulse = '1' then
          v_ce_inc := v_ce_inc + 1;
          if dmem_ce_cnt_u /= C_MAX_U32 then
            dmem_ce_cnt_u <= dmem_ce_cnt_u + 1;
          end if;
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
          if imem_ue_cnt_u /= C_MAX_U32 then
            imem_ue_cnt_u <= imem_ue_cnt_u + 1;
          end if;
        end if;
        if dmem_ue_pulse = '1' then
          v_ue_inc := v_ue_inc + 1;
          if dmem_ue_cnt_u /= C_MAX_U32 then
            dmem_ue_cnt_u <= dmem_ue_cnt_u + 1;
          end if;
        end if;
        if v_ue_inc /= "00" then
          ecc_ue_latched <= '1';
          if ecc_ue_cnt_u <= (C_MAX_U32 - resize(v_ue_inc, 32)) then
            ecc_ue_cnt_u <= ecc_ue_cnt_u + resize(v_ue_inc, 32);
          else
            ecc_ue_cnt_u <= C_MAX_U32;
          end if;
        end if;

        if bus_parity_err_p = '1' and bus_par_cnt_u /= C_MAX_U32 then
          bus_par_cnt_u <= bus_par_cnt_u + 1;
        end if;
        if bus_timeout_p = '1' and bus_to_cnt_u /= C_MAX_U32 then
          bus_to_cnt_u <= bus_to_cnt_u + 1;
        end if;
        if dma_err_pulse_s = '1' and dma_err_cnt_u /= C_MAX_U32 then
          dma_err_cnt_u <= dma_err_cnt_u + 1;
        end if;
        if crypto_flt_pulse_s = '1' and crypto_flt_cnt_u /= C_MAX_U32 then
          crypto_flt_cnt_u <= crypto_flt_cnt_u + 1;
        end if;
        if can_fifo_par_p_s = '1' and can_fifo_par_cnt_u /= C_MAX_U32 then
          can_fifo_par_cnt_u <= can_fifo_par_cnt_u + 1;
        end if;
        if G_ENABLE_FT and G_ENABLE_SEM_HOOK and sem_uncorr_s2_r = '1' and sem_uncorr_prev_r = '0' then
          sem_uncorr_latch_r <= '1';
          if sem_uncorr_cnt_u /= x"FFFF" then
            sem_uncorr_cnt_u <= sem_uncorr_cnt_u + 1;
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
    variable v_m0_wr, v_m0_rd, v_m0_any : boolean;
    variable v_m1_wr, v_m1_rd, v_m1_any : boolean;
    variable v_m2_wr, v_m2_rd, v_m2_any : boolean;
    variable v_grant                    : natural range 0 to 3;
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        arb_state     <= ARB_IDLE;
        arb_rr_ptr_r  <= (others => '0');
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
            v_m2_wr  := G_ENABLE_SG_DMA and (dma_m_axil_o.awvalid = '1');
            v_m2_rd  := G_ENABLE_SG_DMA and (dma_m_axil_o.arvalid = '1');
            v_m0_any := v_m0_wr or v_m0_rd;
            v_m1_any := v_m1_wr or v_m1_rd;
            v_m2_any := v_m2_wr or v_m2_rd;

            -- Fair 3-master round-robin priority selection (0=RMAP, 1=CPU, 2=SG-DMA, 3=none)
            v_grant := 3;
            case arb_rr_ptr_r is
              when "00" =>
                if v_m0_any then v_grant := 0;
                elsif v_m1_any then v_grant := 1;
                elsif v_m2_any then v_grant := 2;
                end if;
              when "01" =>
                if v_m1_any then v_grant := 1;
                elsif v_m2_any then v_grant := 2;
                elsif v_m0_any then v_grant := 0;
                end if;
              when others =>
                if v_m2_any then v_grant := 2;
                elsif v_m0_any then v_grant := 0;
                elsif v_m1_any then v_grant := 1;
                end if;
            end case;

            if v_grant = 0 then
              arb_rr_ptr_r <= "01";
              if v_m0_wr then
                arb_tgt_r <= decode_target(rmap_m_axil_o.awaddr);
                arb_state <= ARB_M0_WR;
              else
                arb_tgt_r <= decode_target(rmap_m_axil_o.araddr);
                arb_state <= ARB_M0_RD;
              end if;
            elsif v_grant = 1 then
              arb_rr_ptr_r <= "10";
              if v_m1_wr then
                arb_tgt_r <= decode_target(cpu_m_axil_o.awaddr);
                arb_state <= ARB_M1_WR;
              else
                arb_tgt_r <= decode_target(cpu_m_axil_o.araddr);
                arb_state <= ARB_M1_RD;
              end if;
            elsif v_grant = 2 then
              arb_rr_ptr_r <= "00";
              if v_m2_wr then
                arb_tgt_r <= decode_target(dma_m_axil_o.awaddr);
                arb_state <= ARB_M2_WR;
              else
                arb_tgt_r <= decode_target(dma_m_axil_o.araddr);
                arb_state <= ARB_M2_RD;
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

          when ARB_M2_WR =>
            if sys_axil_o.bvalid = '1' and dma_m_axil_o.bready = '1' then
              arb_state <= ARB_IDLE;
            end if;

          when ARB_M2_RD =>
            if sys_axil_o.rvalid = '1' and dma_m_axil_o.rready = '1' then
              arb_state <= ARB_IDLE;
            end if;

          when others =>
            arb_state     <= ARB_IDLE;
            arb_seu_err_r <= '1';
        end case;
      end if;
    end if;
  end process p_arbiter_fsm;

  -- Master mux (drives sys_axil_i into axil_integrity_guard, reads sys_axil_o)
  p_master_mux_comb : process(arb_state, rmap_m_axil_o, cpu_m_axil_o, dma_m_axil_o, sys_axil_o)
    variable v_bus_req : t_axi4lite_subordinate_in;
  begin
    v_bus_req     := c_axi4lite_subordinate_in_zero;
    rmap_m_axil_i <= c_axi4lite_subordinate_out_zero;
    cpu_m_axil_i  <= c_axi4lite_subordinate_out_zero;
    dma_m_axil_i  <= c_axi4lite_subordinate_out_zero;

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

      when ARB_M2_WR =>
        v_bus_req.awvalid := dma_m_axil_o.awvalid;
        v_bus_req.awaddr  := dma_m_axil_o.awaddr;
        v_bus_req.awprot  := dma_m_axil_o.awprot;
        v_bus_req.wvalid  := dma_m_axil_o.wvalid;
        v_bus_req.wdata   := dma_m_axil_o.wdata;
        v_bus_req.wstrb   := dma_m_axil_o.wstrb;
        v_bus_req.bready  := dma_m_axil_o.bready;
        dma_m_axil_i.awready <= sys_axil_o.awready;
        dma_m_axil_i.wready  <= sys_axil_o.wready;
        dma_m_axil_i.bvalid  <= sys_axil_o.bvalid;
        dma_m_axil_i.bresp   <= sys_axil_o.bresp;

      when ARB_M2_RD =>
        v_bus_req.arvalid := dma_m_axil_o.arvalid;
        v_bus_req.araddr  := dma_m_axil_o.araddr;
        v_bus_req.arprot  := dma_m_axil_o.arprot;
        v_bus_req.rready  := dma_m_axil_o.rready;
        dma_m_axil_i.arready <= sys_axil_o.arready;
        dma_m_axil_i.rvalid  <= sys_axil_o.rvalid;
        dma_m_axil_i.rdata   <= sys_axil_o.rdata;
        dma_m_axil_i.rresp   <= sys_axil_o.rresp;

      when others =>
        null;
    end case;

    sys_axil_i <= v_bus_req;
  end process p_master_mux_comb;

  -- Subordinate demux (driven by guarded_axil_i from axil_integrity_guard)
  p_sub_demux_comb : process(arb_state, arb_tgt_r, guarded_axil_i,
                             imem_axil_o, dmem_axil_o, sup_axil_o_eff, spfi_axil_o,
                             can_axil_o, dma_csr_axil_o, crypto_axil_o, eth_axil_o, cptp_axil_o, ext_axil_i)
    variable v_bus_rsp : t_axi4lite_subordinate_out;
  begin
    imem_axil_i    <= c_axi4lite_subordinate_in_zero;
    dmem_axil_i    <= c_axi4lite_subordinate_in_zero;
    sup_axil_i     <= c_axi4lite_subordinate_in_zero;
    spfi_axil_i    <= c_axi4lite_subordinate_in_zero;
    can_axil_i     <= c_axi4lite_subordinate_in_zero;
    dma_csr_axil_i <= c_axi4lite_subordinate_in_zero;
    crypto_axil_i  <= c_axi4lite_subordinate_in_zero;
    eth_axil_i     <= c_axi4lite_subordinate_in_zero;
    cptp_axil_i    <= c_axi4lite_subordinate_in_zero;
    ext_axil_o     <= c_axi4lite_subordinate_in_zero;
    v_bus_rsp      := c_axi4lite_subordinate_out_zero;

    if arb_state /= ARB_IDLE then
      case arb_tgt_r is
        when TGT_IMEM =>
          imem_axil_i    <= guarded_axil_i;
          v_bus_rsp      := imem_axil_o;
        when TGT_DMEM =>
          dmem_axil_i    <= guarded_axil_i;
          v_bus_rsp      := dmem_axil_o;
        when TGT_SUP =>
          sup_axil_i     <= guarded_axil_i;
          v_bus_rsp      := sup_axil_o_eff;
        when TGT_SPFI =>
          spfi_axil_i    <= guarded_axil_i;
          v_bus_rsp      := spfi_axil_o;
        when TGT_CAN =>
          can_axil_i     <= guarded_axil_i;
          v_bus_rsp      := can_axil_o;
        when TGT_DMA =>
          dma_csr_axil_i <= guarded_axil_i;
          v_bus_rsp      := dma_csr_axil_o;
        when TGT_CRYPTO =>
          crypto_axil_i  <= guarded_axil_i;
          v_bus_rsp      := crypto_axil_o;
        when TGT_ETH =>
          eth_axil_i     <= guarded_axil_i;
          v_bus_rsp      := eth_axil_o;
        when TGT_CPTP =>
          cptp_axil_i    <= guarded_axil_i;
          v_bus_rsp      := cptp_axil_o;
        when others =>
          ext_axil_o     <= guarded_axil_i;
          v_bus_rsp      := ext_axil_i;
      end case;
    end if;

    guarded_axil_o <= v_bus_rsp;
  end process p_sub_demux_comb;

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
  -- 9b. Optional ECSS-E-ST-50-11C Single/Dual-Lane 2-VC SpaceFibre Subsystem
  --     MMIO mapped @ 0xF001_0000 (Link 0) & 0xF001_0100 (Link 1)
  -- ---------------------------------------------------------------------------
  gen_spacefibre : if G_ENABLE_SPACEFIBRE generate
    signal l0_lane_start, l0_auto_start, l0_lane_reset, l0_standby_req : std_logic;
    signal l0_lb_mode     : std_logic_vector(1 downto 0);
    signal l0_active      : std_logic;
    signal l0_state       : std_logic_vector(3 downto 0);
    signal l0_word_sync   : std_logic;
    signal l0_vc0_cred, l0_vc1_cred, l0_ber_cnt : std_logic_vector(7 downto 0);
    signal l0_crc_err_p, l0_8b10b_err_p, l0_nack_tx_p, l0_retry_tx_p : std_logic;
    signal l0_tx0_d, l0_tx1_d, l0_rx0_d, l0_rx1_d : std_logic_vector(31 downto 0);
    signal l0_tx0_k, l0_tx1_k, l0_rx0_k, l0_rx1_k : std_logic_vector(3 downto 0);
    signal l0_tx0_v, l0_tx0_r, l0_tx0_l, l0_tx0_u : std_logic;
    signal l0_tx1_v, l0_tx1_r, l0_tx1_l, l0_tx1_u : std_logic;
    signal l0_rx0_v, l0_rx0_r, l0_rx0_l, l0_rx0_u : std_logic;
    signal l0_rx1_v, l0_rx1_r, l0_rx1_l, l0_rx1_u : std_logic;
    signal l0_tx_10b, l0_rx_10b_mux : std_logic_vector(9 downto 0);
    signal l0_tx_val, l0_rx_val_mux : std_logic;
    signal l0_near_lb     : std_logic;
    signal l0_seu_err     : std_logic;

    signal l1_lane_start, l1_auto_start, l1_lane_reset, l1_standby_req : std_logic;
    signal l1_lb_mode     : std_logic_vector(1 downto 0);
    signal l1_active      : std_logic := '0';
    signal l1_state       : std_logic_vector(3 downto 0) := (others => '0');
    signal l1_word_sync   : std_logic := '0';
    signal l1_vc0_cred, l1_vc1_cred, l1_ber_cnt : std_logic_vector(7 downto 0) := (others => '0');
    signal l1_crc_err_p, l1_8b10b_err_p, l1_nack_tx_p, l1_retry_tx_p : std_logic := '0';
    signal l1_tx0_d, l1_tx1_d, l1_rx0_d, l1_rx1_d : std_logic_vector(31 downto 0) := (others => '0');
    signal l1_tx0_k, l1_tx1_k, l1_rx0_k, l1_rx1_k : std_logic_vector(3 downto 0) := (others => '0');
    signal l1_tx0_v, l1_tx0_r, l1_tx0_l, l1_tx0_u : std_logic := '0';
    signal l1_tx1_v, l1_tx1_r, l1_tx1_l, l1_tx1_u : std_logic := '0';
    signal l1_rx0_v, l1_rx0_r, l1_rx0_l, l1_rx0_u : std_logic := '0';
    signal l1_rx1_v, l1_rx1_r, l1_rx1_l, l1_rx1_u : std_logic := '0';
    signal l1_tx_10b, l1_rx_10b_mux : std_logic_vector(9 downto 0) := (others => '0');
    signal l1_tx_val, l1_rx_val_mux : std_logic := '0';
    signal l1_near_lb     : std_logic := '0';
    signal l1_seu_err     : std_logic := '0';
  begin
    u_spfi_bridge : component spfi_axil_bridge
      generic map (
        G_NUM_LINKS => G_NUM_SPACEFIBRE_LINKS
      )
      port map (
        clk_i              => clk_i,
        rst_n_i            => rst_n_i,
        s_axil_i           => spfi_axil_i,
        s_axil_o           => spfi_axil_o,
        l0_lane_start_o    => l0_lane_start,
        l0_auto_start_o    => l0_auto_start,
        l0_lane_reset_o    => l0_lane_reset,
        l0_standby_req_o   => l0_standby_req,
        l0_lb_mode_o       => l0_lb_mode,
        l0_lane_active_i   => l0_active,
        l0_lane_state_i    => l0_state,
        l0_rx_word_sync_i  => l0_word_sync,
        l0_vc0_credits_i   => l0_vc0_cred,
        l0_vc1_credits_i   => l0_vc1_cred,
        l0_ber_cnt_i       => l0_ber_cnt,
        l0_crc_err_p_i     => l0_crc_err_p,
        l0_8b10b_err_p_i   => l0_8b10b_err_p,
        l0_nack_tx_p_i     => l0_nack_tx_p,
        l0_retry_tx_p_i    => l0_retry_tx_p,
        l0_tx_vc0_tdata_o  => l0_tx0_d,
        l0_tx_vc0_tkeep_o  => l0_tx0_k,
        l0_tx_vc0_tvalid_o => l0_tx0_v,
        l0_tx_vc0_tready_i => l0_tx0_r,
        l0_tx_vc0_tlast_o  => l0_tx0_l,
        l0_tx_vc0_tuser_o  => l0_tx0_u,
        l0_tx_vc1_tdata_o  => l0_tx1_d,
        l0_tx_vc1_tkeep_o  => l0_tx1_k,
        l0_tx_vc1_tvalid_o => l0_tx1_v,
        l0_tx_vc1_tready_i => l0_tx1_r,
        l0_tx_vc1_tlast_o  => l0_tx1_l,
        l0_tx_vc1_tuser_o  => l0_tx1_u,
        l0_rx_vc0_tdata_i  => l0_rx0_d,
        l0_rx_vc0_tkeep_i  => l0_rx0_k,
        l0_rx_vc0_tvalid_i => l0_rx0_v,
        l0_rx_vc0_tready_o => l0_rx0_r,
        l0_rx_vc0_tlast_i  => l0_rx0_l,
        l0_rx_vc0_tuser_i  => l0_rx0_u,
        l0_rx_vc1_tdata_i  => l0_rx1_d,
        l0_rx_vc1_tkeep_i  => l0_rx1_k,
        l0_rx_vc1_tvalid_i => l0_rx1_v,
        l0_rx_vc1_tready_o => l0_rx1_r,
        l0_rx_vc1_tlast_i  => l0_rx1_l,
        l0_rx_vc1_tuser_i  => l0_rx1_u,
        l1_lane_start_o    => l1_lane_start,
        l1_auto_start_o    => l1_auto_start,
        l1_lane_reset_o    => l1_lane_reset,
        l1_standby_req_o   => l1_standby_req,
        l1_lb_mode_o       => l1_lb_mode,
        l1_lane_active_i   => l1_active,
        l1_lane_state_i    => l1_state,
        l1_rx_word_sync_i  => l1_word_sync,
        l1_vc0_credits_i   => l1_vc0_cred,
        l1_vc1_credits_i   => l1_vc1_cred,
        l1_ber_cnt_i       => l1_ber_cnt,
        l1_crc_err_p_i     => l1_crc_err_p,
        l1_8b10b_err_p_i   => l1_8b10b_err_p,
        l1_nack_tx_p_i     => l1_nack_tx_p,
        l1_retry_tx_p_i    => l1_retry_tx_p,
        l1_tx_vc0_tdata_o  => l1_tx0_d,
        l1_tx_vc0_tkeep_o  => l1_tx0_k,
        l1_tx_vc0_tvalid_o => l1_tx0_v,
        l1_tx_vc0_tready_i => l1_tx0_r,
        l1_tx_vc0_tlast_o  => l1_tx0_l,
        l1_tx_vc0_tuser_o  => l1_tx0_u,
        l1_tx_vc1_tdata_o  => l1_tx1_d,
        l1_tx_vc1_tkeep_o  => l1_tx1_k,
        l1_tx_vc1_tvalid_o => l1_tx1_v,
        l1_tx_vc1_tready_i => l1_tx1_r,
        l1_tx_vc1_tlast_o  => l1_tx1_l,
        l1_tx_vc1_tuser_o  => l1_tx1_u,
        l1_rx_vc0_tdata_i  => l1_rx0_d,
        l1_rx_vc0_tkeep_i  => l1_rx0_k,
        l1_rx_vc0_tvalid_i => l1_rx0_v,
        l1_rx_vc0_tready_o => l1_rx0_r,
        l1_rx_vc0_tlast_i  => l1_rx0_l,
        l1_rx_vc0_tuser_i  => l1_rx0_u,
        l1_rx_vc1_tdata_i  => l1_rx1_d,
        l1_rx_vc1_tkeep_i  => l1_rx1_k,
        l1_rx_vc1_tvalid_i => l1_rx1_v,
        l1_rx_vc1_tready_o => l1_rx1_r,
        l1_rx_vc1_tlast_i  => l1_rx1_l,
        l1_rx_vc1_tuser_i  => l1_rx1_u
      );

    -- Mode 01 near-end parallel loopback & Mode 10 cross-loopback mux
    l0_near_lb    <= '1' when l0_lb_mode = "01" else '0';
    l0_rx_10b_mux <= l1_tx_10b when (G_NUM_SPACEFIBRE_LINKS = 2 and l0_lb_mode = "10") else spfi_serdes_rx_10b_i;
    l0_rx_val_mux <= l1_tx_val when (G_NUM_SPACEFIBRE_LINKS = 2 and l0_lb_mode = "10") else spfi_serdes_rx_valid_i;

    u_spacefibre_0 : component spfi_core_top
      generic map (
        G_CLEARLINE_CYCLES => G_SPFI_CLEARLINE_CYCLES,
        G_INIT_GOOD_WORDS  => G_SPFI_INIT_GOOD_WORDS
      )
      port map (
        clk_i                => clk_i,
        rst_n_i              => rst_n_i,
        lane_start_i         => l0_lane_start,
        auto_start_i         => l0_auto_start,
        lane_reset_i         => l0_lane_reset,
        standby_req_i        => l0_standby_req,
        no_signal_i          => '0',
        near_end_loopback_i  => l0_near_lb,
        s_axis_vc0_tdata     => l0_tx0_d,
        s_axis_vc0_tkeep     => l0_tx0_k,
        s_axis_vc0_tvalid    => l0_tx0_v,
        s_axis_vc0_tready    => l0_tx0_r,
        s_axis_vc0_tlast     => l0_tx0_l,
        s_axis_vc0_tuser     => l0_tx0_u,
        s_axis_vc1_tdata     => l0_tx1_d,
        s_axis_vc1_tkeep     => l0_tx1_k,
        s_axis_vc1_tvalid    => l0_tx1_v,
        s_axis_vc1_tready    => l0_tx1_r,
        s_axis_vc1_tlast     => l0_tx1_l,
        s_axis_vc1_tuser     => l0_tx1_u,
        m_axis_vc0_tdata     => l0_rx0_d,
        m_axis_vc0_tkeep     => l0_rx0_k,
        m_axis_vc0_tvalid    => l0_rx0_v,
        m_axis_vc0_tready    => l0_rx0_r,
        m_axis_vc0_tlast     => l0_rx0_l,
        m_axis_vc0_tuser     => l0_rx0_u,
        m_axis_vc1_tdata     => l0_rx1_d,
        m_axis_vc1_tkeep     => l0_rx1_k,
        m_axis_vc1_tvalid    => l0_rx1_v,
        m_axis_vc1_tready    => l0_rx1_r,
        m_axis_vc1_tlast     => l0_rx1_l,
        m_axis_vc1_tuser     => l0_rx1_u,
        bc_tx_valid_i        => '0',
        bc_tx_ready_o        => open,
        bc_tx_ch_i           => (others => '0'),
        bc_tx_type_i         => (others => '0'),
        bc_tx_data_i         => (others => '0'),
        bc_rx_valid_o        => open,
        bc_rx_ch_o           => open,
        bc_rx_type_o         => open,
        bc_rx_data_o         => open,
        bc_rx_status_o       => open,
        serdes_tx_10b_o      => l0_tx_10b,
        serdes_tx_valid_o    => l0_tx_val,
        serdes_rx_10b_i      => l0_rx_10b_mux,
        serdes_rx_valid_i    => l0_rx_val_mux,
        lane_active_o        => l0_active,
        lane_state_o         => l0_state,
        rx_word_sync_o       => l0_word_sync,
        tx_ack_pulse_o       => open,
        rx_ack_pulse_o       => open,
        tx_nack_pulse_o      => l0_nack_tx_p,
        rx_nack_pulse_o      => open,
        tx_retry_pulse_o     => l0_retry_tx_p,
        rx_retry_pulse_o     => open,
        tx_skip_pulse_o      => open,
        rx_skip_pulse_o      => open,
        rx_full_pulse_o      => open,
        rx_crc_err_pulse_o   => l0_crc_err_p,
        rx_8b10b_err_pulse_o => l0_8b10b_err_p,
        ber_err_cnt_o        => l0_ber_cnt,
        ber_trip_pulse_o     => open,
        vc0_tx_credits_o     => l0_vc0_cred,
        vc1_tx_credits_o     => l0_vc1_cred,
        fsm_seu_err_o        => l0_seu_err
      );

    spfi_serdes_tx_10b_o   <= l0_tx_10b;
    spfi_serdes_tx_valid_o <= l0_tx_val;
    spfi_lane_active_o     <= l0_active;
    spfi_lane_state_o      <= l0_state;
    spfi_s_axis_vc0_tready <= '0';
    spfi_s_axis_vc1_tready <= '0';
    spfi_m_axis_vc0_tdata  <= l0_rx0_d;
    spfi_m_axis_vc0_tkeep  <= l0_rx0_k;
    spfi_m_axis_vc0_tvalid <= l0_rx0_v;
    spfi_m_axis_vc0_tlast  <= l0_rx0_l;
    spfi_m_axis_vc0_tuser  <= l0_rx0_u;
    spfi_m_axis_vc1_tdata  <= l0_rx1_d;
    spfi_m_axis_vc1_tkeep  <= l0_rx1_k;
    spfi_m_axis_vc1_tvalid <= l0_rx1_v;
    spfi_m_axis_vc1_tlast  <= l0_rx1_l;
    spfi_m_axis_vc1_tuser  <= l0_rx1_u;

    gen_spfi_link1 : if G_NUM_SPACEFIBRE_LINKS = 2 generate
      l1_near_lb    <= '1' when l1_lb_mode = "01" else '0';
      l1_rx_10b_mux <= l0_tx_10b when l1_lb_mode = "10" else spfi1_serdes_rx_10b_i;
      l1_rx_val_mux <= l0_tx_val when l1_lb_mode = "10" else spfi1_serdes_rx_valid_i;

      u_spacefibre_1 : component spfi_core_top
        generic map (
          G_CLEARLINE_CYCLES => G_SPFI_CLEARLINE_CYCLES,
          G_INIT_GOOD_WORDS  => G_SPFI_INIT_GOOD_WORDS
        )
        port map (
          clk_i                => clk_i,
          rst_n_i              => rst_n_i,
          lane_start_i         => l1_lane_start,
          auto_start_i         => l1_auto_start,
          lane_reset_i         => l1_lane_reset,
          standby_req_i        => l1_standby_req,
          no_signal_i          => '0',
          near_end_loopback_i  => l1_near_lb,
          s_axis_vc0_tdata     => l1_tx0_d,
          s_axis_vc0_tkeep     => l1_tx0_k,
          s_axis_vc0_tvalid    => l1_tx0_v,
          s_axis_vc0_tready    => l1_tx0_r,
          s_axis_vc0_tlast     => l1_tx0_l,
          s_axis_vc0_tuser     => l1_tx0_u,
          s_axis_vc1_tdata     => l1_tx1_d,
          s_axis_vc1_tkeep     => l1_tx1_k,
          s_axis_vc1_tvalid    => l1_tx1_v,
          s_axis_vc1_tready    => l1_tx1_r,
          s_axis_vc1_tlast     => l1_tx1_l,
          s_axis_vc1_tuser     => l1_tx1_u,
          m_axis_vc0_tdata     => l1_rx0_d,
          m_axis_vc0_tkeep     => l1_rx0_k,
          m_axis_vc0_tvalid    => l1_rx0_v,
          m_axis_vc0_tready    => l1_rx0_r,
          m_axis_vc0_tlast     => l1_rx0_l,
          m_axis_vc0_tuser     => l1_rx0_u,
          m_axis_vc1_tdata     => l1_rx1_d,
          m_axis_vc1_tkeep     => l1_rx1_k,
          m_axis_vc1_tvalid    => l1_rx1_v,
          m_axis_vc1_tready    => l1_rx1_r,
          m_axis_vc1_tlast     => l1_rx1_l,
          m_axis_vc1_tuser     => l1_rx1_u,
          bc_tx_valid_i        => '0',
          bc_tx_ready_o        => open,
          bc_tx_ch_i           => (others => '0'),
          bc_tx_type_i         => (others => '0'),
          bc_tx_data_i         => (others => '0'),
          bc_rx_valid_o        => open,
          bc_rx_ch_o           => open,
          bc_rx_type_o         => open,
          bc_rx_data_o         => open,
          bc_rx_status_o       => open,
          serdes_tx_10b_o      => l1_tx_10b,
          serdes_tx_valid_o    => l1_tx_val,
          serdes_rx_10b_i      => l1_rx_10b_mux,
          serdes_rx_valid_i    => l1_rx_val_mux,
          lane_active_o        => l1_active,
          lane_state_o         => l1_state,
          rx_word_sync_o       => l1_word_sync,
          tx_ack_pulse_o       => open,
          rx_ack_pulse_o       => open,
          tx_nack_pulse_o      => l1_nack_tx_p,
          rx_nack_pulse_o      => open,
          tx_retry_pulse_o     => l1_retry_tx_p,
          rx_retry_pulse_o     => open,
          tx_skip_pulse_o      => open,
          rx_skip_pulse_o      => open,
          rx_full_pulse_o      => open,
          rx_crc_err_pulse_o   => l1_crc_err_p,
          rx_8b10b_err_pulse_o => l1_8b10b_err_p,
          ber_err_cnt_o        => l1_ber_cnt,
          ber_trip_pulse_o     => open,
          vc0_tx_credits_o     => l1_vc0_cred,
          vc1_tx_credits_o     => l1_vc1_cred,
          fsm_seu_err_o        => l1_seu_err
        );
    end generate gen_spfi_link1;

    spfi1_serdes_tx_10b_o   <= l1_tx_10b;
    spfi1_serdes_tx_valid_o <= l1_tx_val;
    spfi1_lane_active_o     <= l1_active;
    spfi1_lane_state_o      <= l1_state;
    spfi_fsm_seu_err        <= l0_seu_err or l1_seu_err;
  end generate gen_spacefibre;

  gen_no_spacefibre : if not G_ENABLE_SPACEFIBRE generate
    spfi_axil_o             <= c_axi4lite_subordinate_out_zero;
    spfi_s_axis_vc0_tready  <= '0';
    spfi_s_axis_vc1_tready  <= '0';
    spfi_m_axis_vc0_tdata   <= (others => '0');
    spfi_m_axis_vc0_tkeep   <= (others => '0');
    spfi_m_axis_vc0_tvalid  <= '0';
    spfi_m_axis_vc0_tlast   <= '0';
    spfi_m_axis_vc0_tuser   <= '0';
    spfi_m_axis_vc1_tdata   <= (others => '0');
    spfi_m_axis_vc1_tkeep   <= (others => '0');
    spfi_m_axis_vc1_tvalid  <= '0';
    spfi_m_axis_vc1_tlast   <= '0';
    spfi_m_axis_vc1_tuser   <= '0';
    spfi_serdes_tx_10b_o    <= (others => '0');
    spfi_serdes_tx_valid_o  <= '0';
    spfi_lane_active_o      <= '0';
    spfi_lane_state_o       <= (others => '0');
    spfi1_serdes_tx_10b_o   <= (others => '0');
    spfi1_serdes_tx_valid_o <= '0';
    spfi1_lane_active_o     <= '0';
    spfi1_lane_state_o      <= (others => '0');
    spfi_fsm_seu_err        <= '0';
  end generate gen_no_spacefibre;

  -- ---------------------------------------------------------------------------
  -- 9c. Optional Class A Gigabit Ethernet MAC + AXI4-Stream Bridge (@ 0xF005_0000)
  -- ---------------------------------------------------------------------------
  gen_eth_mac : if G_ENABLE_ETH_MAC generate
    signal br_mac_tx_tdata  : std_logic_vector(7 downto 0);
    signal br_mac_tx_tvalid : std_logic;
    signal br_mac_tx_tready : std_logic;
    signal br_mac_tx_tlast  : std_logic;
    signal br_mac_tx_tuser  : std_logic;
    signal br_mac_rx_tdata  : std_logic_vector(7 downto 0);
    signal br_mac_rx_tvalid : std_logic;
    signal br_mac_rx_tready : std_logic;
    signal br_mac_rx_tlast  : std_logic;
    signal br_mac_rx_tuser  : std_logic;
    signal br_mii_mode_eff  : std_logic;
    signal br_tx_done_p     : std_logic;
    signal br_rx_fcs_ok_p   : std_logic;
    signal br_rx_fcs_err_p  : std_logic;
    signal br_mdio_req_v    : std_logic;
    signal br_mdio_req_rw   : std_logic;
    signal br_mdio_req_phy  : std_logic_vector(4 downto 0);
    signal br_mdio_req_reg  : std_logic_vector(4 downto 0);
    signal br_mdio_req_wd   : std_logic_vector(15 downto 0);
    signal br_mdio_req_rdy  : std_logic;
    signal br_mdio_rsp_v    : std_logic;
    signal br_mdio_rsp_rd   : std_logic_vector(15 downto 0);
    signal br_seu_err       : std_logic;
    signal mac_seu_err      : std_logic;
  begin
    u_eth_bridge : component eth_axis_bridge
      generic map (
        G_FIFO_DEPTH_WORDS => 64
      )
      port map (
        clk_i                => clk_i,
        rst_n_i              => rst_n_i,
        s_axil_i             => eth_axil_i,
        s_axil_o             => eth_axil_o,
        ext_s_axis_tx_tdata  => eth_s_axis_tx_tdata,
        ext_s_axis_tx_tvalid => eth_s_axis_tx_tvalid,
        ext_s_axis_tx_tready => eth_s_axis_tx_tready,
        ext_s_axis_tx_tlast  => eth_s_axis_tx_tlast,
        ext_s_axis_tx_tuser  => eth_s_axis_tx_tuser,
        ext_m_axis_rx_tdata  => eth_m_axis_rx_tdata,
        ext_m_axis_rx_tvalid => eth_m_axis_rx_tvalid,
        ext_m_axis_rx_tready => eth_m_axis_rx_tready,
        ext_m_axis_rx_tlast  => eth_m_axis_rx_tlast,
        ext_m_axis_rx_tuser  => eth_m_axis_rx_tuser,
        mac_m_axis_tx_tdata  => br_mac_tx_tdata,
        mac_m_axis_tx_tvalid => br_mac_tx_tvalid,
        mac_m_axis_tx_tready => br_mac_tx_tready,
        mac_m_axis_tx_tlast  => br_mac_tx_tlast,
        mac_m_axis_tx_tuser  => br_mac_tx_tuser,
        mac_s_axis_rx_tdata  => br_mac_rx_tdata,
        mac_s_axis_rx_tvalid => br_mac_rx_tvalid,
        mac_s_axis_rx_tready => br_mac_rx_tready,
        mac_s_axis_rx_tlast  => br_mac_rx_tlast,
        mac_s_axis_rx_tuser  => br_mac_rx_tuser,
        mii_mode_ext_i       => eth_mii_mode_i,
        mii_mode_eff_o       => br_mii_mode_eff,
        tx_done_pulse_i      => br_tx_done_p,
        rx_fcs_ok_pulse_i    => br_rx_fcs_ok_p,
        rx_fcs_err_pulse_i   => br_rx_fcs_err_p,
        mdio_req_valid_o     => br_mdio_req_v,
        mdio_req_rw_o        => br_mdio_req_rw,
        mdio_req_phy_o       => br_mdio_req_phy,
        mdio_req_reg_o       => br_mdio_req_reg,
        mdio_req_wdata_o     => br_mdio_req_wd,
        mdio_req_ready_i     => br_mdio_req_rdy,
        mdio_rsp_valid_i     => br_mdio_rsp_v,
        mdio_rsp_rdata_i     => br_mdio_rsp_rd,
        fsm_seu_err_o        => br_seu_err
      );

    u_eth_mac : component eth_mac_top
      generic map (
        G_USE_RX_ASYNC_FIFO => true,
        G_ENABLE_MII_MODE   => G_ETH_ENABLE_MII_MODE,
        G_MDIO_CLK_DIV      => 20
      )
      port map (
        clk_i              => clk_i,
        rst_n_i            => rst_n_i,
        mii_mode_i         => br_mii_mode_eff,
        s_axis_tx_tdata    => br_mac_tx_tdata,
        s_axis_tx_tvalid   => br_mac_tx_tvalid,
        s_axis_tx_tready   => br_mac_tx_tready,
        s_axis_tx_tlast    => br_mac_tx_tlast,
        s_axis_tx_tuser    => br_mac_tx_tuser,
        m_axis_rx_tdata    => br_mac_rx_tdata,
        m_axis_rx_tvalid   => br_mac_rx_tvalid,
        m_axis_rx_tready   => br_mac_rx_tready,
        m_axis_rx_tlast    => br_mac_rx_tlast,
        m_axis_rx_tuser    => br_mac_rx_tuser,
        gmii_txd_o         => eth_gmii_txd_o,
        gmii_tx_en_o       => eth_gmii_tx_en_o,
        gmii_tx_er_o       => eth_gmii_tx_er_o,
        gmii_rxc_i         => eth_gmii_rxc_i,
        gmii_rxd_i         => eth_gmii_rxd_i,
        gmii_rx_dv_i       => eth_gmii_rx_dv_i,
        gmii_rx_er_i       => eth_gmii_rx_er_i,
        mdio_req_valid_i   => br_mdio_req_v,
        mdio_req_rw_i      => br_mdio_req_rw,
        mdio_req_phy_i     => br_mdio_req_phy,
        mdio_req_reg_i     => br_mdio_req_reg,
        mdio_req_wdata_i   => br_mdio_req_wd,
        mdio_req_ready_o   => br_mdio_req_rdy,
        mdio_rsp_valid_o   => br_mdio_rsp_v,
        mdio_rsp_rdata_o   => br_mdio_rsp_rd,
        mdc_o              => eth_mdc_o,
        mdio_i             => eth_mdio_i,
        mdio_o             => eth_mdio_o,
        mdio_t_o           => eth_mdio_t_o,
        tx_done_pulse_o    => br_tx_done_p,
        rx_fcs_ok_pulse_o  => br_rx_fcs_ok_p,
        rx_fcs_err_pulse_o => br_rx_fcs_err_p,
        fsm_seu_err_o      => mac_seu_err
      );

    eth_fsm_seu_err <= br_seu_err or mac_seu_err;
  end generate gen_eth_mac;

  gen_no_eth_mac : if not G_ENABLE_ETH_MAC generate
    eth_axil_o           <= c_axi4lite_subordinate_out_zero;
    eth_s_axis_tx_tready <= '0';
    eth_m_axis_rx_tdata  <= (others => '0');
    eth_m_axis_rx_tvalid <= '0';
    eth_m_axis_rx_tlast  <= '0';
    eth_m_axis_rx_tuser  <= '0';
    eth_gmii_txd_o       <= (others => '0');
    eth_gmii_tx_en_o     <= '0';
    eth_gmii_tx_er_o     <= '0';
    eth_mdc_o            <= '0';
    eth_mdio_o           <= '1';
    eth_mdio_t_o         <= '1';
    eth_fsm_seu_err      <= '0';
  end generate gen_no_eth_mac;

  -- ---------------------------------------------------------------------------
  -- 9d. Optional CAN 2.0B / CAN-FD Controller Subsystem (@ 0xF002_0000)
  -- ---------------------------------------------------------------------------
  gen_can : if G_ENABLE_CAN generate
    function f_can_fifo_depth(tier : natural) return positive is
    begin
      if tier = 1 then
        return 2;
      else
        return 4;
      end if;
    end function f_can_fifo_depth;
    constant C_CAN_FIFO_DEPTH : positive range 2 to 4 := f_can_fifo_depth(G_TIER_CLASS);
  begin
    u_can_ctrl : component can_axil_top
      generic map (
        G_ENABLE_FT  => G_ENABLE_FT,
        G_FIFO_DEPTH => C_CAN_FIFO_DEPTH
      )
      port map (
        clk_i                => clk_i,
        rst_n_i              => rst_n_i,
        s_axil_i             => can_axil_i,
        s_axil_o             => can_axil_o,
        can_tx_o             => can_tx_o,
        can_rx_i             => can_rx_sync_s,
        fifo_par_inj_i       => can_fifo_par_inj_i,
        irq_o                => open,
        fifo_par_err_pulse_o => can_fifo_par_p_s,
        fsm_seu_err_o        => can_fsm_seu_err
      );
  end generate gen_can;

  gen_no_can : if not G_ENABLE_CAN generate
    can_axil_o       <= c_axi4lite_subordinate_out_zero;
    can_tx_o         <= '1';
    can_fifo_par_p_s <= '0';
    can_fsm_seu_err  <= '0';
  end generate gen_no_can;

  -- ---------------------------------------------------------------------------
  -- 9e. Optional Scatter-Gather DMA Engine (@ 0xF003_0000, Cheby regs/sg_dma.cheby)
  -- ---------------------------------------------------------------------------
  gen_sg_dma : if G_ENABLE_SG_DMA generate
    u_sg_dma : component sg_dma_engine
      generic map (
        G_ENABLE_FT          => G_ENABLE_FT,
        G_DMA_TIMEOUT_CYCLES => G_DMA_TIMEOUT_CYCLES
      )
      port map (
        clk_i            => clk_i,
        rst_n_i          => rst_n_i,
        s_axil_csr_i     => dma_csr_axil_i,
        s_axil_csr_o     => dma_csr_axil_o,
        m_axil_mem_o     => dma_m_axil_o,
        m_axil_mem_i     => dma_m_axil_i,
        m_axis_tx_tdata  => m_axis_dma_tx_tdata,
        m_axis_tx_tkeep  => m_axis_dma_tx_tkeep,
        m_axis_tx_tvalid => m_axis_dma_tx_tvalid,
        m_axis_tx_tready => m_axis_dma_tx_tready,
        m_axis_tx_tlast  => m_axis_dma_tx_tlast,
        m_axis_tx_tuser  => m_axis_dma_tx_tuser,
        s_axis_rx_tdata  => s_axis_dma_rx_tdata,
        s_axis_rx_tkeep  => s_axis_dma_rx_tkeep,
        s_axis_rx_tvalid => s_axis_dma_rx_tvalid,
        s_axis_rx_tready => s_axis_dma_rx_tready,
        s_axis_rx_tlast  => s_axis_dma_rx_tlast,
        s_axis_rx_tuser  => s_axis_dma_rx_tuser,
        irq_o            => dma_irq_o,
        dma_err_pulse_o  => dma_err_pulse_s,
        fsm_seu_err_o    => dma_fsm_seu_err
      );
  end generate gen_sg_dma;

  gen_no_sg_dma : if not G_ENABLE_SG_DMA generate
    dma_csr_axil_o       <= c_axi4lite_subordinate_out_zero;
    dma_m_axil_o         <= c_axi4lite_subordinate_in_zero;
    m_axis_dma_tx_tdata  <= (others => '0');
    m_axis_dma_tx_tkeep  <= (others => '0');
    m_axis_dma_tx_tvalid <= '0';
    m_axis_dma_tx_tlast  <= '0';
    m_axis_dma_tx_tuser  <= '0';
    s_axis_dma_rx_tready <= '0';
    dma_irq_o            <= '0';
    dma_err_pulse_s      <= '0';
    dma_fsm_seu_err      <= '0';
  end generate gen_no_sg_dma;

  -- ---------------------------------------------------------------------------
  -- 9f. Optional Configurable Crypto & Secure Boot Subsystem (@ 0xF004_0000)
  -- ---------------------------------------------------------------------------
  gen_crypto : if G_ENABLE_CRYPTO generate
    signal ecc_ue_any_p : std_logic;
  begin
    ecc_ue_any_p <= imem_ue_pulse or dmem_ue_pulse;

    u_crypto : component crypto_top
      generic map (
        G_ENABLE_FT      => G_ENABLE_FT,
        G_CRYPTO_SHA256  => G_CRYPTO_SHA256,
        G_CRYPTO_AES_GCM => G_CRYPTO_AES_GCM,
        G_CRYPTO_ASCON   => G_CRYPTO_ASCON
      )
      port map (
        clk_i                => clk_i,
        rst_n_i              => rst_n_i,
        s_axil_i             => crypto_axil_i,
        s_axil_o             => crypto_axil_o,
        dcls_mismatch_i      => dcls_mismatch_pulse,
        ecc_ue_alert_i       => ecc_ue_any_p,
        crypto_fault_inj_i   => crypto_fault_inj_i,
        crypto_fault_pulse_o => crypto_flt_pulse_s,
        fsm_seu_err_o        => crypto_fsm_seu_err
      );
  end generate gen_crypto;

  gen_no_crypto : if not G_ENABLE_CRYPTO generate
    crypto_axil_o      <= c_axi4lite_subordinate_out_zero;
    crypto_flt_pulse_s <= '0';
    crypto_fsm_seu_err <= '0';
  end generate gen_no_crypto;

  -- ---------------------------------------------------------------------------
  -- 9g. Optional SpaceWire CPTP (ECSS-E-ST-50-53C PID 0x02) PUS-C Mailbox (@ 0xF006_0000)
  -- ---------------------------------------------------------------------------
  gen_spw_cptp : if G_ENABLE_SPW_CPTP generate
    u_spw_cptp_demux : component spw_cptp_demux
      generic map (
        G_MAX_PKT_BYTES => 512
      )
      port map (
        clk_i           => clk_i,
        rst_n_i         => rst_n_i,
        s_axil_i        => cptp_axil_i,
        s_axil_o        => cptp_axil_o,
        spw_rx_valid_i  => spw_cptp_rx_valid_i,
        spw_rx_ready_o  => spw_cptp_rx_ready_o,
        spw_rx_data_i   => spw_cptp_rx_data_i,
        spw_rx_eop_i    => spw_cptp_rx_eop_i,
        spw_rx_eep_i    => spw_cptp_rx_eep_i,
        spw_tx_valid_o  => spw_cptp_tx_valid_o,
        spw_tx_ready_i  => spw_cptp_tx_ready_i,
        spw_tx_data_o   => spw_cptp_tx_data_o,
        spw_tx_eop_o    => spw_cptp_tx_eop_o,
        spw_tx_eep_o    => spw_cptp_tx_eep_o,
        rmap_rx_valid_o => open,
        rmap_rx_ready_i => '1',
        rmap_rx_data_o  => open,
        rmap_rx_eop_o   => open,
        rmap_rx_eep_o   => open,
        rmap_tx_valid_i => '0',
        rmap_tx_ready_o => open,
        rmap_tx_data_i  => (others => '0'),
        rmap_tx_eop_i   => '0',
        rmap_tx_eep_i   => '0',
        rx_irq_o        => pus_rx_irq_o,
        fsm_seu_err_o   => cptp_fsm_seu_err
      );
  end generate gen_spw_cptp;

  gen_no_spw_cptp : if not G_ENABLE_SPW_CPTP generate
    cptp_axil_o         <= c_axi4lite_subordinate_out_zero;
    spw_cptp_rx_ready_o <= '0';
    spw_cptp_tx_valid_o <= '0';
    spw_cptp_tx_data_o  <= (others => '0');
    spw_cptp_tx_eop_o   <= '0';
    spw_cptp_tx_eep_o   <= '0';
    pus_rx_irq_o        <= '0';
    cptp_fsm_seu_err    <= '0';
  end generate gen_no_spw_cptp;

  -- ---------------------------------------------------------------------------
  -- 10. Top-Level Safety Alerts
  -- ---------------------------------------------------------------------------
  clk_fail_alert_o <= clk_mon_alert_s;
  safe_mode_o      <= fdir_safe_mode_s;
  dcls_locked_o    <= dcls_locked;
  dcls_rollback_o  <= dcls_rollback;
  dcls_mismatch_o  <= eff_dcls_latch_s;
  ecc_ue_alert_o   <= eff_ue_latch_s;
  fsm_seu_err_o    <= dcls_fsm_seu_err or imem_fsm_seu_err or dmem_fsm_seu_err or
                      arb_seu_err_r or imem_bax_seu_r or dmem_bax_seu_r or x2a_seu_err_r or
                      spfi_fsm_seu_err or eth_fsm_seu_err or can_fsm_seu_err or dma_fsm_seu_err or
                      crypto_fsm_seu_err or cptp_fsm_seu_err or bus_guard_seu_err;

end architecture rtl;
