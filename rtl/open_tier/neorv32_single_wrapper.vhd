-- =============================================================================
-- BlueConnect.ai BCAI-RVFT (Open-Tier) - Single-Core NEORV32 Wrapper
-- Pure VHDL-2008: Drop-in pin- and generic-compatible open-tier counterpart to
-- `neorv32_dcls_wrapper` (selected when `G_ENABLE_FT = false`).
-- Instantiates a single NEORV32 processor core with external IMEM/DMEM over
-- XBUS, supports `cpu_hold_reset_i` for RMAP/AXI4-Lite firmware upload, and
-- ties off fault-tolerance comparison/rollback outputs cleanly.
-- =============================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library neorv32;
use neorv32.neorv32_package.all;

entity neorv32_single_wrapper is
  generic (
    CLOCK_FREQUENCY    : natural                        := 100_000_000;
    G_BOOT_MODE_SELECT : natural range 0 to 2           := 0; -- 0=Bootloader, 1=Custom, 2=External IMEM @ 0x00000000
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
    G_LOCKSTEP_DELAY   : natural range 0 to 4           := 2; -- Unused in single-core open tier
    G_ROLLBACK_CYCLES  : positive range 2 to 64         := 8  -- Unused in single-core open tier
  );
  port (
    -- Global clock & active-low reset
    clk_i                 : in  std_logic;
    rst_n_i               : in  std_logic;

    -- Supervisor control & telemetry (FT controls ignored in open tier)
    dcls_en_i             : in  std_logic;
    auto_rollback_en_i    : in  std_logic;
    cpu_hold_reset_i      : in  std_logic := '0';
    dcls_mismatch_pulse_o : out std_logic;
    dcls_rollback_o       : out std_logic;
    dcls_locked_o         : out std_logic;
    fault_pc_o            : out std_logic_vector(31 downto 0);
    fsm_seu_err_o         : out std_logic;

    -- Verification / BIST fault-injection port (ignored in open tier)
    dcls_fault_inj_i      : in  std_logic := '0';

    -- External Bus Interface (XBUS, gated while cpu_hold_reset_i = '1')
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

    -- Primary UART0
    uart0_txd_o           : out std_logic;
    uart0_rxd_i           : in  std_logic := '1';

    -- GPIO (8-bit)
    gpio_o                : out std_logic_vector(7 downto 0);
    gpio_i                : in  std_logic_vector(7 downto 0) := (others => '0');

    -- External Interrupt
    irq_mei_i             : in  std_logic := '0'
  );
end entity neorv32_single_wrapper;

architecture rtl of neorv32_single_wrapper is

  -- Map G_BOOT_MODE_SELECT = 2 with external IMEM (IMEM_EN = false) to NEORV32
  -- custom boot address 0x00000000 so NEORV32 fetches directly from external IMEM over XBUS.
  function neorv_boot_mode_f(sel : natural; int_imem : boolean) return natural is
  begin
    if (sel = 2) and (not int_imem) then
      return 1;
    else
      return sel;
    end if;
  end function neorv_boot_mode_f;

  function neorv_boot_addr_f(sel : natural; int_imem : boolean; custom_addr : std_ulogic_vector(31 downto 0))
    return std_ulogic_vector is
  begin
    if (sel = 2) and (not int_imem) then
      return x"00000000";
    else
      return custom_addr;
    end if;
  end function neorv_boot_addr_f;

  constant C_NEORV_BOOT_MODE : natural range 0 to 2           := neorv_boot_mode_f(G_BOOT_MODE_SELECT, IMEM_EN);
  constant C_NEORV_BOOT_ADDR : std_ulogic_vector(31 downto 0) := neorv_boot_addr_f(G_BOOT_MODE_SELECT, IMEM_EN, BOOT_ADDR_CUSTOM);

  signal core_rstn      : std_logic;
  signal a_xbus_adr     : std_ulogic_vector(31 downto 0);
  signal a_xbus_dat     : std_ulogic_vector(31 downto 0);
  signal a_xbus_cti     : std_ulogic_vector(2 downto 0);
  signal a_xbus_tag     : std_ulogic_vector(2 downto 0);
  signal a_xbus_we      : std_ulogic;
  signal a_xbus_sel     : std_ulogic_vector(3 downto 0);
  signal a_xbus_stb     : std_ulogic;
  signal a_xbus_cyc     : std_ulogic;
  signal a_uart0_txd    : std_ulogic;
  signal a_gpio_full    : std_ulogic_vector(31 downto 0);
  signal gpio_in_full   : std_ulogic_vector(31 downto 0);

begin

  core_rstn    <= rst_n_i and (not cpu_hold_reset_i);
  gpio_in_full <= (31 downto 8 => '0') & std_ulogic_vector(gpio_i);

  -- Single NEORV32 processor core (open-tier configuration)
  -- Cache Policy: Tightly-coupled on-chip BRAMs (and SECDED BRAMs in FT tier) are
  -- intentionally uncached (ICACHE_EN=false, DCACHE_EN=false) for deterministic
  -- latency and zero unprotected cache-SRAM SEU surface; caches are reserved for
  -- future off-chip EDAC DDR3/SDRAM (Tier-2 64/128-bit AXI4 upgrade).
  u_neorv32_core : entity neorv32.neorv32_top
    generic map (
      CLOCK_FREQUENCY  => CLOCK_FREQUENCY,
      DUAL_CORE_EN     => false,
      TRACE_PORT_EN    => false,
      BOOT_MODE_SELECT => C_NEORV_BOOT_MODE,
      BOOT_ADDR_CUSTOM => C_NEORV_BOOT_ADDR,
      RISCV_ISA_C      => RISCV_ISA_C,
      RISCV_ISA_M      => RISCV_ISA_M,
      RISCV_ISA_Zicntr => RISCV_ISA_Zicntr,
      RISCV_ISA_Zfinx  => RISCV_ISA_Zfinx,
      RISCV_ISA_Zba    => RISCV_ISA_Zba,
      RISCV_ISA_Zbb    => RISCV_ISA_Zbb,
      RISCV_ISA_Zbs    => RISCV_ISA_Zbs,
      IMEM_EN          => IMEM_EN,
      IMEM_SIZE        => IMEM_SIZE,
      DMEM_EN          => DMEM_EN,
      DMEM_SIZE        => DMEM_SIZE,
      ICACHE_EN        => false,
      DCACHE_EN        => false,
      XBUS_EN          => true,
      XBUS_TIMEOUT     => XBUS_TIMEOUT,
      IO_GPIO_NUM      => 8,
      IO_CLINT_EN      => true,
      IO_UART0_EN      => true,
      IO_UART0_RX_FIFO => 16,
      IO_UART0_TX_FIFO => 16
    )
    port map (
      clk_i       => clk_i,
      rstn_i      => core_rstn,
      xbus_adr_o  => a_xbus_adr,
      xbus_dat_o  => a_xbus_dat,
      xbus_cti_o  => a_xbus_cti,
      xbus_tag_o  => a_xbus_tag,
      xbus_we_o   => a_xbus_we,
      xbus_sel_o  => a_xbus_sel,
      xbus_stb_o  => a_xbus_stb,
      xbus_cyc_o  => a_xbus_cyc,
      xbus_dat_i  => std_ulogic_vector(xbus_dat_i),
      xbus_ack_i  => xbus_ack_i,
      xbus_err_i  => xbus_err_i,
      gpio_o      => a_gpio_full,
      gpio_i      => gpio_in_full,
      uart0_txd_o => a_uart0_txd,
      uart0_rxd_i => uart0_rxd_i,
      irq_mei_i   => irq_mei_i
    );

  -- Open-tier status outputs (no lockstep comparator or rollback active)
  dcls_mismatch_pulse_o <= '0';
  dcls_rollback_o       <= '0';
  dcls_locked_o         <= rst_n_i and (not cpu_hold_reset_i);
  fault_pc_o            <= (others => '0');
  fsm_seu_err_o         <= '0';

  -- Gate XBUS transactions cleanly while held in reset
  xbus_adr_o  <= std_logic_vector(a_xbus_adr);
  xbus_dat_o  <= std_logic_vector(a_xbus_dat);
  xbus_cti_o  <= std_logic_vector(a_xbus_cti);
  xbus_tag_o  <= std_logic_vector(a_xbus_tag);
  xbus_we_o   <= a_xbus_we;
  xbus_sel_o  <= std_logic_vector(a_xbus_sel);
  xbus_stb_o  <= a_xbus_stb when cpu_hold_reset_i = '0' else '0';
  xbus_cyc_o  <= a_xbus_cyc when cpu_hold_reset_i = '0' else '0';

  uart0_txd_o <= a_uart0_txd;
  gpio_o      <= std_logic_vector(a_gpio_full(7 downto 0));

end architecture rtl;
