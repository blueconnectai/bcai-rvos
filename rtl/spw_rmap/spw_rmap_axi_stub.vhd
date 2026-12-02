-- =============================================================================
-- BlueConnect.ai BCAI-RVFT - Open-Tier SpaceWire Router + RMAP AXI4-Lite Stub
-- Pure VHDL-2008 simulation/open-tier drop-in matching the interface of the
-- verified proprietary ECSS SpaceWire codec + 5/6-port wormhole router +
-- ECSS-E-ST-50-52C RMAP target + rmap_mem_to_axil bridge cataloged in
-- docs/ref/spw_interface_summary.md.
--
-- When G_USE_PROPRIETARY_SPW = false (open-tier / GHDL simulation), this stub
-- bridges the external AXI4-Lite management injection port (`s_axil_mgmt_*`)
-- directly onto the SoC RMAP AXI4-Lite master port (`m_axil_rmap_*`).
-- When G_USE_PROPRIETARY_SPW = true (Vivado flight synthesis), bcai_rvft_top
-- binds the matching proprietary entity from `rtl/spw_rmap/proprietary/`.
-- =============================================================================

library ieee;
use ieee.std_logic_1164.all;

use work.axi4lite_pkg.all;

entity spw_rmap_axi_stub is
  generic (
    G_SYS_CLK_MHZ   : positive := 100;
    G_NUM_SPW_PORTS : positive := 4
  );
  port (
    -- Clocks & active-low synchronous reset (matches spw_core_axil / Cheby)
    sys_clk_i       : in  std_logic;
    spw_tx_clk_i    : in  std_logic := '0';
    areset_n_i      : in  std_logic;

    -- Physical SpaceWire Data/Strobe links (Ports 1..G_NUM_SPW_PORTS)
    spw_di_i        : in  std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0) := (others => '0');
    spw_si_i        : in  std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0) := (others => '0');
    spw_do_o        : out std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0);
    spw_so_o        : out std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0);

    -- Open-Tier Management / RMAP Injection AXI4-Lite Subordinate Port
    s_axil_mgmt_i   : in  t_axi4lite_subordinate_in;
    s_axil_mgmt_o   : out t_axi4lite_subordinate_out;

    -- RMAP AXI4-Lite Master Port (matches rmap_mem_to_axil -> SoC Crossbar)
    m_axil_rmap_o   : out t_axi4lite_manager_out;
    m_axil_rmap_i   : in  t_axi4lite_manager_in;

    -- SpaceWire / RMAP Telemetry Sideband (matches bcai_rmap_ctrl_regs STATUS)
    rmap_busy_o     : out std_logic;
    spw_link_up_o   : out std_logic_vector(G_NUM_SPW_PORTS - 1 downto 0)
  );
end entity spw_rmap_axi_stub;

architecture rtl of spw_rmap_axi_stub is

  signal tx_active_r : std_logic := '0';

begin

  -- Physical SpaceWire DS lines remain idle in open-tier stub
  spw_do_o      <= (others => '0');
  spw_so_o      <= (others => '0');
  spw_link_up_o <= (others => '0');

  -- Transparent zero-latency AXI4-Lite bridge from management port to RMAP master
  m_axil_rmap_o <= s_axil_mgmt_i when areset_n_i = '1' else c_axi4lite_subordinate_in_zero;
  s_axil_mgmt_o <= m_axil_rmap_i when areset_n_i = '1' else c_axi4lite_subordinate_out_zero;

  -- Track RMAP bus activity for telemetry parity with spw_rmap_target.rmap_busy
  p_busy : process(sys_clk_i)
  begin
    if rising_edge(sys_clk_i) then
      if areset_n_i = '0' then
        tx_active_r <= '0';
      else
        if (s_axil_mgmt_i.awvalid = '1') or (s_axil_mgmt_i.wvalid = '1') or (s_axil_mgmt_i.arvalid = '1') then
          tx_active_r <= '1';
        elsif ((m_axil_rmap_i.bvalid = '1') and (s_axil_mgmt_i.bready = '1')) or
              ((m_axil_rmap_i.rvalid = '1') and (s_axil_mgmt_i.rready = '1')) then
          tx_active_r <= '0';
        end if;
      end if;
    end if;
  end process p_busy;

  rmap_busy_o <= tx_active_r;

end architecture rtl;
