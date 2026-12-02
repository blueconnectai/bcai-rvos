-- =============================================================================
-- BlueConnect.ai BCAI-RVFT - Pure VHDL-2008 AXI4-Lite Record Package
-- Compatible with CERN cheby (bus: axi4-lite-32, x-hdl: { busgroup: true })
-- =============================================================================

library ieee;
use ieee.std_logic_1164.all;

package axi4lite_pkg is

  -- Manager -> Subordinate (Subordinate Input)
  type t_axi4lite_subordinate_in is record
    awvalid : std_logic;
    awaddr  : std_logic_vector(31 downto 0);
    awprot  : std_logic_vector(2 downto 0);
    wvalid  : std_logic;
    wdata   : std_logic_vector(31 downto 0);
    wstrb   : std_logic_vector(3 downto 0);
    bready  : std_logic;
    arvalid : std_logic;
    araddr  : std_logic_vector(31 downto 0);
    arprot  : std_logic_vector(2 downto 0);
    rready  : std_logic;
  end record t_axi4lite_subordinate_in;

  -- Subordinate -> Manager (Subordinate Output)
  type t_axi4lite_subordinate_out is record
    awready : std_logic;
    wready  : std_logic;
    bvalid  : std_logic;
    bresp   : std_logic_vector(1 downto 0);
    arready : std_logic;
    rvalid  : std_logic;
    rdata   : std_logic_vector(31 downto 0);
    rresp   : std_logic_vector(1 downto 0);
  end record t_axi4lite_subordinate_out;

  -- Convenient manager-side aliases
  subtype t_axi4lite_manager_out is t_axi4lite_subordinate_in;
  subtype t_axi4lite_manager_in  is t_axi4lite_subordinate_out;

  -- AXI4-Lite response encodings
  constant c_axi4lite_resp_okay   : std_logic_vector(1 downto 0) := "00";
  constant c_axi4lite_resp_slverr : std_logic_vector(1 downto 0) := "10";
  constant c_axi4lite_resp_decerr : std_logic_vector(1 downto 0) := "11";

  -- Default idle records
  constant c_axi4lite_subordinate_in_zero : t_axi4lite_subordinate_in := (
    awvalid => '0',
    awaddr  => (others => '0'),
    awprot  => (others => '0'),
    wvalid  => '0',
    wdata   => (others => '0'),
    wstrb   => (others => '0'),
    bready  => '0',
    arvalid => '0',
    araddr  => (others => '0'),
    arprot  => (others => '0'),
    rready  => '0'
  );

  constant c_axi4lite_subordinate_out_zero : t_axi4lite_subordinate_out := (
    awready => '0',
    wready  => '0',
    bvalid  => '0',
    bresp   => (others => '0'),
    arready => '0',
    rvalid  => '0',
    rdata   => (others => '0'),
    rresp   => (others => '0')
  );

end package axi4lite_pkg;
