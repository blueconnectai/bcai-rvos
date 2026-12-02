-- =============================================================================
-- BlueConnect.ai BCAI-RVFT (Open-Tier) - Synchronous 32-Bit AXI4-Lite BRAM
-- Pure VHDL-2008: Unencoded synchronous Block RAM (`ram_style = "block"`) with
-- byte write enables and a standard AXI4-Lite subordinate interface.
-- Matches the generic and supervisor status interface of `bram_scrubber` while
-- tying `scrub_active_o`, `ecc_ce_pulse_o`, and `ecc_ue_pulse_o` low (`'0'`).
-- Safe one-hot FSM encoding with explicit `when others =>` recovery to ST_IDLE.
-- =============================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.axi4lite_pkg.all;

entity axil_simple_bram is
  generic (
    G_ADDR_WIDTH       : positive := 10;   -- Word address width (2**10 = 1024 words = 4 KiB)
    G_SCRUB_PERIOD     : natural  := 16;   -- Unused in open tier (kept for generic compatibility)
    G_ENABLE_FAULT_INJ : boolean  := false -- Unused in open tier (kept for generic compatibility)
  );
  port (
    clk_i          : in  std_logic;
    rst_n_i        : in  std_logic;

    -- Supervisor status compatibility ports (tied idle in open tier)
    scrub_en_i     : in  std_logic := '0';
    scrub_active_o : out std_logic;
    ecc_ce_pulse_o : out std_logic;
    ecc_ue_pulse_o : out std_logic;
    fsm_seu_err_o  : out std_logic;

    -- Standard 32-bit AXI4-Lite Subordinate Interface
    s_axil_i       : in  t_axi4lite_subordinate_in;
    s_axil_o       : out t_axi4lite_subordinate_out
  );
end entity axil_simple_bram;

architecture rtl of axil_simple_bram is

  constant C_DEPTH : positive := 2**G_ADDR_WIDTH;

  type t_ram32 is array (0 to C_DEPTH - 1) of std_logic_vector(31 downto 0);
  signal mem_ram : t_ram32 := (others => (others => '0'));

  attribute ram_style : string;
  attribute ram_style of mem_ram : signal is "block";

  -- Safe one-hot AXI4-Lite subordinate FSM
  subtype t_state is std_logic_vector(2 downto 0);
  constant ST_IDLE    : t_state := "001";
  constant ST_RD_WAIT : t_state := "010";
  constant ST_RESP    : t_state := "100";

  signal state_r      : t_state := ST_IDLE;
  signal is_wr_r      : std_logic := '0';
  signal aw_seen_r    : std_logic := '0';
  signal w_seen_r     : std_logic := '0';
  signal aw_addr_r    : std_logic_vector(G_ADDR_WIDTH - 1 downto 0) := (others => '0');
  signal w_data_r     : std_logic_vector(31 downto 0) := (others => '0');
  signal w_strb_r     : std_logic_vector(3 downto 0)  := (others => '0');
  signal ram_dout_r   : std_logic_vector(31 downto 0) := (others => '0');
  signal fsm_seu_r    : std_logic := '0';

  -- Synchronous RAM port signals
  signal ram_en_s     : std_logic;
  signal ram_we_s     : std_logic_vector(3 downto 0);
  signal ram_addr_s   : std_logic_vector(G_ADDR_WIDTH - 1 downto 0);
  signal ram_wdata_s  : std_logic_vector(31 downto 0);

  attribute syn_encoding   : string;
  attribute fsm_encoding   : string;
  attribute fsm_safe_state : string;
  attribute syn_encoding   of state_r : signal is "safe,onehot";
  attribute fsm_encoding   of state_r : signal is "one_hot";
  attribute fsm_safe_state of state_r : signal is "default_state";

begin

  -- Open-tier FT status tie-offs
  scrub_active_o <= '0';
  ecc_ce_pulse_o <= '0';
  ecc_ue_pulse_o <= '0';
  fsm_seu_err_o  <= fsm_seu_r;

  -- AXI4-Lite handshake outputs
  s_axil_o.awready <= '1' when (state_r = ST_IDLE and aw_seen_r = '0') else '0';
  s_axil_o.wready  <= '1' when (state_r = ST_IDLE and w_seen_r  = '0') else '0';
  s_axil_o.arready <= '1' when (state_r = ST_IDLE and aw_seen_r = '0' and w_seen_r = '0' and s_axil_i.awvalid = '0') else '0';
  s_axil_o.bvalid  <= '1' when (state_r = ST_RESP and is_wr_r = '1') else '0';
  s_axil_o.bresp   <= c_axi4lite_resp_okay;
  s_axil_o.rvalid  <= '1' when (state_r = ST_RESP and is_wr_r = '0') else '0';
  s_axil_o.rdata   <= ram_dout_r;
  s_axil_o.rresp   <= c_axi4lite_resp_okay;

  -- Combinational RAM port drive from AXI4-Lite handshake
  p_ram_ctrl : process(state_r, aw_seen_r, w_seen_r, aw_addr_r, w_data_r, w_strb_r, s_axil_i)
    variable v_aw_ok : boolean;
    variable v_w_ok  : boolean;
    variable v_addr  : std_logic_vector(G_ADDR_WIDTH - 1 downto 0);
    variable v_wdata : std_logic_vector(31 downto 0);
    variable v_wstrb : std_logic_vector(3 downto 0);
  begin
    ram_en_s    <= '0';
    ram_we_s    <= (others => '0');
    ram_addr_s  <= aw_addr_r;
    ram_wdata_s <= w_data_r;

    if state_r = ST_IDLE then
      v_aw_ok := (aw_seen_r = '1') or (s_axil_i.awvalid = '1');
      v_w_ok  := (w_seen_r = '1') or (s_axil_i.wvalid = '1');

      if aw_seen_r = '1' then
        v_addr := aw_addr_r;
      else
        v_addr := s_axil_i.awaddr(G_ADDR_WIDTH + 1 downto 2);
      end if;

      if w_seen_r = '1' then
        v_wdata := w_data_r;
        v_wstrb := w_strb_r;
      else
        v_wdata := s_axil_i.wdata;
        v_wstrb := s_axil_i.wstrb;
      end if;

      if v_aw_ok and v_w_ok then
        ram_en_s    <= '1';
        ram_we_s    <= v_wstrb;
        ram_addr_s  <= v_addr;
        ram_wdata_s <= v_wdata;
      elsif (s_axil_i.arvalid = '1') and (not v_aw_ok) and (not v_w_ok) then
        ram_en_s   <= '1';
        ram_we_s   <= (others => '0');
        ram_addr_s <= s_axil_i.araddr(G_ADDR_WIDTH + 1 downto 2);
      end if;
    end if;
  end process p_ram_ctrl;

  -- Textbook synchronous byte-write-enable Block RAM (no reset on memory array/output)
  p_ram : process(clk_i)
  begin
    if rising_edge(clk_i) then
      if ram_en_s = '1' then
        if ram_we_s /= "0000" then
          for b in 0 to 3 loop
            if ram_we_s(b) = '1' then
              mem_ram(to_integer(unsigned(ram_addr_s)))(8 * b + 7 downto 8 * b) <=
                ram_wdata_s(8 * b + 7 downto 8 * b);
            end if;
          end loop;
        else
          ram_dout_r <= mem_ram(to_integer(unsigned(ram_addr_s)));
        end if;
      end if;
    end if;
  end process p_ram;

  -- Safe One-Hot AXI4-Lite Control FSM
  p_fsm : process(clk_i)
    variable v_aw_now : std_logic;
    variable v_w_now  : std_logic;
  begin
    if rising_edge(clk_i) then
      if rst_n_i = '0' then
        state_r   <= ST_IDLE;
        is_wr_r   <= '0';
        aw_seen_r <= '0';
        w_seen_r  <= '0';
        aw_addr_r <= (others => '0');
        w_data_r  <= (others => '0');
        w_strb_r  <= (others => '0');
        fsm_seu_r <= '0';
      else
        fsm_seu_r <= '0';

        case state_r is
          when ST_IDLE =>
            v_aw_now := aw_seen_r;
            v_w_now  := w_seen_r;

            if s_axil_i.awvalid = '1' and aw_seen_r = '0' then
              aw_addr_r <= s_axil_i.awaddr(G_ADDR_WIDTH + 1 downto 2);
              aw_seen_r <= '1';
              v_aw_now  := '1';
            end if;

            if s_axil_i.wvalid = '1' and w_seen_r = '0' then
              w_data_r <= s_axil_i.wdata;
              w_strb_r <= s_axil_i.wstrb;
              w_seen_r <= '1';
              v_w_now  := '1';
            end if;

            if v_aw_now = '1' and v_w_now = '1' then
              -- Write commits to synchronous BRAM on this rising edge
              aw_seen_r <= '0';
              w_seen_r  <= '0';
              is_wr_r   <= '1';
              state_r   <= ST_RESP;
            elsif s_axil_i.arvalid = '1' and v_aw_now = '0' and v_w_now = '0' then
              -- Read latches ram_dout_r on this rising edge; ready next cycle
              is_wr_r <= '0';
              state_r <= ST_RESP;
            end if;

          when ST_RD_WAIT =>
            -- Reserved state for optional extra read pipeline cycle
            state_r <= ST_RESP;

          when ST_RESP =>
            if is_wr_r = '1' then
              if s_axil_i.bready = '1' then
                state_r <= ST_IDLE;
              end if;
            else
              if s_axil_i.rready = '1' then
                state_r <= ST_IDLE;
              end if;
            end if;

          when others =>
            -- Safe recovery to IDLE on SEU-induced illegal state encoding
            state_r   <= ST_IDLE;
            aw_seen_r <= '0';
            w_seen_r  <= '0';
            fsm_seu_r <= '1';
        end case;
      end if;
    end if;
  end process p_fsm;

end architecture rtl;
