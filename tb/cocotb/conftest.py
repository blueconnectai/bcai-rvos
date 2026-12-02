"""Pytest session hook to configure GHDL + cocotb 2.1.0 DLL/module search paths."""

import sys
from pathlib import Path

_TB_DIR = Path(__file__).resolve().parent
if str(_TB_DIR) not in sys.path:
    sys.path.insert(0, str(_TB_DIR))

from ghdl_env import configure_ghdl_cocotb_env  # noqa: E402

configure_ghdl_cocotb_env(_TB_DIR)
