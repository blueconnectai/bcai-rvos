"""
Shared GHDL + cocotb 2.1.0 environment helper for Windows/Linux portability.
Note: cocotb 2.1.0's Runner._set_env_common() calls `self.env.update(os.environ)`
and sets `self.env["PYTHONPATH"] = os.pathsep.join(sys.path)` AFTER merging
`extra_env`. Therefore we must update `os.environ["PATH"]` and `sys.path`
directly so GHDL's `lib/libghdlvpi.dll`, cocotb's `libs/gpi.dll`, and
Python 3.12's DLL are resolvable by `ghdl -r --vpi=...` on Windows.
"""

from __future__ import annotations

import os
import shutil
import sys
from pathlib import Path

import cocotb_tools.config as cocotb_config


def configure_ghdl_cocotb_env(tb_dir: Path) -> None:
    tb_str = str(tb_dir.resolve())
    if tb_str not in sys.path:
        sys.path.insert(0, tb_str)

    path_prepend: list[str] = [
        str(cocotb_config.libs_dir),
        str(Path(sys.base_prefix)),
    ]
    ghdl_bin = shutil.which("ghdl")
    if ghdl_bin:
        ghdl_root = Path(ghdl_bin).resolve().parent.parent
        for sub in ("lib", "bin"):
            d = ghdl_root / sub
            if d.is_dir():
                path_prepend.append(str(d))

    current_entries = [p for p in os.environ.get("PATH", "").split(os.pathsep) if p]
    new_entries: list[str] = []
    seen: set[str] = set()
    for p in path_prepend + current_entries:
        norm = os.path.normcase(os.path.normpath(p))
        if norm not in seen:
            seen.add(norm)
            new_entries.append(p)
    os.environ["PATH"] = os.pathsep.join(new_entries)
