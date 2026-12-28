#!/usr/bin/env python3
"""This export's golden check: P6c's check (``../../2026-12-22_p6c_stand_net/export/check_export.py``, which says what it
does and needs), on the files in this folder.

  python check_export.py            # from anywhere; exit code 0 = PASS
"""
import importlib.util
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location(
    "p6c_check_export", HERE.parents[1] / "2026-12-22_p6c_stand_net/export/check_export.py")
check = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(check)

if __name__ == "__main__":
    sys.exit(check.main(HERE))
