# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Put the test tools (the sim/tools submodule) on the import path for the tests that live with the firmware."""
from pathlib import Path
import sys

TOOLS = Path(__file__).resolve().parents[1] / "tools" / "check"
if not (TOOLS / "recordings.py").is_file():
    raise ImportError("sim/tools is empty: run `git submodule update --init sim/tools`")
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))
