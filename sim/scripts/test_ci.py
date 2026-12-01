# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
import os
from pathlib import Path
import shlex
import unittest
from unittest.mock import patch
import ci


class ExecutableSelection(unittest.TestCase):
    def test_limits_uses_selected_executable(self):
        with patch.dict(os.environ, {"G2CORE_SIM": "custom build/g2core-sim"}):
            commands = ci.commands(Path("results"), 6)
        limits = commands["limits"]
        template = limits[limits.index("--sim") + 1]
        self.assertEqual(shlex.split(template)[0], str(Path("custom build/g2core-sim").resolve()))
