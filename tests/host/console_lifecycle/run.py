#!/usr/bin/env python3
"""Compile unchanged production console input/lifecycle bodies against host leaves."""

import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "harness"))
from c_extract import console_sources, console_unit

ROOT = Path(os.environ.get("SOURCE_ROOT", HERE.parents[2]))
sources = console_sources(ROOT, relay=True)

with tempfile.TemporaryDirectory(prefix="receiver-console-lifecycle-") as directory:
    temporary = Path(directory)
    (temporary / "production.inc").write_text(console_unit(sources, "console.c"))
    binary = temporary / "console-lifecycle"
    subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
        "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
        "-g", "-O1", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        "-fno-pie", "-no-pie", "-I", str(temporary), "-I", str(ROOT / "src"),
        str(HERE / "test_console.c"), "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)
