"""Provide the additional versioned Abseil libraries required by the RoboStack bridge."""

import hashlib
import subprocess
import urllib.request
from pathlib import Path

pkg = "libabseil-20260526.0-cxx17_hbb87c76_4.conda"
out = Path(".deps") / pkg
urllib.request.urlretrieve(
    "https://conda.anaconda.org/conda-forge/linux-64/" + pkg, out
)
if (
    hashlib.sha256(out.read_bytes()).hexdigest()
    != "f166aba5880bfca9c56d06b8d199049ec0e7dfa896880dff422055a5d471ef41"
):
    raise ValueError("bad checksum")
subprocess.run(
    [".deps/bin/micromamba", "package", "extract", out, ".deps/bridge-libs"], check=True
)
