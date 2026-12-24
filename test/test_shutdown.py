"""Both nodes must exit cleanly, so launch does not report a normal stop as a crash."""

import signal
import subprocess
import sys
import time

import pytest
from conftest import ROOT


@pytest.mark.parametrize("script", ["cmd_vel_filter.py", "odometry_node.py"])
@pytest.mark.parametrize("stop_signal", [signal.SIGINT, signal.SIGTERM])
def test_exits_cleanly(script, stop_signal):
    process = subprocess.Popen(
        [sys.executable, str(ROOT / "src" / script)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    time.sleep(2)
    process.send_signal(stop_signal)
    output, _ = process.communicate(timeout=10)
    assert "Traceback" not in output, output
    assert process.returncode == 0
