"""Both nodes must exit cleanly, so launch does not report a normal stop as a crash."""

import signal
import subprocess
import sys
import time

import pytest
from conftest import ROOT


@pytest.mark.parametrize("script", ["cmd_vel_filter.py", "odometry_node.py"])
@pytest.mark.parametrize(
    "stop_signals",
    [
        [signal.SIGINT],
        [signal.SIGTERM],
        # Ctrl-C on ros2 launch reaches the nodes from the terminal and from launch.
        [signal.SIGINT, signal.SIGINT],
    ],
)
def test_exits_cleanly(script, stop_signals):
    process = subprocess.Popen(
        [sys.executable, str(ROOT / "src" / script)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    time.sleep(2)
    for stop_signal in stop_signals:
        process.send_signal(stop_signal)
        time.sleep(0.003)
    output, _ = process.communicate(timeout=10)
    assert "Traceback" not in output, output
    assert process.returncode == 0
