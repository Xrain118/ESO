"""Smoke-test the configured full-controller object, even without a PX4 connection."""
import signal
import subprocess
import sys


process = subprocess.Popen(
    [sys.argv[1], "--ros-args", "--params-file", sys.argv[2]],
    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
)
try:
    output, _ = process.communicate(timeout=2)
except subprocess.TimeoutExpired:
    process.send_signal(signal.SIGINT)
    output, _ = process.communicate(timeout=5)
    assert process.returncode == 0, output
else:
    raise AssertionError(f"Configured full controller exited at startup ({process.returncode}): {output}")
