import subprocess
import sys
import time

import pytest

from tools.probe_process import run_pumped


def test_parameter_write_keeps_probe_callbacks_running():
    ticks = []

    def pump():
        ticks.append(time.monotonic())
        time.sleep(0.001)

    run_pumped([sys.executable, "-c", "import time; time.sleep(0.08)"], pump)
    assert len(ticks) > 5
    assert ticks[-1] - ticks[0] >= 0.06


def test_parameter_failure_is_not_accepted():
    with pytest.raises(subprocess.CalledProcessError) as error:
        run_pumped([sys.executable, "-c", "raise SystemExit(7)"], lambda: time.sleep(0.001))
    assert error.value.returncode == 7


def test_parameter_timeout_stops_the_owned_child():
    with pytest.raises(subprocess.TimeoutExpired):
        run_pumped([sys.executable, "-c", "import time; time.sleep(30)"],
                   lambda: time.sleep(0.001), timeout=0.05)
