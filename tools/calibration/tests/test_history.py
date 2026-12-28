"""Reproduce historical results from selected members only. Never extract over an archive."""

import tarfile

import numpy as np
import pytest

from tools.calibration import logs, streams
from tools.calibration.__main__ import simulation
from tools.calibration.common import HOME, ROOT, sha

ARCHIVE = HOME / "ESO-artifacts/simple-quadcopter-20261130/docs/evidence"


def member(tar, name, target, digest):
    with tarfile.open(ARCHIVE / tar, "r:gz") as arc, target.open("xb") as f:
        f.write(arc.extractfile(name).read())
    assert sha(target) == digest


def test_x500_rosbag(tmp_path):
    bag = tmp_path / "dds"
    bag.mkdir()
    for name, digest in [
        ("dds_0.db3", "b7bab418d8972fcb0b363235186bd5bdfd1acbfc32887b36c7a94f11508d4eea"),
        ("metadata.yaml", "2bd520ec931b39254a6f7f413cab5fc44f6ac700ae4cd2c595f468e5d1aab994"),
    ]:
        member("t10/x500-t10.tar.gz", "dds/" + name, bag / name, digest)
    h, mark = simulation()
    window = (42964000, 54964000)
    result = logs.analyze(
        streams.stream(bag, True), h, tmp_path, window, tau=[0.0125, 0.025], watermark=mark
    )
    assert result["status_comparisons"] > 10000 and result["hover_n"] > 1000
    assert abs(result["thrust_n_per_unit"] - h["thrust_n_per_unit"]) < 0.1
    a = np.genfromtxt(tmp_path / "allocator.csv", delimiter=",", skip_header=1)
    hover = a[(a[:, 0] >= window[0]) & (a[:, 0] < window[1])]
    assert np.max(abs(hover[:, 1:7])) < 0.001 and not hover[:, 7].any()


def test_x500_ulg_and_external_wrench(tmp_path):
    log = tmp_path / "sim.ulg"
    wrench = tmp_path / "wrench.csv"
    tar = "g5_v2_20261128/flights-1301.tar.gz"
    member(
        tar,
        "flights/1301/0/px4/log/2026-11-28/04_18_28.ulg",
        log,
        "407683e2df5e43ce58ac2382b8f1cc6f5f2cb4d5ffc44107735186c047c3cf5d",
    )
    member(
        tar,
        "flights/1301/0/wrench_audit.csv",
        wrench,
        "c068ec778c685b627924181bf92f35c924937335bf276d288914962c6fcaddea",
    )
    h, _ = simulation()
    r = logs.analyze(streams.stream(log), h, tmp_path, tau=[0.0125, 0.025])
    assert r["pairs"] > 1000 and r["correlation"] and r["hover_h"] is None
    out = tmp_path / "external"
    out.mkdir()
    assert logs.existing_csv(wrench, h, out)["pairs"] == 0


@pytest.mark.parametrize("channel", ["position", "attitude"])
def test_old_si_csv(tmp_path, channel):
    path = ROOT / f"test/pregme/data/{channel}_eso_v1.csv"
    assert logs.existing_csv(path, simulation()[0], tmp_path)["pairs"] > 100
