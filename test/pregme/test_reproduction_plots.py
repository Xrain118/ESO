"""M2 T06 统一复现图的格式、水印、哈希与确定性测试。"""

import hashlib
import json
from pathlib import Path
import struct

import pytest

from tools.pregme_reference.plot_reproduction import FIGURE_STEMS
from tools.pregme_reference.plot_reproduction import WATERMARK
from tools.pregme_reference.plot_reproduction import generate_reproduction_plots


REPO_ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def figures(tmp_path_factory, closed_loop_dir):
    output_dir = tmp_path_factory.mktemp("figures")
    generate_reproduction_plots(closed_loop_dir, output_dir)
    return output_dir


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _png_dimensions(path):
    header = path.read_bytes()[:24]
    assert header[:8] == b"\x89PNG\r\n\x1a\n"
    assert header[12:16] == b"IHDR"
    return struct.unpack(">II", header[16:24])


def test_m2_fig_01_all_png_and_svg_assets_exist_with_fixed_canvas(figures):
    for stem in FIGURE_STEMS:
        png = figures / f"{stem}.png"
        svg = figures / f"{stem}.svg"
        assert png.is_file() and svg.is_file()
        assert _png_dimensions(png) == (1800, 900)
        svg_text = svg.read_text(encoding="utf-8")
        assert "viewBox=\"0 0 864 432\"" in svg_text


def test_m2_fig_02_every_figure_carries_both_explicit_watermarks(figures):
    manifest = json.loads((figures / "m2_plot_manifest.json").read_text(encoding="utf-8"))
    fixture_watermark = "FIXTURE:m2_fixture_v1:964ca70ac47d"
    assert manifest["watermarks"] == [WATERMARK, fixture_watermark]
    for stem in FIGURE_STEMS:
        svg_text = (figures / f"{stem}.svg").read_text(encoding="utf-8")
        assert WATERMARK in svg_text
        assert fixture_watermark in svg_text


def test_m2_fig_03_manifest_hashes_all_sources_data_and_assets(figures, closed_loop_dir):
    manifest = json.loads((figures / "m2_plot_manifest.json").read_text(encoding="utf-8"))
    expected_sources = {
        "plot_reproduction": REPO_ROOT / "tools/pregme_reference/plot_reproduction.py",
        "closed_loop_manifest": closed_loop_dir / "closed_loop_v1_manifest.json",
        "closed_loop_position": closed_loop_dir / "closed_loop_position_v1.csv",
        "closed_loop_attitude": closed_loop_dir / "closed_loop_attitude_v1.csv",
    }
    for name, path in expected_sources.items():
        assert manifest["source_sha256"][name] == _sha256(path)
    assert set(manifest["assets_sha256"]) == {
        f"{stem}.{extension}"
        for stem in FIGURE_STEMS
        for extension in ("png", "svg")
    }
    for filename, expected_hash in manifest["assets_sha256"].items():
        assert _sha256(figures / filename) == expected_hash
    assert manifest["backend"].lower() == "agg"
    assert manifest["pixel_size"] == [1800, 900]


def test_m2_fig_04_plot_regeneration_is_byte_identical(tmp_path, figures, closed_loop_dir):
    output_dir = tmp_path / "figures"
    generated_manifest = generate_reproduction_plots(closed_loop_dir, output_dir)
    assert generated_manifest.read_bytes() == (figures / "m2_plot_manifest.json").read_bytes()
    for stem in FIGURE_STEMS:
        for extension in ("png", "svg"):
            assert (output_dir / f"{stem}.{extension}").read_bytes() == (
                figures / f"{stem}.{extension}"
            ).read_bytes()
