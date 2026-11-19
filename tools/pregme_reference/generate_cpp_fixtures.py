"""把冻结的 M2 ESO CSV 转换为确定性的 C++ constexpr 黄金夹具。"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Mapping, Sequence

from .equations import load_paper_default, paper_default_sha256


REPO_ROOT = Path(__file__).resolve().parents[2]
PAPER_SHA256 = "6f7559bad4f0f3e28a81b2cbfa0d552bc51c8b024d6b509a1bb0bd7780b2bf8b"
STATUS_VALUES = {
    "initialized": 0,
    "integrated": 1,
    "duplicate": 2,
    "invalid_zero_timestamp": 3,
    "timestamp_regression": 4,
    "dt_out_of_range": 5,
    "nonfinite_input": 6,
    "needs_reset": 7,
}


@dataclass(frozen=True)
class DatasetSpec:
    stem: str
    symbol: str
    y_prefix: str
    u_prefix: str
    h_prefix: str
    innovation_prefix: str
    disturbance_prefix: str
    formula: str


DATASETS = (
    DatasetSpec(
        stem="position_eso_v1",
        symbol="PositionEso",
        y_prefix="velocity_ned_m_s",
        u_prefix="known_acceleration_ned_m_s2",
        h_prefix="h_v_ned_m_s",
        innovation_prefix="innovation_ned_m_s",
        disturbance_prefix="disturbance_hat_ned_m_s2",
        formula="论文式 (3)(7)",
    ),
    DatasetSpec(
        stem="attitude_eso_v1",
        symbol="AttitudeEso",
        y_prefix="angular_velocity_frd_rad_s",
        u_prefix="known_angular_acceleration_frd_rad_s2",
        h_prefix="h_omega_frd_rad_s",
        innovation_prefix="innovation_frd_rad_s",
        disturbance_prefix="disturbance_hat_frd_rad_s2",
        formula="论文式 (3)(13)(14)",
    ),
)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _vector(row: Mapping[str, str], prefix: str) -> List[float]:
    return [float(row[f"{prefix}_{axis}"]) for axis in "xyz"]


def _float(value: float) -> str:
    return repr(float(value))


def _array(values: Iterable[float]) -> str:
    return "{" + ", ".join(_float(value) for value in values) + "}"


def _load_rows(csv_path: Path, manifest: Mapping[str, object], spec: DatasetSpec):
    expected_columns = list(manifest["columns"])
    with csv_path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != expected_columns:
            raise ValueError(f"{csv_path} 列定义与 manifest 不一致")
        rows = list(reader)
    if len(rows) != int(manifest["sample_count"]):
        raise ValueError(f"{csv_path} 样本数与 manifest 不一致")

    required = ["timestamp_us", "status", "integrated"]
    for prefix in (
        spec.y_prefix,
        spec.u_prefix,
        spec.h_prefix,
        spec.innovation_prefix,
        spec.disturbance_prefix,
    ):
        required.extend(f"{prefix}_{axis}" for axis in "xyz")
    missing = [column for column in required if column not in expected_columns]
    if missing:
        raise ValueError(f"{csv_path} 缺少列：{missing}")
    return rows


def _parameter_values(spec: DatasetSpec, manifest: Mapping[str, object]):
    paper = load_paper_default()
    channel = paper.position if spec.symbol == "PositionEso" else paper.attitude
    parameters = manifest["parameters"]
    return {
        "alpha": channel.eso.alpha,
        "epsilon": channel.eso.epsilon,
        "w": paper.variable_gain.w,
        "d": paper.variable_gain.d,
        "minimum_period_s": float(parameters["minimum_period_s"]),
        "maximum_period_s": float(parameters["maximum_period_s"]),
    }


def _render_header(
    spec: DatasetSpec,
    rows: Sequence[Mapping[str, str]],
    manifest: Mapping[str, object],
    csv_hash: str,
) -> str:
    prefix = f"k{spec.symbol}"
    values = _parameter_values(spec, manifest)
    watermark = manifest["fixture"]["watermark"]
    lines = [
        "#pragma once",
        "",
        "#include <cstddef>",
        "#include <cstdint>",
        "",
        "// 本文件由 generate_cpp_fixtures.py 生成；禁止手工修改。",
        f"// {spec.formula}；{watermark}",
        "namespace pregme::test_data",
        "{",
        "",
        "#ifndef PREGME_CORE_TEST_ESO_GOLDEN_SAMPLE_DEFINED",
        "#define PREGME_CORE_TEST_ESO_GOLDEN_SAMPLE_DEFINED",
        "struct EsoGoldenSample {",
        "  std::uint64_t timestamp_us;",
        "  double y[3];",
        "  double u[3];",
        "  double h[3];",
        "  double innovation[3];",
        "  double disturbance_hat[3];",
        "  std::uint8_t status;",
        "  bool integrated;",
        "};",
        "#endif",
        "",
        f'inline constexpr char {prefix}PaperSha256[] = "{PAPER_SHA256}";',
        f'inline constexpr char {prefix}CsvSha256[] = "{csv_hash}";',
        f'inline constexpr char {prefix}FixtureWatermark[] = "{watermark}";',
        f'inline constexpr char {prefix}Formula[] = "{spec.formula}";',
        f"inline constexpr double {prefix}Alpha[3] = {_array(values['alpha'])};",
        f"inline constexpr double {prefix}Epsilon[3] = {_array(values['epsilon'])};",
        f"inline constexpr double {prefix}W = {_float(values['w'])};",
        f"inline constexpr double {prefix}D = {_float(values['d'])};",
        f"inline constexpr double {prefix}MinimumPeriodS = {_float(values['minimum_period_s'])};",
        f"inline constexpr double {prefix}MaximumPeriodS = {_float(values['maximum_period_s'])};",
        "",
        f"inline constexpr EsoGoldenSample {prefix}Samples[] = {{",
    ]
    for row in rows:
        status = row["status"]
        if status not in STATUS_VALUES:
            raise ValueError(f"未知 ESO 状态：{status}")
        integrated = row["integrated"]
        if integrated not in ("0", "1"):
            raise ValueError(f"非法 integrated 值：{integrated}")
        lines.append(
            "  {"
            + f"{int(row['timestamp_us'])}ULL, "
            + f"{_array(_vector(row, spec.y_prefix))}, "
            + f"{_array(_vector(row, spec.u_prefix))}, "
            + f"{_array(_vector(row, spec.h_prefix))}, "
            + f"{_array(_vector(row, spec.innovation_prefix))}, "
            + f"{_array(_vector(row, spec.disturbance_prefix))}, "
            + f"{STATUS_VALUES[status]}, {'true' if integrated == '1' else 'false'}"
            + "},"
        )
    lines.extend(
        [
            "};",
            f"inline constexpr std::size_t {prefix}SampleCount =",
            f"  sizeof({prefix}Samples) / sizeof({prefix}Samples[0]);",
            "",
            "}  // namespace pregme::test_data",
            "",
        ]
    )
    return "\n".join(lines)


def generate(data_dir: Path, output_dir: Path) -> List[Path]:
    if paper_default_sha256() != PAPER_SHA256:
        raise ValueError("config/paper_default.yaml SHA-256 与冻结锚点不一致")
    output_dir.mkdir(parents=True, exist_ok=True)
    outputs = []
    for spec in DATASETS:
        csv_path = data_dir / f"{spec.stem}.csv"
        manifest_path = data_dir / f"{spec.stem}_manifest.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        csv_hash = _sha256(csv_path)
        if csv_hash != manifest["csv_sha256"]:
            raise ValueError(f"{csv_path} SHA-256 与 manifest 不一致")
        if manifest["paper"]["paper_default_sha256"] != PAPER_SHA256:
            raise ValueError(f"{manifest_path} 的论文参数锚点不一致")
        rows = _load_rows(csv_path, manifest, spec)
        output = output_dir / f"{spec.stem.replace('_v1', '')}_golden.hpp"
        output.write_text(
            _render_header(spec, rows, manifest, csv_hash), encoding="utf-8", newline="\n"
        )
        outputs.append(output)
    return outputs


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=REPO_ROOT / "test/pregme/data")
    parser.add_argument(
        "--output-dir", type=Path, default=REPO_ROOT / "src/pregme_core/test/data"
    )
    arguments = parser.parse_args()
    for output in generate(arguments.data_dir, arguments.output_dir):
        print(output)


if __name__ == "__main__":
    main()
