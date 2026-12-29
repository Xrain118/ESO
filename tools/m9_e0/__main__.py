"""Analyse an M9-E0 session, a standalone SQLite3 rosbag directory, or one ULog."""

import argparse
from pathlib import Path
import sqlite3

from tools.calibration.common import check, load
from . import data
from .alignment import align
from .review import analyse
from .report import report


def run(source, out, ulog=None, params=None, notes=None):
    source = source.resolve(strict=True)
    out = out.resolve()
    check(not out.exists(), "输出目录已存在，必须使用新路径")
    if source.name == "manifest.json":
        source = source.parent
    if source.is_dir():
        check(not out.is_relative_to(source), "报告必须与原件分目录保存")
    manifest = {}
    ros = {}
    ul = {}
    q = dict(problems=[], dual_clock=False)
    resources = []
    events = []
    if source.suffix.lower() == ".ulg" and source.is_file():
        check(not ulog, "一次只能指定一个 ULog")
        ulog = source
        manifest = dict(source="historical", session_id=source.name)
    else:
        check(source.is_dir(), "请输入会话、清单、bag 目录或 ULog")
        root = source
        folder = root / "raw/rosbag"
        if not folder.exists():
            folder = source
            if (source.parent.parent / "manifest.json").is_file() and source.name == "rosbag":
                root = source.parent.parent
        check(not out.is_relative_to(root), "报告需与原件隔离")
        verified = data.verify(root)
        manifest_path = root / "manifest.json"
        if manifest_path.exists():
            manifest = load(manifest_path)
            check(manifest.get("state") != "BOOT", "未收尾会话，先执行检查或副本恢复")
            if verified:
                expected = {manifest_path}
                for name, metadata in manifest["files"].items():
                    target = root / name
                    check(
                        not target.is_symlink()
                        and verified.get(target) == metadata["sha256"]
                        and target.stat().st_size == metadata["size"],
                        "文件清单不匹配 " + name,
                    )
                    expected.add(target)
                check(set(verified) == expected, "封存清单覆盖不符")
        if not verified:
            q["problems"].append("缺原件 SHA-256 清单")
        receipts = root / "diagnostics/receipts.csv"
        q["dual_clock"] = receipts.exists()
        ros, dbs = data.bag(folder, receipts, q["problems"])
        q["inputs"] = {str(p.relative_to(root)): v for p, v in verified.items()}
        for p in dbs + [
            folder / "metadata.yaml",
            receipts,
            root / "diagnostics/resources.jsonl",
            root / "events/events.jsonl",
        ]:
            if p.is_file() and p not in verified:
                check(not verified, "输入未纳入原件清单 " + p.name)
                q["inputs"][str(p.relative_to(root))] = data.digest(p)
        for topic, meta in manifest.get("topics", {}).items():
            check(
                len(ros.get(data.short(topic), {}).get("timestamp", [])) == meta["count"],
                "话题计数不符 " + topic,
            )
        if manifest.get("topics"):
            q["recorded_flags"] = {name: r["errors"] for name, r in manifest["topics"].items()}
        events = data.jsonl(root / "events/events.jsonl")
        resources = data.jsonl(root / "diagnostics/resources.jsonl")
        if ulog is None:
            found = list((root / "raw/ulog").glob("*.ulg"))
            if len(found) == 1:
                ulog = found[0]
            elif len(found) > 1:
                q["problems"].append("存在多个 ULog，未自动选择，请指定 --ulog")
    if ulog:
        ul, q["ulog"] = data.ulog(ulog)
        if q["ulog"]["corrupt"] or q["ulog"]["dropouts_ms"]:
            q["problems"].append("ULog 损坏或含日志丢失段")
    for key, path in [("params", params), ("notes", notes)]:
        if path:
            q[key] = data.attachment(path)
    q["alignment"] = align(ros.get(data.S, {}) if q["dual_clock"] else {}, ul.get(data.S, {}))
    s, events, plots = analyse(ros, ul, manifest, resources, events, q)
    out.mkdir(parents=True)
    report(out, s, q, events, plots)
    return s, q


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--out", type=Path, required=True, help="全新输出路径")
    for key in ("ulog", "params", "notes"):
        parser.add_argument("--" + key, type=Path)
    args = parser.parse_args()
    try:
        s, q = run(**vars(args))
    except (ValueError, KeyError, OSError, sqlite3.Error, ImportError) as exc:
        parser.exit(2, f"无法完成分析，原件未修改。{exc}\n")
    print(
        f"{args.out/'index.html'}　{s['plot_count']} 图　ROS {q['decoded']} 帧　{q['alignment']['status']}"
    )
    for problem in q["problems"]:
        print("需复核　" + problem)


if __name__ == "__main__":
    main()
