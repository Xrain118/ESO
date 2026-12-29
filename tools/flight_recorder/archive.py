"""Immutable session evidence, integrity checks and copy-only salvage."""

from contextlib import closing, contextmanager
from datetime import datetime, timezone
import csv
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import sqlite3
import subprocess
import sys
import tempfile
import uuid

import yaml

from .topics import CORE, EVENT, TOPICS, classes, definitions

BASE = Path(__file__).resolve().parents[2]
DEFAULT = BASE / "config/flight_recorder.json"
RECEIPTS = "diagnostics/receipts.csv"
FIELDS = (
    "seq",
    "topic",
    "wall_ns",
    "mono_ns",
    "timestamp",
    "timestamp_sample",
    "source_timestamp",
    "received_timestamp",
    "publication_sequence_number",
    "reception_sequence_number",
    "publisher_gid",
    "quality",
)
SUMS = "SHA256SUMS.txt"


def load_config(path=DEFAULT):
    return json.loads(Path(path).read_text())


def validate(cfg):
    if (
        cfg.keys() != load_config().keys()
        or cfg["source"] not in ("board", "synthetic", "historical")
        or cfg["mode"] != 0
        or cfg["enable_control_output"] is not False
    ):
        raise ValueError("仅支持固定 Mode 0 只读配置")
    aircraft = cfg["aircraft_id"]
    if (
        not aircraft
        or not all(c.isalnum() or c in "_-" for c in aircraft)
        or not Path(cfg["root"]).is_absolute()
    ):
        raise ValueError("数据根目录须为绝对路径，机体号仅允许字母、数字、_ 和 -")
    bounds = {
        "queue_size": (1, 65536),
        "depth": (1, 1024),
        "split_bytes": (100000, 2**40),
        "min_free_bytes": (1, 2**63 - 1),
    }
    for key, (low, high) in bounds.items():
        if type(cfg[key]) is not int or not low <= cfg[key] <= high:
            raise ValueError("配置超出范围 " + key)
    if cfg["source"] == "board" and cfg["min_free_bytes"] < 256 * 1024**2:
        raise ValueError("板端至少保留 256 MiB")


def disk_check(cfg):
    root = Path(cfg["root"])
    p = next(p for p in (root, *root.parents) if p.exists())
    if not p.is_dir() or not os.access(p, os.W_OK | os.X_OK):
        raise PermissionError(str(p))
    free = shutil.disk_usage(p).free
    if free <= cfg["min_free_bytes"]:
        raise OSError(f"磁盘剩余 {free} B 已达到保留线")
    return free


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024**2), b""):
            h.update(block)
    return h.hexdigest()


def atomic(path, value):
    tmp = path.with_name("." + path.name + ".tmp")
    with tmp.open("w") as f:
        f.write(
            value
            if isinstance(value, str)
            else json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        )
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    fd = os.open(path.parent, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def identity():
    if (BASE / "revision.json").exists():
        return load_config(BASE / "revision.json")
    try:

        def git(*args):
            return (
                subprocess.check_output(
                    ["git", "--no-optional-locks", *args],
                    cwd=BASE,
                    stderr=subprocess.DEVNULL,
                    timeout=5,
                )
                .decode()
                .strip()
            )

        return dict(
            head=git("rev-parse", "HEAD"),
            branch=git("branch", "--show-current"),
            status=git("status", "--porcelain"),
        )
    except (OSError, subprocess.SubprocessError):
        return None


def create_session(cfg, start):
    sid = (
        datetime.fromtimestamp(start / 1e9, timezone.utc).strftime("%Y%m%dT%H%M%SZ_")
        + uuid.uuid4().hex
    )
    path = Path(cfg["root"]) / cfg["aircraft_id"] / sid
    path.mkdir(parents=True, mode=0o700, exist_ok=False)
    for d in ("raw/ulog", "metadata/messages", "diagnostics", "events", "analysis"):
        (path / d).mkdir(parents=True)
    atomic(path / "manifest.json", dict(session_id=sid, state="BOOT", started_ns=start))
    atomic(path.parents[1] / ".latest.json", dict(path=str(path)))
    return path


def metadata(path, cfg):
    from ament_index_python.packages import get_package_share_directory as share
    import xml.etree.ElementTree as ET

    dest = path / "metadata"
    atomic(dest / "config.json", cfg)
    base = BASE / "config/px4_v118_readonly.yaml"
    params = yaml.safe_load(base.read_bytes())["pregme_control"]["ros__parameters"]
    if (
        params["mode"] != 0
        or params["enable_control_output"] is not False
        or params["use_sim_time"] is not False
    ):
        raise ValueError("只读基线与配置不符")
    shutil.copyfile(base, dest / "px4_v118_readonly.yaml")
    for kind, data in definitions().items():
        (dest / "messages" / (kind.split("/")[-1] + ".msg")).write_bytes(data)
    versions = {
        p: ET.parse(Path(share(p)) / "package.xml").findtext("version")
        for p in (
            "rosbag2_py",
            "rosbag2_storage_default_plugins",
            "px4_msgs",
            "eso_interfaces",
            "rclpy",
        )
    }
    programs = [Path(sys.executable), *Path(__file__).parent.glob("*.py")]
    if cfg["source"] == "board":
        programs += [
            Path(
                "/home/cat/ESO-onboard-v118/install/pregme_control/lib/pregme_control/pregme_control_node"
            ),
            Path("/home/cat/opt/micro-xrce-dds-agent-2.4.3/bin/MicroXRCEAgent"),
        ]
    atomic(
        dest / "software.json",
        dict(
            revision=identity(),
            platform=platform.platform(),
            python=sys.version,
            packages=versions,
            binary_files={str(p): sha(p) if p.is_file() else None for p in programs},
            ros={
                k: os.getenv(k)
                for k in ("ROS_DISTRO", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION")
            },
            px4_firmware_observed=None,
            qos_requested=dict(
                reliability="BEST_EFFORT",
                durability="VOLATILE",
                history="KEEP_LAST",
                depth=cfg["depth"],
            ),
            types=TOPICS,
        ),
    )
    atomic(
        dest / "notes.template.json",
        dict.fromkeys(
            "mass_kg battery motors propellers payload weather wind pilot time px4_params notes".split()
        ),
    )


def seal(path, manifest):
    files = {}
    for p in sorted(path.rglob("*")):
        name = str(p.relative_to(path))
        if p.is_file() and name not in ("manifest.json", SUMS):
            with p.open("rb") as f:
                os.fsync(f.fileno())
            files[name] = dict(size=p.stat().st_size, sha256=sha(p))
    manifest["files"] = files
    atomic(path / "manifest.json", manifest)
    atomic(
        path / SUMS,
        "".join(f"{v['sha256']}  {n}\n" for n, v in files.items())
        + f"{sha(path/'manifest.json')}  manifest.json\n",
    )


def volumes(path):
    return sorted(
        (path / "raw/rosbag").glob("rosbag_*.db3"), key=lambda p: int(p.stem.rsplit("_", 1)[1])
    )


def rows(db):
    return db.execute(
        "SELECT t.name,t.type,m.timestamp,m.data FROM messages m "
        "LEFT JOIN topics t ON t.id=m.topic_id ORDER BY m.id"
    )


def verify(path):
    """Check explicit inventory and each CDR against the receive-order index, without a DDS context."""
    from rclpy.serialization import deserialize_message

    definitions()
    types = classes()
    m = load_config(path / "manifest.json")
    if any(p.is_symlink() for p in path.rglob("*")):
        raise ValueError("会话含符号链接")
    if m.get("state") in ("BOOT", "ERROR") or m.get("source") == "recovery":
        raise ValueError("未正常收尾或为抢救副本 " + m["state"])
    files = m["files"]
    expected = {n: v["sha256"] for n, v in files.items()}
    expected["manifest.json"] = sha(path / "manifest.json")
    sums = (path / SUMS).read_text().splitlines()
    if len(sums) != len(expected) or set(sums) != {f"{v}  {n}" for n, v in expected.items()}:
        raise ValueError("SHA256SUMS 与清单不一致")
    for name, v in files.items():
        p = path / name
        if (
            not p.resolve().is_relative_to(path.resolve())
            or p.stat().st_size != v["size"]
            or sha(p) != v["sha256"]
        ):
            raise ValueError("文件大小或摘要不符 " + name)
    dbs = volumes(path)
    folder = path / "raw/rosbag"
    if set(folder.iterdir()) != set(dbs) | {folder / "metadata.yaml"}:
        raise ValueError("分卷目录有额外文件或未完成 WAL")
    required = {str(p.relative_to(path)) for p in dbs} | {
        "raw/rosbag/metadata.yaml",
        RECEIPTS,
        "events/events.jsonl",
        "diagnostics/resources.jsonl",
        "metadata/config.json",
        "metadata/software.json",
    }
    if not required <= files.keys():
        raise ValueError("封存清单缺文件")
    meta = yaml.safe_load((folder / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    if not dbs or [d.name for d in dbs] != meta["relative_file_paths"]:
        raise ValueError("分卷不符")
    if "diagnostics/graph.jsonl" in files:
        changes = set()
        with (path / "events/events.jsonl").open() as events:
            for line in events:
                record = json.loads(line)
                if record["kind"] == "graph":
                    changes.add(record["detail"]["sample"])
        seen = 0
        version = 0
        with (path / "diagnostics/graph.jsonl").open() as graph:
            for seen, line in enumerate(graph, 1):
                item = json.loads(line)
                if seen in changes:
                    version = seen
                if item["sample"] != seen or not version or item["last_change"] != version:
                    raise ValueError("图抽查序号与变化记录不符")
        if seen != m["graph_checks"] or any(i > seen for i in changes):
            raise ValueError("图抽查计数不符")
    counts = dict.fromkeys(TOPICS, 0)
    n = 0
    with (path / RECEIPTS).open() as f:
        index = csv.DictReader(f)
        if tuple(index.fieldnames or ()) != FIELDS:
            raise ValueError("接收索引字段不符")
        for p in dbs:
            with closing(sqlite3.connect(p.resolve().as_uri() + "?immutable=1", uri=True)) as db:
                if db.execute("PRAGMA quick_check").fetchall() != [("ok",)]:
                    raise ValueError("SQLite 结构异常 " + p.name)
                stored = db.execute("SELECT name,type,serialization_format FROM topics").fetchall()
                if sorted(stored) != sorted((k, v, "cdr") for k, v in TOPICS.items()):
                    raise ValueError("分卷类型表不符 " + p.name)
                for name, kind, stamp, data in rows(db):
                    n += 1
                    item = next(index, None)
                    if (
                        name not in TOPICS
                        or TOPICS[name] != kind
                        or not item
                        or name != item["topic"]
                        or int(item["wall_ns"]) != stamp
                    ):
                        raise ValueError(f"接收序与 CDR 不匹配 #{n}")
                    msg = deserialize_message(data, types[name])
                    if (
                        str(msg.timestamp) != item["timestamp"]
                        or int(item["seq"]) != n
                        or str(getattr(msg, "timestamp_sample", "")) != item["timestamp_sample"]
                    ):
                        raise ValueError(f"原生时戳或序号不匹配 #{n}")
                    counts[name] += 1
        if next(index, None) or n != m["written"] or n != meta["message_count"]:
            raise ValueError("记录条数不符")
    for name, count in counts.items():
        if m["topics"][name]["count"] != count:
            raise ValueError("分路计数不符 " + name)
    missing = [k for k in CORE if not counts[k] and k != EVENT]
    if not counts[EVENT] and not m.get("event_publisher_seen"):
        missing.append(EVENT)
    if missing or not n or m["state"] != "COMPLETE" or m["overflow"] or m["rmw_lost"]:
        raise ValueError(f"存在缺流或已知丢失 {missing}，状态 {m['state']}，原因 {m['reason']}")
    return m


@contextmanager
def quiescent(path):
    lock = path.parents[1] / ".lock"
    if lock.is_file():
        with lock.open("rb") as fp:
            fcntl.flock(fp, fcntl.LOCK_SH | fcntl.LOCK_NB)
            yield
    else:  # detached copy
        yield


def open_bag(path, split):
    import rosbag2_py as bag

    writer = bag.SequentialWriter()
    writer.open(
        bag.StorageOptions(
            uri=str(path / "raw/rosbag"),
            storage_id="sqlite3",
            max_bagfile_size=split,
            storage_preset_profile="resilient",
            max_cache_size=0,
        ),
        bag.ConverterOptions("cdr", "cdr"),
    )
    for name, kind in TOPICS.items():
        writer.create_topic(bag.TopicMetadata(name=name, type=kind, serialization_format="cdr"))
    return writer


def recover(path, reserve):
    """Rebuild a *new* playable bag from readable rows, replaying WAL only on scratch copies."""
    from rclpy.serialization import deserialize_message

    definitions()
    types = classes()
    dbs = volumes(path)
    if not dbs or any(p.is_symlink() for p in path.rglob("*")):
        raise ValueError("无分卷或存在符号链接")
    size = sum(p.stat().st_size for p in (path / "raw/rosbag").iterdir())
    if shutil.disk_usage(path.parent).free < reserve + 3 * size:
        raise ValueError("副本空间不足，先导出残缺原件到主机")
    dest = path.with_name("recovered_" + uuid.uuid4().hex)
    dest.mkdir(mode=0o700)
    (dest / "raw").mkdir()
    errors = []
    count = 0
    writer = open_bag(dest, 268435456)
    try:
        for p in dbs:
            with tempfile.TemporaryDirectory(dir=dest) as tmp:
                for suffix in ("", "-wal", "-journal"):
                    src = Path(str(p) + suffix)
                    if src.is_file():
                        shutil.copyfile(src, Path(tmp) / src.name)
                try:
                    with closing(sqlite3.connect(Path(tmp) / p.name)) as db:
                        for i, (name, kind, t, data) in enumerate(rows(db)):
                            try:
                                if name not in types or TOPICS[name] != kind:
                                    raise ValueError("未知类型")
                                deserialize_message(data, types[name])
                            except Exception as exc:
                                errors.append(f"{p.name} #{i+1} {exc}")
                                continue
                            writer.write(name, data, t)
                            count += 1
                except sqlite3.Error as exc:
                    errors.append(f"{p.name} {exc}")
    finally:
        writer.close()
    seal(
        dest,
        dict(
            session_id=dest.name,
            source="recovery",
            original=str(path),
            state="INCOMPLETE",
            reason="salvaged_without_complete_receipts",
            errors=errors,
            written=count,
        ),
    )
    if not count:
        raise ValueError(f"无可恢复消息，见 {dest}")
    return dest, count
