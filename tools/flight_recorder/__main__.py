"""M9-E0 CLI. Status, verification and salvage never initialize DDS."""

import argparse
import json
import os
from pathlib import Path
import sys
import time

from . import archive as a
from .topics import STATUS


def status(path):
    m = a.load_config(path / "manifest.json")
    state = m["state"]
    live = False
    if state == "BOOT":
        try:
            with a.quiescent(path):
                state = "INCOMPLETE（检测到异常中断）"
        except BlockingIOError:
            if (path / "diagnostics/status.json").is_file():
                m = a.load_config(path / "diagnostics/status.json")
                state = m["state"]
                age = (time.monotonic_ns() - m["mono_ns"]) / 1e9
                live = 0 <= age < 5 and Path(f"/proc/{m['pid']}").exists()
                if not live:
                    state += "（心跳失联或正在封存，请检查服务）"
    if state == "COMPLETE" and not (path / a.SUMS).is_file():
        state = "INCOMPLETE（封存清单缺失）"
    other = [
        d.name
        for d in path.parent.glob("*_*")
        if d != path and d.is_dir() and (d / "raw").exists() and not (d / a.SUMS).is_file()
    ]
    if other:
        print("该机体另有未封存会话，请单独保全", sorted(other))
    print(f"会话 {path}\n状态 {state}  录包心跳 {'正常' if live else '无'}  原因 {m.get('reason')}")
    print(
        f"剩余 {a.shutil.disk_usage(path).free/2**30:.2f} GiB  分卷 {len(a.volumes(path))}  "
        f"已写 {m.get('written')}  队列 {m.get('queue_depth')}  溢出 {m.get('overflow')}  "
        f"RMW 丢失 {m.get('rmw_lost')}  告警 {m.get('alarms')}"
    )
    latest = m.get("latest", {})
    eso = latest.get("eso", {})
    print(
        "请求 / 实际模式",
        eso.get("requested_mode"),
        "/",
        eso.get("active_mode"),
        "输出使能",
        eso.get("output_enabled"),
        "最新故障",
        eso.get("fault_flags"),
        "输入有效",
        eso.get("input_valid"),
        "DDS 建信",
        latest.get("dds_trusted"),
    )
    if live and m.get("topics", {}).get(STATUS, {}).get("gap"):
        print("警告　ESO 状态已断流，显示的是最后一次观测")
    print("最新观测", json.dumps(m.get("latest"), ensure_ascii=False))
    for key, d in m.get("topics", {}).items():
        rate = d["hz"] if live else d["mean_hz"]
        print(
            f"{key:43} {('-' if rate is None else format(rate,'.1f')):>7} Hz  "
            f"{d['count']:9}  {'断流' if d['gap'] else ''}"
        )
    if not (path / a.SUMS).is_file():
        print("尚无封存清单，不能判完整")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["preflight", "record", "status", "check", "recover"])
    parser.add_argument("session", type=Path, nargs="?")
    parser.add_argument("--config", type=Path, default=a.DEFAULT)
    args = parser.parse_args()
    cfg = a.load_config(args.config)
    a.validate(cfg)
    if args.action in ("preflight", "record"):
        if args.session:
            parser.error("启动时禁止指定已有目录")
        from . import ros

        if args.action == "record":
            return ros.record(cfg)
        print("环境检查通过，磁盘可用字节", ros.preflight(cfg))
        return 0
    path = args.session
    if path is None:
        latest = Path(cfg["root"]) / ".latest.json"
        if not latest.is_file():
            raise ValueError("没有最近会话")
        path = Path(a.load_config(latest)["path"])
        if path.resolve().parent != (Path(cfg["root"]) / cfg["aircraft_id"]).resolve():
            raise ValueError("最近会话与机体或目录不符，请明确指定路径")
    path = path.resolve(strict=True)
    if args.action == "status":
        status(path)
        return 0
    with a.quiescent(path):
        if args.action == "recover":
            dest, n = a.recover(path, cfg["min_free_bytes"])
            print(f"恢复 {n} 条至 {dest}，保留 INCOMPLETE，原件未改")
        else:
            if not (path / a.SUMS).exists():
                raise ValueError(f"INCOMPLETE 未封存，请保全原件并在副本恢复 {path}")
            m = a.verify(path)
            print(f"存档校验通过 {path}  共 {m['written']} 条。仅指存档，不代表飞行或安全验收。")
            print(
                "图采样",
                m["graph_checks"],
                "只读告警",
                m["alarms"],
                "安全事件帧",
                m["event_stream_observed"],
            )
            if not m["event_stream_observed"]:
                print("事件触发流无消息，写端曾可见", m.get("event_publisher_seen"))
            print(
                "有间隔异常的通道", [k for k, v in m["topics"].items() if v["errors"].get("gaps")]
            )
    return 0


if __name__ == "__main__":
    os.umask(0o077)
    try:
        sys.exit(main())
    except BlockingIOError:
        sys.exit("录包锁被占用，请勿重复启动或处理活动文件")
    except Exception as error:
        sys.exit(f"M9-E0 未通过 {type(error).__name__} {error}")
