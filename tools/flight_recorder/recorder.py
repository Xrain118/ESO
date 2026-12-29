"""A single nonblocking producer, a bounded FIFO and one owner of all recording files."""

from collections import Counter
import csv
import fcntl
import json
import os
from pathlib import Path
import queue
import shutil
import threading
import time

from . import archive
from .quality import Monitor
from .topics import CORE, EVENT, TOPICS, classes


def line(fp, **data):
    fp.write(json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")


def clocks():
    mono = time.monotonic_ns()
    return time.time_ns(), mono


class Recorder:
    def __init__(self, cfg):
        archive.validate(cfg)
        self.cfg = dict(cfg)
        self.root = Path(cfg["root"])
        self.q = queue.Queue(maxsize=cfg["queue_size"])
        self.halt = threading.Event()
        self.ready = threading.Event()
        self.started = False
        self.error = None
        self.reason = "manual_stop"
        self.losses = Counter()
        self.drops = Counter()
        self.written = self.peak = self.decode_errors = 0
        self.max_lag = self.max_write = 0.0
        self.monitor = Monitor(self._emit)
        self.worker = threading.Thread(target=self._run, name="bag-writer")
        self.state = "BOOT"

    def start(self):
        if self.started:
            raise RuntimeError("会话不能重复启动")
        archive.disk_check(self.cfg)
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.lock = (self.root / ".lock").open("a")
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.started = True
            self.start_wall, self.start_mono = clocks()
            self.path = archive.create_session(self.cfg, self.start_wall)
            self.worker.start()
            self.ready.wait()
            if self.error:
                self.worker.join()
                raise self.error
        except BaseException:
            self.lock.close()
            raise
        return self

    def _put(self, name, value, info, wall_ns, mono_ns):
        if self.halt.is_set() or not self.started:
            return False
        now = time.monotonic_ns()
        try:
            self.q.put_nowait(
                (
                    name,
                    value,
                    info,
                    time.time_ns() if wall_ns is None else wall_ns,
                    now if mono_ns is None else mono_ns,
                    now,
                )
            )
            self.peak = max(self.peak, self.q.qsize())
            return True
        except queue.Full:
            self.drops[name or "graph"] += 1
            return False

    def submit(self, topic, cdr_bytes, wall_ns=None, mono_ns=None, info=None):
        if topic not in TOPICS:
            raise ValueError(topic)
        return self._put(topic, cdr_bytes, info or {}, wall_ns, mono_ns)

    def graph(self, nodes, publishers, wall_ns=None, mono_ns=None):
        return self._put(None, (nodes, publishers), {}, wall_ns, mono_ns)

    def lost(self, topic, count):
        self.losses[topic] += count

    def close(self, reason="manual_stop"):
        if not self.started:
            raise RuntimeError("尚未开始")
        if not self.halt.is_set():
            self.reason = reason
            self.halt.set()
        self.worker.join()
        self.lock.close()
        if self.error:
            raise self.error
        return self.manifest

    def _emit(self, kind, topic, detail):
        # Rate-limit journal messages separately. The event file retains every observation.
        if kind in ("mode_violation", "unexpected_writer", "low_disk") and (
            self.monitor.alarms < 3 or self.monitor.alarms % 500 == 0 or kind == "low_disk"
        ):
            print("M9-E0 告警", self.path.name, kind, topic, flush=True)
        line(
            self.events, wall_ns=self.wall, mono_ns=self.mono, kind=kind, topic=topic, detail=detail
        )

    def _state(self, state):
        self.state = state
        self._emit("state", "", state)

    def _receive(self, writer, item):
        from rclpy.serialization import deserialize_message

        name, data, info, self.wall, self.mono, arrival = item
        self.max_lag = max(self.max_lag, (time.monotonic_ns() - arrival) / 1e6)
        if name is None:
            self.monitor.graph(*data)
            line(
                self.graphs,
                mono_ns=self.mono,
                wall_ns=self.wall,
                sample=self.monitor.graph_checks,
                last_change=self.monitor.graph_version,
            )
            return
        start = time.monotonic_ns()
        writer.write(name, data, self.wall)
        self.max_write = max(self.max_write, (time.monotonic_ns() - start) / 1e6)
        self.written += 1
        if self.state == "WAITING_FOR_DATA":
            self._state("RECORDING")
        try:
            msg = deserialize_message(data, self.types[name])
        except Exception as exc:
            self.decode_errors += 1
            self._emit("decode_error", name, str(exc))
            quality, stamp, sample = "decode_error", None, None
        else:
            quality = self.monitor.observe(name, msg, self.wall, self.mono)
            stamp, sample = msg.timestamp, getattr(msg, "timestamp_sample", None)
        gid = info.get("publisher_gid")
        self.receipts.writerow(
            [
                self.written,
                name,
                self.wall,
                self.mono,
                stamp,
                sample,
                *(info.get(k) for k in archive.FIELDS[6:10]),
                bytes(gid).hex() if gid is not None else None,
                quality,
            ]
        )

    def _snapshot(self, elapsed=None):
        m = self.monitor
        return dict(
            session_id=self.path.name,
            aircraft_id=self.cfg["aircraft_id"],
            source=self.cfg["source"],
            state=self.state,
            reason=self.reason if self.halt.is_set() else None,
            pid=os.getpid(),
            started_ns=self.start_wall,
            start_mono_ns=self.start_mono,
            mode=0,
            enable_control_output=False,
            written=self.written,
            queue_peak=self.peak,
            queue_depth=self.q.qsize(),
            overflow=sum(self.drops.values()),
            drops=dict(self.drops),
            rmw_lost=sum(self.losses.values()),
            rmw_by_topic=dict(self.losses),
            decode_errors=self.decode_errors,
            write_max_ms=self.max_write,
            lag_max_ms=self.max_lag,
            alarms=m.alarms,
            graph_checks=m.graph_checks,
            latest=m.latest,
            sync=m.sync,
            topics={k: s.snapshot(elapsed) for k, s in m.streams.items()},
        )

    def _tick(self):
        self.wall, self.mono = clocks()
        now, cpu = time.monotonic(), time.process_time()
        elapsed = max(0.000001, now - self.tick)
        free = shutil.disk_usage(self.path).free
        if free <= self.cfg["min_free_bytes"] and not self.halt.is_set():
            self.reason = "low_disk"
            self.halt.set()
            self._emit("low_disk", "", free)
        if self.cfg["source"] != "historical" and self.q.empty():
            for stream in self.monitor.streams.values():
                stream.gap(self.mono, self._emit)
            if (
                self.monitor.clock.anchor
                and self.mono // 1000 - self.monitor.clock.anchor[1] > 2500000
            ):
                self.monitor.clock.observe(self.wall // 1000, self.mono // 1000)
                self.monitor.change("", "dds_trusted", False)
        self.index.flush()
        self.graphs.flush()
        self.events.flush()
        files = archive.volumes(self.path)
        total = sum(
            p.stat().st_size for p in [*files, Path(self.index.name), Path(self.events.name)]
        )
        valid_window = self.total and elapsed >= 0.1
        io = dict(row.split(": ") for row in Path("/proc/self/io").read_text().splitlines())
        io_total = int(io["write_bytes"])
        r = dict(
            mono_ns=self.mono,
            wall_ns=self.wall,
            rss_bytes=int(Path("/proc/self/statm").read_text().split()[1])
            * os.sysconf("SC_PAGE_SIZE"),
            free_bytes=free,
            cpu_pct=(cpu - self.cpu) * 100 / elapsed if valid_window else None,
            io_bytes_per_s=(io_total - self.io_total) / elapsed if valid_window else None,
            bytes_per_s=(total - self.total) / elapsed if valid_window else None,
            bag_files=len(files),
            bytes=total,
        )
        snap = self._snapshot(elapsed)
        line(
            self.resources,
            **r,
            **{
                k: snap[k]
                for k in (
                    "queue_depth",
                    "queue_peak",
                    "overflow",
                    "written",
                    "write_max_ms",
                    "lag_max_ms",
                    "rmw_lost",
                    "graph_checks",
                )
            },
            hz={k: v["hz"] for k, v in snap["topics"].items()},
        )
        self.resources.flush()
        archive.atomic(self.path / "diagnostics/status.json", {**snap, **r})
        self.tick, self.cpu, self.total = now, cpu, total
        self.io_total = io_total

    def _write(self):
        self._state("BOOT")
        self.receipts = csv.writer(self.index)
        self.receipts.writerow(archive.FIELDS)
        writer = archive.open_bag(self.path, self.cfg["split_bytes"])
        try:
            self._state("WAITING_FOR_DATA")
            self.tick, self.cpu, self.total = time.monotonic(), time.process_time(), 0
            self._tick()
            self.ready.set()
            while not self.halt.is_set() or not self.q.empty():
                try:
                    item = self.q.get(timeout=0.1)
                except queue.Empty:
                    pass
                else:
                    self._receive(writer, item)
                if time.monotonic() - self.tick >= 1.0:
                    self._tick()
            self._state("FINALIZING")
            self._tick()
        finally:
            writer.close()

    def _run(self):
        try:
            archive.metadata(self.path, self.cfg)
            self.types = classes()
            self.wall, self.mono = clocks()
            with (
                (self.path / "events/events.jsonl").open("x") as self.events,
                (self.path / "diagnostics/graph.jsonl").open("x") as self.graphs,
                (self.path / archive.RECEIPTS).open("x", newline="") as self.index,
                (self.path / "diagnostics/resources.jsonl").open("x") as self.resources,
            ):
                self._write()
                missing = [n for n in CORE if n != EVENT and not self.monitor.streams[n].n]
                if not self.monitor.streams[EVENT].n and not self.monitor.event_publisher_seen:
                    missing.append(EVENT)
                issue = (
                    self.reason not in ("manual_stop", "SIGTERM", "SIGINT")
                    or self.drops
                    or self.losses
                    or self.decode_errors
                    or missing
                )
                self._state("INCOMPLETE" if issue else "COMPLETE")
                self.manifest = self._snapshot()
                self.manifest.update(
                    ended_ns=self.wall,
                    end_mono_ns=self.mono,
                    missing_core=missing,
                    event_stream_observed=bool(self.monitor.streams[EVENT].n),
                    event_publisher_seen=self.monitor.event_publisher_seen,
                )
            archive.seal(self.path, self.manifest)
        except BaseException as exc:
            self.error = exc
            self.halt.set()
            self.state = "ERROR"
            try:
                archive.atomic(
                    self.path / "manifest.json",
                    dict(self._snapshot(), reason=str(exc), ended_ns=time.time_ns()),
                )
            except OSError:
                pass  # Original BOOT marker and absence of a seal still identify an interrupted session.
        finally:
            self.ready.set()
