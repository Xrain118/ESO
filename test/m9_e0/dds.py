"""Integration test only. Use run.sh dds. Never connect to a board or real Agent."""
import csv
import json
import os
import pty
import socket
import subprocess
import sys
import threading
import time
import tty
from pathlib import Path
from collections import Counter


def isolated():
    if not (__debug__ and os.geteuid() == 0 and os.environ["ROS_DOMAIN_ID"] == "93"
            and os.environ["ROS_LOCALHOST_ONLY"] == "1"
            and os.environ["RMW_IMPLEMENTATION"] == "rmw_fastrtps_cpp"
            and os.readlink("/proc/self/ns/net") != os.environ["PARENT_NET"]
            and str(os.stat("/dev/shm").st_dev) != os.environ["PARENT_SHM"]
            and [name for _, name in socket.if_nameindex()] == ["lo"]):
        raise RuntimeError("Use run.sh dds with a private namespace and SHM")


if __name__ != "__main__":
    raise ImportError("Use run.sh dds")
isolated()

import paramiko
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from synthetic import HZ, TYPES, messages
from verify import reread
from tools.flight_recorder.archive import load_config, verify

OUT = Path(sys.argv[1])
CONFIG = OUT/"synthetic-config.json"
CMD = [sys.executable, "-B", "-m", "tools.flight_recorder"]
KEY = paramiko.RSAKey.generate(2048)
HOST = paramiko.RSAKey.generate(2048)


class Login(paramiko.ServerInterface):
    """A one-shot in-process SSH fixture with no shell, password, or forwarding."""
    def __init__(self):
        self.ready = threading.Event()
        self.fds = None

    def check_auth_publickey(self, username, key):
        if username == "fixture" and key == KEY:
            return paramiko.AUTH_SUCCESSFUL
        return paramiko.AUTH_FAILED

    def check_channel_request(self, kind, chanid):
        return paramiko.OPEN_SUCCEEDED if kind == "session" else paramiko.OPEN_FAILED_ADMINISTRATIVELY_PROHIBITED

    def check_channel_pty_request(self, channel, term, width, height, px, py, modes):
        self.fds = pty.openpty()
        return True

    def check_channel_exec_request(self, channel, command):
        if command not in (b"start", b"status", b"stop"):
            return False
        self.command = command
        self.ready.set()
        return True


def ssh(command, service):
    """Real SSH over private loopback. Process supervisor outlives each login."""
    isolated()
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        client = paramiko.Transport(socket.create_connection(listener.getsockname()))
        server = paramiko.Transport(listener.accept()[0])
    login = Login()
    try:
        server.add_server_key(HOST)
        server.start_server(server=login, event=threading.Event())
        client.connect(hostkey=HOST, username="fixture", pkey=KEY)
        channel = client.open_session(timeout=5)
        peer = server.accept(5)
        channel.settimeout(10)
        channel.get_pty()
        channel.exec_command(command)
        assert peer and login.ready.wait(5)
        service.action(login.command)
        peer.send_exit_status(0)
        assert channel.recv_exit_status() == 0
    finally:
        client.close()
        server.close()
        if login.fds:
            master, slave = login.fds
            os.close(master)
            assert os.read(slave, 1) == b""
            os.close(slave)
    assert not server.is_active() and not client.is_active()


class Supervisor:
    """Minimal stand-in for systemd's independent session, READY and SIGTERM."""
    process = None

    def action(self, command):
        args = ["--config", str(CONFIG)]
        if command == b"start":
            assert self.process is None
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as notify, (OUT/"service.log").open("xb") as log:
                address = "\0e0-fixture-" + str(os.getpid())
                notify.bind(address)
                notify.settimeout(10)
                self.process = subprocess.Popen(CMD+["record"]+args, start_new_session=True,
                    stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                    env={**os.environ, "NOTIFY_SOCKET": "@"+address[1:]})
                assert b"READY=1" in notify.recv(4096)
                assert os.getsid(self.process.pid) != os.getsid(0)
        elif command == b"status":
            assert self.process.poll() is None
            with (OUT/"status.log").open("xb") as log:
                subprocess.run(CMD+["status"]+args, check=True, timeout=10, stdout=log)
        elif command == b"stop":
            assert self.process.poll() is None
            self.process.terminate()
            assert self.process.wait(30) == 0


class SyntheticLink:
    """A PTY paces the test publisher. No serial device or XRCE implementation."""
    fds = None
    nodes = None

    def __init__(self):
        self.sent = Counter()

    def connect(self):
        assert not self.fds
        self.fds = pty.openpty()
        tty.setraw(self.fds[1])

    def disconnect(self):
        if self.fds:
            master, slave = self.fds
            os.close(master)
            assert os.read(slave, 1) == b""
            os.close(slave)
            self.fds = None

    def agent(self):
        self.shutdown()
        self.nodes = [rclpy.create_node("synthetic_bridge"), rclpy.create_node("pregme_control")]
        self.writers = {}
        for topic, cls in TYPES.items():
            eso = topic.startswith("/eso/pregme/")
            if not (eso or topic.startswith("/fmu/out/")):
                raise ValueError(topic)
            qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.writers[topic] = self.nodes[int(eso)].create_publisher(cls, topic, 10 if eso else qos)
        deadline = time.monotonic()+10
        while not all(w.get_subscription_count() for w in self.writers.values()):
            assert time.monotonic() < deadline, "subscriber discovery timeout"
            time.sleep(.05)

    def shutdown(self):
        for node in self.nodes or []:
            node.destroy_node()
        self.nodes = None

    def emit(self, seconds, tick):
        t0 = time.monotonic()
        base = time.time_ns()//1000 - tick*5000
        interval = [time.time_ns()]
        for i in range(int(seconds*HZ)):
            time.sleep(max(0., t0+i/HZ-time.monotonic()))
            if self.fds:
                master, slave = self.fds
                os.write(master, b"+")
                assert os.read(slave, 1) == b"+"
            for name, sample in messages(i+tick, time.time_ns()//1000, base):
                if self.fds or name.startswith("/eso/"):
                    self.writers[name].publish(sample)
                    self.sent[name] += 1
        interval.append(time.time_ns())
        return interval


def network(on):
    isolated()
    subprocess.run(["ip", "link", "set", "lo", "up" if on else "down"], check=True)
    link = json.loads(subprocess.check_output(["ip", "-j", "link", "show", "lo"]))[0]
    assert ("UP" in link["flags"]) == on


def exercise():
    cfg = load_config()
    cfg.update(source="synthetic", root=str(OUT/"archive"), aircraft_id="synthetic-v6x")
    CONFIG.write_text(json.dumps(cfg))
    service = Supervisor()
    link = SyntheticLink()
    intervals = {}
    try:
        ssh("start", service)
        time.sleep(1.2)  # no publishers yet
        session = Path(load_config(OUT/"archive/.latest.json")["path"])
        assert load_config(session/"diagnostics/status.json")["state"] == "WAITING_FOR_DATA"
        rclpy.init(args=[])
        link.agent()
        link.emit(1, 0)  # PX4 source delayed, only ESO diagnostics
        link.connect()
        intervals["after_ssh_logout"] = link.emit(2, 200)
        network(False)
        try:
            intervals["network_down"] = link.emit(2, 600)
            assert service.process.poll() is None
        finally:
            network(True)
        link.disconnect()
        intervals["pty_lost"] = link.emit(3, 1000)
        link.connect()
        intervals["pty_recovered"] = link.emit(2, 1600)
        link.shutdown()
        time.sleep(1.5)
        assert service.process.poll() is None
        link.agent()
        intervals["bridge_recreated"] = link.emit(2, 2000)
        ssh("status", service)
        ssh("stop", service)
    finally:
        link.disconnect()
        link.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
        if service.process and service.process.poll() is None:
            service.process.terminate()
            service.process.wait(10)
    manifest = verify(session)
    assert manifest["reason"] == "SIGTERM" and manifest["graph_checks"] > 5
    assert manifest["latest"]["eso_nodes"] == 1 and manifest["alarms"] == 0
    assert session.name in (OUT/"status.log").read_text()
    data = reread(session)
    assert data["counts"] == link.sent, link.sent - data["counts"]
    events = [json.loads(s) for s in (session/"events/events.jsonl").read_text().splitlines()]
    assert any(e["kind"] == "graph" and "/synthetic_bridge" in str(e) for e in events)
    attitude = "/fmu/out/vehicle_attitude"
    changes = [e["kind"] for e in events if e["topic"] == attitude]
    assert changes.count("gap") >= 2 and changes.count("recovered") >= 2, changes
    with (session/"diagnostics/receipts.csv").open() as fp:
        rows = list(csv.DictReader(fp))
    assert all(r["source_timestamp"] and r["received_timestamp"] for r in rows)
    windows = {}
    for name, (begin, end) in intervals.items():
        def received(topic):
            return sum(row["topic"] == topic and begin+100_000_000 < int(row["wall_ns"]) < end-100_000_000
                       for row in rows)
        state, pose = received("/eso/pregme/status"), received(attitude)
        assert state > 20 and (pose == 0 if name == "pty_lost" else pose > 20), (name, state, pose)
        windows[name] = dict(eso_status=state, vehicle_attitude=pose)
    result = dict(session=str(session), windows=windows, edges=data["edges"],
                  sent=sum(link.sent.values()), eso_nodes=manifest["latest"]["eso_nodes"],
                  attitude_transitions=changes, received=manifest["written"],
                  graph_checks=manifest["graph_checks"], queue_peak=manifest["queue_peak"],
                  reason=manifest["reason"], overflow=manifest["overflow"], rmw_lost=manifest["rmw_lost"])
    print(json.dumps(result, indent=2))
    (OUT/"dds.json").write_text(json.dumps(result, indent=2)+"\n")


exercise()
