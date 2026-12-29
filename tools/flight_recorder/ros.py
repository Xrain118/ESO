"""Humble transport adapter. No serial device, service client, command or PX4 publisher."""

import os
import signal
import socket
import threading
import time

from . import archive, Recorder
from .topics import TOPICS, classes, definitions


def preflight(cfg):
    archive.validate(cfg)
    domain = os.getenv("ROS_DOMAIN_ID")
    if (
        os.getenv("ROS_DISTRO") != "humble"
        or os.getenv("ROS_LOCALHOST_ONLY") != "1"
        or os.getenv("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp"
    ):
        raise ValueError("需要 Humble、仅本机、Fast DDS")
    if cfg["source"] == "board":
        if domain != "95":
            raise ValueError("板端只读服务域不符")
    elif not (
        cfg["source"] == "synthetic"
        and domain == "93"
        and [name for _, name in socket.if_nameindex()] == ["lo"]
        and os.getenv("PARENT_NET")
        and os.readlink("/proc/self/ns/net") != os.environ["PARENT_NET"]
        and os.getenv("PARENT_SHM")
        and str(os.stat("/dev/shm").st_dev) != os.environ["PARENT_SHM"]
    ):
        raise ValueError("合成 DDS 限隔离域 93、私有网络与共享内存")
    import rosbag2_py
    from rclpy.serialization import serialize_message, deserialize_message

    if "sqlite3" not in rosbag2_py.get_registered_writers() or not hasattr(
        rosbag2_py.SequentialWriter, "close"
    ):
        raise ValueError("需要 Humble rosbag2_py、sqlite3 存储插件及显式 close")
    definitions()
    for cls in classes().values():
        deserialize_message(serialize_message(cls()), cls)
    return archive.disk_check(cfg)


def notify(text):
    path = os.getenv("NOTIFY_SOCKET")
    if path:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
            sock.sendto(text.encode(), "\0" + path[1:] if path.startswith("@") else path)


def graph(node, rec):
    names = set(TOPICS)
    names.update(n for n, _ in node.get_topic_names_and_types() if n.startswith("/fmu/in/"))
    pubs = {}
    for name in sorted(names):
        endpoints = node.get_publishers_info_by_topic(name)
        pubs[name] = [
            dict(
                node=e.node_namespace.rstrip("/") + "/" + e.node_name,
                type=e.topic_type,
                gid=bytes(e.endpoint_gid).hex(),
                reliability=int(e.qos_profile.reliability),
                durability=int(e.qos_profile.durability),
                depth=e.qos_profile.depth,
            )
            for e in endpoints
        ]
    nodes = [ns.rstrip("/") + "/" + n for n, ns in node.get_node_names_and_namespaces()]
    rec.graph(sorted(nodes), pubs)


def record(cfg):
    if cfg["source"] == "board" and not (os.getenv("NOTIFY_SOCKET") and os.getenv("INVOCATION_ID")):
        raise RuntimeError("请使用独立 systemd 单元和 flight_start.sh")
    preflight(cfg)
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.qos_event import SubscriptionEventCallbacks
    from rclpy.signals import SignalHandlerOptions

    class CaptureExecutor(SingleThreadedExecutor):
        # Humble normally discards tuple[1]. Preserve the metadata from the SAME take.
        def _take_subscription(self, sub):
            if not sub.raw:
                return super()._take_subscription(sub)
            with sub.handle:
                return sub.handle.take_message(sub.msg_type, True)

    stop = threading.Event()
    reason = "shutdown_error"

    def request_stop(sig, frame):
        nonlocal reason
        reason = signal.Signals(sig).name
        stop.set()

    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, request_stop)
    rec = Recorder(cfg).start()
    executor = node = None
    try:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node(
            "eso_flight_recorder",
            enable_rosout=False,
            start_parameter_services=False,
            use_global_arguments=False,
        )
        executor = CaptureExecutor()
        executor.add_node(node)
        qos = QoSProfile(
            depth=cfg["depth"],
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        for name, cls in classes().items():
            events = SubscriptionEventCallbacks(
                message_lost=lambda e, n=name: rec.lost(n, e.total_count_change)
            )
            node.create_subscription(
                cls,
                name,
                lambda pair, n=name: rec.submit(n, pair[0], info=pair[1]),
                qos,
                raw=True,
                event_callbacks=events,
            )
        graph(node, rec)
        notify("READY=1\nSTATUS=" + rec.path.name)
        next_graph = time.monotonic() + 0.25
        while not stop.is_set() and not rec.halt.is_set():
            executor.spin_once(timeout_sec=0.05)
            if time.monotonic() >= next_graph:
                graph(node, rec)
                next_graph = time.monotonic() + 0.25
    finally:
        try:
            rec.close(reason)
        finally:
            if executor:
                executor.shutdown()
            if node:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    print(rec.state, rec.reason, rec.path)
    return 0 if rec.reason in ("SIGTERM", "SIGINT") else 1
