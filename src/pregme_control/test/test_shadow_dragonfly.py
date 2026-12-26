#!/usr/bin/env python3
"""以合成 PX4 消息检查 Dragonfly 双路影子观测及输出隔离。"""

import hashlib
import importlib.util
import os
from pathlib import Path
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
from eso_interfaces.msg import PregmeStatus
from rosgraph_msgs.msg import Clock


HERE = Path(__file__).resolve().parent
SCENARIO = os.environ.get("PREGME_TEST_SCENARIO", "sitl")
CONFIG = HERE.parents[2] / "config" / f"shadow_dragonfly_{SCENARIO}.yaml"
PROFILE = f"dragonfly_{SCENARIO}_frd_v1"


def generate_test_description():
    node = launch_ros.actions.Node(
        package="pregme_control",
        executable="pregme_control_node",
        output="screen",
        parameters=[str(CONFIG), {"status_rate_hz": 100.0}],
    )
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()])


class _OverrideInput:
    """保留夹具中的消息类型、时间戳和发布顺序，只改指定字段。"""

    def __init__(self, publisher, **fields):
        self.publisher = publisher
        self.fields = fields

    def publish(self, message):
        for field, value in self.fields.items():
            setattr(message, field, value)
        self.publisher.publish(message)


class TestDragonflyShadow(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # launch_testing 按文件路径加载，复用八路输入、三个输出计数器及参数客户端。
        spec = importlib.util.spec_from_file_location("safety", HERE / "test_node_safety.py")
        safety = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(safety)
        cls.io = safety.TestNodeSafety
        cls.io.setUpClass()
        cls.addClassCleanup(cls.io.tearDownClass)
        cls.clock = cls.io.node.create_publisher(Clock, "/clock", 10)
        pubs = cls.io.input_publishers
        pubs["native_thrust"] = _OverrideInput(pubs["native_thrust"], xyz=[0.25, -0.125, -0.5])
        pubs["native_torque"] = _OverrideInput(pubs["native_torque"], xyz=[0.125, 0.0, 0.0])

    def _feed_until(self, condition, *, use_clock=True):
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            stamp = self.io.sample_timestamp_us + 10_000
            if use_clock:
                clock = Clock()
                clock.clock.sec = stamp // 1_000_000
                clock.clock.nanosec = (stamp % 1_000_000) * 1000
                self.clock.publish(clock)
                # 等状态回显时钟后再送同拍 EKF 样本，不假设 DDS 跨主题有序。
                if not self.io._spin_until(lambda: self.io.latest_status.timestamp == stamp, 0.1):
                    continue
            self.io._publish_valid_inputs()
            if self.io._spin_until(
                lambda: self.io.latest_status.vehicle_status_timestamp == stamp
                and self.io.latest_status.local_position_timestamp_sample == stamp
                and self.io.latest_status.angular_velocity_timestamp_sample == stamp,
                0.1,
            ):
                status = self.io.latest_status
                self.assertFalse(status.output_enabled)
                if condition(status):
                    return status
        self.fail(f"影子状态未达到预期，最后一拍为 {self.io.latest_status}")

    def test_clock_pairing_link_loss_and_output_isolation(self):
        self.assertTrue(self.io._spin_until(
            lambda: self.io.latest_status is not None and self.clock.get_subscription_count() > 0
        ))
        self.assertTrue(self.io.parameter_client.wait_for_service(timeout_sec=3.0))

        def check_graph():
            # 参数服务可先于节点名被发现，等状态发布者出现在图上后检查。
            self.assertTrue(self.io._spin_until(
                lambda: any(p.node_name == "pregme_control" for p in
                            self.io.node.get_publishers_info_by_topic("/eso/pregme/status"))
            ))
            for topic in ("offboard_control_mode", "vehicle_thrust_setpoint",
                          "vehicle_torque_setpoint", "vehicle_command"):
                self.assertEqual(self.io.node.count_publishers("/fmu/in/" + topic), 0, topic)

        check_graph()
        waiting = self._feed_until(lambda s: s.validity_flags == 255, use_clock=False)
        self.assertEqual(waiting.fixture_id, PROFILE)
        self.assertTrue(waiting.fault_flags & PregmeStatus.FAULT_SIMULATION_CONTEXT)
        self.assertFalse(waiting.position_eso_timestamp_sample or waiting.attitude_eso_timestamp_sample)
        self.assertEqual(waiting.eso_update_count, 0)

        # 门控就绪后才收集输入。两路首样只初始化，后续样本才有扰动估计。
        def integrated(s):
            return (s.input_valid and s.position_eso_timestamp_sample and s.attitude_eso_timestamp_sample
                    and s.position_eso_status == 1 and s.attitude_eso_status == 1)

        active = self._feed_until(integrated)
        self.assertEqual(active.active_mode, PregmeStatus.MODE_SHADOW)
        self.assertEqual(active.fault_flags, 0)
        self.assertTrue(active.has_placeholder)
        self.assertEqual(active.fixture_id, PROFILE)
        digest = hashlib.sha256(
            (CONFIG.parent / f"{PROFILE}.yaml").read_bytes()
            + (CONFIG.parent / "paper_default.yaml").read_bytes()
        ).hexdigest()
        self.assertEqual(active.parameter_set_sha256, digest)
        self.assertEqual(active.fixture_watermark, f"FIXTURE:{PROFILE}:{digest[:12]}")
        self.assertGreaterEqual(active.eso_update_count, 2)
        self.assertEqual(active.position_eso_timestamp_sample, active.local_position_timestamp_sample)
        self.assertEqual(active.attitude_eso_timestamp_sample, active.angular_velocity_timestamp_sample)
        for stamp, source in (
            (active.position_eso_timestamp_sample, active.position_eso_thrust_timestamp_sample),
            (active.position_eso_timestamp_sample, active.position_eso_attitude_timestamp_sample),
            (active.attitude_eso_timestamp_sample, active.attitude_eso_torque_timestamp_sample),
        ):
            self.assertGreater(source, 0)
            self.assertLessEqual(source, stamp)
            self.assertLessEqual(stamp - source, 60_000)
        self.assertAlmostEqual(active.position_eso_dt_s, 0.01)
        self.assertAlmostEqual(active.attitude_eso_dt_s, 0.01)
        # 静止测量配非零平面比力和滚转角加速度，估计应反向抵消输入。
        self.assertLess(active.position_eso_disturbance_hat_ned_m_s2[0], 0.0)
        self.assertGreater(active.position_eso_disturbance_hat_ned_m_s2[1], 0.0)
        self.assertLess(active.attitude_eso_disturbance_hat_frd_rad_s2[0], 0.0)

        # 仅冻结 /clock，PX4 八路仍递增。随后停掉全部输入，验证稳态陈旧判据。
        stalled = self._feed_until(
            lambda s: s.fault_flags & PregmeStatus.FAULT_SIMULATION_CONTEXT, use_clock=False
        )
        self.assertFalse(stalled.position_eso_timestamp_sample or stalled.attitude_eso_timestamp_sample)
        self.assertTrue(self.io._spin_until(
            lambda: self.io.latest_status.fault_flags & PregmeStatus.FAULT_LOCAL_POSITION
        ))
        self.assertFalse(self.io.latest_status.input_valid)
        resumed = self._feed_until(integrated)
        self.assertGreater(resumed.eso_update_count, active.eso_update_count)

        # 改变 EKF 计数器后，旧估计必须清空，后续只能由新时间戳重新初始化。
        pubs = self.io.input_publishers
        pubs["local"] = _OverrideInput(pubs["local"], xy_reset_counter=1)
        reset = self._feed_until(lambda s: s.reset_count > resumed.reset_count)
        self.assertFalse(reset.position_eso_timestamp_sample or reset.attitude_eso_timestamp_sample)
        after_reset = self._feed_until(integrated)
        self.assertGreater(after_reset.position_eso_timestamp_sample, reset.timestamp_sample)
        allocator = pubs["allocator"]
        pubs["allocator"] = _OverrideInput(allocator, torque_setpoint_achieved=False)
        rejected = self._feed_until(lambda s: s.fault_flags & PregmeStatus.FAULT_ALLOCATOR_STATUS)
        self.assertFalse(rejected.input_valid)
        self.assertFalse(rejected.position_eso_timestamp_sample or rejected.attitude_eso_timestamp_sample)
        pubs["allocator"] = allocator
        self._feed_until(integrated)

        for mode in (0, 1, 2, 3):
            # SetParameters 逐项处理，允许申请模式，拒绝开启影子配置的硬开关。
            response = self.io._set_mode_and_enable(mode)
            self.assertIsNotNone(response)
            self.assertEqual([r.successful for r in response.results], [True, False])
            state = self._feed_until(
                lambda s: s.requested_mode == mode and (mode != 1 or integrated(s))
            )
            self.assertFalse(state.algorithm_ready)
            if mode != 1:
                self.assertEqual(state.active_mode, PregmeStatus.MODE_NATIVE)
                self.assertFalse(state.position_eso_timestamp_sample or state.attitude_eso_timestamp_sample)
            if mode >= 2:
                self.assertTrue(state.fault_flags & PregmeStatus.FAULT_ALGORITHM_UNAVAILABLE)
                self.assertTrue(state.fault_flags & PregmeStatus.FAULT_OUTPUT_DISABLED)
        check_graph()
        self.assertEqual(self.io.output_counts, {"mode": 0, "thrust": 0, "torque": 0})
