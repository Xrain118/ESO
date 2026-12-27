"""Smoke-test an installed launch from d0_isolate.sh. No ROS daemon."""
import importlib.util
import json
from pathlib import Path
import signal
import subprocess
import sys
import time
from unittest.mock import patch

from c2k_format import isolation
isolation()
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from ament_index_python.packages import get_package_share_directory
from eso_interfaces.msg import PregmeStatus
from px4_msgs.msg import VehicleStatus

profile = sys.argv[1]
assert __debug__ and profile in ('sitl', 'c2j', 'shadow')
assert VehicleStatus.MESSAGE_VERSION == (1 if profile == 'sitl' else 4)
share = Path(get_package_share_directory('pregme_control'))
bringup = Path(get_package_share_directory('eso_bringup'))
spec = importlib.util.spec_from_file_location('onboard', bringup/'launch/onboard.launch.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
module.generate_launch_description()
manifest = (share/'px4_inputs.sha256').read_text().splitlines()
assert len(manifest) == (8 if profile == 'sitl' else 9)
for bad in [manifest[:-1], manifest[:-1]+manifest[:1],
            manifest[:-1]+['0'*64+'  '+manifest[-1].split()[1]]]:
    with patch.object(Path, 'read_text', return_value='\n'.join(bad)):
        try:
            module.generate_launch_description()
        except RuntimeError as error:
            assert 'manifest' in str(error) or 'overlay differs' in str(error)
        else:
            raise AssertionError(bad)
rclpy.init(args=[])
node = rclpy.create_node('launch_probe')
rows = []
node.create_subscription(PregmeStatus, '/eso/pregme/status', rows.append, 50)
proc = subprocess.Popen(['ros2', 'launch', 'eso_bringup', 'onboard.launch.py'])
try:
    end = time.monotonic()+8
    while time.monotonic() < end and len(rows) < 20:
        rclpy.spin_once(node, timeout_sec=.05)
        assert proc.poll() is None
    assert len(rows) >= 20
    writers = sorted(n for n, _ in node.get_publisher_names_and_types_by_node('pregme_control', '/'))
    if profile != 'sitl':
        assert not any(n.startswith('/fmu/in/') for n in writers)
    if profile == 'shadow':
        assert writers == ['/eso/pregme/status'], writers
        assert not (bringup/'deploy').exists()
        client = node.create_client(SetParametersAtomically, '/pregme_control/set_parameters_atomically')
        assert client.wait_for_service(timeout_sec=2)
        for name, value in [('mode', 1), ('mode', 2), ('mode', 3), ('enable_control_output', True)]:
            req = SetParametersAtomically.Request(parameters=[Parameter(name, value=value).to_parameter_msg()])
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=2)
            assert future.done() and not future.result().result.successful
        assert all(m.fixture_id == 'unverified' and not m.eso_update_count for m in rows)
    assert all(not (m.requested_mode or m.active_mode or m.output_enabled or m.offboard_preparing or
                    m.position_eso_timestamp_sample or m.attitude_eso_timestamp_sample) for m in rows)
finally:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
    proc.wait(timeout=8)
    node.destroy_node()
    rclpy.shutdown()
assert proc.returncode == 0
Path('launch.json').write_text(json.dumps(dict(profile=profile, writers=writers, frames=len(rows),
    schemas=len(manifest), rejected_manifests=3, target=(share/'px4_target').read_text().strip()), indent=2))
