#!/usr/bin/env python3
"""시뮬레이터 I/O 프로브 (일시적)."""
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from mujoco_ros2_control_msgs.srv import SetPause, StepSimulation

ROBOT_DESCRIPTION_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class Probe(Node):
    def __init__(self):
        super().__init__('probe')
        self.urdf = None
        self.create_subscription(
            String, 'robot_description', self._on_urdf, ROBOT_DESCRIPTION_QOS)
        self.pause = self.create_client(SetPause, '/mujoco_ros2_control_node/set_pause')
        self.step = self.create_client(StepSimulation, '/mujoco_ros2_control_node/step_simulation')

    def _on_urdf(self, msg):
        self.urdf = msg.data


def main():
    rclpy.init()
    n = Probe()
    for _ in range(50):
        rclpy.spin_once(n, timeout_sec=0.1)
        if n.urdf:
            break
    assert n.urdf, 'robot_description 미수신'
    root = ET.fromstring(n.urdf)
    for j in root.findall('joint'):
        if j.get('name') == 'gripper_joint':
            lim = j.find('limit')
            print('gripper_joint limit', lim.get('lower'), lim.get('upper'), lim.get('velocity'))
    print('end_effector links',
          [l.get('name') for l in root.findall('link') if 'end_effector' in (l.get('name') or '')])

    assert n.pause.wait_for_service(5.0)
    req = SetPause.Request()
    req.paused = True
    fut = n.pause.call_async(req)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=5.0)
    print('set_pause', fut.result())

    assert n.step.wait_for_service(5.0)
    sreq = StepSimulation.Request()
    sreq.steps = 50
    fut = n.step.call_async(sreq)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=5.0)
    print('step_simulation', fut.result())
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
