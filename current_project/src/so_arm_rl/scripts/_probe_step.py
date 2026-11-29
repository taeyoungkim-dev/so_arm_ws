#!/usr/bin/env python3
import time

import rclpy
from mujoco_ros2_control_msgs.srv import SetPause, StepSimulation


def call(node, cli, req, label, timeout=5.0):
    fut = cli.call_async(req)
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
        if fut.done():
            r = fut.result()
            ok = getattr(r, 'success', None)
            msg = getattr(r, 'message', '')
            print(f'{label}: done in {time.monotonic() - t0:.2f}s success={ok} msg={msg!r}')
            return r
    print(f'{label}: TIMEOUT after {timeout}s')
    return None


def main() -> None:
    rclpy.init()
    node = rclpy.create_node('probe_step')
    pause = node.create_client(SetPause, '/mujoco_ros2_control_node/set_pause')
    step = node.create_client(StepSimulation, '/mujoco_ros2_control_node/step_simulation')
    assert pause.wait_for_service(5.0) and step.wait_for_service(5.0)

    print('--- unpause then step ---')
    call(node, pause, SetPause.Request(paused=False), 'unpause')
    call(node, step, StepSimulation.Request(steps=10), 'step_while_running')

    print('--- pause then step ---')
    call(node, pause, SetPause.Request(paused=True), 'pause')
    call(node, step, StepSimulation.Request(steps=10), 'step_while_paused')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
