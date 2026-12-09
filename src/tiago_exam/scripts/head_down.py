#!/usr/bin/env python3
import sys
import time
from threading import Thread

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


HEAD_ACTION = "/head_controller/follow_joint_trajectory"
HEAD_PAN = 0.0
HEAD_TILT = -0.98
TRAJECTORY_SIM_TIME = 2.0
ACTION_TIMEOUT_WALL = 35.0
POSITION_TOL = 0.03


class HeadDown(Node):
    def __init__(self):
        super().__init__("task3_head_down")

        self.head_1 = None
        self.head_2 = None

        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            HEAD_ACTION,
        )

        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_cb,
            20,
        )

    def joint_cb(self, msg):
        positions = dict(zip(msg.name, msg.position))
        self.head_1 = positions.get("head_1_joint", self.head_1)
        self.head_2 = positions.get("head_2_joint", self.head_2)

    @staticmethod
    def wait_future(future, timeout):
        deadline = time.time() + timeout
        while rclpy.ok() and not future.done() and time.time() < deadline:
            time.sleep(0.05)
        return future.done()

    def run_command(self):
        self.get_logger().info(
            "Commanding head down: pan={:.2f}, tilt={:.2f}".format(
                HEAD_PAN, HEAD_TILT
            )
        )

        if not self.client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error(
                "{} action server is unavailable.".format(HEAD_ACTION)
            )
            return False

        trajectory = JointTrajectory()
        trajectory.joint_names = [
            "head_1_joint",
            "head_2_joint",
        ]

        point = JointTrajectoryPoint()
        point.positions = [HEAD_PAN, HEAD_TILT]
        point.time_from_start.sec = int(TRAJECTORY_SIM_TIME)
        point.time_from_start.nanosec = int(
            (TRAJECTORY_SIM_TIME - int(TRAJECTORY_SIM_TIME)) * 1e9
        )
        trajectory.points = [point]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        send_future = self.client.send_goal_async(goal)
        if not self.wait_future(send_future, 15.0):
            self.get_logger().error("Timed out sending head goal.")
            return False

        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("Head trajectory goal was rejected.")
            return False

        self.get_logger().info("Head goal accepted; waiting for execution...")

        result_future = handle.get_result_async()
        deadline = time.time() + ACTION_TIMEOUT_WALL

        while rclpy.ok() and time.time() < deadline:
            if (
                self.head_1 is not None
                and self.head_2 is not None
                and abs(self.head_1 - HEAD_PAN) <= POSITION_TOL
                and abs(self.head_2 - HEAD_TILT) <= POSITION_TOL
            ):
                self.get_logger().info(
                    "HEAD DOWN reached from /joint_states: "
                    "head_1={:.3f}, head_2={:.3f}".format(
                        self.head_1, self.head_2
                    )
                )
                return True

            if result_future.done():
                wrapped = result_future.result()
                if (
                    wrapped is not None
                    and wrapped.status == GoalStatus.STATUS_SUCCEEDED
                ):
                    self.get_logger().info(
                        "Head action succeeded: head_1={}, head_2={}".format(
                            "unknown" if self.head_1 is None else "{:.3f}".format(self.head_1),
                            "unknown" if self.head_2 is None else "{:.3f}".format(self.head_2),
                        )
                    )
                    return True

                status = None if wrapped is None else wrapped.status
                self.get_logger().error(
                    "Head action ended with status {}.".format(status)
                )
                return False

            time.sleep(0.05)

        self.get_logger().error(
            "Head did not reach target within {:.1f}s wall time. "
            "Last joint state: head_1={}, head_2={}".format(
                ACTION_TIMEOUT_WALL,
                "unknown" if self.head_1 is None else "{:.3f}".format(self.head_1),
                "unknown" if self.head_2 is None else "{:.3f}".format(self.head_2),
            )
        )
        return False


def main():
    rclpy.init()
    node = HeadDown()

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()

    success = False
    try:
        time.sleep(1.0)
        success = node.run_command()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        thread.join(timeout=1.0)

    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
