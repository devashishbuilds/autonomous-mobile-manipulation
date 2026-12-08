#!/usr/bin/env python3

import sys

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


ARM_ACTION = "/arm_controller/follow_joint_trajectory"
TORSO_ACTION = "/torso_controller/follow_joint_trajectory"

ARM_JOINTS = [
    "arm_1_joint",
    "arm_2_joint",
    "arm_3_joint",
    "arm_4_joint",
    "arm_5_joint",
    "arm_6_joint",
    "arm_7_joint",
]

ARM_TUCK = [2.6, -1.5, 0.6, 2.0, 1.2, -1.39, 2.0]
TORSO_TUCK = 0.0

ARM_TIME = 5.0
TORSO_TIME = 3.0
SERVER_TIMEOUT = 20.0
RESULT_TIMEOUT = 60.0


class TuckArm(Node):

    def __init__(self):
        super().__init__("tuck_arm")

        self.arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            ARM_ACTION,
        )

        self.torso_client = ActionClient(
            self,
            FollowJointTrajectory,
            TORSO_ACTION,
        )

    def execute_trajectory(
        self,
        client,
        joints,
        positions,
        duration,
        label,
    ):
        self.get_logger().info("{}...".format(label))

        if not client.wait_for_server(
            timeout_sec=SERVER_TIMEOUT
        ):
            self.get_logger().error(
                "{} action server is unavailable.".format(label)
            )
            return False

        trajectory = JointTrajectory()
        trajectory.joint_names = list(joints)

        point = JointTrajectoryPoint()
        point.positions = [float(x) for x in positions]

        whole = int(duration)
        point.time_from_start.sec = whole
        point.time_from_start.nanosec = int(
            (duration - whole) * 1e9
        )

        trajectory.points = [point]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        send_future = client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self,
            send_future,
            timeout_sec=SERVER_TIMEOUT,
        )

        if not send_future.done():
            self.get_logger().error(
                "{} goal-send timed out.".format(label)
            )
            return False

        handle = send_future.result()

        if handle is None or not handle.accepted:
            self.get_logger().error(
                "{} goal was rejected.".format(label)
            )
            return False

        result_future = handle.get_result_async()

        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=RESULT_TIMEOUT,
        )

        if not result_future.done():
            self.get_logger().error(
                "{} execution timed out.".format(label)
            )
            return False

        wrapped = result_future.result()

        if (
            wrapped is None
            or wrapped.status != GoalStatus.STATUS_SUCCEEDED
        ):
            status = (
                None if wrapped is None else wrapped.status
            )

            self.get_logger().error(
                "{} failed with action status {}.".format(
                    label,
                    status,
                )
            )
            return False

        self.get_logger().info(
            "{} complete.".format(label)
        )
        return True

    def run(self):
        self.get_logger().info("Tucking arm...")

        if not self.execute_trajectory(
            self.arm_client,
            ARM_JOINTS,
            ARM_TUCK,
            ARM_TIME,
            "Arm tuck",
        ):
            return False

        if not self.execute_trajectory(
            self.torso_client,
            ["torso_lift_joint"],
            [TORSO_TUCK],
            TORSO_TIME,
            "Torso lower",
        ):
            return False

        self.get_logger().info("Done!")
        return True


def main():
    rclpy.init()
    node = TuckArm()

    try:
        success = node.run()
    except KeyboardInterrupt:
        success = False
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
