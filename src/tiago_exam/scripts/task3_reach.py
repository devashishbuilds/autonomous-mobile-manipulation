#!/usr/bin/env python3
"""
Task 3 REACH : Group 18
"""

import math
import os
import sys
import time

import rclpy
import yaml

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import tf2_ros


LOCATION_FILE = os.path.expanduser("~/tiago_ws/amr_exam/locations.yaml")

TIMEOUT = 600.0

HANDOFF_MAP_DISTANCE = 0.50
HANDOFF_TABLE_RANGE = 0.85
PICK_HANDOFF_MAP_DISTANCE = 0.20
PICK_HANDOFF_TABLE_RANGE = 0.60
PLACE_HANDOFF_MAP_DISTANCE = 0.20
PLACE_HANDOFF_TABLE_RANGE = 0.60
NAV_FINISHED_ACCEPT_DISTANCE = 0.60
NAV_SPEED_PERCENT = 35.0
NAV_NORMAL_SPEED_PERCENT = 100.0

MARKER_STALE = 2.0
READY_HOLD_TIME = 0.50

HEAD_TILT = -0.98
HEAD_SEARCH_PANS = [0.00, -0.08, 0.08, -0.14, 0.14, -0.20, 0.20]
HEAD_MOVE_TIME = 0.8
HEAD_HOLD_TIME = 0.9
HEAD_SEARCH_TIMEOUT = 30.0

MAX_NAV_RETRIES = 10
RETRY_SETTLE_TIME = 2.0
RETRY_MIN_PROGRESS = 0.05

CANCEL_TIMEOUT = 3.0
STOP_BURST_TIME = 0.8


class ReachLocation(Node):

    def __init__(self, which, cube_id=None):
        super().__init__("task3_reach")

        self.which = which
        self.cube_id = cube_id
        self.target = self.load_pose(which)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self,
        )

        if self.target is None:
            raise RuntimeError(
                "Could not load saved {} pose.".format(which)
            )

        # Pose / localization.
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.have_amcl = False

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            "navigate_to_pose",
        )
        self.nav_cancel_client = self.create_client(
            CancelGoal,
            "/navigate_to_pose/_action/cancel_goal",
        )
        self.goal_handle = None
        self.navigating = False
        self.nav_finished = False
        self.nav_status = None
        self.nav_feedback_distance = None

        self.nav_attempt = 0
        self.attempt_start_distance = None
        self.retry_after = None

        self.cmd_pub = self.create_publisher(Twist, "/key_vel", 10)
        self.speed_limit_pub = self.create_publisher(
            SpeedLimit,
            "/speed_limit",
            10,
        )

        self.head_pub = self.create_publisher(
            JointTrajectory,
            "/head_controller/joint_trajectory",
            10,
        )
        # Marker state.
        self.pick_table_time = None
        self.pick_table_x = None
        self.pick_table_y = None

        self.place_table_time = None
        self.place_table_x = None
        self.place_table_y = None

        self.cube63_time = None
        self.cube582_time = None

        self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self.amcl_cb,
            10,
        )
        self.create_subscription(
            PoseStamped,
            "/aruco_pick_table/pose",
            self.pick_table_cb,
            10,
        )
        self.create_subscription(
            PoseStamped,
            "/aruco_place_table/pose",
            self.place_table_cb,
            10,
        )
        self.create_subscription(
            PoseStamped,
            "/aruco63/pose",
            self.cube63_cb,
            10,
        )
        self.create_subscription(
            PoseStamped,
            "/aruco582/pose",
            self.cube582_cb,
            10,
        )

        # Fully event-driven like Task 2.
        self.start_wall = time.time()
        self.last_log = 0.0
        self.done = False
        self.success = False
        self.started_navigation = False
        self.head_initialized = False
        self.head_init_time = None
        self.pick_search_start = None
        self.pick_search_index = 0
        self.pick_ready_start = None
        self.place_search_start = None
        self.place_search_index = 0
        self.mode = "START"

        self.create_timer(0.10, self.state_machine)

        self.get_logger().info(
            "TASK3 REACH - TASK2 NAV STYLE + V5 HANDOFF (TF POSE FIX)"
        )

    def load_pose(self, which):
        try:
            with open(LOCATION_FILE, "r") as stream:
                data = yaml.safe_load(stream)

            entry = data[which]

            pose = PoseStamped()
            pose.header.frame_id = "map"

            pose.pose.position.x = float(entry["position"]["x"])
            pose.pose.position.y = float(entry["position"]["y"])
            pose.pose.position.z = float(
                entry["position"].get("z", 0.0)
            )

            pose.pose.orientation.x = float(entry["orientation"]["x"])
            pose.pose.orientation.y = float(entry["orientation"]["y"])
            pose.pose.orientation.z = float(entry["orientation"]["z"])
            pose.pose.orientation.w = float(entry["orientation"]["w"])

            pose.header.stamp.sec = 0
            pose.header.stamp.nanosec = 0

            return pose

        except Exception as exc:
            self.get_logger().error(
                "Could not load {}: {}".format(which, exc)
            )
            return None

    def amcl_cb(self, msg):
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        self.have_amcl = True

    def update_pose_from_tf(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                "map",
                "base_footprint",
                rclpy.time.Time(),
            )
            self.robot_x = float(tf.transform.translation.x)
            self.robot_y = float(tf.transform.translation.y)
            self.have_amcl = True
            return True
        except Exception:
            return False

    def pick_table_cb(self, msg):
        self.pick_table_time = time.time()
        self.pick_table_x = float(msg.pose.position.x)
        self.pick_table_y = float(msg.pose.position.y)

    def place_table_cb(self, msg):
        self.place_table_time = time.time()
        self.place_table_x = float(msg.pose.position.x)
        self.place_table_y = float(msg.pose.position.y)

    def cube63_cb(self, _msg):
        self.cube63_time = time.time()

    def cube582_cb(self, _msg):
        self.cube582_time = time.time()

    @staticmethod
    def fresh(timestamp):
        return (
            timestamp is not None
            and time.time() - timestamp <= MARKER_STALE
        )

    def requested_cube_visible(self):
        if self.cube_id == 63:
            return self.fresh(self.cube63_time)
        if self.cube_id == 582:
            return self.fresh(self.cube582_time)
        return False

    def table_visible(self):
        if self.which == "pick":
            return self.fresh(self.pick_table_time)
        return self.fresh(self.place_table_time)

    def table_range(self):
        if self.which == "pick":
            x, y = self.pick_table_x, self.pick_table_y
        else:
            x, y = self.place_table_x, self.place_table_y

        if x is None or y is None:
            return float("inf")

        return math.hypot(x, y)

    def map_distance(self):
        return math.hypot(
            self.robot_x - self.target.pose.position.x,
            self.robot_y - self.target.pose.position.y,
        )

    def command_head(self, pan, tilt=HEAD_TILT, seconds=HEAD_MOVE_TIME):
        trajectory = JointTrajectory()
        trajectory.joint_names = [
            "head_1_joint",
            "head_2_joint",
        ]

        point = JointTrajectoryPoint()
        point.positions = [float(pan), float(tilt)]

        whole = int(seconds)
        point.time_from_start.sec = whole
        point.time_from_start.nanosec = int(
            (seconds - whole) * 1e9
        )

        trajectory.points = [point]
        self.head_pub.publish(trajectory)

    def stop_robot(self):
        # Same idea as Task 2: zero only through /key_vel.
        for _ in range(6):
            self.cmd_pub.publish(Twist())

    def set_nav_speed_percent(self, percent):
        msg = SpeedLimit()
        msg.percentage = True
        msg.speed_limit = float(percent)

        for _ in range(3):
            self.speed_limit_pub.publish(msg)

    def navigate_to_saved_pose(self):
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                "Nav2 navigate_to_pose unavailable."
            )
            return False

        self.target.header.stamp.sec = 0
        self.target.header.stamp.nanosec = 0

        goal = NavigateToPose.Goal()
        goal.pose = self.target

        self.nav_attempt += 1
        self.navigating = True
        self.nav_finished = False
        self.nav_status = None
        self.nav_feedback_distance = None
        self.attempt_start_distance = (
            self.map_distance() if self.have_amcl else None
        )

        self.set_nav_speed_percent(NAV_SPEED_PERCENT)

        self.get_logger().info(
            "Nav2 attempt {}/{} -> {} at {:.0f}% speed"
            .format(
                self.nav_attempt,
                MAX_NAV_RETRIES + 1,
                self.which,
                NAV_SPEED_PERCENT,
            )
        )

        future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=self.nav_feedback,
        )
        future.add_done_callback(self.nav_response)
        return True

    def nav_response(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(
                "Nav2 goal response error: {}".format(exc)
            )
            self.navigating = False
            self.nav_finished = True
            self.nav_status = -1
            return

        if handle is None or not handle.accepted:
            self.get_logger().error("Nav2 goal rejected.")
            self.navigating = False
            self.nav_finished = True
            self.nav_status = -1
            return

        self.goal_handle = handle

        result_future = handle.get_result_async()
        result_future.add_done_callback(self.nav_done)

    def nav_feedback(self, feedback_msg):
        try:
            self.nav_feedback_distance = float(
                feedback_msg.feedback.distance_remaining
            )
        except Exception:
            return

        self.get_logger().info(
            "Nav2 remaining {:.2f} m"
            .format(self.nav_feedback_distance),
            throttle_duration_sec=4.0,
        )

    def nav_done(self, future):
        try:
            self.nav_status = future.result().status
        except Exception:
            self.nav_status = -1

        self.navigating = False
        self.nav_finished = True
        self.goal_handle = None

        if self.nav_status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Nav2 goal SUCCEEDED.")
        elif self.nav_status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info("Nav2 goal CANCELED.")
        else:
            self.get_logger().warn(
                "Nav2 goal ended status={}."
                .format(self.nav_status)
            )

    def cancel_goal(self):
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.goal_handle = None

        self.navigating = False

    def cancel_all_nav_goals(self):
        # Kept intentionally close to Task 2.
        self.cancel_goal()

        if self.nav_cancel_client.wait_for_service(timeout_sec=1.0):
            try:
                request = CancelGoal.Request()
                self.nav_cancel_client.call_async(request)
            except Exception:
                pass

        self.stop_robot()

    def finish_success(self):
        self.cancel_all_nav_goals()
        self.stop_robot()
        self.set_nav_speed_percent(NAV_NORMAL_SPEED_PERCENT)
        self.success = True
        self.done = True
        self.mode = "DONE"

    def finish_failure(self, message):
        self.get_logger().error(message)
        self.cancel_all_nav_goals()
        self.stop_robot()
        self.set_nav_speed_percent(NAV_NORMAL_SPEED_PERCENT)
        self.success = False
        self.done = True
        self.mode = "DONE"

    def begin_pick_search(self):
        self.cancel_all_nav_goals()
        self.pick_search_start = time.time()
        self.pick_search_index = 0
        self.pick_ready_start = None
        self.mode = "PICK_SEARCH"

        self.get_logger().info(
            "BASE FROZEN - head-only search for table 26 + cube {}"
            .format(self.cube_id)
        )

    def begin_place_search(self):
        self.cancel_all_nav_goals()
        self.place_search_start = time.time()
        self.place_search_index = 0
        self.mode = "PLACE_SEARCH"

        self.get_logger().info(
            "BASE FROZEN - waiting/head-searching for marker 238"
        )

    def state_machine(self):
        if self.done:
            return

        if time.time() - self.start_wall > TIMEOUT:
            self.finish_failure(
                "Reach timeout after {:.0f}s.".format(TIMEOUT)
            )
            return

        if self.mode == "START":
            if not self.head_initialized:
                self.get_logger().info(
                    "State machine running. Initializing head..."
                )
                self.command_head(0.0, HEAD_TILT, 1.5)
                self.head_initialized = True
                self.head_init_time = time.time()
                return

            if time.time() - self.head_init_time < 1.7:
                return

            if not self.have_amcl:
                self.update_pose_from_tf()

            if not self.have_amcl:
                self.get_logger().info(
                    "Waiting for localized pose (TF map->base_footprint)...",
                    throttle_duration_sec=2.0,
                )
                return

            self.get_logger().info(
                "Localized pose available. Starting NavigateToPose."
            )
            self.mode = "NAV"
            self.navigate_to_saved_pose()
            return

        if self.mode == "NAV":
            self.update_pose_from_tf()
            if not self.have_amcl:
                return

            dist = self.map_distance()
            table_ok = self.table_visible()
            marker_range = self.table_range()

            if time.time() - self.last_log > 1.5:
                if self.which == "pick":
                    self.get_logger().info(
                        "NAV: map_dist={:.2f}m table26={} range={:.2f}m "
                        "cube{}={}"
                        .format(
                            dist,
                            table_ok,
                            marker_range,
                            self.cube_id,
                            self.requested_cube_visible(),
                        )
                    )
                else:
                    self.get_logger().info(
                        "NAV: map_dist={:.2f}m table238={} range={:.2f}m"
                        .format(
                            dist,
                            table_ok,
                            marker_range,
                        )
                    )
                self.last_log = time.time()

            # Keep the original handoff logic, but require the robot to
            # get closer for PICK so the cube remains safely reachable.
            handoff_map_distance = (
                PICK_HANDOFF_MAP_DISTANCE
                if self.which == "pick"
                else PLACE_HANDOFF_MAP_DISTANCE
            )
            handoff_table_range = (
                PICK_HANDOFF_TABLE_RANGE
                if self.which == "pick"
                else PLACE_HANDOFF_TABLE_RANGE
            )

            if (
                table_ok
                and dist <= handoff_map_distance
                and marker_range <= handoff_table_range
            ):
                self.get_logger().info(
                    "TABLE VISIBLE + NEAR SAVED POSE -> freeze base"
                )

                if self.which == "place":
                    self.finish_success()
                else:
                    self.begin_pick_search()
                return

            if not self.nav_finished:
                return

            if dist <= NAV_FINISHED_ACCEPT_DISTANCE:
                self.get_logger().warn(
                    "Nav2 finished near saved pose at {:.2f}m."
                    .format(dist)
                )

                if self.which == "place":
                    if table_ok:
                        self.finish_success()
                    else:
                        self.begin_place_search()
                else:
                    self.begin_pick_search()
                return

            if self.nav_attempt <= MAX_NAV_RETRIES:
                moved = None
                if self.attempt_start_distance is not None:
                    moved = self.attempt_start_distance - dist

                self.get_logger().warn(
                    "Nav2 stopped {:.2f}m from target; retrying same saved "
                    "pose ({}/{}){}"
                    .format(
                        dist,
                        self.nav_attempt,
                        MAX_NAV_RETRIES,
                        ""
                        if moved is None
                        else ", progress={:+.2f}m".format(moved),
                    )
                )

                self.cancel_all_nav_goals()
                self.nav_finished = False
                self.nav_status = None
                self.retry_after = time.time() + RETRY_SETTLE_TIME
                self.mode = "RETRY_WAIT"
                return

            self.finish_failure(
                "Nav2 failed after {} attempts; still {:.2f}m from target."
                .format(self.nav_attempt, dist)
            )
            return

        if self.mode == "RETRY_WAIT":
            self.stop_robot()

            if time.time() < self.retry_after:
                return

            self.mode = "NAV"
            self.navigate_to_saved_pose()
            return

        if self.mode == "PICK_SEARCH":
            self.stop_robot()

            table_ok = self.fresh(self.pick_table_time)
            cube_ok = self.requested_cube_visible()

            if table_ok and cube_ok:
                if self.pick_ready_start is None:
                    self.pick_ready_start = time.time()

                if (
                    time.time() - self.pick_ready_start
                    >= READY_HOLD_TIME
                ):
                    self.get_logger().info(
                        "PICK REACH LOCKED - table 26 + cube {} visible"
                        .format(self.cube_id)
                    )
                    self.finish_success()
                    return
            else:
                self.pick_ready_start = None

            if (
                time.time() - self.pick_search_start
                > HEAD_SEARCH_TIMEOUT
            ):
                self.finish_failure(
                    "Timed out searching for table 26 + cube {}."
                    .format(self.cube_id)
                )
                return

            phase = int(
                (time.time() - self.pick_search_start)
                / (HEAD_MOVE_TIME + HEAD_HOLD_TIME)
            )
            if phase != self.pick_search_index:
                self.pick_search_index = phase
                pan = HEAD_SEARCH_PANS[
                    phase % len(HEAD_SEARCH_PANS)
                ]
                self.command_head(pan)
            return

        if self.mode == "PLACE_SEARCH":
            self.stop_robot()

            if self.table_visible():
                self.get_logger().info(
                    "PLACE REACH LOCKED - marker 238 visible"
                )
                self.finish_success()
                return

            if (
                time.time() - self.place_search_start
                > HEAD_SEARCH_TIMEOUT
            ):
                self.finish_failure(
                    "Timed out waiting for marker 238."
                )
                return

            phase = int(
                (time.time() - self.place_search_start) / 0.9
            )
            if phase != self.place_search_index:
                self.place_search_index = phase
                pan = HEAD_SEARCH_PANS[
                    phase % len(HEAD_SEARCH_PANS)
                ]
                self.command_head(pan)
            return

def main():
    args = remove_ros_args(args=sys.argv)

    if len(args) < 2 or args[1] not in ("pick", "place"):
        print("Usage:")
        print("  ros2 run tiago_exam task3_reach.py pick [63|582]")
        print("  ros2 run tiago_exam task3_reach.py place")
        return 2

    which = args[1]
    cube_id = None

    if which == "pick":
        if len(args) != 3 or args[2] not in ("63", "582"):
            print("Usage: ros2 run tiago_exam task3_reach.py pick [63|582]")
            return 2
        cube_id = int(args[2])
    elif len(args) != 2:
        print("Usage: ros2 run tiago_exam task3_reach.py place")
        return 2

    rclpy.init()

    try:
        node = ReachLocation(which, cube_id)
    except Exception as exc:
        print("Failed to initialize reach node: {}".format(exc))
        rclpy.shutdown()
        return 1

    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.cancel_all_nav_goals()
        node.stop_robot()
        success = node.success
        node.destroy_node()
        rclpy.shutdown()

    if success:
        if which == "pick":
            print(
                "REACHED PICK LOCATION FOR CUBE {} - BASE FROZEN"
                .format(cube_id)
            )
        else:
            print("REACHED PLACE LOCATION - BASE FROZEN")
    else:
        print("FAILED TO REACH {}".format(which.upper()))

    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
