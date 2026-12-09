#!/usr/bin/env python3
"""
Task 3 PLACE operation : Group 18

"""

import math
import statistics
import sys
import time
from collections import deque
from threading import Thread

import PyKDL as kdl
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from linkattacher_msgs.srv import DetachLink
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import tf2_ros

from pymoveit2 import MoveIt2

JOINT_NAMES = [
    "torso_lift_joint",
    "arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint",
    "arm_5_joint", "arm_6_joint", "arm_7_joint"]
GROUP = "arm_torso"
ARM_GROUP = "arm"
ARM_JOINT_NAMES = ["arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint", "arm_5_joint", "arm_6_joint", "arm_7_joint"]
BASE_LINK = "base_link"
END_EFFECTOR = "gripper_grasping_frame"
PLANNER = "RRTConnectkConfigDefault"
MAX_VEL = 0.30
MAX_ACC = 0.30
FINAL_VEL = 0.12
FINAL_ACC = 0.12
READY_ARM = [2.6, -1.5, 0.6, 2.0, 1.2, -1.39, 2.0]
CARRY_ARM = [2.6, -1.5, 0.6, 2.0, 1.2, -1.39, 2.0]
TORSO_DEFAULT = 0.15
TORSO_RETRY = 0.30
TOP_DOWN_QUAT = [0.0, 0.70711, 0.0, 0.70711]
CAMERA_FRAME = "head_front_camera_rgb_optical_frame"
PLACE_MARKER_FRAME = "place_table_marker_frame"
PLACE_INSET = 0.06 # Go 6 cm inward from the front face.
PLACE_LATERAL_OFFSET = {63: -0.07, 582: 0.07,}
PLACE_GRASP_FRAME_Z = 0.342 # 0.197 table + 0.035 cube half + 0.105 pick grasp offset + ~0.005 clearance.
PLACE_HOVER = 0.18
SAFE_TORSO_UP = 0.30
NAV_TORSO = 0.15
TORSO_MIN = 0.01
TORSO_MAX = 0.34
TORSO_RAISE_TIME = 2.2
TORSO_DESCEND_TIME = 2.8
TORSO_POSITION_TOL = 0.012
TORSO_ACTION_TIMEOUT = 30.0
TORSO_SETTLE_TIME = 0.40
ACTION_SEND_TIMEOUT = 20.0
LINK_SERVICE_WAIT_TIMEOUT = 15.0
LINK_RESPONSE_TIMEOUT = 45.0
MIN_SAMPLES = 10
MAX_SAMPLES = 60
SAMPLE_TIMEOUT = 12.0
MAX_POSITION_SPREAD = 0.050
MAX_MARKER_RANGE = 2.0
MAX_MARKER_ABS_Y = 1.50
MIN_MARKER_Z = 0.02
MAX_MARKER_Z = 1.50

GRIPPER_JOINTS = ["gripper_left_finger_joint", "gripper_right_finger_joint"]
GRIPPER_ACTION = "/gripper_controller/follow_joint_trajectory"
TORSO_ACTION = "/torso_controller/follow_joint_trajectory"

OPEN_POS = 0.044
OPEN_TIME = 3.0
GRIPPER_TIMEOUT = 25.0

ROBOT_MODEL = "tiago"
GRIPPER_LINK = "gripper_left_finger_link"

CUBE_MODELS = {63: "aruco_cube_exam_id63", 582: "aruco_cube_exam_id582"}
CUBE_LINK = "link"

def frame_from_transform(transform):
    return kdl.Frame(
        kdl.Rotation.Quaternion(
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        ),
        kdl.Vector(
            transform.translation.x,
            transform.translation.y,
            transform.translation.z,
        ),
    )

def frame_from_pose(pose):
    return kdl.Frame(
        kdl.Rotation.Quaternion(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ),
        kdl.Vector(
            pose.position.x,
            pose.position.y,
            pose.position.z,
        ),
    )

def dot(a, b):
    return a.x() * b.x() + a.y() * b.y() + a.z() * b.z()

class PlaceCube(Node):

    def __init__(self, cube_id):
        super().__init__("task3_place")

        self.cube_id = cube_id
        self.cube_model = CUBE_MODELS[cube_id]

        self.get_logger().info("TASK3 PLACE"
        )
        self.get_logger().info("Marker source: /aruco_place_table/pose + TF fallback ""'{}'".format(PLACE_MARKER_FRAME))
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener( self.tf_buffer, self)
        self.samples = deque(maxlen=MAX_SAMPLES)
        self.torso_pos = None
        self.create_subscription( JointState,"/joint_states", self.joint_cb, 20)
        self.pose_messages = 0
        self.pose_accepted = 0
        self.tf_accepted = 0
        self.rejected = 0
        self.last_debug = None
        self.create_subscription(PoseStamped, "/aruco_place_table/pose", self.marker_cb, 10)
        self.create_timer(0.10, self.poll_marker_tf)

        cb = ReentrantCallbackGroup()

        self.arm_moveit = MoveIt2(
            node=self,
            joint_names=ARM_JOINT_NAMES,
            base_link_name=BASE_LINK,
            end_effector_name=END_EFFECTOR,
            group_name=ARM_GROUP,
            callback_group=cb,
        )
        self.arm_moveit.planner_id = PLANNER
        self.arm_moveit.max_velocity = MAX_VEL
        self.arm_moveit.max_acceleration = MAX_ACC

        self.gripper_client = ActionClient(
            self,
            FollowJointTrajectory,
            GRIPPER_ACTION,
            callback_group=cb,
        )

        self.torso_client = ActionClient(
            self,
            FollowJointTrajectory,
            TORSO_ACTION,
            callback_group=cb,
        )

        self.detach_client = self.create_client(
            DetachLink,
            "/DETACHLINK",
        )
    def joint_cb(self, msg):
        positions = dict(zip(msg.name, msg.position))
        self.torso_pos = positions.get(
            "torso_lift_joint",
            self.torso_pos,
        )

    def camera_position(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                BASE_LINK,
                CAMERA_FRAME,
                rclpy.time.Time(),
            )
            t = tf.transform.translation
            return kdl.Vector(t.x, t.y, t.z)
        except Exception:
            return None

    def add_marker_frame(self, marker, source_name):
        mx = marker.p.x()
        my = marker.p.y()
        mz = marker.p.z()

        normal = marker.M.UnitZ()
        cam = self.camera_position()
        if cam is not None:
            to_camera = cam - marker.p
            if dot(normal, to_camera) < 0.0:
                normal = kdl.Vector(
                    -normal.x(), -normal.y(), -normal.z()
                )
        else:
            to_robot = kdl.Vector(-mx, -my, -mz)
            if dot(normal, to_robot) < 0.0:
                normal = kdl.Vector(
                    -normal.x(), -normal.y(), -normal.z()
                )
        nx = normal.x()
        ny = normal.y()
        horizontal_len = math.hypot(nx, ny)
        if horizontal_len < 0.20:
            self.rejected += 1
            self.last_debug = (
                source_name, mx, my, mz,
                normal.x(), normal.y(), normal.z(),
                "normal_projection",
            )
            return False
        nx /= horizontal_len
        ny /= horizontal_len
        marker_range = math.hypot(mx, my)
        if not (
            math.isfinite(mx)
            and math.isfinite(my)
            and math.isfinite(mz)
            and marker_range < MAX_MARKER_RANGE
            and abs(my) < MAX_MARKER_ABS_Y
            and MIN_MARKER_Z < mz < MAX_MARKER_Z
        ):
            self.rejected += 1
            self.last_debug = (
                source_name, mx, my, mz,
                nx, ny, normal.z(),
                "sanity",
            )
            return False
        self.samples.append((mx, my, mz, nx, ny))
        if source_name == "pose_topic":
            self.pose_accepted += 1
        else:
            self.tf_accepted += 1
        self.last_debug = (source_name, mx, my, mz, nx, ny, normal.z(),"accepted")
        return True

    def marker_cb(self, msg):
        self.pose_messages += 1
        source = msg.header.frame_id or "base_footprint"

        try:
            base_from_source = self.tf_buffer.lookup_transform(
                BASE_LINK,
                source,
                rclpy.time.Time())
            marker = (
                frame_from_transform(base_from_source.transform)
                * frame_from_pose(msg.pose))
            self.add_marker_frame(marker, "pose_topic")
        except Exception as exc:
            self.last_debug = (
                "pose_topic", 0, 0, 0, 0, 0, 0,
                "TF error: {}".format(exc))

    def poll_marker_tf(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                BASE_LINK,
                PLACE_MARKER_FRAME,
                rclpy.time.Time() )
            marker = frame_from_transform(tf.transform)
            self.add_marker_frame(marker, "tf_frame")
        except Exception:
            pass

    def stable_place_marker(self):
        self.samples.clear()
        self.pose_messages = 0
        self.pose_accepted = 0
        self.tf_accepted = 0
        self.rejected = 0
        self.last_debug = None

        start = time.time()
        last_log = 0.0

        self.get_logger().info("Collecting stable marker 238 measurements...")

        while rclpy.ok() and time.time() - start < SAMPLE_TIMEOUT:
            if len(self.samples) >= MIN_SAMPLES:
                xs = [s[0] for s in self.samples]
                ys = [s[1] for s in self.samples]
                zs = [s[2] for s in self.samples]
                spread = max(
                    max(xs) - min(xs),
                    max(ys) - min(ys),
                    max(zs) - min(zs),)
                if spread <= MAX_POSITION_SPREAD:
                    break

            if time.time() - last_log > 2.0:
                self.get_logger().info(
                    "marker samples={} | pose msgs={} accepted={} | "
                    "TF accepted={} | rejected={}".format(
                        len(self.samples),
                        self.pose_messages,
                        self.pose_accepted,
                        self.tf_accepted,
                        self.rejected,
                    )
                )
                last_log = time.time()
            time.sleep(0.05)

        if len(self.samples) < MIN_SAMPLES:
            self.get_logger().error(
                "Could not acquire marker 238: only {}/{} valid samples. "
                "pose_msgs={} pose_ok={} tf_ok={} rejected={}".format(
                    len(self.samples),
                    MIN_SAMPLES,
                    self.pose_messages,
                    self.pose_accepted,
                    self.tf_accepted,
                    self.rejected,
                )
            )
            if self.last_debug is not None:
                self.get_logger().error(
                    "Last marker diagnostic: {}".format(self.last_debug)
                )
            self.get_logger().error(
                "Check: ros2 topic echo /aruco_place_table/pose --once"
            )
            self.get_logger().error(
                "Check: ros2 run tf2_ros tf2_echo "
                "base_link place_table_marker_frame"
            )
            return None

        xs = [s[0] for s in self.samples]
        ys = [s[1] for s in self.samples]
        zs = [s[2] for s in self.samples]

        spread = max(
            max(xs) - min(xs),
            max(ys) - min(ys),
            max(zs) - min(zs),
        )

        if spread > MAX_POSITION_SPREAD:
            self.get_logger().error(
                "Marker 238 is too noisy: {:.3f} m spread.".format(
                    spread
                )
            )
            return None

        mx = float(statistics.median(xs))
        my = float(statistics.median(ys))
        mz = float(statistics.median(zs))

        nx = float(statistics.median([s[3] for s in self.samples]))
        ny = float(statistics.median([s[4] for s in self.samples]))

        nlen = math.hypot(nx, ny)
        nx /= nlen
        ny /= nlen

        self.get_logger().info(
            "Marker 238 ACCEPTED: x={:.3f} y={:.3f} z={:.3f}, "
            "outward=({:.3f}, {:.3f}), spread={:.3f} m".format(
                mx, my, mz, nx, ny, spread
            )
        )
        self.get_logger().info(
            "Acquisition sources: pose_ok={}, tf_ok={}".format(
                self.pose_accepted,
                self.tf_accepted,
            )
        )
        return mx, my, mz, nx, ny
    @staticmethod
    def wait_future(future, timeout):
        start = time.time()
        while rclpy.ok() and not future.done():
            if time.time() - start > timeout:
                return False
            time.sleep(0.02)
        return future.done()

    def open_gripper(self):
        if not self.gripper_client.wait_for_server(timeout_sec=ACTION_SEND_TIMEOUT):
            self.get_logger().error(
                "Gripper trajectory action is unavailable."
            )
            return False

        traj = JointTrajectory()
        traj.joint_names = GRIPPER_JOINTS

        point = JointTrajectoryPoint()
        point.positions = [OPEN_POS, OPEN_POS]
        point.time_from_start.sec = int(OPEN_TIME)
        point.time_from_start.nanosec = int(
            (OPEN_TIME - int(OPEN_TIME)) * 1e9
        )
        traj.points = [point]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj

        sf = self.gripper_client.send_goal_async(goal)
        if not self.wait_future(sf, 5.0):
            self.get_logger().error("Timed out sending gripper-open goal.")
            return False

        handle = sf.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("Gripper-open goal rejected.")
            return False

        rf = handle.get_result_async()
        if not self.wait_future(rf, GRIPPER_TIMEOUT):
            self.get_logger().error("Gripper-open action timed out.")
            return False

        wrapped = rf.result()
        if wrapped is None or wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                "Gripper-open action did not succeed."
            )
            return False

        return True

    def current_torso(self):
        if self.torso_pos is not None and math.isfinite(self.torso_pos):
            return float(self.torso_pos)
        return None

    def wait_for_torso_state(self, timeout=3.0):
        deadline = time.time() + timeout
        while rclpy.ok() and time.time() < deadline:
            if self.current_torso() is not None:
                return True
            time.sleep(0.05)
        self.get_logger().error("No torso_lift_joint state received.")
        return False

    def set_torso(self, target, seconds, label):
        """Move ONLY torso_lift_joint while seven arm joints remain fixed."""
        target = float(target)

        if not (TORSO_MIN <= target <= TORSO_MAX):
            self.get_logger().error(
                "{} torso target {:.3f} outside [{:.2f}, {:.2f}]".format(
                    label, target, TORSO_MIN, TORSO_MAX
                )
            )
            return False

        if not self.torso_client.wait_for_server(timeout_sec=ACTION_SEND_TIMEOUT):
            self.get_logger().error("Torso trajectory action unavailable.")
            return False

        trajectory = JointTrajectory()
        trajectory.joint_names = ["torso_lift_joint"]
        point = JointTrajectoryPoint()
        point.positions = [target]
        whole = int(seconds)
        point.time_from_start.sec = whole
        point.time_from_start.nanosec = int((seconds - whole) * 1e9)
        trajectory.points = [point]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        self.get_logger().info("{}: torso -> {:.3f} m (arm held fixed)".format(label, target))

        sf = self.torso_client.send_goal_async(goal)
        if not self.wait_future(sf, ACTION_SEND_TIMEOUT):
            self.get_logger().error(
                "{}: goal send timeout after {:.1f}s wall time.".format(
                    label, ACTION_SEND_TIMEOUT
                )
            )
            return False

        handle = sf.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("{}: torso goal rejected.".format(label))
            return False

        rf = handle.get_result_async()
        deadline = time.time() + TORSO_ACTION_TIMEOUT
        reached_since = None

        while rclpy.ok() and time.time() < deadline:
            actual = self.current_torso()

            if actual is not None and abs(actual - target) <= TORSO_POSITION_TOL:
                if reached_since is None:
                    reached_since = time.time()
                elif time.time() - reached_since >= TORSO_SETTLE_TIME:
                    self.get_logger().info(
                        "{} reached target from /joint_states: torso={:.3f} m"
                        .format(label, actual)
                    )
                    if rf.done():
                        wrapped = rf.result()
                        if (
                            wrapped is not None
                            and wrapped.status not in (
                                GoalStatus.STATUS_SUCCEEDED,
                                GoalStatus.STATUS_EXECUTING,
                            )
                        ):
                            self.get_logger().warn(
                                "{} reached target although action status={}"
                                .format(label, wrapped.status)
                            )
                    return True
            else:
                reached_since = None

            if rf.done():
                wrapped = rf.result()

                if (
                    wrapped is not None
                    and wrapped.status == GoalStatus.STATUS_SUCCEEDED
                ):
                    time.sleep(0.25)
                    actual = self.current_torso()
                    if actual is None:
                        self.get_logger().info(
                            "{} action succeeded.".format(label)
                        )
                        return True

                    error = abs(actual - target)
                    if error <= 2.0 * TORSO_POSITION_TOL:
                        self.get_logger().info(
                            "{} action succeeded: torso={:.3f} m"
                            .format(label, actual))
                        return True

                    self.get_logger().error("{} action succeeded but torso error is {:.3f} m".format(label, error))
                    return False

                status = None if wrapped is None else wrapped.status
                self.get_logger().error("{} torso action ended early with status {}".format(label, status))
                return False

            time.sleep(0.05)

        actual = self.current_torso()
        self.get_logger().error(
            "{}: torso timeout after {:.1f}s wall time; actual={}, target={:.3f}"
            .format(
                label,
                TORSO_ACTION_TIMEOUT,
                "unknown" if actual is None else "{:.3f}".format(actual),
                target,
            )
        )
        return False

    def current_grasp_frame_z(self):
        try:
            tf = self.tf_buffer.lookup_transform(BASE_LINK, END_EFFECTOR, rclpy.time.Time())
            return float(tf.transform.translation.z)
        except Exception as exc:
            self.get_logger().error("Could not read {} height: {}".format(END_EFFECTOR, exc))
            return None

    def lower_torso_until_grasp_frame_z(self, desired_z, label):
        if not self.wait_for_torso_state():
            return False

        current_torso = self.current_torso()
        current_z = self.current_grasp_frame_z()
        if current_torso is None or current_z is None:
            return False

        dz = current_z - float(desired_z)
        target_torso = current_torso - dz

        self.get_logger().info(
            "{}: EE z {:.3f} -> {:.3f}; torso {:.3f} -> {:.3f}".format(
                label, current_z, desired_z, current_torso, target_torso))

        if not self.set_torso(
            target_torso,
            TORSO_DESCEND_TIME,
            label,
        ):
            return False

        final_z = self.current_grasp_frame_z()
        if final_z is not None:
            error = final_z - desired_z
            self.get_logger().info("{} final EE z={:.3f}, error={:+.3f} m".format(label, final_z, error))
            if abs(error) > 0.025:
                self.get_logger().error("{} vertical error too large.".format(label))
                return False
        return True

    def go_folded_high(self, label):
        """Fold ONLY arm joints; torso is held high by torso_controller."""
        torso_before = self.current_torso()

        self.arm_moveit.max_velocity = MAX_VEL
        self.arm_moveit.max_acceleration = MAX_ACC

        self.get_logger().info("{}: ARM-ONLY fold; torso remains high.".format(label) )
        self.arm_moveit.move_to_configuration([float(value) for value in CARRY_ARM])
        ok = bool(self.arm_moveit.wait_until_executed())
        torso_after = self.current_torso()
        if (torso_before is not None and torso_after is not None and abs(torso_after - torso_before) > 0.012):
            self.get_logger().error("{}: torso moved unexpectedly during arm-only fold.".format(label))
            return False
        return ok

    def move_pose(self, position, label):
        """Move ONLY the seven arm joints; torso is excluded from planning."""
        self.arm_moveit.max_velocity = MAX_VEL
        self.arm_moveit.max_acceleration = MAX_ACC
        torso_before = self.current_torso()
        self.get_logger().info("{} ARM-ONLY -> x={:.3f} y={:.3f} z={:.3f} | torso held near {}".format(
                label,
                position[0], position[1], position[2],
                "unknown" if torso_before is None
                else "{:.3f}".format(torso_before),
            ))
        self.arm_moveit.move_to_pose(position=position,
            quat_xyzw=TOP_DOWN_QUAT,
            frame_id=BASE_LINK,
            cartesian=False,)

        ok = bool(self.arm_moveit.wait_until_executed())

        torso_after = self.current_torso()
        if (torso_before is not None and torso_after is not None and abs(torso_after - torso_before) > 0.012):
            self.get_logger().error(
                "{}: torso moved unexpectedly from {:.3f} to {:.3f} m."
                .format(label, torso_before, torso_after))
            return False

        if not ok:
            self.get_logger().error("{} arm-only motion failed.".format(label))
        return ok

    def detach_cube(self):
        if not self.detach_client.wait_for_service(timeout_sec=LINK_SERVICE_WAIT_TIMEOUT):
            self.get_logger().error("/DETACHLINK is unavailable.")
            return False

        request = DetachLink.Request()
        request.model1_name = ROBOT_MODEL
        request.link1_name = GRIPPER_LINK
        request.model2_name = self.cube_model
        request.link2_name = CUBE_LINK

        self.get_logger().info("DETACH {}::{} <-> {}::{}".format(
                ROBOT_MODEL,
                GRIPPER_LINK,
                self.cube_model,
                CUBE_LINK,))
        future = self.detach_client.call_async(request)

        if not self.wait_future(future, LINK_RESPONSE_TIMEOUT):
            self.get_logger().error(
                "/DETACHLINK has not replied after {:.1f}s wall time. "
                "The request may still be pending; for safety the robot will "
                "NOT move and the gripper will remain closed."
                .format(LINK_RESPONSE_TIMEOUT))
            return False

        result = future.result()

        if result is None or not result.success:
            self.get_logger().error(
                "/DETACHLINK failed: {}".format(
                    "no response" if result is None else result.message
                )
            )
            return False

        self.get_logger().info(
            "Cube {} DETACHED successfully.".format(self.cube_id)
        )
        return True

    def run_place(self):
        marker = self.stable_place_marker()
        if marker is None:
            return False

        mx, my, _mz, nx, ny = marker
        inward_x = -nx
        inward_y = -ny
        tangent_x = -ny
        tangent_y = nx

        lateral = PLACE_LATERAL_OFFSET[self.cube_id]
        drop_x = (mx + inward_x * PLACE_INSET + tangent_x * lateral)
        drop_y = (my + inward_y * PLACE_INSET + tangent_y * lateral)

        drop = [drop_x, drop_y, PLACE_GRASP_FRAME_Z,]

        hover = [drop_x, drop_y, PLACE_GRASP_FRAME_Z + PLACE_HOVER,]

        self.get_logger().info("=" * 60)
        self.get_logger().info("ARM-ONLY + SAFE-TORSO place target for cube {}".format(self.cube_id) )
        self.get_logger().info("DROP  x={:.3f} y={:.3f} z={:.3f}".format(*drop) )
        self.get_logger().info("CLEAR x={:.3f} y={:.3f} z={:.3f}".format(*hover))
        self.get_logger().info("=" * 60)

        # 1. Arrive with arm folded, then raise torso before unfolding.
        self.get_logger().info("1/8 RAISE torso before unfolding")
        if not self.set_torso(SAFE_TORSO_UP, TORSO_RAISE_TIME, "SAFE RAISE"):
            return False

        # 2. Unfold above table.
        self.get_logger().info("2/8 UNFOLD / plan to high PRE-PLACE while torso is raised")
        if not self.move_pose(hover, "HIGH PRE-PLACE"):
            return False

        # 3. Lower only torso. Arm joints stay fixed.
        self.get_logger().info("3/8 LOWER TORSO ONLY to release height")
        if not self.lower_torso_until_grasp_frame_z(drop[2], "TORSO PLACE DESCENT"):
            self.get_logger().error("Could not reach release height; cube remains attached.")
            return False

        time.sleep(0.8)

        # 4. Detach while cube is supported.
        self.get_logger().info("4/8 DETACH cube")
        if not self.detach_cube():
            self.get_logger().error(
                "DETACH was not positively confirmed. SAFETY HOLD: "
                "keeping the gripper closed and staying at the release pose. "
                "Do not move the robot until /DETACHLINK state is understood."
            )
            return False

        # 5. Open visibly.
        self.get_logger().info("5/8 OPEN gripper")
        if not self.open_gripper():
            return False

        time.sleep(0.8)

        # 6. Raise torso only before any folding motion.
        self.get_logger().info(
            "6/8 RAISE TORSO ONLY away from table")
        if not self.set_torso(
            SAFE_TORSO_UP,
            TORSO_RAISE_TIME,
            "TORSO RETREAT"):
            return False

        # 7. Fold while torso high.
        self.get_logger().info("7/8 FOLD arm while torso remains high")
        if not self.go_folded_high("HIGH FOLD"):
            return False

        # 8. Lower torso only after arm is safely tucked.
        self.get_logger().info("8/8 LOWER torso to navigation height with arm folded")
        if not self.set_torso(NAV_TORSO, TORSO_RAISE_TIME, "NAVIGATION TORSO"):
            return False

        self.get_logger().info("=" * 60)
        self.get_logger().info("PLACE COMPLETE — cube {} released; arm folded safely".format(self.cube_id))
        self.get_logger().info("=" * 60)
        return True

def main():
    args = remove_ros_args(args=sys.argv)

    if len(args) != 2 or args[1] not in ("63", "582"):
        print("Usage: ros2 run tiago_exam task3_place.py [63|582]")
        return 2

    cube_id = int(args[1])
    rclpy.init()
    node = PlaceCube(cube_id)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    success = False
    try:
        time.sleep(2.0)
        success = node.run_place()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        node.get_logger().error(
            "Unhandled place error: {}".format(exc)
        )
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        thread.join(timeout=1.0)

    return 0 if success else 1

if __name__ == "__main__":
    sys.exit(main())
