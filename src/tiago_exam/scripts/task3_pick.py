#!/usr/bin/env python3
"""
Task 3 PICK operation - Group 18 — ARM-ONLY + SAFE TORSO V6.1

Marker-driven TOP-DOWN grasp with mandatory Link Attacher.

Usage:
    python3 ~/tiago_ws/task3_pick.py 63
    python3 ~/tiago_ws/task3_pick.py 582

This node:
- DOES NOT publish TF.
- DOES NOT use grasp_broadcaster.py.
- subscribes directly to /aruco63/pose or /aruco582/pose;
- transforms the measured pose into base_link using the existing TF tree;
- computes the cube centre from the 7 cm cube geometry;
- performs a straight-down Cartesian grasp;
- closes the gripper visibly;
- requires /ATTACHLINK to report success before lifting.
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
from linkattacher_msgs.srv import AttachLink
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
    "arm_5_joint", "arm_6_joint", "arm_7_joint",
]
GROUP = "arm_torso" 
ARM_GROUP = "arm"
ARM_JOINT_NAMES = [
    "arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint",
    "arm_5_joint", "arm_6_joint", "arm_7_joint",
]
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
#Cube / grasp geometry
CUBE_SIZE = 0.07
CUBE_HALF = CUBE_SIZE / 2.0
GRASP_FRAME_TO_CUBE_CENTER_Z = 0.105
APPROACH_HEIGHT = 0.18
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
#ArUco filtering
CAMERA_FRAME = "head_front_camera_rgb_optical_frame"
MIN_SAMPLES = 15
MAX_SAMPLES = 50
SAMPLE_TIMEOUT = 10.0
MAX_POSITION_SPREAD = 0.035
#Gripper 
GRIPPER_JOINTS = ["gripper_left_finger_joint","gripper_right_finger_joint"]
GRIPPER_ACTION = "/gripper_controller/follow_joint_trajectory"
TORSO_ACTION = "/torso_controller/follow_joint_trajectory"
OPEN_POS = 0.044
GRIP_CMD = 0.030
OPEN_TIME = 2.0
CLOSE_TIME = 3.0
GRIPPER_TIMEOUT = 25.0
#Link Attacher 
ROBOT_MODEL = "tiago"
GRIPPER_LINK = "gripper_left_finger_link"

CUBE_MODELS = {
    63: "aruco_cube_exam_id63",
    582: "aruco_cube_exam_id582",
}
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


class PickCube(Node):

    def __init__(self, cube_id):
        super().__init__("task3_pick")

        self.cube_id = cube_id
        self.get_logger().info("TASK3 PICK V6.1 — robust slow-simulation timeouts")
        self.cube_model = CUBE_MODELS[cube_id]
        self.marker_topic = "/aruco{}/pose".format(cube_id)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self,)

        self.samples = deque(maxlen=MAX_SAMPLES)
        self.left_finger = None
        self.right_finger = None
        self.torso_pos = None

        self.create_subscription( PoseStamped, self.marker_topic, self.marker_cb,10,)
        self.create_subscription(JointState,"/joint_states", self.joint_cb, 20,)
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
        self.gripper_client = ActionClient( self, FollowJointTrajectory, GRIPPER_ACTION, callback_group=cb)

        self.torso_client = ActionClient(self, FollowJointTrajectory, TORSO_ACTION, callback_group=cb,)
        self.attach_client = self.create_client( AttachLink,"/ATTACHLINK",)

    def joint_cb(self, msg):
        positions = dict(zip(msg.name, msg.position))
        self.left_finger = positions.get( "gripper_left_finger_joint", self.left_finger,)
        self.right_finger = positions.get("gripper_right_finger_joint", self.right_finger,)
        self.torso_pos = positions.get("torso_lift_joint", self.torso_pos,)

    def marker_cb(self, msg):
        source = msg.header.frame_id or CAMERA_FRAME

        try:
            base_from_source = self.tf_buffer.lookup_transform(BASE_LINK,
                source,
                rclpy.time.Time(), )

            marker = (frame_from_transform(base_from_source.transform) * frame_from_pose(msg.pose))
            base_from_camera = self.tf_buffer.lookup_transform(
                BASE_LINK,
                CAMERA_FRAME,
                rclpy.time.Time(),)
            cam_t = base_from_camera.transform.translation
            camera_position = kdl.Vector(cam_t.x, cam_t.y, cam_t.z)

            normal = marker.M.UnitZ()
            to_camera = camera_position - marker.p

            if dot(normal, to_camera) < 0.0:
                normal = kdl.Vector(
                    -normal.x(),
                    -normal.y(),
                    -normal.z(),
                )
            centre = marker.p - normal * CUBE_HALF

            if not (
                0.10 < centre.x() < 1.30
                and -0.90 < centre.y() < 0.90
                and 0.15 < centre.z() < 1.40
            ):
                return

            marker_x = marker.M.UnitX()
            marker_yaw = math.atan2(marker_x.y(), marker_x.x())

            self.samples.append((centre.x(),
                    centre.y(),
                    centre.z(),
                    math.sin(marker_yaw),
                    math.cos(marker_yaw),))

        except Exception:
            return

    def stable_cube_centre(self):
        self.samples.clear()
        start = time.time()

        self.get_logger().info("Collecting stable ArUco measurements for cube {}...".format(
                self.cube_id))

        while rclpy.ok() and time.time() - start < SAMPLE_TIMEOUT:
            if len(self.samples) >= MIN_SAMPLES:
                xs = [sample[0] for sample in self.samples]
                ys = [sample[1] for sample in self.samples]
                zs = [sample[2] for sample in self.samples]

                spread = max(
                    max(xs) - min(xs),
                    max(ys) - min(ys),
                    max(zs) - min(zs),)

                if spread <= MAX_POSITION_SPREAD:
                    break

            time.sleep(0.05)

        if len(self.samples) < MIN_SAMPLES:
            self.get_logger().error(
                "Only {}/{} stable cube measurements received.".format(
                    len(self.samples),
                    MIN_SAMPLES,))
            return None

        xs = [sample[0] for sample in self.samples]
        ys = [sample[1] for sample in self.samples]
        zs = [sample[2] for sample in self.samples]

        spread = max(
            max(xs) - min(xs),
            max(ys) - min(ys),
            max(zs) - min(zs),)

        if spread > MAX_POSITION_SPREAD:
            self.get_logger().error("Cube detection is too noisy: {:.3f} m spread.".format(spread))
            return None

        centre = [
            float(statistics.median(xs)),
            float(statistics.median(ys)),
            float(statistics.median(zs)),]

        self.get_logger().info("Cube {} centre in base_link: x={:.3f} y={:.3f} z={:.3f}".format(
                self.cube_id,
                centre[0],
                centre[1],
                centre[2],))
        # Circular average of marker yaw.
        sin_yaw = sum(sample[3] for sample in self.samples)
        cos_yaw = sum(sample[4] for sample in self.samples)
        cube_yaw = math.atan2(sin_yaw, cos_yaw)

        self.get_logger().info(
            "Top-face ArUco accepted; cube edge yaw={:.1f} deg.".format(
                math.degrees(cube_yaw)))
        self.get_logger().info("Gripper will rotate to cube yaw so fingers close on flat sides, "
            "not diagonal corners." )
        return centre, cube_yaw

    @staticmethod
    def wait_future(future, timeout):
        start = time.time()
        while rclpy.ok() and not future.done():
            if time.time() - start > timeout:
                return False
            time.sleep(0.02)
        return future.done()

    def set_gripper(self, position, duration, closing=False):
        if not self.gripper_client.wait_for_server(timeout_sec=ACTION_SEND_TIMEOUT):
            self.get_logger().error(
                "Gripper trajectory action is unavailable."
            )
            return False

        trajectory = JointTrajectory()
        trajectory.joint_names = GRIPPER_JOINTS

        point = JointTrajectoryPoint()
        point.positions = [float(position), float(position)]

        whole = int(duration)
        point.time_from_start.sec = whole
        point.time_from_start.nanosec = int((duration - whole) * 1e9)
        trajectory.points = [point]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        send_future = self.gripper_client.send_goal_async(goal)
        if not self.wait_future(send_future, ACTION_SEND_TIMEOUT):
            self.get_logger().error(
                "Timed out sending gripper command after {:.1f}s wall time."
                .format(ACTION_SEND_TIMEOUT))
            return False

        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("Gripper command was rejected.")
            return False

        result_future = handle.get_result_async()
        completed = self.wait_future(result_future, GRIPPER_TIMEOUT)
        time.sleep(0.3)

        if self.left_finger is not None and self.right_finger is not None:
            self.get_logger().info(
                "Finger positions: left={:.4f}, right={:.4f}".format(
                    self.left_finger,
                    self.right_finger,
                )
            )

        if not completed:
            if closing and self.left_finger is not None:
                if self.left_finger < OPEN_POS - 0.005:
                    self.get_logger().warn("Close action timed out after contact, but fingers ""did close visibly; continuing.")
                    return True

            self.get_logger().error("Gripper command timed out.")
            return False

        wrapped = result_future.result()
        if wrapped is None:
            return False

        if wrapped.status == GoalStatus.STATUS_SUCCEEDED:
            return True

        # Same contact allowance for a close trajectory.
        if closing and self.left_finger is not None:
            if self.left_finger < OPEN_POS - 0.005:
                self.get_logger().warn(
                    "Close action did not report SUCCEEDED, but fingers "
                    "closed visibly; continuing to Link Attacher.")
                return True

        self.get_logger().error("Gripper action ended with status {}.".format(wrapped.status))
        return False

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
        """Move ONLY torso_lift_joint. Arm joints remain fixed."""
        target = float(target)

        if not (TORSO_MIN <= target <= TORSO_MAX):
            self.get_logger().error(
                "{} torso target {:.3f} outside [{:.2f}, {:.2f}]".format(
                    label, target, TORSO_MIN, TORSO_MAX))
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

        send_future = self.torso_client.send_goal_async(goal)
        if not self.wait_future(send_future, ACTION_SEND_TIMEOUT):
            self.get_logger().error(
                "{}: goal send timeout after {:.1f}s wall time.".format(
                    label, ACTION_SEND_TIMEOUT))
            return False

        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("{}: torso goal rejected.".format(label))
            return False

        result_future = handle.get_result_async()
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

                    if result_future.done():
                        wrapped = result_future.result()
                        if (wrapped is not None and wrapped.status not in (
                                GoalStatus.STATUS_SUCCEEDED,
                                GoalStatus.STATUS_EXECUTING,)):
                            self.get_logger().warn("{} reached target although action status={}".format(label, wrapped.status))
                    return True
            else:
                reached_since = None

            if result_future.done():
                wrapped = result_future.result()

                if (wrapped is not None and wrapped.status == GoalStatus.STATUS_SUCCEEDED):
                    time.sleep(0.25)
                    actual = self.current_torso()
                    if actual is None:
                        self.get_logger().info("{} action succeeded.".format(label))
                        return True

                    error = abs(actual - target)
                    if error <= 2.0 * TORSO_POSITION_TOL:
                        self.get_logger().info("{} action succeeded: torso={:.3f} m".format(label, actual))
                        return True

                    self.get_logger().error("{} action succeeded but torso error is {:.3f} m".format(label, error))
                    return False

                status = None if wrapped is None else wrapped.status
                self.get_logger().error(
                    "{} torso action ended early with status {}"
                    .format(label, status)
                )
                return False

            time.sleep(0.05)

        actual = self.current_torso()
        self.get_logger().error("{}: torso timeout after {:.1f}s wall time; actual={}, target={:.3f}".format( label,
                TORSO_ACTION_TIMEOUT,
                "unknown" if actual is None else "{:.3f}".format(actual),
                target,
            )
        )
        return False

    def current_grasp_frame_z(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                BASE_LINK,
                END_EFFECTOR,
                rclpy.time.Time(),
            )
            return float(tf.transform.translation.z)
        except Exception as exc:
            self.get_logger().error(
                "Could not read {} height: {}".format(END_EFFECTOR, exc)
            )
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
                label, current_z, desired_z, current_torso, target_torso
            )
        )

        if dz < 0.02:
            self.get_logger().warn(
                "{}: expected a downward clearance, but dz={:.3f} m".format(
                    label, dz
                )
            )

        if not self.set_torso(
            target_torso,
            TORSO_DESCEND_TIME,
            label,
        ):
            return False

        final_z = self.current_grasp_frame_z()
        if final_z is not None:
            error = final_z - desired_z
            self.get_logger().info(
                "{} final EE z={:.3f}, error={:+.3f} m".format(
                    label, final_z, error
                )
            )
            if abs(error) > 0.025:
                self.get_logger().error(
                    "{} vertical error too large.".format(label)
                )
                return False
        return True

    def go_folded_high(self, label):
        """Fold ONLY arm joints. Torso stays at SAFE_TORSO_UP."""
        torso_before = self.current_torso()

        self.arm_moveit.max_velocity = MAX_VEL
        self.arm_moveit.max_acceleration = MAX_ACC

        self.get_logger().info("{}: ARM-ONLY fold; torso must remain high.".format(label))

        self.arm_moveit.move_to_configuration( [float(value) for value in CARRY_ARM] )
        ok = bool(self.arm_moveit.wait_until_executed())
        torso_after = self.current_torso()
        if (torso_before is not None
            and torso_after is not None
            and abs(torso_after - torso_before) > 0.012 ):
            self.get_logger().error(
                "{}: torso moved unexpectedly during arm-only fold."
                .format(label))
            return False

        return ok

    def cube_aligned_top_down_quat(self, cube_yaw):
        rotation = (
            kdl.Rotation.RotZ(float(cube_yaw))
            * kdl.Rotation.RotY(math.pi / 2.0)
        )
        qx, qy, qz, qw = rotation.GetQuaternion()
        return [qx, qy, qz, qw]

    def move_pose(self, position, quat, label):
        self.arm_moveit.max_velocity = MAX_VEL
        self.arm_moveit.max_acceleration = MAX_ACC

        torso_before = self.current_torso()

        self.get_logger().info("{} ARM-ONLY -> x={:.3f} y={:.3f} z={:.3f} | torso held near {}"
            .format(label, position[0], position[1], position[2],"unknown" 
                    if torso_before is None 
                    else "{:.3f}".format(torso_before),))

        self.arm_moveit.move_to_pose(position=position, quat_xyzw=quat, frame_id=BASE_LINK, cartesian=False,)

        ok = bool(self.arm_moveit.wait_until_executed())

        torso_after = self.current_torso()
        if (torso_before is not None
            and torso_after is not None
            and abs(torso_after - torso_before) > 0.012):
            self.get_logger().error("{}: torso moved unexpectedly from {:.3f} to {:.3f} m.".format(label, torso_before, torso_after))
            return False

        if not ok:
            self.get_logger().error("{} arm-only motion failed.".format(label))
        return ok

    def attach_cube(self):
        if not self.attach_client.wait_for_service(timeout_sec=LINK_SERVICE_WAIT_TIMEOUT):
            self.get_logger().error("/ATTACHLINK is unavailable.")
            return False

        request = AttachLink.Request()
        request.model1_name = ROBOT_MODEL
        request.link1_name = GRIPPER_LINK
        request.model2_name = self.cube_model
        request.link2_name = CUBE_LINK

        self.get_logger().info(
            "ATTACH {}::{} <-> {}::{}".format(
                ROBOT_MODEL,
                GRIPPER_LINK,
                self.cube_model,
                CUBE_LINK,
            )
        )
        future = self.attach_client.call_async(request)
        if not self.wait_future(future, LINK_RESPONSE_TIMEOUT):
            self.get_logger().error(
                "/ATTACHLINK has not replied after {:.1f}s wall time. "
                "The request may still be pending; for safety the robot will "
                "NOT lift or open the gripper."
                .format(LINK_RESPONSE_TIMEOUT)
            )
            return False
        result = future.result()
        if result is None or not result.success:
            self.get_logger().error("/ATTACHLINK failed: {}".format("no response" if result is None else result.message))
            return False

        self.get_logger().info("Cube {} ATTACHED successfully.".format(self.cube_id))
        return True

    # ───────────────────── Sequence ───────────────────────────────
    def run_pick(self):
        cube_result = self.stable_cube_centre()
        if cube_result is None:
            return False

        centre, cube_yaw = cube_result
        grasp_quat = self.cube_aligned_top_down_quat(cube_yaw)

        grasp = [centre[0],centre[1],centre[2] + GRASP_FRAME_TO_CUBE_CENTER_Z,]

        # High enough that unfolding happens safely above the table/cube.
        approach = [grasp[0], grasp[1], grasp[2] + APPROACH_HEIGHT,]

        self.get_logger().info("=" * 60)
        self.get_logger().info("ARM-ONLY + SAFE-TORSO grasp for cube {}".format(self.cube_id) )
        self.get_logger().info("GRASP    x={:.3f} y={:.3f} z={:.3f}".format(*grasp))
        self.get_logger().info("CLEARANCE x={:.3f} y={:.3f} z={:.3f}".format(*approach))
        self.get_logger().info("=" * 60)

        # 1. Open while arm is still folded.
        self.get_logger().info("1/9 OPEN gripper")
        if not self.set_gripper(OPEN_POS, OPEN_TIME):
            return False

        # 2. Raise torso FIRST with arm still tucked/folded.
        self.get_logger().info("2/9 RAISE torso before unfolding")
        if not self.set_torso(SAFE_TORSO_UP, TORSO_RAISE_TIME, "SAFE RAISE",):
            return False

        # 3. Unfold only at high clearance.
        self.get_logger().info("3/9 UNFOLD / plan to high PRE-GRASP while torso is raised")
        if not self.move_pose(approach, grasp_quat, "HIGH PRE-GRASP"):
            return False

        # 4. Final descent is TORSO ONLY: arm joints do not sweep near table.
        self.get_logger().info("4/9 LOWER TORSO ONLY to grasp height")
        if not self.lower_torso_until_grasp_frame_z(grasp[2], "TORSO GRASP DESCENT",):
            return False

        # 5. Grasp.
        self.get_logger().info("5/9 CLOSE gripper visibly")
        if not self.set_gripper(GRIP_CMD, CLOSE_TIME, closing=True,):
            return False

        # 6. Mandatory attachment.
        self.get_logger().info("6/9 ATTACH cube")
        if not self.attach_cube():
            self.get_logger().error(
                "ATTACH was not positively confirmed. SAFETY HOLD: "
                "keeping the gripper closed and staying at the grasp pose. "
                "The cube will not be lifted.")
            return False

        # 7. Lift using torso only.
        self.get_logger().info("7/9 RAISE TORSO ONLY with attached cube")
        if not self.set_torso(SAFE_TORSO_UP, TORSO_RAISE_TIME, "TORSO LIFT",):
            return False

        # 8. Fold arm while high, so elbow cannot hit table.
        self.get_logger().info("8/9 FOLD arm while torso remains high")
        if not self.go_folded_high("HIGH FOLD"):
            return False

        # 9. Only after arm is folded, lower torso for navigation.
        self.get_logger().info("9/9 LOWER torso to navigation height with arm folded")
        if not self.set_torso(NAV_TORSO, TORSO_RAISE_TIME, "NAVIGATION TORSO",):
            return False

        self.get_logger().info("=" * 60)
        self.get_logger().info("PICK COMPLETE - cube {} attached; arm folded safely".format(self.cube_id))
        self.get_logger().info("=" * 60)
        return True


def main():
    args = remove_ros_args(args=sys.argv)

    if len(args) != 2 or args[1] not in ("63", "582"):
        print("Usage: ros2 run tiago_exam task3_pick.py [63|582]")
        return 2

    cube_id = int(args[1])

    rclpy.init()
    node = PickCube(cube_id)

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()

    success = False

    try:
        time.sleep(2.0)
        success = node.run_pick()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        node.get_logger().error(
            "Unhandled pick error: {}".format(exc)
        )
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        thread.join(timeout=1.0)

    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
