#!/usr/bin/env python3
"""
Task 2: group 18

"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from aruco_msgs.msg import MarkerArray
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from std_srvs.srv import Empty

import tf2_ros
import PyKDL as kdl
import math
import yaml
import os
import time

PICK_MARKER_ID    = 26
PLACE_MARKER_ID   = 238
DESIRED_RANGE     = 0.45     # final stand-off distance from marker
COV_THRESH        = 0.10     # localization converged threshold (x,y,yaw)
LOC_ROTATE_SPEED  = 0.5
LOC_FORWARD_SPEED = 0.15
SWEEP_SPEED       = 0.4      # rad/s for the 360 sweep
SWEEP_ANGLE       = 2 * math.pi
SWEEP_DURATION    = 40
HEAD_SEARCH_TILT  = -0.98
HEAD_ALIGN_TILT   = -0.98   # tilt when approaching marker
WAYPOINT_ARRIVE_DIST = 0.20 
MARKER_POS_TOL = 0.10         # cancel Nav2 if within this distance of goal
MARKER_YAW_TOL = math.radians(18.0)  # cancel if orientation error < 18°
APPROACH_SIDE = 1.0 #If the robot ends up parked BEHIND the marker (facing away from where it should be), flip this to -1.0.
MIN_NORMAL_LEN = 1e-3 # Minimum length (in the ground-plane projection) of the marker's normal vector before we trust it.
MARKER_NAV_SPEED_PERCENT = 30.0
NORMAL_NAV_SPEED_PERCENT = 100.0

# Map bounds (from amr_exam/map.yaml)
MAP_X_MIN = -3.0
MAP_X_MAX =  5.5
MAP_Y_MIN = -7.5
MAP_Y_MAX =  0.9
WAYPOINT_SPACING = 2.5

SAVE_PATH = os.path.expanduser('~/tiago_ws/amr_exam/locations.yaml')

class Task2Full(Node):
    def __init__(self):
        super().__init__('task2_full')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.global_loc_client = self.create_client(
            Empty, '/reinitialize_global_localization')
        self.nav_cancel_client = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal')

        self.create_subscription(
            MarkerArray, '/marker_publisher/markers', self.aruco_callback, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/key_vel', 10)
        self.pick_pub = self.create_publisher(PoseStamped, '/pick_pose', 1)
        self.place_pub = self.create_publisher(PoseStamped, '/place_pose', 1)
        self.head_pub = self.create_publisher(
            JointTrajectory, '/head_controller/joint_trajectory', 10)
        self.speed_limit_pub = self.create_publisher(
            SpeedLimit, '/speed_limit', 10)
        self.state = 'LOCALIZE'
        self.global_loc_called = False

        self.cov_x = self.cov_y = self.cov_yaw = 99.0
        self.converged = False
        self.loc_phase = 0
        self.loc_phase_start = time.time()
        self.set_head_tilt(HEAD_ALIGN_TILT)

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0   # current yaw from AMCL

        self.navigating = False
        self.nav_succeeded = False
        self.goal_handle = None

        self.sweep_start = None

        self.waypoints = self.build_waypoints()
        self.wp_index = 0

        self.pick_pose = None
        self.place_pose = None
        self.pick_found = False
        self.place_found = False
        self.saved = False

        self.marker_nav_pose = None     # PoseStamped of approach pose
        self.marker_nav_id = None       # which marker we are navigating to

        self.create_timer(0.1, self.state_machine)
        self.create_timer(1.0, self.publish_viz)

        self.get_logger().info('=' * 55)
        self.get_logger().info('Task 2 - Group 18 (Nav2 direct 0.45 m approach)')
        self.get_logger().info('Waypoints: {}'.format(len(self.waypoints)))
        self.get_logger().info('Sweep: 360 at {} rad/s'.format(SWEEP_SPEED))
        self.get_logger().info('Marker approach via Nav2, standoff 0.45 m')
        self.get_logger().info('Approach direction: marker normal (face-on fix)')
        self.get_logger().info('=' * 55)

    def set_head_tilt(self, tilt):
        traj = JointTrajectory()
        traj.joint_names = ['head_1_joint', 'head_2_joint']
        p = JointTrajectoryPoint()
        p.positions = [0.0, float(tilt)]
        p.time_from_start.sec = 1
        traj.points = [p]
        self.head_pub.publish(traj)

    def build_waypoints(self):
        pts = []
        x = MAP_X_MIN + WAYPOINT_SPACING/2
        col = 0
        while x <= MAP_X_MAX:
            ys = []
            y = MAP_Y_MIN + WAYPOINT_SPACING/2
            while y <= MAP_Y_MAX:
                ys.append(y)
                y += WAYPOINT_SPACING
            if col % 2:
                ys.reverse()
            for y in ys:
                ps = PoseStamped()
                ps.header.frame_id = 'map'
                ps.pose.position.x = x
                ps.pose.position.y = y
                ps.pose.orientation.w = 1.0
                pts.append(ps)
            x += WAYPOINT_SPACING
            col += 1
        return pts

    def publish_viz(self):
        now = self.get_clock().now().to_msg()
        if self.pick_pose:
            self.pick_pose.header.stamp = now
            self.pick_pub.publish(self.pick_pose)
        if self.place_pose:
            self.place_pose.header.stamp = now
            self.place_pub.publish(self.place_pose)

    def amcl_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

        c = msg.pose.covariance
        self.cov_x, self.cov_y, self.cov_yaw = c[0], c[7], c[35]
        if (self.cov_x < COV_THRESH and self.cov_y < COV_THRESH
                and self.cov_yaw < COV_THRESH):
            self.converged = True

    def aruco_callback(self, msg):
        """
        When a target marker is seen and not yet found, compute its approach pose (0.45 m in front) and start Nav2 navigation to it.
        """
        if self.state not in ('GOTO_WAYPOINT', 'WAIT_WAYPOINT', 'SWEEP'):
            return

        for m in msg.markers:
            if m.id == PICK_MARKER_ID and not self.pick_found:
                self.start_marker_navigation(PICK_MARKER_ID, m)
                return
            if m.id == PLACE_MARKER_ID and not self.place_found:
                self.start_marker_navigation(PLACE_MARKER_ID, m)
                return

    def set_nav_speed_percent(self, percent):
        msg = SpeedLimit()
        msg.percentage = True
        msg.speed_limit = float(percent)
        self.speed_limit_pub.publish(msg)

    def start_marker_navigation(self, marker_id, marker):
        """
        Compute the 0.45 m stand-off pose in front of the marker and send Nav2
        to navigate there.
        """
        pose = self.compute_approach_pose(marker)
        if pose is None:
            self.get_logger().warn('Could not compute approach pose for marker {}'.format(marker_id))
            return

        self.get_logger().info(f'Navigating to marker {marker_id} stand-off pose.')
        self.marker_nav_pose = pose
        self.marker_nav_id = marker_id
        self.state = 'NAV_TO_MARKER'
        self.cancel_all_nav_goals()   # cancel any active waypoint goal
        self.set_head_tilt(HEAD_ALIGN_TILT)
        self.set_nav_speed_percent(MARKER_NAV_SPEED_PERCENT)
        self.get_logger().info(
            'Marker stand-off uses normal Nav2 at {:.0f}% speed.'.format(
                MARKER_NAV_SPEED_PERCENT))
        self.navigate_to(pose)

    def compute_approach_pose(self, marker):
        """
        Compute a goal pose DESIRED_RANGE in front of the marker's own face, facing straight into it.
        """
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'head_front_camera_rgb_optical_frame', rclpy.time.Time())
            t = tf.transform
            cam = kdl.Frame(
                kdl.Rotation.Quaternion(
                    t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
                kdl.Vector(t.translation.x, t.translation.y, t.translation.z))
            mp = marker.pose.pose
            mk = kdl.Frame(
                kdl.Rotation.Quaternion(
                    mp.orientation.x, mp.orientation.y,
                    mp.orientation.z, mp.orientation.w),
                kdl.Vector(mp.position.x, mp.position.y, mp.position.z))
            marker_map = cam * mk
            mx, my = marker_map.p.x(), marker_map.p.y()

            normal = marker_map.M.UnitZ()
            nx, ny = normal.x() * APPROACH_SIDE, normal.y() * APPROACH_SIDE
            n_len = math.hypot(nx, ny)

            if n_len < MIN_NORMAL_LEN:

                self.get_logger().warn(
                    'Marker normal nearly vertical; falling back to '
                    'robot-relative approach direction.')
                nx = self.robot_x - mx
                ny = self.robot_y - my
                n_len = math.hypot(nx, ny)
                if n_len < MIN_NORMAL_LEN:
                    nx, ny, n_len = 1.0, 0.0, 1.0

            nx /= n_len
            ny /= n_len

            ax = mx + nx * DESIRED_RANGE
            ay = my + ny * DESIRED_RANGE
            yaw = math.atan2(my - ay, mx - ax)

            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x = ax
            goal.pose.position.y = ay
            goal.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.orientation.w = math.cos(yaw / 2)
            return goal
        except Exception as e:
            self.get_logger().warn('TF error: {}'.format(e))
            return None

    def save_locations(self):
        if not (self.pick_pose and self.place_pose) or self.saved:
            return
        def pack(p, mid):
            return {
                'marker_id': mid,
                'position': {'x': float(p.pose.position.x),
                             'y': float(p.pose.position.y),
                             'z': float(p.pose.position.z)},
                'orientation': {'x': float(p.pose.orientation.x),
                                'y': float(p.pose.orientation.y),
                                'z': float(p.pose.orientation.z),
                                'w': float(p.pose.orientation.w)},
            }
        data = {'pick': pack(self.pick_pose, PICK_MARKER_ID),
                'place': pack(self.place_pose, PLACE_MARKER_ID)}
        with open(SAVE_PATH, 'w') as f:
            yaml.dump(data, f, default_flow_style=False)
        self.saved = True
        self.get_logger().info('Locations SAVED to {}'.format(SAVE_PATH))

    def trigger_global_localization(self):
        self.get_logger().info('Calling global localization...')
        if self.global_loc_client.wait_for_service(timeout_sec=5.0):
            self.global_loc_client.call_async(Empty.Request())
            self.get_logger().info('Global localization triggered.')
        else:
            self.get_logger().warn('Global localization service missing.')

    def localize_drive(self):
        msg = Twist()
        el = time.time() - self.loc_phase_start
        if self.loc_phase == 0:
            msg.angular.z = LOC_ROTATE_SPEED
            if el > 6.0:
                self.loc_phase = 1
                self.loc_phase_start = time.time()
        else:
            msg.linear.x = LOC_FORWARD_SPEED
            if el > 3.0:
                self.loc_phase = 0
                self.loc_phase_start = time.time()
        self.cmd_pub.publish(msg)

    def stop_robot(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())

    def do_sweep(self):
        if self.sweep_start is None:
            self.sweep_start = time.time()
            self.get_logger().info('Starting 360 sweep...')
        el = time.time() - self.sweep_start
        if el < SWEEP_DURATION:
            msg = Twist()
            msg.angular.z = SWEEP_SPEED
            self.cmd_pub.publish(msg)
            return False
        self.stop_robot()
        self.sweep_start = None
        self.get_logger().info('Sweep complete.')
        return True

    def navigate_to(self, pose):
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.navigating = False
            return
        g = NavigateToPose.Goal()
        g.pose = pose
        self.navigating = True
        self.nav_succeeded = False
        fut = self.nav_client.send_goal_async(g, feedback_callback=self.nav_fb)
        fut.add_done_callback(self.nav_resp)

    def nav_resp(self, fut):
        h = fut.result()
        if not h.accepted:
            self.navigating = False
            self.nav_succeeded = False
            return
        self.goal_handle = h
        h.get_result_async().add_done_callback(self.nav_done)

    def nav_done(self, fut):
        self.navigating = False
        self.nav_succeeded = (fut.result().status == GoalStatus.STATUS_SUCCEEDED)
        self.goal_handle = None   # clear the handle after completion

    def nav_fb(self, fb):
        self.get_logger().info('dist {:.2f}m'.format(
            fb.feedback.distance_remaining), throttle_duration_sec=5.0)

    def cancel_goal(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.navigating = False

    def cancel_all_nav_goals(self):
        """
        Cancel any active Nav2 goals using the cancel service. This ensures the controller stops sending velocity commands.
        """
        if not self.nav_cancel_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn('Nav2 cancel service not available.')
            return
        req = CancelGoal.Request()   # empty goal_info.goal_id = cancel all
        fut = self.nav_cancel_client.call_async(req)
        # Optionally wait briefly to ensure the cancellation is processed
        deadline = time.time() + 3.0
        while not fut.done() and time.time() < deadline:
            time.sleep(0.05)
        self.get_logger().info('Nav2 goals cancelled.')

    def state_machine(self):
        # 1. LOCALIZE
        if self.state == 'LOCALIZE':
            if not self.global_loc_called:
                self.trigger_global_localization()
                self.global_loc_called = True
                return
            if self.converged:
                self.stop_robot()
                self.get_logger().info('LOCALIZED. Beginning coverage.')
                self.set_head_tilt(HEAD_SEARCH_TILT)
                self.wp_index = 0
                self.state = 'GOTO_WAYPOINT'
            else:
                self.localize_drive()

        # 2. GOTO_WAYPOINT
        elif self.state == 'GOTO_WAYPOINT':
            if self.pick_found and self.place_found:
                self.finish()
                return
            if not self.navigating:
                if self.wp_index >= len(self.waypoints):
                    self.wp_index = 0
                wp = self.waypoints[self.wp_index]
                wp.header.stamp = self.get_clock().now().to_msg()
                self.get_logger().info('Waypoint {}/{}'.format(
                    self.wp_index + 1, len(self.waypoints)))
                self.navigate_to(wp)
                self.state = 'WAIT_WAYPOINT'

        # wait until arrive (or fail), then cancel Nav2 and sweep
        elif self.state == 'WAIT_WAYPOINT':
            if self.pick_found and self.place_found:
                self.cancel_all_nav_goals()
                self.finish()
                return
            # Early stop: if we are close enough, cancel navigation and go to sweep
            if self.wp_index < len(self.waypoints):
                wp = self.waypoints[self.wp_index]
                dist = math.hypot(self.robot_x - wp.pose.position.x,
                                  self.robot_y - wp.pose.position.y)
                if dist < WAYPOINT_ARRIVE_DIST and self.navigating:
                    self.get_logger().info(
                        f'Reached within {dist:.2f} m of waypoint, cancelling Nav2.')
                    self.cancel_goal()
                    self.cancel_all_nav_goals()
                    self.navigating = False
                    self.stop_robot()
                    time.sleep(0.5)
                    self.sweep_start = None
                    self.state = 'SWEEP'
                    return
            if not self.navigating:
                # Cancel any lingering Nav2 goal to free /cmd_vel
                self.cancel_all_nav_goals()
                self.stop_robot()
                # Small delay to let everything settle before rotating
                time.sleep(0.5)
                self.sweep_start = None
                self.state = 'SWEEP'

        elif self.state == 'SWEEP':
            if self.pick_found and self.place_found:
                self.stop_robot()
                self.finish()
                return
            if self.do_sweep():
                self.wp_index += 1
                self.state = 'GOTO_WAYPOINT'

        # Navigating to marker stand-off pose
        elif self.state == 'NAV_TO_MARKER':
            if self.pick_found and self.place_found:
                self.cancel_all_nav_goals()
                self.finish()
                return

            if self.marker_nav_pose is not None:
                goal_x = self.marker_nav_pose.pose.position.x
                goal_y = self.marker_nav_pose.pose.position.y
                dist = math.hypot(self.robot_x - goal_x, self.robot_y - goal_y)
                q = self.marker_nav_pose.pose.orientation
                goal_yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y),
                                      1.0 - 2.0*(q.y*q.y + q.z*q.z))
                yaw_err = abs(self.normalize_angle(self.robot_yaw - goal_yaw))

                if self.navigating and dist < MARKER_POS_TOL and yaw_err < MARKER_YAW_TOL:
                    self.get_logger().info(
                        f'Close enough to marker ({dist:.2f} m, yaw err {math.degrees(yaw_err):.1f}°).')
                    self.cancel_goal()
                    self.cancel_all_nav_goals()
                    self.navigating = False

            if not self.navigating:
                self.register_marker_pose()
                self.state = 'WAIT_AFTER_REGISTER'
                self.wait_start_time = time.time()
                self.stop_robot()
                self.set_head_tilt(HEAD_SEARCH_TILT)

        elif self.state == 'WAIT_AFTER_REGISTER':
            if time.time() - self.wait_start_time >= 5.0:
                # Continue to next waypoint
                self.wp_index += 1
                self.state = 'GOTO_WAYPOINT'

        elif self.state == 'DONE':
            pass

    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]."""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def register_marker_pose(self):
        """Save the approach pose used for navigation as the marker location."""
        if self.marker_nav_id is None or self.marker_nav_pose is None:
            return
        if self.marker_nav_id == PICK_MARKER_ID:
            self.pick_pose = self.marker_nav_pose
            self.pick_found = True
            self.get_logger().info('PICK registered (stand-off pose).')
        elif self.marker_nav_id == PLACE_MARKER_ID:
            self.place_pose = self.marker_nav_pose
            self.place_found = True
            self.get_logger().info('PLACE registered (stand-off pose).')
        self.marker_nav_id = None
        self.marker_nav_pose = None
        self.set_nav_speed_percent(NORMAL_NAV_SPEED_PERCENT)

    def finish(self):
        self.set_nav_speed_percent(NORMAL_NAV_SPEED_PERCENT)
        self.stop_robot()
        self.cancel_all_nav_goals()
        self.save_locations()
        self.get_logger().info('=' * 55)
        self.get_logger().info('Both markers found and saved.')
        self.get_logger().info('TASK 2 (discovery) COMPLETE.')
        self.get_logger().info('Saved at {}'.format(SAVE_PATH))
        self.get_logger().info('=' * 55)
        self.state = 'DONE'


def main(args=None):
    rclpy.init(args=args)
    node = Task2Full()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()