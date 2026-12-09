#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from std_srvs.srv import Empty
import time


# Convergence thresholds (covariance must drop below these)
COV_X_THRESH = 0.10
COV_Y_THRESH = 0.10
COV_YAW_THRESH = 0.10

# Motion parameters
ROTATE_SPEED = 0.5    # rad/s
FORWARD_SPEED = 0.15  # m/s


class AutoLocalize(Node):

    def __init__(self):
        super().__init__('auto_localize')

        self.cmd_pub = self.create_publisher(
            Twist, '/mobile_base_controller/cmd_vel_unstamped', 10
        )

        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, 10
        )

        self.global_loc_client = self.create_client(
            Empty, '/reinitialize_global_localization'
        )

        self.cov_x = 99.0
        self.cov_y = 99.0
        self.cov_yaw = 99.0
        self.converged = False
        self.phase = 0       # 0=rotate, 1=forward, alternating
        self.phase_start = time.time()

        # Trigger global localization on startup
        self.trigger_global_localization()

        self.timer = self.create_timer(0.1, self.drive_loop)
        self.check_timer = self.create_timer(2.0, self.report_status)

        self.get_logger().info('=' * 55)
        self.get_logger().info('Autonomous Localization Helper')
        self.get_logger().info('Will drive until AMCL converges...')
        self.get_logger().info('=' * 55)

    def trigger_global_localization(self):
        self.get_logger().info('Calling global localization service...')
        if self.global_loc_client.wait_for_service(timeout_sec=5.0):
            req = Empty.Request()
            self.global_loc_client.call_async(req)
            self.get_logger().info(
                'Global localization triggered! '
                'Particles scattered across map.'
            )
        else:
            self.get_logger().warn(
                'Global localization service not available - '
                'continuing anyway.'
            )

    def amcl_callback(self, msg):
        cov = msg.pose.covariance
        self.cov_x = cov[0]
        self.cov_y = cov[7]
        self.cov_yaw = cov[35]

        if (self.cov_x < COV_X_THRESH and
                self.cov_y < COV_Y_THRESH and
                self.cov_yaw < COV_YAW_THRESH):
            if not self.converged:
                self.get_logger().info('=' * 55)
                self.get_logger().info('LOCALIZATION CONVERGED!')
                self.get_logger().info(
                    'cov_x={:.3f} cov_y={:.3f} cov_yaw={:.3f}'.format(
                        self.cov_x, self.cov_y, self.cov_yaw)
                )
                self.get_logger().info('Robot is now localized.')
                self.get_logger().info('=' * 55)
            self.converged = True

    def drive_loop(self):
        if self.converged:
            # Stop the robot
            self.cmd_pub.publish(Twist())
            return

        msg = Twist()
        elapsed = time.time() - self.phase_start

        if self.phase == 0:
            # Rotate in place to scan surroundings
            msg.angular.z = ROTATE_SPEED
            if elapsed > 6.0:   # rotate ~6 seconds
                self.phase = 1
                self.phase_start = time.time()
        else:
            # Move forward a bit
            msg.linear.x = FORWARD_SPEED
            if elapsed > 3.0:   # forward ~3 seconds
                self.phase = 0
                self.phase_start = time.time()

        self.cmd_pub.publish(msg)

    def report_status(self):
        if not self.converged:
            self.get_logger().info(
                'Converging... cov_x={:.2f} cov_y={:.2f} cov_yaw={:.2f} '
                '(target < {})'.format(
                    self.cov_x, self.cov_y, self.cov_yaw, COV_X_THRESH)
            )


def main(args=None):
    rclpy.init(args=args)
    node = AutoLocalize()
    try:
        while rclpy.ok() and not node.converged:
            rclpy.spin_once(node, timeout_sec=0.1)

        if node.converged:
            for _ in range(10):
                node.cmd_pub.publish(Twist())
                time.sleep(0.05)
            node.get_logger().info("Localization complete. Exiting.")
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
