import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose


class TurtlesimController(Node):

    def __init__(self):
        super().__init__("turtlesim_controller")

        self.twist_pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)

        self.pose = None
        self.create_subscription(Pose, "/turtle1/pose", self.update_pose, 10)

        self.get_logger().info("Turtlesim Controller ready.")

    # ------------------------------------------------------
    # UPDATE POSE
    # ------------------------------------------------------
    def update_pose(self, msg):
        self.pose = msg

    # ------------------------------------------------------
    # STOP
    # ------------------------------------------------------
    def stop(self):
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.twist_pub.publish(msg)
        time.sleep(0.01)

    # ------------------------------------------------------
    # TURN TO EXACT ANGLE
    # ------------------------------------------------------
    def set_heading(self, target_angle_rad, speed=3.0):

        if self.pose is None:
            rclpy.spin_once(self)

        # normalize angles
        current = self.pose.theta
        diff = (target_angle_rad - current + math.pi) % (2 * math.pi) - math.pi

        msg = Twist()
        msg.angular.z = speed if diff > 0 else -speed

        t0 = time.time()
        duration = abs(diff) / speed

        while time.time() - t0 < duration and rclpy.ok():
            self.twist_pub.publish(msg)
            rclpy.spin_once(self)

        self.stop()

    # ------------------------------------------------------
    # PRECISE TURN
    # ------------------------------------------------------
    def turn(self, angle_deg, angular_speed):
        angle_rad = math.radians(angle_deg)
        duration = abs(angle_rad) / angular_speed

        msg = Twist()
        msg.angular.z = angular_speed if angle_rad > 0 else -angular_speed

        t0 = time.time()
        while time.time() - t0 < duration and rclpy.ok():
            self.twist_pub.publish(msg)
            rclpy.spin_once(self)

        self.stop()

    # ------------------------------------------------------
    # FORWARD
    # ------------------------------------------------------
    def forward(self, distance, speed):
        duration = abs(distance) / speed
        msg = Twist()
        msg.linear.x = speed if distance > 0 else -speed

        t0 = time.time()
        while time.time() - t0 < duration and rclpy.ok():
            self.twist_pub.publish(msg)
            rclpy.spin_once(self)

        self.stop()

    # ------------------------------------------------------
    # KOCH CURVE
    # ------------------------------------------------------
    def koch(self, order, length, ang_speed, lin_speed):
        if order == 0:
            self.forward(length, lin_speed)
            return

        self.koch(order - 1, length / 3, ang_speed, lin_speed)
        self.turn(60, ang_speed)

        self.koch(order - 1, length / 3, ang_speed, lin_speed)
        self.turn(-120, ang_speed)

        self.koch(order - 1, length / 3, ang_speed, lin_speed)
        self.turn(60, ang_speed)

        self.koch(order - 1, length / 3, ang_speed, lin_speed)

    # ------------------------------------------------------
    # DRAW KOCH SNOWFLAKE
    # ------------------------------------------------------
    def draw_koch_snowflake(self, order=3, size=4.0, ang_speed=2.0, lin_speed=2.0):

        import subprocess

        # Reset turtle
        subprocess.call(
            'ros2 service call /turtle1/teleport_absolute turtlesim/srv/TeleportAbsolute '
            '"{x: 5.5, y: 5.5, theta: 0.0}"',
            shell=True
        )
        time.sleep(0.2)

        cx, cy = 5.5, 5.5
        S = size
        h = math.sqrt(3) / 2 * S

        # mirrored triangle
        v1 = (cx - S/2, cy + h/3)
        v2 = (cx + S/2, cy + h/3)
        v3 = (cx,       cy - 2*h/3)

        vertices = [v1, v2, v3, v1]  # wrap around

        # Move to start vertex
        subprocess.call(
            f'ros2 service call /turtle1/teleport_absolute turtlesim/srv/TeleportAbsolute '
            f'"{{x: {v1[0]}, y: {v1[1]}, theta: 0.0}}"',
            shell=True
        )
        time.sleep(0.15)

        # Draw 3 Koch sides with correct heading
        for i in range(3):
            x1, y1 = vertices[i]
            x2, y2 = vertices[i+1]

            heading = math.atan2(y2 - y1, x2 - x1)
            self.set_heading(heading)

            self.koch(order, S, ang_speed, lin_speed)

        self.get_logger().info("Koch Snowflake DONE!")


def main(args=None):
    rclpy.init(args=args)
    node = TurtlesimController()

    node.draw_koch_snowflake(order=3, size=3.0, ang_speed=2.0, lin_speed=2.0)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
