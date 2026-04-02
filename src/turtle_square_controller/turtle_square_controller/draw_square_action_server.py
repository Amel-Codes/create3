import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import math
import time

from turtle_square_interfaces.action import DrawSquare
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class DrawSquareActionServer(Node):

    def __init__(self):
        super().__init__('draw_square_action_server')
        
        # so that we can run callbacks on different threads
        # simultaneously
        self.cb_group = ReentrantCallbackGroup()
        self.current_x = None
        self.current_y = None
        self.current_theta = None
        
        # QoS compatible with Create 3 (Best Effort)
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        self.odom_subscriber = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            odom_qos,
            callback_group=self.cb_group)
        
        self.cmd_vel_publisher = self.create_publisher(
            Twist,
            'cmd_vel',
            10)
        
        self._action_server = ActionServer(
            self,
            DrawSquare,
            'draw_square',
            self.execute_callback,
            callback_group=self.cb_group)
        
        # node parameters with defaults
        self.declare_parameter('side_length', 2.0)
        self.declare_parameter('speed', 1.0)
    
    @staticmethod
    def quaternion_to_yaw(orientation):
        """Convert quaternion to yaw (theta) angle."""
        x = orientation.x
        y = orientation.y
        z = orientation.z
        w = orientation.w
        # yaw (z-axis rotation)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_theta = self.quaternion_to_yaw(msg.pose.pose.orientation)

    def execute_callback(self, goal_handle):
        self.get_logger().info('Drawing square...')
        
        # wait for odometry data
        while self.current_x is None:
            time.sleep(0.1)
    
        side_length = goal_handle.request.side_length
        speed = goal_handle.request.speed
        
        # oal parameters override node parameters
        side_length = goal_handle.request.side_length
        speed = goal_handle.request.speed
        if side_length == 0.0:
            side_length = self.get_parameter('side_length').value
        if speed == 0.0:
            speed = self.get_parameter('speed').value
        
        # Total distance for the full square (4 sides)
        total_distance = 4.0 * side_length
        distance_completed = 0.0
        
        # draw 4 sides
        for side in range(4):
            # we save the starting position
            start_x = self.current_x
            start_y = self.current_y
            
            # the robot will move forward EXACTLY side_length using proportional control
            # speed = Kp * error, capped at max speed
            Kp = 1.0  # proportional gain (conservative for real robot)
            twist = Twist()
            
            while True:
                dx = self.current_x - start_x
                dy = self.current_y - start_y
                distance_traveled = math.sqrt(dx * dx + dy * dy)
                error = side_length - distance_traveled
                
                if abs(error) < 0.01:  # 1cm tolerance for real robot
                    break
                
                # speed = Kp * error, capped at max speed
                cmd_speed = min(Kp * error, speed)
                cmd_speed = max(cmd_speed, 0.05)  # minimum speed to overcome friction
                twist.linear.x = cmd_speed
                
                # we publish feedback
                feedback = DrawSquare.Feedback()
                feedback.remaining_distance = total_distance - (distance_completed + distance_traveled)
                goal_handle.publish_feedback(feedback)

                self.cmd_vel_publisher.publish(twist)
                time.sleep(0.05)
            
            # Stop
            self.cmd_vel_publisher.publish(Twist())

            distance_completed += side_length
            time.sleep(0.5)  # let the robot fully stop
            
            # we rotate EXACTLY 90 degrees using proportional control
            # angular_speed = Kp * error, capped at max speed
            rotation_start_theta = self.current_theta
            target_angle = math.pi / 2
            Kp_rot = 2.0  # proportional gain for rotation (conservative)
            
            twist = Twist()
            
            while True:
                current_diff = self.current_theta - rotation_start_theta
                while current_diff > math.pi:
                    current_diff -= 2 * math.pi
                while current_diff < -math.pi:
                    current_diff += 2 * math.pi
                
                error = target_angle - current_diff
                
                if abs(error) < 0.02:  # ~1 degree tolerance for real robot
                    break
                
                # angular_speed = Kp * error, capped at max speed
                cmd_angular = min(Kp_rot * error, speed)
                cmd_angular = max(cmd_angular, 0.1)  # minimum angular speed
                twist.angular.z = cmd_angular
                self.cmd_vel_publisher.publish(twist)
                time.sleep(0.05)
            
            # we stop rotation
            self.cmd_vel_publisher.publish(Twist())
            time.sleep(0.5)  # let the robot fully stop
        
        self.get_logger().info('Square completed')
        goal_handle.succeed()
        result = DrawSquare.Result()
        result.success = True
        return result


def main(args=None):
    rclpy.init(args=args)

    draw_square_action_server = DrawSquareActionServer()

    executor = MultiThreadedExecutor()
    rclpy.spin(draw_square_action_server, executor=executor)


if __name__ == '__main__':
    main()