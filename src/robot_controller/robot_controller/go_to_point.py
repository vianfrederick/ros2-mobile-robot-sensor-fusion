import rclpy
import math
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from robot_controller.utils import quaternion_to_yaw, normalize_angle

class GoToPoint(Node):
    def __init__(self, node_name):
        super().__init__(node_name)
        self.declare_parameter('linear_speed', 0.1)
        self.declare_parameter('angular_speed', 0.3)
        self.declare_parameter('goal_tolerance',0.05)
        self.declare_parameter('angle_tolerance',0.1)
        self.declare_parameter('goal_pose_x',1.0)
        self.declare_parameter('goal_pose_y',1.0)
        self.start_position_x = None
        self.start_position_y = None
        self.start_heading = None
        self.current_x = None
        self.current_y = None
        self.current_heading = None
        self.publisher = self.create_publisher(Twist,'cmd_vel',10)
        self.create_subscription(Odometry,'odom',self.subscription_callback,10)
        self.timer = self.create_timer(0.1,self.control_loop)

    def control_loop(self):
        if self.start_heading is None:
            return
        goal_pose_x = self.get_parameter('goal_pose_x').value
        goal_pose_y = self.get_parameter('goal_pose_y').value
        dx = goal_pose_x - self.current_x
        dy = goal_pose_y - self.current_y
        target_distance = math.hypot(dy,dx)
        target_heading  = math.atan2(dy,dx)
        heading_difference = normalize_angle(target_heading - self.current_heading)
        input_command = Twist()

        if target_distance < self.get_parameter('goal_tolerance').value:
            end_message = f"Robot stopped at x: {self.current_x:.3f}, y: {self.current_y:.3f} and with a heading of {self.current_heading:.3f}"
            self.get_logger().info(end_message)
            self.timer.cancel()
            self.stop_robot()
            return        
        elif abs(heading_difference) >= self.get_parameter('angle_tolerance').value:
            input_command.angular.z = math.copysign(self.get_parameter('angular_speed').value,heading_difference)
            input_command.linear.x = 0.0
        else:
            input_command.linear.x = self.get_parameter('linear_speed').value
            input_command.angular.z = 0.0

        self.publisher.publish(input_command)     
            

    def stop_robot(self):
        input_command = Twist()
        self.publisher.publish(input_command)
        self.get_logger().info('Stopping Robot')
         
        
    def subscription_callback(self,msg):
        if self.start_position_x is None or self.start_position_y is None or self.start_heading is None:
            self.start_position_x = msg.pose.pose.position.x
            self.start_position_y = msg.pose.pose.position.y
            self.start_heading = quaternion_to_yaw(msg.pose.pose.orientation)
            start_message = f"Robot started at x: {self.start_position_x:.3f}, y: {self.start_position_y:.3f} and with a heading of {self.start_heading:.3f}"
            self.get_logger().info(start_message)

        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_heading = quaternion_to_yaw(msg.pose.pose.orientation)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    go_to_point = GoToPoint('go_to_point')

    try:
        rclpy.spin(go_to_point)
    except KeyboardInterrupt:
        pass
    finally:
        go_to_point.stop_robot()
        go_to_point.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()