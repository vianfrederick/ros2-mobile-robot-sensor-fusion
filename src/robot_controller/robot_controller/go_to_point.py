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
        self.declare_parameter('max_linear_speed', 0.2)
        self.declare_parameter('max_linear_acceleration',0.5)
        self.declare_parameter('max_angular_acceleration',2.0)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('goal_tolerance',0.05)
        self.declare_parameter('angle_tolerance',0.1)
        self.declare_parameter('goal_pose_x',1.0)
        self.declare_parameter('goal_pose_y',1.0)
        self.declare_parameter('kp_linear',0.5)
        self.declare_parameter('kp_angular',1.0)
        self.dt = 0.1
        self.last_linear_cmd = 0.0
        self.last_angular_cmd = 0.0
        self.start_position_x = None
        self.start_position_y = None
        self.start_heading = None
        self.current_x = None
        self.current_y = None
        self.current_heading = None
        self.publisher = self.create_publisher(Twist,'cmd_vel',10)
        self.create_subscription(Odometry,'odom',self.subscription_callback,10)
        self.timer = self.create_timer(self.dt,self.control_loop)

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
        kp_linear = self.get_parameter('kp_linear').value
        kp_angular = self.get_parameter('kp_angular').value
        max_linear_speed = self.get_parameter('max_linear_speed').value
        max_angular_speed = self.get_parameter('max_angular_speed').value
        max_linear_acceleration = self.get_parameter('max_linear_acceleration').value
        max_angular_acceleration = self.get_parameter('max_angular_acceleration').value
        max_linear_step = max_linear_acceleration*self.dt
        max_angular_step = max_angular_acceleration*self.dt

        input_command = Twist()

        if target_distance < self.get_parameter('goal_tolerance').value:
            end_message = f"Robot stopped at x: {self.current_x:.3f}, y: {self.current_y:.3f} and with a heading of {math.degrees(self.current_heading):.3f}"
            self.get_logger().info(end_message)
            self.timer.cancel()
            self.stop_robot()
            return        
        elif abs(heading_difference) >= self.get_parameter('angle_tolerance').value:
            current_angular_command = kp_angular*heading_difference
            current_linear_command = 0.0
            angular_rate_limited = max(self.last_angular_cmd-max_angular_step, min(current_angular_command,self.last_angular_cmd+max_angular_step))
            linear_rate_limited = max(self.last_linear_cmd-max_linear_step,min(current_linear_command,self.last_linear_cmd+max_linear_step))
            input_command.linear.x = min(linear_rate_limited, max_linear_speed)
            input_command.angular.z = max(-max_angular_speed,min(angular_rate_limited,max_angular_speed))
        else:
            current_angular_command = kp_angular*heading_difference
            current_linear_command = kp_linear*target_distance
            angular_rate_limited = max(self.last_angular_cmd-max_angular_step, min(current_angular_command,self.last_angular_cmd+max_angular_step))
            linear_rate_limited = max(self.last_linear_cmd-max_linear_step,min(current_linear_command,self.last_linear_cmd+max_linear_step))
            input_command.linear.x = min(linear_rate_limited, max_linear_speed)
            input_command.angular.z = max(-max_angular_speed, min(angular_rate_limited,max_angular_speed))

        self.last_linear_cmd = input_command.linear.x
        self.last_angular_cmd = input_command.angular.z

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
            start_message = f"Robot started at x: {self.start_position_x:.3f}, y: {self.start_position_y:.3f} and with a heading of {math.degrees(self.start_heading):.3f}"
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