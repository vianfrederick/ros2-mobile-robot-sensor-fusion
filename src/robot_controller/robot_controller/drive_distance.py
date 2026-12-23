import rclpy
import math
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

class DriveDistanceNode(Node):
    def __init__(self,node_name):
        super().__init__(node_name)
        self.declare_parameter('target_distance',1.0)
        self.declare_parameter('linear_speed',0.1)
        self.start_position_x = None
        self.start_position_y = None
        self.current_x = None
        self.current_y = None
        self.publisher = self.create_publisher(Twist,'cmd_vel',10)
        self.subscriber = self.create_subscription(Odometry,'odom',self.subscription_callback,10)
        self.timer = self.create_timer(0.1,self.control_loop)

    def control_loop(self):
        if self.start_position_x is None or self.start_position_y is None:
            return
        target = self.get_parameter('target_distance').value
        dx = self.current_x - self.start_position_x
        dy = self.current_y - self.start_position_y
        distance_traveled = math.hypot(dx,dy)
        if distance_traveled < target:
            msg = Twist()
            msg.linear.x = self.get_parameter('linear_speed').value
            self.publisher.publish(msg)
        else:
            end_message = f"Traveled Distance: {distance_traveled:.3f} m"
            self.get_logger().info(end_message)
            self.timer.cancel()
            self.stop_robot()


    def subscription_callback(self, msg):
        if self.start_position_x is None or self.start_position_y is None:
            self.start_position_x = msg.pose.pose.position.x
            self.start_position_y = msg.pose.pose.position.y
            start_position = f"Robot starting at: x:{self.start_position_x:.3f}, y: {self.start_position_y:.3f}"
            self.get_logger().info(start_position)
        
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def stop_robot(self):
        stop_msg = Twist()
        self.publisher.publish(stop_msg)
        self.get_logger().info("Stopping Robot")

def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    drive_distance_node = DriveDistanceNode('drive_distance_node')

    try:
        rclpy.spin(drive_distance_node)
    except KeyboardInterrupt:
        pass
    finally:
        drive_distance_node.stop_robot()
        drive_distance_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()