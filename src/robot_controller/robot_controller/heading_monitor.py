import rclpy
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
import math
from rclpy.node import Node

class HeadingMonitor(Node):
    def __init__(self,node_name):
        super().__init__(node_name)
        self.orientation = None
        self.subscriber = self.create_subscription(Odometry, 'odom',self.subscription_callback,10)
        self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        if self.orientation is None:
            return
        yaw = quaternion_to_yaw(self.orientation)
        self.get_logger().info(f'Yaw in degrees: {math.degrees(yaw): .2f}')

    def subscription_callback(self,msg):
        self.orientation = msg.pose.pose.orientation

def quaternion_to_yaw(q):
    x = q.x
    y = q.y
    z = q.z
    w = q.w

    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return yaw

def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    heading_monitor = HeadingMonitor('heading_monitor')

    try:
        rclpy.spin(heading_monitor)
    except KeyboardInterrupt:
        pass
    finally:
        heading_monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()