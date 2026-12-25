import rclpy
import csv
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from robot_controller.utils import quaternion_to_yaw

class RunRecorder(Node):
    def __init__(self, node_name):
        super().__init__(node_name)
        self.declare_parameter('output_file', 'run.csv')
        output_file_name = self.get_parameter('output_file').value
        self.file = open(output_file_name, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['time','x','y','yaw','linear_cmd','angular_cmd'])
        self.time_first = None
        self.linear_speed = 0.00
        self.angular_speed = 0.00
        self.get_logger().info(f'Recording to {output_file_name}')
        self.subscriber_odom = self.create_subscription(Odometry, 'odom', self.subscription_callback_odom, 10)
        self.subscriber_cmd_vel = self.create_subscription(Twist, 'cmd_vel', self.subscription_callback_cmd_vel,10 )

    def subscription_callback_odom(self, msg):
        if self.time_first is None:
            self.time_first = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        time = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9) - self.time_first
        current_x = msg.pose.pose.position.x
        current_y = msg.pose.pose.position.y
        current_heading = quaternion_to_yaw(msg.pose.pose.orientation)
        self.writer.writerow([round(time,4), round(current_x,4), round(current_y,4), round(current_heading,4), round(self.linear_speed,4), round(self.angular_speed,4)])

    def subscription_callback_cmd_vel(self, msg):
        self.linear_speed = msg.linear.x
        self.angular_speed = msg.angular.z

    def stop_recording(self):
        self.file.close()
        self.get_logger().info("Recording Ended")


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    run_recorder = RunRecorder('run_recorder')
    try:
        rclpy.spin(run_recorder)
    except KeyboardInterrupt:
        pass
    finally:
        run_recorder.stop_recording()
        run_recorder.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()