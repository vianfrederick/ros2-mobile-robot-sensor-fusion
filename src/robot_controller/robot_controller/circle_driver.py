import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist

class CircleDriver(Node):
    def __init__(self, node_name):
        super().__init__(node_name)
        self.declare_parameter('linear_speed',0.1)
        self.declare_parameter('angular_speed',0.5)
        self.publisher = self.create_publisher(Twist,'cmd_vel',10)
        self.create_timer(0.1,self.timer_callback)
        linear_speed = self.get_parameter('linear_speed').value
        angular_speed = self.get_parameter('angular_speed').value
        logger_message = f"Starting with Linear Speed: {linear_speed} and Angular Speed: {angular_speed}"
        self.get_logger().info(logger_message)

    def timer_callback(self):
        msg = Twist()
        linear_speed = self.get_parameter('linear_speed').value
        angular_speed = self.get_parameter('angular_speed').value
        msg.linear.x = linear_speed
        msg.angular.z = angular_speed
        self.publisher.publish(msg)

    def stop_robot(self):
        stop_msg = Twist()
        self.publisher.publish(stop_msg)
        self.get_logger().info("Stopping Robot")

def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    circle_driver = CircleDriver('circle_driver')
    try:
        rclpy.spin(circle_driver)

    except KeyboardInterrupt:
        pass
    finally:        
        circle_driver.stop_robot()
        circle_driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()