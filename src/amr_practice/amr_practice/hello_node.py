import time
import rclpy
from geometry_msgs.msg import Twist
rclpy.init()
node = rclpy.create_node('hello_node')
print(node.get_name())
publisher = node.create_publisher(Twist, '/practice_cmd_vel', 10)
message = Twist()
message.linear.x = 0.0
message.angular.z = 0.2
start_time = time.monotonic()

def send_message():
    if time.monotonic() - start_time >= 3.0:
        message.linear.x = 0.0
        message.angular.z = 0.0
    publisher.publish(message)
node.create_timer(1.0, send_message)
rclpy.spin(node)
node.destroy_node()
rclpy.shutdown()
