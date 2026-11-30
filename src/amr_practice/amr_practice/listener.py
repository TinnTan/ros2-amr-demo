import rclpy
from geometry_msgs.msg import Twist

def receive_message(message):
    print(message.linear.x, message.angular.z)
def main():
    rclpy.init()
    node = rclpy.create_node('practice_listener')
    node.create_subscription(Twist, '/practice_cmd_vel' , receive_message, 10)
    rclpy.spin(node)
if __name__ == '__main__':
    main()
