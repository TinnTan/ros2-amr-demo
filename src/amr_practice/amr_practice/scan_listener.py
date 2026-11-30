import rclpy
import time
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
latest_distance = None
last_scan_time = None
last_velocity_time = None
def receive_message(message):
    front = message.ranges[:16] + message.ranges[-15:]
    valid = []
    for d in front:
        if message.range_min <= d <= message.range_max:
            valid.append(d)
    nearest = min(valid, default=None)
    global latest_distance, last_scan_time
    latest_distance = nearest
    last_scan_time = time.monotonic()
    if nearest is None:
        print('没有有效读数')
    elif nearest < 0.5:
        print('前方太近', nearest)
    else:
        print('前方距离足够', nearest)
def should_stop():
    now = time.monotonic()
    return (
        last_scan_time is None
        or now - last_scan_time > 0.5
        or latest_distance is None
        or latest_distance < 0.5
        or last_velocity_time is None
        or now - last_velocity_time > 1.5
    )

def check_safety():
    if should_stop():
        publisher.publish(Twist())

def receive_velocity(message):
    global last_velocity_time
    last_velocity_time = time.monotonic()
    if should_stop():
        print('拦下请求，应该停车')
        publisher.publish(Twist())
    else:
        print('放行请求', message.linear.x, message.angular.z)
        publisher.publish(message)
def main():
    rclpy.init()
    node = rclpy.create_node('practice_listener')
    node.create_subscription(Twist, '/practice_cmd_vel', receive_velocity, 10)
    node.create_subscription(LaserScan, '/scan' , receive_message, 10)
    global publisher
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    node.create_timer(0.1, check_safety)
    rclpy.spin(node)
if __name__ == '__main__':
    main()
