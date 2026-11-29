"""Day 0 ROS 2 check: publish a few strings on /hello, then exit."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main():
    rclpy.init()
    node = Node("qr_hello")
    count = node.declare_parameter("count", 3).value
    pub = node.create_publisher(String, "hello", 10)
    for i in range(count):
        pub.publish(String(data=f"hello quadrotor {i}"))
        node.get_logger().info(f"published hello {i}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
