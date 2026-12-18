"""
Optional ROS 2 observation publisher.
Run in a ROS 2 environment with rclpy and std_msgs installed.
This publishes data only; it does not subscribe to or command actuators.
"""
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class FEF4SDObserver(Node):
    def __init__(self):
        super().__init__("fef4sd_observer")
        self.pub = self.create_publisher(String, "/fef4sd/observation", 10)
        self.get_logger().info("Observation publisher ready; no actuator topics are used.")

    def publish_json(self, payload):
        msg = String()
        msg.data = json.dumps(payload)
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = FEF4SDObserver()
    node.get_logger().info("Connect /fef4sd/observation to a verified NEPI workflow.")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
