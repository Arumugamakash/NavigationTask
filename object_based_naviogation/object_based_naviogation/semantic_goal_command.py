import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SemanticCommand(Node):

    def __init__(self):
        super().__init__('semantic_command')
        self.pub   = self.create_publisher(String, '/semantic_goal', 10)
        self.timer = self.create_timer(3.0, self.get_input)
        self.get_logger().info(
            "SemanticCommand ready. Labels: crate1 / box1 / pallet / bench / crate2")

    def get_input(self):
        try:
            cmd = input("Enter goal label: ").strip()
        except EOFError:
            return
        if cmd:
            self.pub.publish(String(data=cmd))
            self.get_logger().info(f"Published semantic goal: '{cmd}'")


def main():
    rclpy.init()
    node = SemanticCommand()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()