import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState

from pynput import mouse
import traceback


class MouseJointPublisher(Node):

    def __init__(self):

        super().__init__('mouse_joint_pub')
        self.mouse_listener = mouse.Listener(on_move=self.on_mouse_move)
        self.joint_state_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.mouse_listener.start()


    def on_mouse_move(self, mouse_position_x, mouse_position_y):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['mouse_x', 'mouse_y']
        msg.position = [float(mouse_position_x), float(mouse_position_y)]
        self.joint_state_pub.publish(msg)
        self.get_logger().debug(f'mouse: ({mouse_position_x}, {mouse_position_y})')

    def destroy_node(self):
        self.mouse_listener.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MouseJointPublisher()
    try:
        rclpy.spin(node)
    except Exception as e:
        node.get_logger().fatal(f"Node crashed with exception: {traceback.format_exc()}")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

