import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

import threading
import evdev 
from evdev import ecodes


class MousePublisher(Node):

    def __init__(self):
        super().__init__('mouse_pub')
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.x = 0.0
        self.y = 0.0
        self.device = self._find_mouse()
        if self.device is None:
            raise RuntimeError('No relative pointer device found')
        self.get_logger().info(f'Using {self.device.name}')

        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _find_mouse(self):
        for path in evdev.list_devices():
            dev = evdev.InputDevice(path)
            caps = dev.capabilities().get(ecodes.EV_REL, [])
            if ecodes.REL_X in caps and ecodes.REL_Y in caps:
                return dev
        return None

    def _read_loop(self):
        for ev in self.device.read_loop():
            if ev.type == ecodes.EV_REL:
                if ev.code == ecodes.REL_X:
                    self.x += ev.value
                elif ev.code == ecodes.REL_Y:
                    self.y += ev.value
            elif ev.type == ecodes.EV_SYN:      # end of one input "frame"
                self._publish()

    def _publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['mouse_x', 'mouse_y']
        msg.position = [0.01*self.x, 0.01*self.y]
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = MousePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
