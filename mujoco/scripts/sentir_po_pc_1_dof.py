#!/usr/bin/env python3

import math
import threading
import select
import sys
import termios
import tty
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import *
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import JointState

import pygame

# ----

USE_JOINT_TORQUE = True

class VirtualWallHaptic(Node):
    def __init__(self):
        super().__init__("virtual_wall_haptic")

        # ----

                # QoS for real-time haptic communication
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        # Subscriber
        self.sub = self.create_subscription(
            JointState,
            "/joint_states",
            self.callback,
            qos
        )

        # ---

        # Publishers
        if USE_JOINT_TORQUE:
            self.pub_torque = self.create_publisher(Vector3, "/tau_e", qos)
            self.pub_q_velocity = self.create_publisher(Vector3, "/dq_e", qos)
        else:
            self.pub_force    = self.create_publisher(Vector3, "/F_e", qos)
            self.pub_velocity = self.create_publisher(Vector3, "/v_e", qos)

        # ---

        # Virtual wall parameters
        self.wall_position = 1.0

        self.K_wall = 500.0 # 800.0
        self.B_wall = 1.0 # 10.0

        self.max_force = 50.0 # 15.0

        # ---

        self.q1 = 0.0
        self.q2 = 0.0

        # ---

        # State
        self.stopping = False

        self.x_e = 0.0
        self.v_e = 0.0
        self.force = 0.0
        self.penetration = 0.0

        self.state_lock = threading.Lock()

        # ---

        # Keyboard
        threading.Thread(
            target=self.keyboard_listener,
            daemon=True
        ).start()

        self.get_logger().info(
            f"Virtual wall initialized at x = "
            f"{self.wall_position:.3f} m"
        )

    # =====

    # Keyboard
    def keyboard_listener(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)

        try:
            tty.setcbreak(fd)

            while rclpy.ok():
                rlist, _, _ = select.select(
                    [sys.stdin],
                    [],
                    [],
                    0.1
                )

                if not rlist:
                    continue

                ch = sys.stdin.read(1)

                if ch.lower() == "q":
                    self.stop_node()
                    break

        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    # =====

    # Stop
    def stop_node(self):
        if self.stopping:
            return

        self.stopping = True

        if USE_JOINT_TORQUE:
            zero_torque = Vector3()
            zero_q_velocity = Vector3()
        else:
            zero_force = Vector3()
            zero_velocity = Vector3()

        for _ in range(20):
            if USE_JOINT_TORQUE:
                self.pub_torque.publish(zero_torque)
                self.pub_q_velocity.publish(zero_q_velocity)
            else:
                self.pub_force.publish(zero_force)
                self.pub_velocity.publish(zero_velocity)

            time.sleep(0.01)

        rclpy.shutdown()

    # =====

    # Joint state callback
    def callback(self, msg):
        if self.stopping:
            return

        if len(msg.position) < 1:
            return

        # ---

        # Sphere state
        self.q1 = msg.position[0]
        x_e = self.q1

        if len(msg.velocity) >= 1:
            v_e = msg.velocity[0]
        else:
            v_e = 0.0

        # ---

        # Virtual wall
        penetration = x_e - self.wall_position

        if penetration > 0.0:
            F = self.K_wall * penetration - self.B_wall * v_e
        else:
            F = 0.0

        # ---

        # Saturation
        F = max(
            min(F, self.max_force),
            -self.max_force
        )

        # ---

        if USE_JOINT_TORQUE:
            # Publish joint torque
            torque_msg = Vector3()
            torque_msg.x = -F * 0.453 # 0.453 [m] -> q1 | 0.265 [m] -> q2
            torque_msg.y = 0.0
            self.pub_torque.publish(torque_msg)

            # Publish joint velocity
            q_velocity_msg = Vector3()
            q_velocity_msg.x = v_e
            q_velocity_msg.y = 0.0
            self.pub_q_velocity.publish(q_velocity_msg)
        else:
            # Publish force
            force_msg = Vector3()
            force_msg.x = F * math.cos(self.q1)
            force_msg.y = 0.0
            force_msg.z = F * math.cos(math.pi/2 - self.q1)
            self.pub_force.publish(force_msg)

            # Publish velocity
            velocity_msg = Vector3()
            velocity_msg.x = v_e
            velocity_msg.y = 0.0
            velocity_msg.z = 0.0
            self.pub_velocity.publish(velocity_msg)

        # ---

        # Update visualization state
        with self.state_lock:
            self.x_e = x_e
            self.v_e = v_e
            self.force = F
            self.penetration = max(penetration, 0.0)

    # =====

    # Visualization
    def run_visualization(self):
        pygame.init()

        width = 600
        height = 800

        screen = pygame.display.set_mode((width, height))

        pygame.display.set_caption("Virtual Wall - Haptic Interaction")

        clock = pygame.time.Clock()

        # ---

        # Fonts
        font = pygame.font.Font(None, 28)

        # ---

        # Physical visualization range
        x_min = -0.8
        x_max = 2.0

        # Vertical screen limits
        screen_top = 100
        screen_bottom = 720

        def x_to_pixel(x):
            # Larger x -> higher on screen
            normalized = (x - x_min) / (x_max - x_min)

            return int(screen_top + normalized * (screen_bottom - screen_top))

        # ---

        # Sphere
        sphere_radius = 25

        center_x = width // 2

        # ---

        # Main loop
        running = True
        while running and rclpy.ok():
            # Events
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_q:
                        running = False

            # ---

            # Read state
            with self.state_lock:
                x_e = self.x_e
                v_e = self.v_e
                force = self.force
                penetration = self.penetration

            # ---

            # Background
            screen.fill((245, 245, 245))

            # ---

            # Wall
            wall_y = x_to_pixel(self.wall_position)

            pygame.draw.line(
                screen,
                (100, 100, 100),
                (80, wall_y),
                (width - 80, wall_y),
                10
            )

            # ---

            # Sphere
            sphere_y = x_to_pixel(x_e)

            sphere_y = max(
                screen_top + sphere_radius,
                min(
                    screen_bottom - sphere_radius,
                    sphere_y
                )
            )

            # Red when touching/penetrating
            if penetration > 0.0:
                sphere_color = (220, 70, 70)
            else:
                sphere_color = (70, 130, 220)

            pygame.draw.circle(
                screen,
                sphere_color,
                (center_x, sphere_y),
                sphere_radius
            )

            pygame.draw.circle(
                screen,
                (30, 30, 30),
                (center_x, sphere_y),
                sphere_radius,
                2
            )

            # ---

            # Force arrow
            if abs(force) > 0.001:
                force_scale = 8.0

                arrow_length = min(abs(force) * force_scale, 180)

                # F > 0 -> downward
                # F < 0 -> upward
                direction = 1 if force < 0 else -1

                start_y = sphere_y

                end_y = (start_y + direction * arrow_length)

                pygame.draw.line(
                    screen,
                    (50, 160, 70),
                    (center_x, start_y),
                    (center_x, end_y),
                    5
                )

                # Arrow head
                head = 12

                pygame.draw.polygon(
                    screen,
                    (50, 160, 70),
                    [
                        (center_x,end_y),
                        (center_x - head, end_y - direction * head),
                        (center_x + head, end_y - direction * head)
                    ]
                )

            # ---

            # Wall label
            wall_text = font.render("Virtual Wall", True, (50, 50, 50))

            screen.blit(wall_text, (90, wall_y - 40))

            # ---

            # Position information
            info = [
                f"x_e = {x_e:+.3f} m",
                f"v_e = {v_e:+.3f} m/s",
                f"F_e = {force:+.3f} N",
                f"penetration = {penetration:.3f} m"
            ]

            y = 20

            for text in info:
                rendered = font.render(text, True, (40, 40, 40))
                screen.blit(rendered, (20, y))
                y += 28

            # ---

            # Contact state
            if penetration > 0.0:
                contact_text = font.render("CONTACT", True, (200, 50, 50))
            else:
                contact_text = font.render("FREE SPACE", True, (50, 130, 70))

            screen.blit(contact_text, (width - 180, 20))

            # ---

            # Update
            pygame.display.flip()
            clock.tick(60)

        pygame.quit()

        if rclpy.ok():
            self.stop_node()


# =====

# Main
def main():
    rclpy.init()

    node = VirtualWallHaptic()

    # ROS in background
    ros_thread = threading.Thread(
        target=rclpy.spin,
        args=(node,),
        daemon=True
    )

    ros_thread.start()

    try:
        # GUI in main thread
        node.run_visualization()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_node()

        ros_thread.join(timeout=1.0)

        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()