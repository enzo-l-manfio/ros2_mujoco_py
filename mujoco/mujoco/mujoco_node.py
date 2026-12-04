import rclpy
from rclpy.node import Node
from rclpy.qos import *

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import JointState

import mujoco_py as mj
import numpy as np
import traceback

import threading
import time

class MuJoCoSim(Node):

    def __init__(self):

        super().__init__('mujoco_node')
        self.get_logger().info('mujoco_node started')

        self.XMLPATH = self.declare_parameter('XMLPATH', '').get_parameter_value().string_value
        self.SIMULATION_TIMESTEP = self.declare_parameter('SIMULATION_TIMESTEP', 0.001).get_parameter_value().double_value
        self.UPDATE_SIM_INTERVAL = self.declare_parameter('UPDATE_SIM_INTERVAL', 0.001).get_parameter_value().double_value
        self.REFERENCE_GEOM_NAME = self.declare_parameter('REFERENCE_GEOM_NAME', 'robot').get_parameter_value().string_value
        self.UPDATE_VIEWER_INTERVAL = self.declare_parameter('UPDATE_VIEWER_INTERVAL', 1/60).get_parameter_value().double_value
        self.USE_JOINT_TORQUE = self.declare_parameter('USE_JOINT_TORQUE', False).get_parameter_value().bool_value

        self.get_logger().info(f"Creating model from {self.XMLPATH}")


        try:
            self.model = mj.load_model_from_path(self.XMLPATH)
            self.get_logger().info('Model created successfully')
        except Exception as e:
            raise RuntimeError(f"Exception when creating model: {e}")
    
        self.sim = mj.MjSim(self.model)
        self.model.opt.timestep = self.SIMULATION_TIMESTEP
        self.REFERENCE_GEOM_ID = self.sim.model.geom_name2id(self.REFERENCE_GEOM_NAME)
        self.REFERENCE_BODY_ID = self.model.geom_bodyid[self.REFERENCE_GEOM_ID]

        self.N_JOINTS = self.model.nq
        self.DOF = self.model.nv
        self.N_CONTROLS = self.model.nu

        self.qfrc_constraint = np.zeros(self.DOF)
        self.j_linear_vector = np.zeros(3 *  self.DOF)
        self.j_angular_vector = np.zeros(3 *  self.DOF)
        self.j_linear = np.zeros((3, self.DOF))
        self.ctrl_command = self.sim.data.ctrl

        self.effort = Vector3()
        self.velocity = Vector3()

        self.simulation_timer = self.create_timer(self.UPDATE_SIM_INTERVAL,
                                                  self.update_sim)

        self.viewer = None
        #self.viewer_timer = self.create_timer(self.UPDATE_VIEWER_INTERVAL, self.viewer.render)
    
        self.sim_lock = threading.Lock()

        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE
        )


        self.join_state_sub = self.create_subscription(JointState,
                                                       "/joint_states",
                                                       self.joint_states_callback,
                                                       qos)
        
        self.vel_subscription = self.create_subscription(Twist,
                                                         'cmd_vel',
                                                         self.vel_callback,
                                                         qos)


        if self.USE_JOINT_TORQUE:
            self.EFFORT_TOPIC_NAME = "/tau_e"
            self.VEL_TOPIC_NAME = "/dq_e"
        else:
            self.EFFORT_TOPIC_NAME = "/F_e"
            self.VEL_TOPIC_NAME = "/v_e"

        self.pub_effort = self.create_publisher(Vector3, self.EFFORT_TOPIC_NAME, qos)
        self.pub_velocity = self.create_publisher(Vector3, self.VEL_TOPIC_NAME, qos)

    def update_jacobian(self):
        geom_xpos = self.sim.data.geom_xpos[self.REFERENCE_GEOM_ID]
        mj.functions.mj_jac(self.sim.model,
                            self.sim.data,
                            self.j_linear_vector,
                            self.j_angular_vector,
                            geom_xpos,
                            self.REFERENCE_BODY_ID)

        self.j_linear = self.j_angular_vector.reshape((3, self.DOF))
        return

    def update_sim(self):

        with self.sim_lock:
            self.sim.data.ctrl[:self.N_CONTROLS] = self.ctrl_command[:self.N_CONTROLS]
            self.sim.step()
        self.update_jacobian()
        qfrc_constraint = self.sim.data.qfrc_constraint;

        if self.USE_JOINT_TORQUE:
 
            qvel = self.sim.data.qvel

            self.effort.x = qfrc_constraint[0]
            self.velocity.x = qvel[0]

            if self.DOF >= 3 :
                self.effort.y = qfrc_constraint[1]
                self.effort.z = qfrc_constraint[2]

                self.velocity.y = qvel[1]
                self.velocity.z = qvel[2]

            elif self.DOF == 2:
                self.effort.y = qfrc_constraint[1]
                self.effort.z = 0.0

                self.velocity.y = qvel[1]
                self.velocity.z = 0.0
            else:
                self.effort.y = 0.0
                self.effort.z = 0.0

                self.velocity.y = 0.0
                self.velocity.z = 0.0


        else:

            xfrc_constraint = np.linalg.pinv(self.j_linear.T)@qfrc_constraint
            self.effort.x = xfrc_constraint[0]
            self.effort.y = xfrc_constraint[1]
            self.effort.z = xfrc_constraint[2]

            velocity = self.sim.data.cvel[self.REFERENCE_BODY_ID][3:6]
            self.velocity.x = velocity[0]
            self.velocity.y = velocity[1]
            self.velocity.z = velocity[2]

        if self.effort.x > 10.0:
            self.effort.x = 10.0
        elif self.effort.x < -10.0:
            self.effort.x = -10.0

        self.pub_effort.publish(self.effort)
        self.pub_velocity.publish(self.velocity)

    def joint_states_callback(self, msg):

        l_pos = len(msg.position)
        if l_pos > 0:
            n = min(l_pos, self.N_CONTROLS)
            self.ctrl_command[:n] = msg.position[:n]
            self.ctrl_command *= 3.0

    def vel_callback(self, msg):
        if self.effort.x*msg.linear.x >= 0.0 : self.ctrl_command[0] += msg.linear.x * self.SIMULATION_TIMESTEP
        if self.effort.y*msg.angular.z >= 0.0 : self.ctrl_command[1] += msg.angular.z * self.SIMULATION_TIMESTEP

    def run_viewer(self):
        if self.viewer == None:
            self.viewer = mj.MjViewer(self.sim)
        while rclpy.ok():
            frame_start = time.perf_counter()
            with self.sim_lock:
                self.viewer.render()

            elapsed = time.perf_counter() - frame_start
            sleep_time = self.UPDATE_VIEWER_INTERVAL - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)


def main(args=None):
    rclpy.init(args=args)
    node = MuJoCoSim()
    viewer_thread = None
    try:
        viewer_thread = threading.Thread(
           target=node.run_viewer,
            daemon=True
        )
        viewer_thread.start()
        rclpy.spin(node=node)
    except KeyboardInterrupt:
        pass
    except Exception:
        node.get_logger().fatal(f"Node crashed with exception: {traceback.format_exc()}")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if viewer_thread is not None:
            viewer_thread.join(timeout=1.0)

if __name__ == '__main__':
    main()
