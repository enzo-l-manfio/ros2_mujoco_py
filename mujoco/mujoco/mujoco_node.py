import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import JointState


import mujoco_py as mj
import numpy as np
import traceback    

class MuJoCoSim(Node):

    def __init__(self):

        super().__init__('mujoco_node')
        self.get_logger().info('mujoco_node started')

        self.XMLPATH = self.declare_parameter('XMLPATH', '').get_parameter_value().string_value
        self.SIMULATION_TIMESTEP = self.declare_parameter('SIMULATION_TIMESTEP', 0.001).get_parameter_value().double_value
        self.UPDATE_SIM_INTERVAL = self.declare_parameter('UPDATE_SIM_INTERVAL', 0.001).get_parameter_value().double_value
        self.REFERENCE_GEOM_NAME = self.declare_parameter('REFERENCE_GEOM_NAME', 'robot').get_parameter_value().string_value
        self.UPDATE_VIEWER_INTERVAL = self.declare_parameter('UPDATE_VIEWER_INTERVAL', 0.01).get_parameter_value().double_value
        self.USE_JOINT_TORQUE = self.declare_parameter('USE_JOINT_TORQUE', False).get_parameter_value().bool_value
        self.ACTUATOR_TYPE = self.declare_parameter('ACTUATOR_TYPE', 'POSITION').get_parameter_value().string_value

        self.get_logger().info(f"Creating model from {self.XMLPATH}")

        if self.ACTUATOR_TYPE not in ("POSITION, VELOCITY, EFFORT"):
            raise RuntimeError(f'Invalid ACTUATOR_TYPE: "{self.ACTUATOR_TYPE}", must be either POSITION, VELOCITY OR EFFORT')

        try:
            self.model = mj.load_model_from_path(self.XMLPATH)
            self.get_logger().info('Model created successfully')
        except Exception as e:
            raise RuntimeError(f"Exception when creating model: {e}")
    
        self.sim = mj.MjSim(self.model)
        self.model.opt.timestep = self.SIMULATION_TIMESTEP
        self.viewer = mj.MjViewer(self.sim)
        self.REFERENCE_GEOM_ID = self.sim.model.geom_name2id(self.REFERENCE_GEOM_NAME)
        self.REFERENCE_BODY_ID = self.model.geom_bodyid[self.REFERENCE_GEOM_ID]

        self.N_JOINTS = self.model.nq
        self.DOF = self.model.nv
        self.N_CONTROLS = self.model.nu

        self.qfrc_constraint = np.zeros(self.DOF)
        self.jacobian = np.zeros((6, self.DOF))
        self.qpos = np.zeros(self.N_JOINTS)
        self.qvel = np.zeros(self.DOF)
        self.ctrl_command = np.zeros(self.N_CONTROLS)
        self.pos_command_received = False
        self.vel_command_received = False
        self.effort = Vector3()
        self.velocity = Vector3()

        self.simulation_timer = self.create_timer(self.UPDATE_SIM_INTERVAL,
                                                  self.update_sim)
    
        self.gui_timer = self.create_timer(self.UPDATE_VIEWER_INTERVAL, self.viewer.render)


        self.join_state_sub = self.create_subscription(JointState,
                                                       "/joint_states",
                                                       self.joint_states_callback,
                                                       10)
        
        self.vel_subscription = self.create_subscription(Twist,
                                                         'cmd_vel',
                                                         self.vel_callback,
                                                         10)
        
        
        if self.USE_JOINT_TORQUE:
            self.EFFORT_TOPIC_NAME = "/tau_e"
            self.VEL_TOPIC_NAME = "/dq_e"
        else:
            self.EFFORT_TOPIC_NAME = "/F_e"
            self.VEL_TOPIC_NAME = "/v_e"

        self.pub_effort = self.create_publisher(Vector3, self.EFFORT_TOPIC_NAME, 10)
        self.pub_velocity = self.create_publisher(Vector3, self.VEL_TOPIC_NAME, 10)


    def update_jacobian(self):
        j_linear = np.zeros(3 *  self.DOF)
        j_angular = np.zeros((3 *  self.DOF))
        geom_xpos = self.sim.data.geom_xpos[self.REFERENCE_GEOM_ID]
        mj.functions.mj_jac(self.sim.model,
                            self.sim.data,
                            j_linear,
                            j_angular,
                            geom_xpos,
                            self.REFERENCE_BODY_ID)

        self.jacobian[:3, :] = j_linear.reshape((3, self.DOF))
        self.jacobian[3:6, :] = j_angular.reshape((3, self.DOF))
        return

    def update_sim(self):
        
        if self.pos_command_received:
            self.sim.data.qpos[:self.N_JOINTS] = self.qpos
        if self.vel_command_received:
            self.sim.data.qvel[:self.DOF] = self.qvel
        self.update_jacobian()

        total_contact_wrench = np.zeros(6)

        for i in range(self.sim.data.ncon):
            # Note that the contact array has more than `ncon` entries,
            # so be careful to only read the valid entries.

            contact = self.sim.data.contact[i]

            if contact.geom1 == self.REFERENCE_GEOM_ID:
                contact_with_reference_body = True
                inverter = True                 #Para obter a força aplicada SOBRE o corpo de referencia
            elif contact.geom2 == self.REFERENCE_GEOM_ID:
                contact_with_reference_body = True
                inverter = False
            else:
                contact_with_reference_body = False

            if contact_with_reference_body :
                contact_wrench_cf = np.zeros(6)
                mj.functions.mj_contactForce(self.sim.model, self.sim.data, i, contact_wrench_cf)

                contact_frame = np.array([contact.frame[:3],
                                          contact.frame[3:6],
                                          contact.frame[6:9]]).T
                if inverter:
                    contact_wrench_cf = contact_wrench_cf * (-1)

                flatten_body_frame = self.sim.data.body_xmat[self.REFERENCE_GEOM_ID]
                body_frame = np.array([flatten_body_frame[:3],
                                       flatten_body_frame[3:6],
                                       flatten_body_frame[6:9]]).T

                frame_transform_3d = body_frame.T @ contact_frame
                frame_transform_6d = np.block([[frame_transform_3d, np.zeros((3, 3))],
                                            [np.zeros((3, 3)), frame_transform_3d]])
                
                contact_force_rf = frame_transform_6d @ contact_wrench_cf
                total_contact_wrench += np.round(contact_force_rf, 6)

        if self.USE_JOINT_TORQUE:
 
            torque = self.jacobian.T@total_contact_wrench
            qvel = self.sim.data.qvel

            self.effort.x = torque[0]
            self.velocity.x = qvel[0]

            if self.DOF >= 3 :
                self.effort.y = torque[1]
                self.effort.z = torque[2]

                self.velocity.y = qvel[1]
                self.velocity.z = qvel[2]

            elif self.DOF == 2:
                self.effort.y = torque[1]
                self.effort.z = 0.0

                self.velocity.y = qvel[1]
                self.velocity.z = 0.0
            else:
                self.effort.y = 0.0
                self.effort.z = 0.0

                self.velocity.y = 0.0
                self.velocity.z = 0.0


        else:

            total_contact_force_list = total_contact_wrench[:3].tolist()
            self.effort.x = total_contact_force_list[0]
            self.effort.y = total_contact_force_list[1]
            self.effort.z = total_contact_force_list[2]

            velocity = self.sim.data.cvel[self.REFERENCE_GEOM_ID][:3]
            self.velocity.x = velocity[0]
            self.velocity.y = velocity[1]
            self.velocity.x = velocity[2]

        self.pub_effort.publish(self.effort)
        self.pub_velocity.publish(self.velocity)
        self.get_logger().info(f"{self.sim.data.qfrc_constraint}")
        self.sim.step()

    def vel_callback(self, msg):
       
        if self.effort.x*msg.linear.x >= 0.0 : self.qpos[0] += msg.linear.x * self.SIMULATION_TIMESTEP
        if self.effort.y*msg.angular.z >= 0.0 : self.qpos[1] += msg.angular.z * self.SIMULATION_TIMESTEP
        self.pos_command_received = True

    def joint_states_callback(self, msg):

        l_pos = len(msg.position)
        if l_pos > 0:
            for i in range(min(l_pos, self.DOF)):
                self.qpos[i] = msg.position[i]
            self.pos_command_received = True
        else:
            self.pos_command_received = False

        l_vel = len(msg.velocity)
        if l_vel > 0:
            for i in range(min(l_vel, self.DOF)):
                self.qvel[i] = msg.velocity[i]
            self.vel_command_received = True
        else:
            self.vel_command_received = False
    

def main(args=None):
    rclpy.init(args=args)
    node = MuJoCoSim()
    try:
        rclpy.spin(node)
    except Exception as e:
        node.get_logger().fatal(f"Node crashed with exception: {traceback.format_exc()}")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
