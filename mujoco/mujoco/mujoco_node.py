import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist


import mujoco_py as mj
import numpy as np


class MuJoCoSim(Node):

    def __init__(self):

        super().__init__('mujoco_node')
        self.get_logger().info('mujoco_node started')

        self.declare_parameter('xmlPath', '')
        self.declare_parameter('simulation_timestep', 0.001)
        self.declare_parameter('update_sim_interval', 0.001)
        self.declare_parameter('reference_body_name', 'robot')
        self.declare_parameter('update_viewer_interval', 0.01)

        self.xmlPath = self.get_parameter('xmlPath').get_parameter_value().string_value
        self.simulation_timestep = self.get_parameter('simulation_timestep').get_parameter_value().double_value
        self.update_sim_interval = self.get_parameter('update_sim_interval').get_parameter_value().double_value
        self.reference_body_name = self.get_parameter('reference_body_name').get_parameter_value().string_value
        self.update_viewer_interval = self.get_parameter('update_viewer_interval').get_parameter_value().double_value

        self.get_logger().info(f"Creating model from {self.xmlPath}")

        try:
            self.model = mj.load_model_from_path(self.xmlPath)
            self.get_logger().info('Model created successfully')
        except Exception as e:
            self.get_logger().info(f"Exception when creating model: {e}")
    
        self.sim = mj.MjSim(self.model)
        self.model.opt.timestep = self.simulation_timestep
        self.viewer = mj.MjViewer(self.sim)

        self.dof = self.model.nv
        self.contact = Float64MultiArray()
        self.joint_pos = np.zeros(self.dof)

        self.simulation_timer = self.create_timer(self.update_sim_interval,
                                                  self.update_sim)
    
        self.gui_timer = self.create_timer(self.update_viewer_interval, self.viewer.render)

        self.contact_publisher = self.create_publisher(Float64MultiArray,
                                                       'contact_forces',
                                                       10)


        self.vel_subscription = self.create_subscription( Twist,
                                                          'cmd_vel',
                                                          self.vel_callback,
                                                          10)

    def update_sim(self):
        
        self.sim.data.qpos[:self.dof] = self.joint_pos
        self.contact.data = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        for i in range(self.sim.data.ncon):
            # Note that the contact array has more than `ncon` entries,
            # so be careful to only read the valid entries.

            contact = self.sim.data.contact[i]

            if self.sim.model.geom_id2name(contact.geom1) == self.reference_body_name:
                reference_body_id = contact.geom1

                #Para obter a força aplicada SOBRE o corpo de referencia
                inverter = True
            elif self.sim.model.geom_id2name(contact.geom2) == self.reference_body_name:
                reference_body_id = contact.geom2
                inverter = False
            else:
                reference_body_id = None

            if reference_body_id :
                contact_forces_cf = np.zeros(6)
                mj.functions.mj_contactForce(self.sim.model, self.sim.data, i, contact_forces_cf)

                contact_frame = np.array([contact.frame[:3],
                                          contact.frame[3:6],
                                          contact.frame[6:9]]).T
                if inverter:
                    contact_forces_cf = contact_forces_cf * (-1)

                flatten_body_frame = self.sim.data.body_xmat[reference_body_id]
                body_frame = np.array([flatten_body_frame[:3],
                                       flatten_body_frame[3:6],
                                       flatten_body_frame[6:9]]).T

                frame_transform_3d = body_frame.T @ contact_frame
                frame_transform_6d = np.block([[frame_transform_3d, np.zeros((3, 3))],
                                            [np.zeros((3, 3)), frame_transform_3d]])
                
                contact_forces_rf = frame_transform_6d @ contact_forces_cf
                
                self.contact.data = contact_forces_rf.tolist()

        self.contact_publisher.publish(self.contact)
        self.sim.step()

    def vel_callback(self, msg):
       
        if self.contact.data[0]*msg.linear.x >= 0.0 : self.joint_pos[0] += msg.linear.x * self.simulation_timestep
        if self.contact.data[1]*msg.angular.z >= 0.0 : self.joint_pos[1] += msg.angular.z * self.simulation_timestep


def main():
    rclpy.init()
    node = MuJoCoSim()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()


