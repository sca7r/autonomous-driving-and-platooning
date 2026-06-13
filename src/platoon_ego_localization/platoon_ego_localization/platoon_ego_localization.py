'''
This node represents the ego-localization component of team Platoon.

By now the interfaces (input and output are implemented)
Also the calculation of the ego-vehicles position in WGS48 coordinate system is done and published.
The velecity in local x and y direction as well as turnrate around z is estimated with a kalman filter

author: Harsh Patil@example.com
date: October 2024
'''
import rclpy
from rclpy.node import Node
import pymap3d as pm  
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import GridCells
from geometry_msgs.msg import TwistStamped
from platoon_msgs.msg import EgoLatLon
from mocap_msgs.msg import RigidBodies, RigidBody
import numpy as np
from filterpy.kalman import KalmanFilter
import math
from datetime import datetime
import csv
import os

class Platoon_Ego_Localization(Node):

    def __init__(self):
        super().__init__('platoon_ego_localization')
        # create publishers for ego_pose, ego_lat_lon and ego_twist
        self.publisher_ego_pose = self.create_publisher(PoseStamped, '/ego_pose', 1)
        self.publisher_twist = self.create_publisher(TwistStamped, '/ego_twist', 1)
        self.publisher_latlon = self.create_publisher(EgoLatLon, '/ego_lat_lon', 1)
        # used for evaluating KF
        self.publisher_gt = self.create_publisher(TwistStamped, '/gt', 1)
        self.store_ot = RigidBody()
        self.subscription_optitrack = self.create_subscription(RigidBodies, '/pose_modelcars', self.optitrack_callback, 1)
        self.subscription_optitrack
        # global coordinates of the origin of model city
        self.lat_0 = 50.24132213367954
        self.lon_0 = 11.321265180951718
        self.alt_0 = 310
        self.car_id = "6"
        # directory where logs are saved (configurable; created if missing)
        self.declare_parameter('log_dir', './src/platoon_ego_localization/logs')
        self.log_dir = self.get_parameter('log_dir').value
        os.makedirs(self.log_dir, exist_ok=True)
        self.filename = 'kf_' + datetime.now().strftime("%Y%m%d_%H%M%S") + '.csv'
        with open(os.path.join(self.log_dir ,self.filename), 'w') as file:
            file.write('timestamp,x,y,yaw,x_dot,y_dot,yaw_dot\n')

        
        self.kf = KalmanFilter(dim_x=9, dim_z=3)
        # assuming optritracks frequency is 30 Hz
        dt = 1/30
        self.kf.F = np.array([
            [1, dt, (dt**2)/2, 0, 0, 0, 0, 0, 0],
            [0, 1, dt, 0, 0, 0, 0, 0, 0],
            [0, 0, 1, 0, 0, 0, 0, 0, 0],
            [0, 0, 0, 1, dt, (dt**2)/2, 0, 0, 0],
            [0, 0, 0, 0, 1, dt, 0, 0, 0],
            [0, 0, 0, 0, 0, 1, 0, 0, 0],
            [0, 0, 0, 0, 0, 0, 1, dt, (dt**2)/2],
            [0, 0, 0, 0, 0, 0, 0, 1, dt],
            [0, 0, 0, 0, 0, 0, 0, 0, 1]
        ])
        self.kf.H = np.array([
            [1, 0, 0, 0, 0, 0, 0, 0, 0],
            [0, 0, 0, 1, 0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0, 0, 1, 0, 0],
        ])
        std_x = 0.001
        std_y = 0.001
        std_phi = 0.001
        std_acc = 0.001
        self.kf.R = np.array([
            [std_x**2, 0, 0],
            [0, std_y**2, 0],
            [0, 0, std_phi**2]
        ])
        #TODO check which implementation of Q works better for the system
        self.kf.Q = np.array([
            [dt**4/4, dt**3/2, dt**2/2, 0, 0, 0, 0, 0, 0],
            [dt**3/2, dt**2, dt, 0, 0, 0, 0, 0, 0],
            [dt**2/2, dt, std_acc**2, 0, 0, 0, 0, 0, 0],
            [0, 0, 0, dt**4/4, dt**3/2, dt**2/2, 0, 0, 0],
            [0, 0, 0, dt**3/2, dt**2, dt, 0, 0, 0],
            [0, 0, 0, dt**2/2, dt, std_acc**2, 0, 0, 0],
            [0, 0, 0, 0, 0, 0, dt**4/4, dt**3/2, dt**2/2],
           [0, 0, 0, 0, 0, 0, dt**3/2, dt**2, dt],
            [0, 0, 0, 0, 0, 0, dt**2/2, dt, std_acc**2]
        ])
        #self.kf.Q = np.identity(9) * std_acc**2
        self.kf.P *= 0.1



    	
    def compute_gt(self, ot_data):
        gt = TwistStamped()
        gt.header.stamp = self.get_clock().now().to_msg()
        current_x = ot_data.pose.position.x
        current_y = ot_data.pose.position.y
        previous_x = self.store_ot.pose.position.x
        previous_y = self.store_ot.pose.position.y
        dt = 1/30
        
        self.i_vel_x = 1/15*(ot_data.pose.position.x + self.store_ot.pose.position.x)
        self.i_vel_x = (current_x - previous_x) / dt
        self.i_vel_y = (current_y - previous_y) / dt
        q_x = ot_data.pose.orientation.x
        q_y = ot_data.pose.orientation.y
        q_z = ot_data.pose.orientation.z
        q_w = ot_data.pose.orientation.w
        siny_cosp = 2 * (q_w * q_z + q_x * q_y)
        cosy_cosp = 1 - 2 * (q_y * q_y + q_z * q_z)
        current_yaw = math.atan2(siny_cosp, cosy_cosp)
        old_q_x = self.store_ot.pose.orientation.x
        old_q_y = self.store_ot.pose.orientation.y
        old_q_z = self.store_ot.pose.orientation.z
        old_q_w = self.store_ot.pose.orientation.w
        old_siny_cosp = 2 * (old_q_w * old_q_z + old_q_x * old_q_y)
        old_cosy_cosp = 1 - 2 * (old_q_y * old_q_y + old_q_z * old_q_z)
        previous_yaw = math.atan2(old_siny_cosp, old_cosy_cosp)
        self.i_vel_yaw = (current_yaw - previous_yaw) / dt
        gt.twist.linear.x = self.i_vel_x
        gt.twist.linear.y = self.i_vel_y
        gt.twist.angular.z = self.i_vel_yaw
        self.publisher_gt.publish(gt)


    def kf_to_file(self):
        timestamp = datetime.now().strftime("%H%M%S%f")
        row = [
            timestamp,
            float(self.kf.x[0]),  # x
            float(self.kf.x[3]),  # y
            float(self.kf.x[6]),  # yaw
            float(self.kf.x[1]),  # x_dot
            float(self.kf.x[4]),  # y_dot
            float(self.kf.x[7])   # yaw_dot
        ]
        with open(os.path.join(self.log_dir ,self.filename), 'a', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(row)


    def populate_and_publish_ego_pose(self, rigid_body):
        ego_pose = PoseStamped()
        ego_pose.header.stamp = self.get_clock().now().to_msg()
        ego_pose.header.frame_id = "map"
        ego_pose.pose.position.x = rigid_body.pose.position.x
        ego_pose.pose.position.y = rigid_body.pose.position.y
        ego_pose.pose.position.z = rigid_body.pose.position.z
        ego_pose.pose.orientation.x = rigid_body.pose.orientation.x
        ego_pose.pose.orientation.y = rigid_body.pose.orientation.y
        ego_pose.pose.orientation.z = rigid_body.pose.orientation.z
        ego_pose.pose.orientation.w = rigid_body.pose.orientation.w
        self.publisher_ego_pose.publish(ego_pose)

    def calc_and_publish_ego_latlon(self, rigid_body):
        latlon = EgoLatLon()
        # (x,y) position of vehicle from rigid body
        pos = (rigid_body.pose.position.x, rigid_body.pose.position.y)
        # Convert to global coordinates using pymap3d
        global_position = pm.enu2geodetic(e= pos[0], n=pos[1], u=0, lat0= self.lat_0, lon0=self.lon_0, h0=self.alt_0)
        latlon.longitude = int(global_position[1] * (10 **7))
        latlon.latitude = int(global_position[0] * (10 **7))
        latlon.altitude = int(global_position[2])
        self.publisher_latlon.publish(latlon)

    def kf_and_publish_ego_twist(self, rigid_body):
        ego_twist = TwistStamped()
        pos = (rigid_body.pose.position.x, rigid_body.pose.position.y)
        q_x = rigid_body.pose.orientation.x
        q_y = rigid_body.pose.orientation.y
        q_z = rigid_body.pose.orientation.z
        q_w = rigid_body.pose.orientation.w
        siny_cosp = 2 * (q_w * q_z + q_x * q_y)
        cosy_cosp = 1 - 2 * (q_y * q_y + q_z * q_z)
        # this is heading / yaw
        phi = math.atan2(siny_cosp, cosy_cosp)
        self.kf.predict()
        measurement = np.array([pos[0], pos[1], phi])
        self.kf.update(measurement)
        updated_state = self.kf.x

        print(f'updated state: {updated_state}')
        print(f'type: {type(updated_state[0])}')
        ego_twist.header.stamp = self.get_clock().now().to_msg()
        ego_twist.header.frame_id = 'map'
        ego_twist.twist.linear.x = float(updated_state[1])
        ego_twist.twist.linear.y = float(updated_state[4])
        ego_twist.twist.angular.z = float(updated_state[7])
        self.publisher_twist.publish(ego_twist)
        self.kf_to_file()
        
        


    def optitrack_callback(self, rigid_bodies_msg:RigidBodies):
        self.get_logger().info("optitrack data received")
        rigid_body = RigidBody()
        # Iterate through the list of rigid bodies to find the one with the matching vehicle ID.
        for rigid_body_temp in rigid_bodies_msg.rigidbodies:
            if rigid_body_temp.rigid_body_name == self.car_id:
                rigid_body = rigid_body_temp
                break   # Exit the loop once the matching rigid body is found
        self.populate_and_publish_ego_pose(rigid_body)
        self.calc_and_publish_ego_latlon(rigid_body)
        self.kf_and_publish_ego_twist(rigid_body)
        self.compute_gt(rigid_body)
        self.store_ot = rigid_body
        
    
def main(args=None):
    rclpy.init(args=args)

    platoon_ego_localization = Platoon_Ego_Localization()

    rclpy.spin(platoon_ego_localization)
    platoon_ego_localization.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
