'''
Localisation ROS2 Node

Runs Monte Carlo Localisation on the live SLAM map
'''

import numpy as np
import rclpy
from geometry_msgs.msg import (
    Pose,
    PoseArray,
    PoseWithCovarianceStamped,
    TransformStamped,
)
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from localisation.mcl_core import ParticleFilter
from localisation.measurement_model import MeasurementModel


class Localisation(Node):
    def __init__(self):
        super().__init__('localisation')

        # Particle filter
        self.declare_parameter('init_mode', "uniform")
        self.declare_parameter('min_update_distance', 0.25)
        self.declare_parameter('min_update_heading', 0.314)
        self.declare_parameter('n_particles', 1000)
        self.declare_parameter('seed', 0)
        self.declare_parameter('alphas', [0.05, 0.05, 0.05, 0.05])

        # Initial pose
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_theta', 0.0)
        self.declare_parameter('sigma_xy', 0.05)
        self.declare_parameter('sigma_theta', 0.03)

        # Measurement model
        self.declare_parameter('sigma_hit', 0.15)
        self.declare_parameter('z_hit', 0.9)
        self.declare_parameter('z_rand', 0.1)
        self.declare_parameter('z_max', 8.0)

        # Sensor offset
        self.declare_parameter('x_sens_off', 0.0)
        self.declare_parameter('y_sens_off', 0.0)

        self.odom_latest = None
        self.odom_last_update = None
        self.map_odom_tf = (0.0,0.0,0.0)

        # Read values in
        self.min_upd_d = self.get_parameter('min_update_distance').value
        self.min_upd_h = self.get_parameter('min_update_heading').value
        n_particles = self.get_parameter('n_particles').value
        seed = self.get_parameter('seed').value
        alphas = tuple(self.get_parameter('alphas').value)

        self.measurement_params = (
            self.get_parameter('sigma_hit').value,
            self.get_parameter('z_hit').value,
            self.get_parameter('z_rand').value,
            self.get_parameter('z_max').value,
        )
        self.x_sens_off = self.get_parameter('x_sens_off').value
        self.y_sens_off = self.get_parameter('y_sens_off').value

        self.pf = ParticleFilter(n_particles, seed, alphas)
        if self.get_parameter('init_mode').value == "concentrated":
            self.pf.init_concentrated_particles(
                self.get_parameter('initial_x').value,
                self.get_parameter('initial_y').value,
                self.get_parameter('initial_theta').value,
                self.get_parameter('sigma_xy').value,
                self.get_parameter('sigma_theta').value,
            )

        # How far ahead odom -> transform is stamped, Nav2 lookups fail if too old
        self.declare_parameter('transform_tolerance', 0.2)
        self.transform_tolerance = self.get_parameter('transform_tolerance').value

        # Measurement model
        self.mm = None

        self.get_logger().info(
            f'Particle filter: n_particles={n_particles}, seed={seed}, alphas={alphas}')
        self.get_logger().info(
            '(sigma_hit, z_hit, z_rand, z_max) = '
            f'{self.measurement_params}, transform_tolerance={self.transform_tolerance}')
        self.get_logger().info(
            'Initial pose: ('
            f'{self.get_parameter("initial_x").value}, '
            f'{self.get_parameter("initial_y").value}, '
            f'{self.get_parameter("initial_theta").value}), '
            f'sigma_xy={self.get_parameter("sigma_xy").value}, '
            f'sigma_theta={self.get_parameter("sigma_theta").value}'
        )

        self.create_subscription(OccupancyGrid,
                                 '/map',
                                  self.on_map_msg,
                                  QoSProfile(
                                        depth=1,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                        reliability=ReliabilityPolicy.RELIABLE,
                                    ))

        self.create_subscription(Odometry,
                                 '/odom',
                                 self.on_odom_msg,
                                 10)

        self.create_subscription(LaserScan,
                                 '/scan',
                                 self.on_scan_msg,
                                 QoSProfile(
                                    depth=1,
                                    durability=DurabilityPolicy.VOLATILE,
                                    reliability=ReliabilityPolicy.BEST_EFFORT,
                                ))

        self.particles_pub = self.create_publisher(PoseArray, '/localisation/particles', 10)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/localisation/pose', 10)

        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info('Localisation node started')
        
    def on_map_msg(self, msg):
        '''
        Rebuild the measurement model from a new map published by SLAM Toolbox
        '''
        self.mm = MeasurementModel(
                resolution = msg.info.resolution,
                width = msg.info.width,
                height = msg.info.height,
                origin_pos_x = msg.info.origin.position.x,
                origin_pos_y = msg.info.origin.position.y,
                data = msg.data,
                params = self.measurement_params)

        self.get_logger().info(
            f'Map updated: {msg.info.width} x {msg.info.height} cells, '
            f'resolution {msg.info.resolution} m, '
            f'origin ({msg.info.origin.position.x}, {msg.info.origin.position.y:})'
        )

        if self.pf.particles is None and self.get_parameter('init_mode').value == "uniform":
            self.pf.init_uniform_particles(self.mm)

            # Publish particle cloud
            cloud = PoseArray()
            cloud.header.stamp = msg.header.stamp
            cloud.header.frame_id = 'map'
            for x, y, th in self.pf.particles:
                p = Pose()
                p.position.x = float(x)
                p.position.y = float(y)
                p.orientation.z = float(np.sin(th/2))
                p.orientation.w =  float(np.cos(th/2))
                cloud.poses.append(p)
            self.particles_pub.publish(cloud)

            self.get_logger().info('Particles initialised in unoccupied cells')


    def on_odom_msg(self, msg):
        '''
        Store latest odometry pose as (x, y, theta)
        '''

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        # Compute Yaw from Quaternion
        self.odom_latest = (
            p.x,
            p.y,
            2 * np.arctan2(q.z, q.w)
        )

    def on_scan_msg(self, msg):
        '''
        Run a complete MCL loop per recieved scan
        '''
        if self.mm is None:
            self.get_logger().info("Waiting for '/map'")
            return
        
        if self.odom_latest is None:
            return

        # Grab odometry so predict and transform publish use same pose
        odom_now = self.odom_latest

        # First scan nothing to predict
        if self.odom_last_update is None : 
            self.odom_last_update = odom_now
            return

        olx, oly, olth = self.odom_last_update
        onx, ony, onth = odom_now
        d_trans = np.hypot(onx - olx, ony - oly)
        d_rot = np.abs(np.arctan2(np.sin(onth - olth), np.cos(onth - olth))) 

        if d_trans <  self.min_upd_d and d_rot < self.min_upd_h:
            # Robot rotation and translation below threshold
            self.pub_map_odom(msg, self.map_odom_tf)
            return

        self.pf.predict(odom_prev=self.odom_last_update, odom_now=odom_now)

        self.pf.update_weights(mm = self.mm,
                               angle_min = msg.angle_min, 
                               angle_increment = msg.angle_increment, 
                               range_min = msg.range_min, 
                               range_max = msg.range_max, 
                               ranges = msg.ranges, 
                               x_sens_off = self.x_sens_off, 
                               y_sens_off = self.y_sens_off)

        self.pf.resample()
        # Publish particle cloud
        cloud = PoseArray()
        cloud.header.stamp = msg.header.stamp
        cloud.header.frame_id = 'map'
        for x, y, th in self.pf.particles:
            p = Pose()
            p.position.x = float(x)
            p.position.y = float(y)
            p.orientation.z = float(np.sin(th/2))
            p.orientation.w =  float(np.cos(th/2))
            cloud.poses.append(p)
        self.particles_pub.publish(cloud)

        # Publish estimated pose
        ex, ey, eth = self.pf.estimate_pose()
        est = PoseWithCovarianceStamped()
        est.header.stamp = msg.header.stamp
        est.header.frame_id = 'map'
        ep = est.pose.pose
        ep.position.x = float(ex)
        ep.position.y = float(ey)
        ep.orientation.z = float(np.sin(eth/2))
        ep.orientation.w =  float(np.cos(eth/2))
        self.pose_pub.publish(est)

        self.map_odom_tf = transform_vals(odom_now, ex, ey, eth)
        self.pub_map_odom(msg, self.map_odom_tf)
        self.get_logger().info(f'Estimate ({ex}, {ey}, {eth} rad)')

        # This pose becomes previous for the next scan
        self.odom_last_update = odom_now


    def pub_map_odom(self, msg, tf_vals):
        # Publish map -> odom correction
        # Stamped ahead by transform_tolerance so lookup succeeds
        t = TransformStamped()
        stamp = Time.from_msg(msg.header.stamp) + Duration(seconds=self.transform_tolerance)
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'

        x_m, y_m, th_m = tf_vals
        t.transform.translation.x = float(x_m)
        t.transform.translation.y = float(y_m)
        t.transform.rotation.z = float(np.sin(th_m / 2))
        t.transform.rotation.w = float(np.cos(th_m / 2))
        self.tf_broadcaster.sendTransform(t)
        
def transform_vals(odom_pose, ex,ey,eth):
    '''
    Computes the map > odom transform

    ROS transform chain is map -> odom -> base_link
    Odometry provides odom -> base_link, robots position relative to odometry start
    MCL provides map -> odom, the offset between map and odom frames
    This results in chain provieds robots position in map frame

    This computes the correction for odometry drift.
    '''

    ox,oy,oth = odom_pose

    th_m = np.arctan2(np.sin(eth - oth), np.cos(eth - oth))

    x_m = ex - (ox*np.cos(th_m) - oy*np.sin(th_m))
    y_m = ey - (ox*np.sin(th_m) + oy*np.cos(th_m))

    return x_m, y_m, th_m



def main():
    rclpy.init()
    node = Localisation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()