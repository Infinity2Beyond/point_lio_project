#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math
import numpy as np
from std_msgs.msg import Bool
import os
from rcl_interfaces.msg import ParameterDescriptor, ParameterType 
from visualization_msgs.msg import Marker
from rclpy import qos
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy, QoSCompatibility
from std_msgs.msg import Header

class Example(Node):
    def __init__(self):
        super().__init__("local_explorer")

        self.gui = os.getenv('GUI')=='true' or os.getenv('GUI')=='True'

        enable_descriptor = ParameterDescriptor(
            name='enable',
            description='Enable or disable the local explorer',
            type=ParameterType.PARAMETER_BOOL
        )
        self.declare_parameter('enable', False, enable_descriptor)

        use_second_scan_descriptor = ParameterDescriptor(
            name='use_second_scan',
            description='Enable or disable the second laser scan',
            type=ParameterType.PARAMETER_BOOL
        )
        self.declare_parameter('use_second_scan', True, use_second_scan_descriptor)

        # Declare parameters
        self.declare_parameter('max_linear_speed', 0.4)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('target_link', 'base_link')

        # Tangential escape parameters
        self.declare_parameter('tangential_escape_kw', 0.5)
        self.declare_parameter('tangential_escape_dobs', 0.5)
        self.declare_parameter('min_rot_angle', 0.3)
        self.declare_parameter('robot_radius', 0.4)
        self.sensor_angle = 80 * np.pi / 180

        # Potential field parameters
        self.declare_parameter('desired_distance', 0.4)
        self.declare_parameter('influence_range', 0.8)
        self.declare_parameter('attractive_gain', 0.4)
        self.declare_parameter('repulsive_gain', 1.0)
        self.declare_parameter('min_distance', 0.3)

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(Marker, '/tangential_escape_marker', 10)
        # try absolute or relative topic name depending on publisher; change to 'scan' if needed
        topic_name = '/scan'   # <-- if no messages, try 'scan'
        self.get_logger().info(f"Subscribing to LaserScan topic: {topic_name} with QoS: reliability={qos_profile.reliability}, history={qos_profile.history}, depth={qos_profile.depth}, durability={qos_profile.durability}")
        self.scan_sub = self.create_subscription(LaserScan, topic_name, self.scan_callback, qos_profile=qos_profile)
        self.scan_sub_2 = self.create_subscription(LaserScan, '/scan_2', self.scan_2_callback, qos_profile=qos_profile)
        self.twist: Twist = Twist()
        self.is_enabled = self.get_parameter('enable').get_parameter_value().bool_value
        self.is_enabled_prev = self.get_parameter('enable').get_parameter_value().bool_value
        self.second_scan_msg = None

        self.get_logger().info("Local explorer started")

    def on_enable(self, msg: Bool):
        """
        Callback to enable or disable the node based on the received message.
        """
        self.is_enabled = msg.data
        if not self.is_enabled:
            self.get_logger().info("Local explorer is disabled")
            self.on_shutdown()
        else:
            self.get_logger().info("Local explorer is enabled")

    def scan_2_callback(self, msg: LaserScan) -> None:
        self.get_logger().debug("Received LaserScan message from scan_2")
        self.second_scan_msg = msg

    def scan_callback(self, msg: LaserScan) -> None:
        self.get_logger().debug("Received LaserScan message")
        self.is_enabled = self.get_parameter('enable').get_parameter_value().bool_value
        self.get_logger().debug(f"Local explorer enabled: {self.is_enabled}")
        if self.is_enabled:
            if self.is_enabled_prev == False:
                self.get_logger().info("Local explorer is enabled")
                self.is_enabled_prev = self.is_enabled
            twist: Twist = self.tangential_escape(msg)
            self.get_logger().debug(f"Linear velocity: {twist.linear.x}, Angular velocity: {twist.angular.z}")
            self.cmd_vel_pub.publish(twist)
        else:
            if self.is_enabled_prev == True:
                self.get_logger().info("Local explorer is disabled")
                self.is_enabled_prev = self.is_enabled
                self.on_shutdown()

    def publish_marker(self, virtual_goal: np.ndarray, msg_header: Header) -> None:
        self.get_logger().debug("Publishing marker")
        marker = Marker()
        marker.header.frame_id = msg_header.frame_id
        marker.header.stamp = msg_header.stamp
        marker.ns = "local_explorer"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = virtual_goal[0]
        marker.pose.position.y = virtual_goal[1]
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.2
        marker.color.a = 1.0
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        self.marker_pub.publish(marker)

    def tangential_escape(self, msg: LaserScan) -> Twist:
        # Control params
        max_linear_vel: float = self.get_parameter('max_linear_speed').get_parameter_value().double_value
        max_angular_vel: float = self.get_parameter('max_angular_speed').get_parameter_value().double_value
        kw: float = self.get_parameter('tangential_escape_kw').get_parameter_value().double_value
        min_rot_angle = self.get_parameter('min_rot_angle').get_parameter_value().double_value
        robot_radius = self.get_parameter('robot_radius').get_parameter_value().double_value

        # Implement tangential escape behavior
        dobs: float = self.get_parameter('tangential_escape_dobs').get_parameter_value().double_value
        real_goal = np.array([1.0, 0.0]) # real goal on base frame


        # LaserScan to numpy
        ranges = np.array(msg.ranges).reshape(-1, 1)
        angle_increment = msg.angle_increment
        angles = np.arange(msg.angle_min, msg.angle_max, angle_increment).reshape(-1, 1)

        # Whether to use the second scan
        if self.get_parameter('use_second_scan').get_parameter_value().bool_value and self.second_scan_msg is not None:
            # self.get_logger().info("Using second scan")
            second_ranges = np.array(self.second_scan_msg.ranges).reshape(-1, 1)
            second_angle_increment = self.second_scan_msg.angle_increment
            second_angles = np.arange(self.second_scan_msg.angle_min, self.second_scan_msg.angle_max, second_angle_increment).reshape(-1, 1)

            ranges = np.vstack([ranges, second_ranges])
            angles = np.vstack([angles, second_angles])

            # print("Ranges shape:", ranges.shape)
            # print("Angles shape:", angles.shape)

        # Invert angles to make it agree with the paper 
        angles = -angles

        points = np.hstack([ranges, angles])

        # Only take points have angle 0 -> 90 and -90 -> 0
        points = points[(-self.sensor_angle <= points[:, 1]) & (points[:, 1] <= self.sensor_angle)]

        # Get points inside influence range
        points = points[(points[:, 0] >= 0) & (points[:, 0] <= dobs)]

        # Get point with minimum distance
        if points.size == 0:
            # print("No obs detected")
            twist = Twist()
            twist.linear.x = max_linear_vel
            self.get_logger().debug(f"No obs detected, moving forward with speed: {max_linear_vel}")
            return twist

        point_min = points[np.argmin(points[:, 0])]

        # print(point_min)

        dmin: float = point_min[0]
        beta: float = point_min[1]
        alpha: float = np.arctan2(real_goal[1], real_goal[0])

        # Calculate the rotation angle
        alpha = np.sign(beta) * np.pi/2 - (beta - alpha)

        # Calculate the virtual goal by rotating the real goal by alpha
        rot_mat = np.array([[np.cos(alpha), -np.sin(alpha)],
                                        [np.sin(alpha),  np.cos(alpha)]])
        virtual_goal = rot_mat @ real_goal

        # Publish the marker for the virtual goal
        self.publish_marker(virtual_goal, msg.header)

        # Calculate distance and angle error
        p: float = np.sqrt(virtual_goal[0]**2 + virtual_goal[1]**2)
        a: float = np.arctan2(virtual_goal[1], virtual_goal[0])
        
        # Calculate the control command
        # u: float = max_linear_vel * np.tanh(p) * np.cos(a) # linear vel
        # w: float = kw*a + max_linear_vel * (np.tanh(p)/p) * np.sin(a) * np.cos(a) # angular vel

        u = max_linear_vel
        w = np.sign(a) * max_angular_vel

        if abs(a) > min_rot_angle:
            u = 0.0
        if dmin <= robot_radius:
            u = 0.0
        range_avr = np.average(points[:, 0])
        if range_avr <= robot_radius:
            u = 0.0

        # Clip range to max 

        twist: Twist = Twist()
        twist.linear.x = u
        twist.angular.z = w

        return twist


    def potential_fields(self, msg: LaserScan) -> Twist:
        """
        The simplest potential fields method.

        - attractive force F_attr = [k_a * v_linear, 0]
        - repulsive force  F_rep,i = k_r * max(d_desired - r_i, 0) * (1 / max(r_i, 0.3)) * [cos(theta_i), sin(theta_i)]
        - total repulsive force F_rep = sum(F_rep, i)
        - total force F_total = F_attr + F_rep
        - velocity commands v_x = clip(F_total_x, -v_linear, v_linear)
                            omega_z = clip(-F_total_y, -omega_max, omega_max)
        """        

        self.linear_speed:float = self.get_parameter('linear_speed').get_parameter_value().double_value
        self.max_angular_speed:float = self.get_parameter('max_angular_speed').get_parameter_value().double_value
        self.desired_distance:float = self.get_parameter('desired_distance').get_parameter_value().double_value
        self.influence_range:float = self.get_parameter('influence_range').get_parameter_value().double_value
        self.attractive_gain:float = self.get_parameter('attractive_gain').get_parameter_value().double_value
        self.repulsive_gain:float = self.get_parameter('repulsive_gain').get_parameter_value().double_value
        self.min_distance:float = self.get_parameter('min_distance').get_parameter_value().double_value

        attractive_force = np.array([self.attractive_gain * self.linear_speed, 0.0])
        repulsive_force = np.array([0.0, 0.0])
        angle_increment = msg.angle_increment
        angles = np.arange(msg.angle_min, msg.angle_max + angle_increment, angle_increment)
        
        for i, (range_val, angle) in enumerate(zip(msg.ranges, angles)):
            if range_val < self.influence_range and range_val > self.min_distance:
                distance_error = max(self.desired_distance - range_val, 0.0)
                force_magnitude = self.repulsive_gain * distance_error / max(range_val, 0.3)
                force_x = force_magnitude * math.cos(angle)
                force_y = force_magnitude * math.sin(angle)
                repulsive_force += np.array([force_x, force_y])
        
        total_force = attractive_force + repulsive_force
        linear_vel = np.clip(total_force[0], -self.linear_speed, self.linear_speed)
        angular_vel = np.clip(-total_force[1], -self.max_angular_speed, self.max_angular_speed)


        self.twist.linear.x = linear_vel
        self.twist.angular.z = np.clip(angular_vel, -self.max_angular_speed, self.max_angular_speed)

        
        min_range = min([r for r in msg.ranges if r > 0], default=float('inf'))
        if min_range < self.min_distance:
            self.twist.linear.x = 0.0
            self.twist.angular.z = self.max_angular_speed

        return self.twist

    def on_shutdown(self):
        self.cmd_vel_pub.publish(Twist())

def main(args=None):
    rclpy.init(args=args)
    node = Example()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.on_shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()