"""Seeded localization proxy and sole TF publisher for the simulated aircraft.

Consumes Isaac truth odometry and emits a bounded noisy estimate. This is not
a GNSS, visual, or inertial state estimator for hardware flight.
"""
import copy
import math
import random
from collections import deque
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def yaw_perturbed(q, delta):
    half = delta/2
    c, s = math.cos(half), math.sin(half)
    return (c*q.w-s*q.z, c*q.x-s*q.y, c*q.y+s*q.x, c*q.z+s*q.w)


class Localizer(Node):
    def __init__(self):
        super().__init__('construction_localizer')
        self.declare_parameter('workspace', str(Path.cwd()))
        self.declare_parameter('scenario', 'construction_site')
        self.declare_parameter('seed', 17)
        self.declare_parameter('position_sigma_m', 0.015)
        self.declare_parameter('velocity_sigma_m_s', 0.02)
        self.declare_parameter('yaw_sigma_rad', 0.005)
        self.declare_parameter('dropout_probability', 0.0)
        self.declare_parameter('position_bias_m', [0.0, 0.0, 0.0])
        self.rng = random.Random(int(self.get_parameter('seed').value))
        root = Path(self.get_parameter('workspace').value).resolve()
        scenario = self.get_parameter('scenario').value
        config = yaml.safe_load((root/'config/scenarios'/f'{scenario}.yaml').read_text())
        localization = config.get('localization', {})
        default_sigma = 0.0 if scenario == 'baseline' else self.get_parameter('position_sigma_m').value
        default_velocity_sigma = 0.0 if scenario == 'baseline' else self.get_parameter('velocity_sigma_m_s').value
        default_yaw_sigma = 0.0 if scenario == 'baseline' else self.get_parameter('yaw_sigma_rad').value
        self.pos_sigma = float(localization.get('sigma', default_sigma))
        self.vel_sigma = float(localization.get('velocity_sigma_m_s',
                               default_velocity_sigma))
        self.yaw_sigma = float(localization.get('yaw_sigma_rad',
                               default_yaw_sigma))
        self.dropout = float(self.get_parameter('dropout_probability').value)
        raw_bias = localization.get('bias', self.get_parameter('position_bias_m').value)
        self.bias = tuple(float(v) for v in raw_bias)
        if len(self.bias) == 2:
            self.bias += (0.0,)
        self.drift = float(localization.get('drift_m_per_s', 0.0))
        self.latency = float(localization.get('latency_s', 0.0))
        self.intervals = [tuple(map(float, interval)) for interval in
                          localization.get('dropout_intervals_s', [])]
        self.buffer = deque()
        if (min(self.pos_sigma, self.vel_sigma, self.yaw_sigma) < 0 or
                not 0 <= self.dropout < 1 or len(self.bias) != 3 or
                self.latency < 0 or any(a < 0 or b <= a for a,b in self.intervals)):
            raise ValueError('invalid localization proxy parameters')
        self.odom_pub = self.create_publisher(Odometry, '/construction/localized_odom',
                                              qos_profile_sensor_data)
        self.dynamic_tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        spray = yaml.safe_load((root/'config/spray_model.yaml').read_text())
        offset = spray['nozzle_offset_m']
        registration = config.get('map_to_site', [0.0, 0.0, 0.0, 0.0])
        if len(registration) != 4:
            raise ValueError('map_to_site must be [x,y,z,yaw]')
        map_tf = TransformStamped()
        map_tf.header.stamp = self.get_clock().now().to_msg()
        map_tf.header.frame_id = 'map'
        map_tf.child_frame_id = 'site'
        map_tf.transform.translation.x, map_tf.transform.translation.y, \
            map_tf.transform.translation.z = [float(v) for v in registration[:3]]
        map_tf.transform.rotation.z = math.sin(float(registration[3])/2)
        map_tf.transform.rotation.w = math.cos(float(registration[3])/2)
        identity = TransformStamped()
        identity.header.stamp = self.get_clock().now().to_msg()
        identity.header.frame_id = 'site'
        identity.child_frame_id = 'odom'
        identity.transform.rotation.w = 1.0
        tip = TransformStamped()
        tip.header.stamp = identity.header.stamp
        tip.header.frame_id = 'base_link'
        tip.child_frame_id = 'spray_tip_nominal'
        tip.transform.translation.x, tip.transform.translation.y, \
            tip.transform.translation.z = [float(v) for v in offset]
        tip.transform.rotation.w = 1.0
        self.static_tf.sendTransform([map_tf, identity, tip])
        self.create_subscription(Odometry, '/construction/odom', self.on_truth,
                                 qos_profile_sensor_data)

    def on_truth(self, truth):
        self.buffer.append(copy.deepcopy(truth))
        now = truth.header.stamp.sec + truth.header.stamp.nanosec*1e-9
        while self.buffer:
            oldest = self.buffer[0]
            stamp = oldest.header.stamp.sec + oldest.header.stamp.nanosec*1e-9
            if stamp + self.latency > now:
                break
            self.buffer.popleft()
            if any(a <= stamp < b for a,b in self.intervals) or self.rng.random() < self.dropout:
                continue
            self.publish_estimate(oldest, stamp)

    def publish_estimate(self, truth, stamp):
        msg = copy.deepcopy(truth)
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        for index, attr in enumerate(('x','y','z')):
            p = getattr(msg.pose.pose.position, attr)
            v = getattr(msg.twist.twist.linear, attr)
            setattr(msg.pose.pose.position, attr,
                    p+self.bias[index]+(self.drift*stamp if index == 0 else 0.0)+
                    self.rng.gauss(0,self.pos_sigma))
            setattr(msg.twist.twist.linear, attr,
                    v+self.rng.gauss(0,self.vel_sigma))
        q = msg.pose.pose.orientation
        q.w, q.x, q.y, q.z = yaw_perturbed(q, self.rng.gauss(0,self.yaw_sigma))
        for i in (0,7,14):
            msg.pose.covariance[i] = self.pos_sigma**2
            msg.twist.covariance[i] = self.vel_sigma**2
        msg.pose.covariance[35] = self.yaw_sigma**2
        self.odom_pub.publish(msg)
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.dynamic_tf.sendTransform(transform)


def main():
    rclpy.init()
    node = Localizer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
