"""RViz markers for the simulation site, route, aircraft, marks, and status."""
import csv
import hashlib
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray

from construction_autonomy.core import GridPlanner, load_layout, route
from construction_interfaces.msg import MarkResult, MissionStatus
from std_msgs.msg import String


def point(x, y, z=0.0):
    value = Point()
    value.x, value.y, value.z = float(x), float(y), float(z)
    return value


class SimVisualizer(Node):
    def __init__(self):
        super().__init__('construction_visualizer')
        self.declare_parameter('workspace', str(Path.cwd()))
        self.declare_parameter('scenario', 'construction_site')
        self.declare_parameter('route_method', '2opt')
        root = Path(self.get_parameter('workspace').value).resolve()
        self.config = yaml.safe_load((root/'config/scenarios'/
                                     f'{self.get_parameter("scenario").value}.yaml').read_text())
        self.planner = GridPlanner(self.config['bounds'], self.config.get('obstacles', []),
                                   self.config['robot_radius'], self.config['clearance'],
                                   self.config['grid_resolution'])
        self.root = root
        self.route_method = self.get_parameter('route_method').value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.site_pub = self.create_publisher(MarkerArray, '/construction/visualization/site', qos)
        self.dynamic_pub = self.create_publisher(MarkerArray,
                                                 '/construction/visualization/dynamic', qos)
        self.path_pub = self.create_publisher(NavPath, '/construction/trajectory', qos)
        self.path = NavPath()
        self.path.header.frame_id = 'site'
        self.last_path_time = -1.0
        self.mark_ids = set()
        self.dynamic_markers = {}
        self.create_subscription(String, '/construction/layout_path', self.on_layout, qos)
        self.create_subscription(Odometry, '/construction/localized_odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(MarkResult, '/construction/mark_result', self.on_mark, 10)
        self.create_subscription(MissionStatus, '/construction/mission_status', self.on_status, 10)
        self.render_layout(root/self.config['layout'])

    def marker(self, namespace, marker_id, kind, xyz=(0,0,0), scale=(1,1,1),
               color=(1,1,1,1)):
        msg = Marker()
        msg.header.frame_id = 'site'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.ns, msg.id, msg.type, msg.action = namespace, marker_id, kind, Marker.ADD
        msg.pose.position = point(*xyz)
        msg.pose.orientation.w = 1.0
        msg.scale.x, msg.scale.y, msg.scale.z = map(float, scale)
        msg.color.r, msg.color.g, msg.color.b, msg.color.a = map(float, color)
        return msg

    def clear(self):
        wipe = Marker()
        wipe.action = Marker.DELETEALL
        self.site_pub.publish(MarkerArray(markers=[wipe]))
        self.dynamic_pub.publish(MarkerArray(markers=[wipe]))
        self.path = NavPath()
        self.path.header.frame_id = 'site'
        self.path_pub.publish(self.path)
        self.mark_ids.clear()
        self.dynamic_markers.clear()

    def publish_dynamic(self, marker):
        self.dynamic_markers[(marker.ns, marker.id)] = marker
        self.dynamic_pub.publish(MarkerArray(markers=list(self.dynamic_markers.values())))

    def on_layout(self, msg):
        self.clear()
        if msg.data:
            self.render_layout(Path(msg.data))

    def render_layout(self, layout):
        points, rejected = load_layout(layout, self.config['bounds'])
        if rejected:
            self.get_logger().error(f'RViz layout rejected {len(rejected)} rows')
            return
        home = tuple(map(float, self.config['home']))
        blocked = {p.point_id for p in points if self.planner.path(home, p.xy) is None}
        markers = []
        xmin,xmax,ymin,ymax = self.config['bounds']
        boundary = self.marker('boundary', 0, Marker.LINE_STRIP, scale=(.1,0,0),
                               color=(.2,.5,1,1))
        boundary.points = [point(x,y,.06) for x,y in
                           ((xmin,ymin),(xmax,ymin),(xmax,ymax),(xmin,ymax),(xmin,ymin))]
        markers.append(boundary)
        markers.append(self.marker('home', 0, Marker.CYLINDER, (*home,.03),
                                   (.7,.7,.06), (.1,.5,1,.8)))
        for index,(x,y) in enumerate(((xmin,ymin),(xmin,ymax),(xmax,ymin),(xmax,ymax))):
            markers.append(self.marker('survey_controls', index, Marker.SPHERE,
                                       (x,y,.15), (.3,.3,.3), (.1,.9,.2,1)))
        for index,p in enumerate(points):
            color = (.95,.15,.15,1) if p.point_id in blocked else (1,.65,.05,1)
            markers.append(self.marker('layout_targets', index, Marker.CYLINDER,
                                       (p.x,p.y,.03), (.22,.22,.06), color))
        for index,(a,b,c,d) in enumerate(self.config.get('obstacles', [])):
            markers.append(self.marker('exclusion_zones', index, Marker.CUBE,
                                       ((a+b)/2,(c+d)/2,1.5), (b-a,d-c,3),
                                       (.9,.1,.1,.25)))
        ordered = route([p for p in points if p.point_id not in blocked], home,
                        self.planner, self.route_method)
        line = self.marker('planned_route', 0, Marker.LINE_STRIP,
                           scale=(.09,0,0), color=(.1,.9,1,.85))
        stops = [home]+[p.xy for p in ordered]+[home]
        for start, finish in zip(stops, stops[1:]):
            segment = self.planner.path(start, finish)
            if segment:
                line.points.extend(point(x,y,1.5) for x,y in segment)
        markers.append(line)
        self.site_pub.publish(MarkerArray(markers=markers))
        self.get_logger().info(f'RViz site: {len(points)} targets, {len(blocked)} blocked')

    def on_odom(self, msg):
        sim_time = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if sim_time-self.last_path_time < .25:
            return
        self.last_path_time = sim_time
        pose = msg.pose.pose
        self.path.header.stamp = msg.header.stamp
        from geometry_msgs.msg import PoseStamped
        stamped = PoseStamped()
        stamped.header = msg.header
        stamped.header.frame_id = 'site'
        stamped.pose = pose
        self.path.poses.append(stamped)
        if len(self.path.poses) > 10000:
            self.path.poses = self.path.poses[-10000:]
        self.path_pub.publish(self.path)
        aircraft = self.marker('aircraft', 0, Marker.CUBE,
                               (pose.position.x,pose.position.y,pose.position.z),
                               (.45,.45,.10), (.08,.17,.22,.9))
        aircraft.pose.orientation = pose.orientation
        self.publish_dynamic(aircraft)

    def on_mark(self, result):
        if result.attempt_id in self.mark_ids:
            return
        self.mark_ids.add(result.attempt_id)
        marker_id = int(hashlib.sha256(result.attempt_id.encode()).hexdigest()[:7],16)
        xy = (result.actual_position.x,result.actual_position.y) if result.success else (
            result.target_position.x,result.target_position.y)
        radius = max(.04, result.footprint_radius_m) if result.success else .12
        marker = self.marker('successful_marks' if result.success else 'failed_marks',
                             marker_id, Marker.CYLINDER, (*xy,.012),
                             (2*radius,2*radius,.025),
                             (.95,.25,.04,.95) if result.success else (.95,.05,.05,.85))
        self.publish_dynamic(marker)

    def on_status(self, status):
        marker = self.marker('mission_status', 0, Marker.TEXT_VIEW_FACING,
                             (self.config['home'][0],self.config['home'][1],2.0),
                             (0,0,.4), (1,1,1,1))
        marker.text = (f'{status.state}: {status.completed}/{status.total} complete, '
                       f'{status.failed} failed, {status.blocked} blocked')
        self.publish_dynamic(marker)


def main():
    rclpy.init()
    node = SimVisualizer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
