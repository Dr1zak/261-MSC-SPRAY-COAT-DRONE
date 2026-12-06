"""ROS action server for the construction marking mission.

The navigation topic is a position setpoint in the Isaac site's ENU frame.
The marking service is simulated; it does not drive physical spray hardware.
"""
import csv
import hashlib
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Float64, String

from construction_autonomy.core import GridPlanner, load_config, load_layout, route, verify
from construction_autonomy.marking import approved_revision, layout_revision, site_estimate
from construction_interfaces.action import ExecuteMission
from construction_interfaces.msg import MissionStatus
from construction_interfaces.srv import ApprovePlan, LoadLayout, ResetMission, TriggerMark
from .reporting import error_metrics, route_distance


class MissionNode(Node):
    def __init__(self):
        super().__init__('construction_mission')
        self.declare_parameter('workspace', str(Path.cwd()))
        self.declare_parameter('scenario', 'construction_site')
        self.declare_parameter('seed', 1)
        self.declare_parameter('cruise_altitude_m', 1.5)
        self.declare_parameter('navigation_tolerance_m', 0.25)
        self.declare_parameter('navigation_timeout_s', 90.0)
        self.declare_parameter('mark_service_timeout_s', 5.0)
        self.declare_parameter('telemetry_path', '')
        self.declare_parameter('start_xy', [-1.0, -1.0])
        self.declare_parameter('evidence_dir', '')
        self.root = Path(self.get_parameter('workspace').value).resolve()
        scenario = self.get_parameter('scenario').value
        self.scenario = scenario
        self.config = load_config(self.root / 'config/scenarios' / f'{scenario}.yaml')
        self.config['seed'] = int(self.get_parameter('seed').value)
        spray_config = yaml.safe_load((self.root/'config/spray_model.yaml').read_text())
        self.nozzle_offset = tuple(float(v) for v in spray_config['nozzle_offset_m'])
        self.planner = GridPlanner(self.config['bounds'], self.config.get('obstacles', []),
                                   self.config['robot_radius'], self.config['clearance'],
                                   self.config['grid_resolution'])
        self.home = tuple(float(v) for v in self.config['home'])
        start_xy = tuple(self.get_parameter('start_xy').value)
        self.start_xy = self.home if start_xy == (-1.0,-1.0) else start_xy
        if not self.planner.free(self.start_xy):
            raise ValueError('start position outside free site space')
        evidence_dir = self.get_parameter('evidence_dir').value
        self.evidence_dir = Path(evidence_dir) if evidence_dir else None
        self.layout_revision = ''
        self.approval = None
        self.points = []
        self.layout_path = ''
        self.active = False
        self.latest_odom = None
        self.odom_received_at = 0.0
        self.odom_stamp_s = 0.0
        self.landed = False
        self.battery_low = False
        self.battery_soc = None
        self.actual_distance_m = None
        self.lock = threading.RLock()
        group = ReentrantCallbackGroup()
        self.goal_pub = self.create_publisher(PoseStamped, '/construction/nav_goal', 10)
        layout_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.layout_pub = self.create_publisher(String, '/construction/layout_path', layout_qos)
        self.status_pub = self.create_publisher(MissionStatus, '/construction/mission_status', 10)
        self.create_subscription(Odometry, '/construction/localized_odom', self.on_odom,
                                 qos_profile_sensor_data, callback_group=group)
        self.create_subscription(Bool, '/construction/landed', self.on_landed,
                                 10, callback_group=group)
        self.create_subscription(BatteryState, '/construction/battery', self.on_battery,
                                 10, callback_group=group)
        self.create_subscription(Float64, '/construction/actual_distance_m', self.on_distance,
                                 10, callback_group=group)
        self.mark_client = self.create_client(TriggerMark, '/construction/trigger_mark',
                                              callback_group=group)
        self.create_service(LoadLayout, '/construction/load_layout', self.on_load,
                            callback_group=group)
        self.create_service(ApprovePlan, '/construction/approve_plan', self.on_approve,
                            callback_group=group)
        self.create_service(ResetMission, '/construction/reset_mission', self.on_reset,
                            callback_group=group)
        self.action = ActionServer(self, ExecuteMission, '/construction/execute_mission',
                                   execute_callback=self.execute, goal_callback=self.accept_goal,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=group)
        default_layout = self.root / self.config['layout']
        self._load(default_layout)
        self.get_logger().info(f'Mission ready: {len(self.points)} points from {self.layout_path}')

    def _load(self, path):
        path = Path(path)
        if not path.is_absolute():
            path = self.root / path
        points, rejected = load_layout(path, self.config['bounds'])
        if rejected or not points:
            raise ValueError(f'layout rejected: {len(rejected)} invalid rows, {len(points)} valid rows')
        with self.lock:
            self.points = points
            self.layout_revision = layout_revision(points)
            self.approval = None
            self.layout_path = str(path.resolve())
            self.layout_pub.publish(String(data=self.layout_path))
        return len(points)

    def on_load(self, request, response):
        with self.lock:
            if self.active:
                response.diagnostic = 'mission active'
                return response
            try:
                response.accepted = self._load(request.path)
                response.layout_revision = self.layout_revision
                response.valid = True
                response.diagnostic = 'loaded'
            except (OSError, ValueError) as exc:
                response.rejected = 1
                response.diagnostic = str(exc)
        return response

    def on_approve(self, request, response):
        with self.lock:
            if self.active or not self.points or request.layout_revision != self.layout_revision:
                response.reason = 'mission active or layout revision is not current'
            elif request.route_method not in ('original', 'nearest', '2opt'):
                response.reason = 'invalid route method'
            else:
                revision = approved_revision(self.layout_revision, request.route_method)
                self.approval = (revision, request.route_method)
                response.approved = True
                response.plan_revision = revision
                self.evidence('plan_approved', run_id=request.mission_id, layout_revision=self.layout_revision,
                              plan_revision=revision, route_method=request.route_method,
                              layout_path=self.layout_path, frame='site',
                              targets={p.point_id:[p.x,p.y,p.z] for p in self.points})
        return response

    def evidence(self, event, **fields):
        if self.evidence_dir:
            with (self.evidence_dir/'mission_events.jsonl').open('a') as stream:
                stream.write(json.dumps({'event':event, 'time_s':self.sim_now(), **fields})+'\n')

    def on_reset(self, _request, response):
        with self.lock:
            if self.active:
                response.reason = 'mission active; cancel it first'
            else:
                self.points = []
                self.layout_revision = ''
                self.approval = None
                self.layout_path = ''
                self.layout_pub.publish(String(data=''))
                response.cleared = True
                response.reason = 'layout and simulated marks cleared'
        return response

    def on_odom(self, msg):
        with self.lock:
            self.latest_odom = msg if site_estimate(msg) is not None else None
            self.odom_received_at = time.monotonic()
            self.odom_stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9

    def sim_now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_landed(self, msg):
        with self.lock:
            self.landed = bool(msg.data)

    def on_battery(self, msg):
        with self.lock:
            self.battery_soc = float(msg.percentage)
            self.battery_low = self.battery_soc <= 0.2

    def on_distance(self, msg):
        with self.lock:
            self.actual_distance_m = float(msg.data)

    def mark_xy(self, point):
        # The nozzle points down at neutral yaw; place its nominal outlet over
        # the ground target. The deposit model applies actual attitude/velocity.
        return (point.x-self.nozzle_offset[0], point.y-self.nozzle_offset[1])

    def accept_goal(self, request):
        with self.lock:
            if (self.active or not self.points or not request.mission_id or
                    self.approval != (request.plan_revision, request.route_method)):
                return GoalResponse.REJECT
            self.active = True
        return GoalResponse.ACCEPT

    def publish_status(self, mission_id, state, point, total, completed, failed, blocked):
        msg = MissionStatus()
        msg.mission_id = mission_id
        msg.plan_revision = self.approval[0]
        msg.layout_revision = self.layout_revision
        msg.state = state
        msg.current_target = point
        msg.total = total
        msg.completed = completed
        msg.failed = failed
        msg.blocked = blocked
        msg.remaining = max(0, total-completed-failed-blocked)
        msg.progress = (completed+failed+blocked)/total if total else 1.0
        self.status_pub.publish(msg)

    def command(self, xyz):
        msg = PoseStamped()
        msg.header.frame_id = 'site'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, xyz)
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)

    def arrive(self, xyz, goal_handle, allow_low_battery=False, honor_cancel=True,
               timeout_s=None, settle_s=0.5, horizontal_tolerance=None, decision=None):
        start = self.sim_now()
        deadline = start + float(timeout_s if timeout_s is not None else
                                 self.config.get('navigation_timeout_s',
                                 self.get_parameter('navigation_timeout_s').value))
        tolerance = float(self.get_parameter('navigation_tolerance_m').value)
        settled_since = None
        last_command = -math.inf
        last_sim = start
        clock_wait_wall = time.monotonic()
        progressed_wall = clock_wait_wall
        while rclpy.ok():
            if honor_cancel and goal_handle.is_cancel_requested:
                return False, 'canceled'
            with self.lock:
                if self.battery_low and not allow_low_battery:
                    return False, 'battery reserve reached'
            now = self.sim_now()
            if now < last_sim-1e-6:
                return False, 'simulation clock moved backward'
            if now > last_sim+1e-6:
                progressed_wall = time.monotonic()
            elif now > 0 and time.monotonic()-progressed_wall > 10:
                return False, 'simulation clock stalled'
            if now <= 0 and time.monotonic()-clock_wait_wall > 30:
                return False, 'simulation clock unavailable'
            if now >= deadline:
                break
            last_sim = now
            if now-last_command >= 1.0:
                self.command(xyz)
                last_command = now
            with self.lock:
                odom, stamp = self.latest_odom, self.odom_stamp_s
            if odom is not None and 0 <= now-stamp < 1.0:
                p = odom.pose.pose.position
                v = odom.twist.twist.linear
                horizontal = math.dist((p.x,p.y), xyz[:2])
                distance = math.dist((p.x, p.y, p.z), xyz)
                speed = math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)
                position_ok = (distance < tolerance if horizontal_tolerance is None else
                               horizontal <= horizontal_tolerance and abs(p.z-xyz[2]) <= tolerance)
                if position_ok and speed < 0.25:
                    if settled_since is None:
                        settled_since = now
                    if now-settled_since >= settle_s:
                        if decision is not None:
                            decision.update(time_s=now, estimated_position_m=[p.x,p.y,p.z],
                                            waypoint_m=list(xyz), error_m=horizontal,
                                            tolerance_m=horizontal_tolerance, frame='site')
                        return True, 'arrived'
                else:
                    settled_since = None
            else:
                settled_since = None
            time.sleep(0.05)
        return False, 'navigation timeout or stale odometry'

    def mark(self, mission_id, point, attempt, goal_handle):
        if not self.mark_client.wait_for_service(timeout_sec=2.0):
            return False, None, 'mark service unavailable', {}
        request = TriggerMark.Request()
        request.mission_id = mission_id
        request.plan_revision = self.approval[0]
        request.point_id = point.point_id
        request.attempt_id = f'{mission_id}:{point.point_id}:{attempt}'
        request.mark_type = point.mark_type
        future = self.mark_client.call_async(request)
        deadline = self.sim_now() + float(self.get_parameter('mark_service_timeout_s').value)
        wall_deadline = time.monotonic() + 10.0
        while (not future.done() and self.sim_now() < deadline and
               time.monotonic() < wall_deadline and rclpy.ok()):
            if goal_handle.is_cancel_requested:
                return False, None, 'canceled', {}
            time.sleep(0.05)
        if not future.done():
            return False, None, 'mark service timeout', {}
        try:
            result = future.result().result
        except Exception as exc:
            return False, None, f'mark service error: {exc}', {}
        outcome = {'ack': True, 'deposited': result.success,
                   'actual': [result.actual_position.x, result.actual_position.y,
                              result.actual_position.z]}
        ok, error, reason = verify(point, outcome, self.config['mark_tolerance'])
        details = {'volume_ml': result.deposited_volume_ml,
                   'footprint_radius_m': result.footprint_radius_m,
                   'fall_time_s': result.fall_time_s,
                   'actual_position_m': outcome['actual'] if result.success else None,
                   'actuated': result.success,
                   'authorization': json.loads(result.authorization_json or '{}'),
                   'authorization_time_s': result.authorization_time_s or None,
                   'paint_command_time_s': result.command_time_s or None,
                   'deposition_time_s': result.deposition_time_s or None,
                   'actual_frame': result.frame_id or None}
        # Placement is scored for evidence only. A confirmed actuation is
        # never retried based on the observed location of its paint.
        if result.success:
            return ok, error, reason, details
        return False, error, result.reason or reason, details

    def land(self, goal_handle, honor_cancel=True):
        deadline = self.sim_now() + 30.0
        last_command = -math.inf
        last_sim = self.sim_now()
        progressed_wall = time.monotonic()
        while self.sim_now() < deadline and rclpy.ok():
            if honor_cancel and goal_handle.is_cancel_requested:
                return False, 'canceled'
            now = self.sim_now()
            if now > last_sim+1e-6:
                progressed_wall = time.monotonic()
            elif time.monotonic()-progressed_wall > 10:
                return False, 'simulation clock stalled'
            last_sim = now
            if now-last_command >= 1.0:
                self.command((self.home[0], self.home[1], 0.34))
                last_command = now
            with self.lock:
                landed, stamp = self.landed, self.odom_stamp_s
            if landed and 0 <= now-stamp < 1.0:
                return True, 'landed'
            time.sleep(0.05)
        return False, 'landing timeout'

    def execute(self, goal_handle):
        start = self.sim_now()
        request = goal_handle.request
        mission_id = request.mission_id or f'mission-{int(start)}'
        with self.lock:
            points = list(self.points)
        result = ExecuteMission.Result()
        records = []
        blocked = []
        completed = failed = 0
        returned_home = False
        landed = False
        terminal = 'complete'
        try:
            with self.lock:
                self.landed = False
                self.actual_distance_m = None
            self.evidence('mission_started', run_id=mission_id, plan_revision=request.plan_revision,
                          planned_start_xy_m=list(self.start_xy))
            blocked = [p for p in points if self.planner.path(self.start_xy, self.mark_xy(p)) is None]
            blocked_ids = {p.point_id for p in blocked}
            ordered = route([p for p in points if p.point_id not in blocked_ids],
                            self.start_xy, self.planner, request.route_method)
            planned_route_m = route_distance(ordered, self.start_xy, self.planner,
                                             self.mark_xy)
            current = self.start_xy
            cruise = float(self.get_parameter('cruise_altitude_m').value)
            total = len(points)
            for point in ordered:
                point_start_s = self.sim_now()
                if goal_handle.is_cancel_requested:
                    terminal = 'canceled'
                    break
                with self.lock:
                    if self.battery_low:
                        terminal = 'battery reserve reached'
                        break
                self.publish_status(mission_id, 'navigating', point.point_id,
                                    total, completed, failed, len(blocked))
                body_xy = self.mark_xy(point)
                path = self.planner.path(current, body_xy)
                arrived = True
                reason = 'arrived'
                for xy in path[1:-1]:
                    arrived, reason = self.arrive((xy[0], xy[1], cruise), goal_handle)
                    if not arrived:
                        break
                arrival = {}
                if arrived:
                    arrived, reason = self.arrive(
                        (*body_xy, cruise), goal_handle, horizontal_tolerance=.75, decision=arrival)
                arrival_time_s = arrival.get('time_s')
                self.evidence('flight_arrival', run_id=mission_id, plan_revision=request.plan_revision,
                              point_id=point.point_id, passed=arrived, reason=reason, **arrival)
                if arrived:
                    self.publish_status(mission_id, 'stabilizing', point.point_id,
                                        total, completed, failed, len(blocked))
                    arrived, reason = self.arrive(
                        (body_xy[0], body_xy[1], cruise), goal_handle,
                        timeout_s=max(20.0, float(self.config['stabilization_s'])+15.0),
                        settle_s=float(self.config['stabilization_s']),
                        horizontal_tolerance=float(self.config['mark_tolerance']))
                if reason == 'canceled':
                    terminal = 'canceled'
                    with self.lock:
                        if self.latest_odom:
                            p = self.latest_odom.pose.pose.position
                            current = (p.x, p.y)
                    break
                attempts = []
                ok = False
                if arrived:
                    for attempt in range(1, int(self.config['max_retries'])+2):
                        self.publish_status(mission_id, 'marking', point.point_id,
                                            total, completed, failed, len(blocked))
                        ok, error, reason, details = self.mark(mission_id, point, attempt, goal_handle)
                        if reason == 'canceled':
                            terminal = 'canceled'
                            break
                        attempts.append({'attempt': attempt,
                                         'attempt_id': f'{mission_id}:{point.point_id}:{attempt}',
                                         'sim_time_s': self.sim_now(), 'success': ok,
                                         'error_m': error, 'reason': reason, **details})
                        if ok or details.get('actuated') or goal_handle.is_cancel_requested:
                            break
                if terminal == 'canceled':
                    break
                records.append({'point_id': point.point_id,
                                'target_m': [point.x, point.y, point.z],
                                'status': 'completed' if ok else 'failed',
                                'reason': reason, 'started_at_s': point_start_s,
                                'arrival_time_s': arrival_time_s,
                                'flight_arrival': arrival or None,
                                'finished_at_s': self.sim_now(), 'attempts': attempts})
                completed += int(ok)
                failed += int(not ok)
                feedback = ExecuteMission.Feedback()
                feedback.state = 'marking' if ok else 'failed'
                feedback.current_point = point.point_id
                feedback.completed = completed
                feedback.remaining = max(0, total-completed-failed-len(blocked))
                feedback.progress = (completed+failed+len(blocked))/total
                goal_handle.publish_feedback(feedback)
                current = body_xy if arrived else current
                if not arrived:
                    terminal = reason
                    with self.lock:
                        if self.latest_odom and 0 <= self.sim_now()-self.odom_stamp_s < 1.0:
                            p = self.latest_odom.pose.pose.position
                            current = (p.x, p.y)
                    break
            self.publish_status(mission_id, 'returning', '', total, completed, failed, len(blocked))
            home_path = self.planner.path(current, self.home)
            if home_path:
                for xy in home_path[1:] or [self.home]:
                    returned_home, reason = self.arrive((xy[0], xy[1], 0.8),
                                                        goal_handle, allow_low_battery=True,
                                                        honor_cancel=False, timeout_s=45.0)
                    if not returned_home:
                        terminal = (f'return home: {reason}' if terminal == 'complete' else
                                    f'{terminal}; return home: {reason}')
                        break
            else:
                terminal = 'return path blocked'
            if returned_home:
                self.publish_status(mission_id, 'landing', '', total, completed, failed,
                                    len(blocked))
                landed, reason = self.land(goal_handle, honor_cancel=False)
                if not landed:
                    terminal = reason
            if terminal == 'complete' and (failed or blocked):
                terminal = 'partial_failure'
            if terminal == 'complete' and not returned_home:
                terminal = 'return home failed'
            visited = {record['point_id'] for record in records}
            records.extend({'point_id': point.point_id,
                            'target_m': [point.x, point.y, point.z],
                            'status': 'blocked' if point.point_id in blocked_ids else 'unattempted',
                            'reason': ('inside inflated obstacle or unreachable' if
                                       point.point_id in blocked_ids else terminal),
                            'started_at_s': None, 'finished_at_s': None, 'attempts': []}
                           for point in points if point.point_id not in visited)
            self.publish_status(mission_id, terminal, '', total, completed, failed, len(blocked))
            if terminal == 'canceled' or goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif terminal == 'complete':
                goal_handle.succeed()
            else:
                goal_handle.abort()
            report_dir = self.root / 'reports' / 'ros_missions'
            report_dir.mkdir(parents=True, exist_ok=True)
            stem = ''.join(c if c.isalnum() or c in '-_' else '_' for c in mission_id)
            report = report_dir / f'{stem}_{time.time_ns()}.json'
            csv_path = report.with_suffix('.csv')
            configuration = {'scenario': self.config,
                             'flight': yaml.safe_load((self.root/'config/x650_flight.yaml').read_text()),
                             'spray': yaml.safe_load((self.root/'config/spray_model.yaml').read_text()),
                             'battery': yaml.safe_load((self.root/'config/x650_battery_model.yaml').read_text())}
            config_hash = hashlib.sha256(json.dumps(configuration,sort_keys=True).encode()).hexdigest()
            asset_manifest = self.root/'assets/generated/x650_asset_manifest.json'
            asset = json.loads(asset_manifest.read_text()) if asset_manifest.exists() else {}
            verified = error_metrics(records)
            payload = {'mission_id': mission_id, 'scenario': self.scenario,
                       'plan_revision': request.plan_revision,
                       'layout_revision': self.layout_revision,
                       'backend': 'isaac_physics', 'seed': self.config['seed'],
                       'route_method': request.route_method,
                       'configuration': configuration,
                       'configuration_sha256': config_hash,
                       'asset_sha256': {'urdf': hashlib.sha256(
                           (self.root/'x650_mount/urdf/x650_sprayer.urdf').read_bytes()).hexdigest(),
                           'frame_mesh': asset.get('frame_mesh_sha256')},
                       'software': {'python': sys.version.split()[0],
                                    'ros_distro': os.environ.get('ROS_DISTRO'),
                                    'isaac_sim': asset.get('version')},
                       'simulation_start_s': start, 'simulation_end_s': self.sim_now(),
                       'telemetry_csv': self.get_parameter('telemetry_path').value,
                       'planned_route_m': planned_route_m,
                       'actual_traveled_m': self.actual_distance_m,
                       'metrics': verified,
                       'success_rate_denominator': 'valid unblocked targets',
                       'success_rate': (completed/len(ordered) if ordered else None),
                       'terminal_reason': terminal,
                       'completed': completed, 'failed': failed,
                       'blocked': [p.point_id for p in blocked], 'records': records,
                       'returned_home': returned_home, 'landed': landed,
                       'duration_s': self.sim_now()-start,
                       'battery_soc_final': self.battery_soc}
            report.write_text(json.dumps(payload, indent=2)+'\n')
            with csv_path.open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=['point_id','status','reason','attempts',
                                                            'last_error_m','started_at_s','finished_at_s'])
                writer.writeheader()
                for row in records:
                    errors = [attempt['error_m'] for attempt in row['attempts']
                              if attempt['error_m'] is not None]
                    writer.writerow({'point_id':row['point_id'], 'status':row['status'],
                                     'reason':row['reason'], 'attempts':len(row['attempts']),
                                     'last_error_m':errors[-1] if errors else '',
                                     'started_at_s':row['started_at_s'],
                                     'finished_at_s':row['finished_at_s']})
            result.success = terminal == 'complete'
            result.terminal_reason = terminal
            result.completed = completed
            result.failed = failed
            result.blocked = len(blocked)
            result.simulation_duration_s = payload['duration_s']
            result.json_report_path = str(report)
            result.csv_report_path = str(csv_path)
            result.returned_home = returned_home
            result.landed = landed
            return result
        finally:
            with self.lock:
                self.active = False


def main():
    rclpy.init()
    node = MissionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
