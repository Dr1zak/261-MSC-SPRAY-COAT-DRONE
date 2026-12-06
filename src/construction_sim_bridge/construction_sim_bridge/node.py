"""ROS 2 adapter for the local Isaac X650 physics process.

Local Unix datagram sockets connect the Isaac Python runtime and this ROS process,
keeping their separate dependency environments isolated.
"""
import json
import math
import socket
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState
from rclpy.node import Node
from rclpy.clock import Clock as RclClock
from rclpy.clock_type import ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Float64, String

from construction_autonomy.core import load_layout
from construction_autonomy.marking import layout_revision, marking_matches, precision_evidence, site_estimate
from construction_interfaces.msg import MarkResult, MissionStatus
from construction_interfaces.srv import TriggerMark


class IsaacAdapter(Node):
    def __init__(self):
        super().__init__('construction_isaac_adapter')
        self.declare_parameter('workspace', str(Path.cwd()))
        self.declare_parameter('scenario', 'construction_site')
        self.declare_parameter('seed', 1)
        self.declare_parameter('command_socket', '/tmp/kfupm_x650_command.sock')
        self.declare_parameter('state_socket', '/tmp/kfupm_x650_state.sock')
        self.declare_parameter('mark_altitude_m', 1.5)
        self.declare_parameter('evidence_dir', '')
        root = Path(self.get_parameter('workspace').value).resolve()
        scenario = self.get_parameter('scenario').value
        import yaml
        config = yaml.safe_load((root/'config/scenarios'/f'{scenario}.yaml').read_text())
        self.bounds = config['bounds']
        self.precision_tolerance = float(config['mark_tolerance'])
        spray = yaml.safe_load((root/'config/spray_model.yaml').read_text())
        self.nozzle_offset = spray['nozzle_offset_m']
        evidence = self.get_parameter('evidence_dir').value
        self.evidence_dir = Path(evidence) if evidence else None
        self.estimated = None
        self.status = None
        self.targets = {}
        self.load_targets(root/config['layout'])
        self.command_address = self.get_parameter('command_socket').value
        self.state_address = self.get_parameter('state_socket').value
        Path(self.state_address).unlink(missing_ok=True)
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.bind(self.state_address)
        self.sock.setblocking(False)
        self.flight_time = None
        self.flight_ready = False
        self.flight_received_at = 0.0
        self.attempts = {}
        self.odom_pub = self.create_publisher(Odometry, '/construction/odom', qos_profile_sensor_data)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.landed_pub = self.create_publisher(Bool, '/construction/landed', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/construction/battery', 10)
        self.distance_pub = self.create_publisher(Float64, '/construction/actual_distance_m', 10)
        self.mark_pub = self.create_publisher(MarkResult, '/construction/mark_result', 10)
        self.create_subscription(PoseStamped, '/construction/nav_goal', self.on_goal, 10)
        layout_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/construction/layout_path', self.on_layout, layout_qos)
        self.create_subscription(MissionStatus, '/construction/mission_status', self.on_status, 10)
        self.create_subscription(Odometry, '/construction/localized_odom', self.on_estimate,
                                 qos_profile_sensor_data)
        self.create_service(TriggerMark, '/construction/trigger_mark', self.on_mark)
        # This timer must run before /clock exists so it can receive Isaac's
        # first state packet and publish the initial simulation timestamp.
        self.create_timer(0.02, self.poll,
                          clock=RclClock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Isaac adapter: command {self.command_address}, '
                               f'state {self.state_address}')

    def load_targets(self, path):
        points, rejected = load_layout(path, self.bounds)
        if rejected or not points:
            raise ValueError('invalid marking layout')
        self.targets = {point.point_id: point.xy for point in points}
        self.layout_revision = layout_revision(points)
        self.attempts = {}

    def on_estimate(self, msg):
        estimate = site_estimate(msg)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        self.estimated = (estimate, stamp) if estimate is not None else None

    def on_status(self, msg):
        self.status = msg

    def on_layout(self, msg):
        self.status = None
        if not msg.data:
            self.targets = {}
            self.layout_revision = ''
            self.attempts = {}
            self.clear_scene_deposits()
            return
        try:
            self.load_targets(msg.data)
            self.clear_scene_deposits()
        except (OSError, ValueError, KeyError) as exc:
            self.get_logger().error(f'Could not load mission targets: {exc}')

    def clear_scene_deposits(self):
        try:
            self.sock.sendto(b'{"type":"clear_deposits"}', self.command_address)
        except (FileNotFoundError, ConnectionRefusedError):
            pass

    def on_goal(self, msg):
        p = msg.pose.position
        if msg.header.frame_id != 'site' or not all(math.isfinite(v) for v in (p.x,p.y,p.z)):
            self.get_logger().error('Rejected navigation goal: expected finite site-frame position')
            return
        packet = {'type': 'target', 'xyz': [p.x,p.y,p.z]}
        try:
            self.sock.sendto(json.dumps(packet).encode(), self.command_address)
        except (FileNotFoundError, ConnectionRefusedError):
            self.get_logger().error('Isaac command socket unavailable')

    def poll(self):
        for _ in range(30):
            try:
                data, address = self.sock.recvfrom(4096)
            except BlockingIOError:
                break
            try:
                state = json.loads(data)
                xyz, velocity, quat = state['xyz'], state['velocity'], state['quaternion_wxyz']
                if (state.get('type') != 'state' or len(xyz) != 3 or len(velocity) != 3
                        or len(quat) != 4 or not all(math.isfinite(float(v)) for v in xyz+velocity+quat)):
                    continue
            except (KeyError, ValueError, TypeError, json.JSONDecodeError):
                continue
            sim_time = float(state['simulation_time_s'])
            self.flight_time = sim_time
            self.flight_received_at = time.monotonic()
            self.flight_ready = (not state.get('landed', False) and
                                 state.get('battery_soc', 0) > .2)
            clock = Clock()
            clock.clock.sec = int(sim_time)
            clock.clock.nanosec = int(round((sim_time-int(sim_time))*1e9))
            if clock.clock.nanosec >= 1_000_000_000:
                clock.clock.sec += 1
                clock.clock.nanosec -= 1_000_000_000
            self.clock_pub.publish(clock)
            msg = Odometry()
            msg.header.frame_id = 'site'
            msg.header.stamp = clock.clock
            msg.child_frame_id = 'base_link'
            msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = xyz
            msg.pose.pose.orientation.w, msg.pose.pose.orientation.x, \
                msg.pose.pose.orientation.y, msg.pose.pose.orientation.z = quat
            msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = velocity
            self.odom_pub.publish(msg)
            self.landed_pub.publish(Bool(data=bool(state.get('landed', False))))
            battery = BatteryState()
            battery.header.stamp = msg.header.stamp
            battery.voltage = float(state.get('battery_voltage_v', float('nan')))
            battery.current = -float(state.get('battery_current_a', float('nan')))
            battery.percentage = float(state.get('battery_soc', float('nan')))
            battery.capacity = float(state.get('battery_capacity_ah', float('nan')))
            battery.design_capacity = battery.capacity
            battery.charge = battery.capacity*battery.percentage
            battery.present = True
            battery.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING
                                           if state.get('landed') else
                                           BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
            self.battery_pub.publish(battery)
            self.distance_pub.publish(Float64(data=float(state.get('actual_distance_m', 0.0))))

    def evidence(self, event, request, **fields):
        if self.evidence_dir:
            with (self.evidence_dir/'paint_events.jsonl').open('a') as stream:
                stream.write(json.dumps({
                    'event':event, 'run_id':request.mission_id, 'point_id':request.point_id,
                    'plan_revision':request.plan_revision, 'attempt_id':request.attempt_id,
                    **fields,
                })+'\n')

    def on_mark(self, request, response):
        key = (request.mission_id, request.plan_revision, request.point_id, request.attempt_id)
        result = MarkResult(mission_id=request.mission_id, plan_revision=request.plan_revision,
                            point_id=request.point_id, attempt_id=request.attempt_id, frame_id='site')
        result.stamp = self.get_clock().now().to_msg()
        target = self.targets.get(request.point_id)
        if target is not None:
            result.target_position.x, result.target_position.y = target
        if (not marking_matches(self.status, request) or
                self.status.layout_revision != self.layout_revision):
            result.reason = 'no matching active approved marking target'
        elif target is None or request.mark_type != 'dot':
            result.reason = 'unknown target or unsupported mark type'
        elif key in self.attempts:
            response.result = self.attempts[key]
            return response
        elif self.estimated is None or self.flight_time is None:
            result.reason = 'localized odometry unavailable'
        else:
            estimate, stamp = self.estimated
            now = self.flight_time
            gate = precision_evidence(estimate, target, self.nozzle_offset,
                                      float(self.get_parameter('mark_altitude_m').value),
                                      now, stamp, self.precision_tolerance)
            gate['flight_ready'] = self.flight_ready and time.monotonic()-self.flight_received_at < 1
            gate['passed'] = gate['passed'] and gate['flight_ready']
            result.authorization_json = json.dumps(gate)
            if gate['passed']:
                result.authorization_time_s = now
                self.evidence('authorized', request, time_s=now, gate=gate)
                self.dispatch_mark(request, result)
            else:
                result.reason = 'estimated precision or safety gate failed'
        self.evidence('paint_result', request, time_s=self.flight_time,
                      success=result.success, reason=result.reason,
                      gate=json.loads(result.authorization_json or '{}'))
        response.result = result
        self.mark_pub.publish(result)
        if result.success or result.reason == 'injected deposition failure':
            self.attempts[key] = result
        return response

    def dispatch_mark(self, request, result):
        packet = {'type':'mark', 'mission_id':request.mission_id,
                  'plan_revision':request.plan_revision, 'point_id':request.point_id,
                  'attempt_id':request.attempt_id}
        try:
            with tempfile.TemporaryDirectory(prefix='x650_ack_', dir='/tmp') as directory:
                with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as reply:
                    reply.bind(str(Path(directory)/'reply'))
                    reply.settimeout(3.0)
                    reply.sendto(json.dumps(packet).encode(), self.command_address)
                    self.evidence('paint_command_issued', request, time_s=self.flight_time)
                    event = json.loads(reply.recv(4096))
                    if self.evidence_dir and event.get('success'):
                        # Exercise the simulator's retry path with a fresh attempt ID.
                        retry_id = request.attempt_id+':retry_probe'
                        reply.sendto(json.dumps({**packet, 'attempt_id':retry_id}).encode(),
                                     self.command_address)
                        repeated = json.loads(reply.recv(4096))
                        same_mark = (repeated.get('attempt_id') == retry_id and
                                     repeated.get('prim_path') == event.get('prim_path') and
                                     repeated.get('simulation_time_s') == event.get('simulation_time_s') and
                                     repeated.get('source_attempt_id') == request.attempt_id)
                        self.evidence('retry_probe', request, passed=same_mark,
                                      retry_attempt_id=retry_id, prim_path=repeated.get('prim_path'))
            if event.get('type') != 'mark_ack' or event.get('attempt_id') != request.attempt_id:
                raise ValueError('unexpected Isaac mark acknowledgement')
            result.success = event['success']
            result.reason = event['reason']
            result.command_time_s = event.get('command_time_s', 0.0)
            if result.success:
                result.deposition_time_s = event['simulation_time_s']
                p = result.actual_position
                p.x, p.y, p.z = event['actual_position_m']
                result.deposited_volume_ml = event['volume_ml']
                result.footprint_radius_m = event['footprint_radius_m']
                result.fall_time_s = event['fall_time_s']
                result.horizontal_error_m = math.dist(
                    (p.x,p.y), (result.target_position.x,result.target_position.y))
        except (OSError, ValueError, KeyError) as exc:
            result.reason = f'Isaac mark acknowledgement unavailable: {exc}'

    def destroy_node(self):
        self.sock.close()
        Path(self.state_address).unlink(missing_ok=True)
        return super().destroy_node()


def main():
    rclpy.init()
    node = IsaacAdapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
