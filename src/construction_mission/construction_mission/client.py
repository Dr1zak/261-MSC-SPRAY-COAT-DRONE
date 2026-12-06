"""Small command-line client for the ROS construction mission action."""
import argparse
import json
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from construction_interfaces.action import ExecuteMission
from construction_interfaces.srv import ApprovePlan, LoadLayout, TriggerMark


def call(node, service, name, request):
    client = node.create_client(service, name)
    if not client.wait_for_service(timeout_sec=20):
        raise RuntimeError(f'{name} unavailable')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=20)
    if not future.done():
        raise RuntimeError(f'{name} timed out')
    return future.result()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mission-id', default='x650_construction_demo')
    parser.add_argument('--route-method', choices=('original','nearest','2opt'), default='2opt')
    approval = parser.add_mutually_exclusive_group(required=True)
    approval.add_argument('--approve-layout', help='Import and approve this layout for the selected route')
    approval.add_argument('--plan-revision', help='Execute an already approved plan revision')
    parser.add_argument('--verify-guards', action='store_true',
                        help='Exercise stale approval, action and paint rejection before execution')
    parser.add_argument('--cancel-after-s', type=float, default=0.0,
                        help='Cancel the action after this much wall time; the server returns home')
    args = parser.parse_args()
    rclpy.init()
    node = Node('construction_mission_client')
    client = ActionClient(node, ExecuteMission, '/construction/execute_mission')
    try:
        if not client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError('mission action server unavailable')
        revision = args.plan_revision
        if args.approve_layout:
            layout = call(node, LoadLayout, '/construction/load_layout',
                          LoadLayout.Request(path=args.approve_layout))
            if not layout.valid:
                raise RuntimeError(layout.diagnostic)
            if args.verify_guards:
                stale = call(node, ApprovePlan, '/construction/approve_plan',
                             ApprovePlan.Request(layout_revision='stale',
                                                 route_method=args.route_method))
                if stale.approved:
                    raise RuntimeError('stale layout was approved')
            plan = call(node, ApprovePlan, '/construction/approve_plan',
                        ApprovePlan.Request(layout_revision=layout.layout_revision,
                                            route_method=args.route_method, mission_id=args.mission_id))
            if not plan.approved:
                raise RuntimeError(plan.reason)
            revision = plan.plan_revision
            node.get_logger().info(f'Approved plan {revision}')
        goal = ExecuteMission.Goal()
        goal.mission_id = args.mission_id
        goal.route_method = args.route_method
        goal.plan_revision = revision
        if args.verify_guards:
            wrong = ExecuteMission.Goal(mission_id=args.mission_id,
                                        route_method=args.route_method, plan_revision='stale')
            refused = client.send_goal_async(wrong)
            rclpy.spin_until_future_complete(node, refused, timeout_sec=20)
            if not refused.done() or refused.result().accepted:
                raise RuntimeError('stale action revision was not rejected')
            mark = call(node, TriggerMark, '/construction/trigger_mark',
                        TriggerMark.Request(mission_id=args.mission_id, plan_revision=revision,
                                            point_id='C003', mark_type='dot',
                                            attempt_id=f'{args.mission_id}:C003:guard'))
            if mark.result.success or mark.result.reason != 'no matching active approved marking target':
                raise RuntimeError('paint outside the active marking phase was not rejected')
            print('Guard probes passed: stale approval, stale action, inactive paint', flush=True)
        sent = client.send_goal_async(goal, feedback_callback=lambda event:
                                      node.get_logger().info(
                                          f'{event.feedback.state}: {event.feedback.current_point} '
                                          f'{event.feedback.completed} completed'))
        rclpy.spin_until_future_complete(node, sent)
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError('mission goal rejected')
        result_future = handle.get_result_async()
        started = time.monotonic()
        cancel_sent = False
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.1)
            if (args.cancel_after_s > 0 and not cancel_sent and
                    time.monotonic()-started >= args.cancel_after_s):
                handle.cancel_goal_async()
                cancel_sent = True
        result = result_future.result().result
        print(json.dumps({'success': result.success, 'terminal_reason': result.terminal_reason,
                          'completed': result.completed, 'failed': result.failed,
                          'blocked': result.blocked, 'returned_home': result.returned_home,
                          'landed': result.landed, 'report': result.json_report_path}))
        if not result.success:
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
