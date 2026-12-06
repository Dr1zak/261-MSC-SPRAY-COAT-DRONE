#!/usr/bin/env python3
"""Request cancellation of the active construction mission action goal."""
import json

import rclpy
from action_msgs.srv import CancelGoal
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node('construction_operator_cancel')
    client = node.create_client(CancelGoal,
                                '/construction/execute_mission/_action/cancel_goal')
    try:
        if not client.wait_for_service(timeout_sec=5.0):
            print(json.dumps({'accepted':False,'reason':'cancel service unavailable'}))
            return 1
        # Zero UUID and zero timestamp request cancellation of every active goal.
        future = client.call_async(CancelGoal.Request())
        rclpy.spin_until_future_complete(node,future,timeout_sec=5.0)
        if not future.done() or future.result() is None:
            print(json.dumps({'accepted':False,'reason':'cancel request timed out'}))
            return 1
        response = future.result()
        accepted = bool(response.goals_canceling)
        print(json.dumps({'accepted':accepted,
                          'goals_canceling':len(response.goals_canceling),
                          'return_code':response.return_code}))
        return 0 if accepted else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    raise SystemExit(main())
