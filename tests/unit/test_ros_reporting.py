"""Checks for the metrics shown in the presentation experiment table."""
import math

from construction_mission.reporting import error_metrics, route_distance


def test_error_metrics_exclude_failed_attempts_and_report_tail():
    records = [
        {'attempts': [{'success': False, 'error_m': 0.8},
                      {'success': True, 'error_m': 0.03}]},
        {'attempts': [{'success': True, 'error_m': 0.04}]},
    ]
    metrics = error_metrics(records)
    assert metrics['count'] == 2
    assert math.isclose(metrics['mean_m'], 0.035)
    assert math.isclose(metrics['rmse_m'], math.sqrt((.03**2+.04**2)/2))
    assert metrics['p95_m'] == metrics['max_m'] == .04


def test_route_distance_includes_return_to_home():
    class Planner:
        @staticmethod
        def distance(a, b):
            return math.dist(a, b)

    assert route_distance([(3, 4)], (0, 0), Planner(), lambda point: point) == 10


def test_no_verified_marks_have_null_accuracy_metrics():
    metrics = error_metrics([{'attempts':[{'success':False,'error_m':.9}]}])
    assert metrics['count'] == 0
    assert metrics['rmse_m'] is None
