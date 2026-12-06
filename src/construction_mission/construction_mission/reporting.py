"""Mission-level metrics shared by ROS reports and tests."""
import math


def error_metrics(records):
    errors = sorted(attempt['error_m'] for record in records
                    for attempt in record.get('attempts', [])
                    if attempt.get('success') and attempt.get('error_m') is not None)
    if not errors:
        return {'count': 0, 'mean_m': None, 'rmse_m': None,
                'max_m': None, 'p95_m': None}
    count = len(errors)
    return {'count': count,
            'mean_m': sum(errors)/count,
            'rmse_m': math.sqrt(sum(error*error for error in errors)/count),
            'max_m': errors[-1],
            'p95_m': errors[math.ceil(.95*count)-1]}


def route_distance(ordered, home, planner, position):
    stops = [tuple(home)] + [position(point) for point in ordered] + [tuple(home)]
    return sum(planner.distance(a,b) for a,b in zip(stops,stops[1:]))
