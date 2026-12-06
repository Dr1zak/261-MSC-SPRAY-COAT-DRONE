"""Shared site-frame evidence and marking authorization rules."""
import hashlib
import json
import math
from dataclasses import asdict


def layout_revision(points):
    payload = {'frame': 'site', 'units': 'm', 'points': [asdict(point) for point in points]}
    return hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()


def approved_revision(revision, route_method):
    return hashlib.sha256(f'{revision}:{route_method}'.encode()).hexdigest()


def site_estimate(odom):
    # The project localizer publishes an identity site -> odom registration.
    # Twist is published in site axes by that same localizer.
    if odom.header.frame_id not in ('site', 'odom') or odom.child_frame_id != 'base_link':
        return None
    p, v = odom.pose.pose.position, odom.twist.twist.linear
    xyz, velocity = (p.x, p.y, p.z), (v.x, v.y, v.z)
    if not all(math.isfinite(value) for value in (*xyz, *velocity)):
        return None
    return xyz, velocity


def precision_evidence(estimate, target_xy, offset_xy, altitude, now, stamp, tolerance):
    xyz, velocity = estimate
    projected = [xyz[i]+offset_xy[i] for i in range(2)]
    evidence = {
        'frame': 'site', 'estimated_position_m': list(xyz),
        'estimated_velocity_m_s': list(velocity), 'estimated_nominal_nozzle_xy_m': projected,
        'estimated_sample_time_s': stamp, 'estimate_age_s': now-stamp, 'max_age_s': 1.0,
        'precision_error_m': math.dist(projected, target_xy), 'precision_tolerance_m': tolerance,
        'altitude_error_m': abs(xyz[2]-altitude), 'altitude_tolerance_m': .25,
        'speed_m_s': math.hypot(*velocity), 'speed_limit_m_s': .25,
    }
    evidence['passed'] = (0 <= evidence['estimate_age_s'] < 1.0 and
                          evidence['precision_error_m'] <= tolerance and
                          evidence['altitude_error_m'] <= .25 and evidence['speed_m_s'] < .25)
    return evidence


def marking_matches(status, request):
    return (status is not None and bool(request.mission_id and request.plan_revision) and
            status.state == 'marking' and status.mission_id == request.mission_id and
            status.plan_revision == request.plan_revision and status.current_target == request.point_id and
            request.attempt_id.startswith(f'{request.mission_id}:{request.point_id}:'))
