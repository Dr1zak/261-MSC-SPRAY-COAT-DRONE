from types import SimpleNamespace as NS

from construction_autonomy.core import Point
from construction_autonomy.marking import (approved_revision, layout_revision, marking_matches,
                                           precision_evidence, site_estimate)


def test_plan_revision_tracks_coordinates_and_routing():
    point = Point('C003', 16.5, 14.0, 0.0, 'dot', 1)
    revision = layout_revision([point])
    assert revision == layout_revision([point])
    assert revision != layout_revision([Point('C003', 16.51, 14.0, 0.0, 'dot', 1)])
    assert approved_revision(revision, 'original') != approved_revision(revision, '2opt')


def test_authorization_requires_matching_active_revision_and_target():
    status = NS(mission_id='r1', plan_revision='rev', current_target='C003', state='marking')
    request = NS(mission_id='r1', plan_revision='rev', point_id='C003', attempt_id='r1:C003:1')
    assert marking_matches(status, request)
    assert not marking_matches(NS(**{**vars(status), 'state':'navigating'}), request)
    assert not marking_matches(NS(**{**vars(status), 'plan_revision':'stale'}), request)
    assert not marking_matches(NS(**{**vars(status), 'current_target':'C004'}), request)
    assert not marking_matches(status, NS(**{**vars(request), 'attempt_id':'unrelated'}))


def test_precision_uses_fresh_site_registered_estimate_and_nozzle_offset():
    odom = NS(header=NS(frame_id='odom'), child_frame_id='base_link',
              pose=NS(pose=NS(position=NS(x=16.42,y=14.02,z=1.5))),
              twist=NS(twist=NS(linear=NS(x=.03,y=0,z=0))))
    estimate = site_estimate(odom)
    gate = precision_evidence(estimate, (16.5,14), (.075,-.02), 1.5, 2, 1.8, .10)
    assert gate['passed'] and gate['precision_error_m'] < .01
    assert not precision_evidence(estimate, (16.5,14), (.075,-.02), 1.5, 2, 1, .10)['passed']
    assert not precision_evidence(estimate, (16.7,14), (.075,-.02), 1.5, 2, 1.8, .10)['passed']
    assert not precision_evidence((estimate[0], (.25,0,0)), (16.5,14),
                                  (.075,-.02), 1.5, 2, 1.8, .10)['passed']
    odom.header.frame_id = 'map'
    assert site_estimate(odom) is None
    odom.header.frame_id = 'site'
    odom.pose.pose.position.x = float('nan')
    assert site_estimate(odom) is None
