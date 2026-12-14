from cafe_autonomy.policy import PositionReadinessGuard, ZoneArbiter, _path_uses_corridor_axis
from cafe_autonomy.yield_policy import (assess_path, choose_yield, opposed_corridor_paths,
                                         passed_blocking_position, reserved_winner_clear)
from cafe_autonomy.dynamic_policy import mutual_peer_block


H = (-3.0, 3.0, -0.6, 0.6)
V = (-0.6, 0.6, -3.0, 3.0)


def arbiter():
    return ZoneArbiter(zones={'horizontal': H, 'vertical': V},
                       axes={'horizontal': 'horizontal', 'vertical': 'vertical'})


def test_perpendicular_crossing_does_not_claim_or_block_other_corridor():
    zones = arbiter()
    zones.owners['horizontal'] = 'robot_01'
    poses = {'robot_01': (-0.8, 0.0), 'robot_02': (0.0, -0.8)}
    routes = {'robot_01': [(-0.8, 0.0), (2.0, 0.0)],
              'robot_02': [(0.0, -0.8), (0.0, 2.0)]}
    hold = zones.update(poses, margin=0.5, routes=routes, body_radius=0.33)
    assert hold == set()
    assert zones.owners == {'horizontal': 'robot_01', 'vertical': 'robot_02'}


def test_same_corridor_waits_before_entry_and_uses_request_priority():
    zones = arbiter()
    poses = {'robot_01': (-0.8, 0.0), 'robot_02': (-3.2, 0.0)}
    routes = {'robot_01': [(-0.8, 0.0), (2.0, 0.0)],
              'robot_02': [(-3.2, 0.0), (2.0, 0.0)]}
    hold = zones.update(poses, margin=0.5, routes=routes, body_radius=0.33,
                        priorities={'robot_01': 1, 'robot_02': 2})
    assert hold == {'robot_02'}
    assert zones.owners['horizontal'] == 'robot_01'


def test_lease_releases_only_after_configured_0_33m_footprint_clears():
    zones = arbiter()
    zones.owners['horizontal'] = 'robot_01'
    poses = {'robot_01': (3.32, 0.0), 'robot_02': (-3.2, 0.0)}
    routes = {'robot_02': [(-3.2, 0.0), (2.0, 0.0)]}
    hold = zones.update(poses, routes=routes, body_radius=0.33)
    assert zones.owners['horizontal'] == 'robot_01'
    assert hold == {'robot_02'}
    zones.update({'robot_01': (3.3301, 0.0), 'robot_02': (-3.2, 0.0)},
                 routes=routes, body_radius=0.33)
    assert zones.owners['horizontal'] == 'robot_02'


def test_cancel_or_route_change_keeps_lease_until_physical_exit():
    zones = arbiter()
    zones.owners['horizontal'] = 'robot_01'
    poses = {'robot_01': (2.8, 0.0), 'robot_02': (-3.2, 0.0)}
    competing = {'robot_02': [(-3.2, 0.0), (2.0, 0.0)]}
    # A canceled task has no active route; physical occupancy still owns the aisle.
    assert zones.update(poses, routes=competing, body_radius=0.33) == {'robot_02'}
    assert zones.owners['horizontal'] == 'robot_01'
    # A changed perpendicular route does not release a still-overlapping footprint.
    changed = {'robot_01': [(2.8, 0.0), (2.8, 2.0)], **competing}
    assert zones.update(poses, routes=changed, body_radius=0.33) == {'robot_02'}
    zones.update({'robot_01': (3.3301, 0.0), 'robot_02': (-3.2, 0.0)},
                 routes=competing, body_radius=0.33)
    assert zones.owners['horizontal'] == 'robot_02'


def test_disconnected_owner_retains_lease_and_blocks_competitor():
    zones = arbiter()
    zones.owners['horizontal'] = 'robot_01'
    hold = zones.update({'robot_02': (-3.2, 0.0)},
                        routes={'robot_02': [(-3.2, 0.0), (2.0, 0.0)]},
                        body_radius=0.33)
    assert zones.owners['horizontal'] == 'robot_01'
    assert hold == {'robot_02'}


def test_restart_reconstructs_owner_from_poses_and_route_intents():
    zones = arbiter()  # Fresh Fleet process: no in-memory owner state.
    poses = {'robot_01': (2.8, 0.0), 'robot_02': (-3.2, 0.0)}
    routes = {'robot_02': [(-3.2, 0.0), (2.0, 0.0)]}
    hold = zones.update(poses, routes=routes, body_radius=0.33,
                        priorities={'robot_01': 1, 'robot_02': 2},
                        all_registered_positions_ready=True)
    assert zones.owners['horizontal'] == 'robot_01'
    assert hold == {'robot_02'}


def test_missing_peer_position_holds_new_entrant_until_all_positions_arrive():
    zones = arbiter()
    route = {'robot_02': [(-3.5, 0.0), (2.0, 0.0)]}
    hold = zones.update({'robot_02': (-3.5, 0.0)}, routes=route,
                        body_radius=0.33, all_registered_positions_ready=False)
    assert hold == {'robot_02'}
    assert 'horizontal' not in zones.owners
    hold = zones.update({'robot_01': (0.0, -3.0), 'robot_02': (-3.5, 0.0)},
                        routes=route, body_radius=0.33,
                        all_registered_positions_ready=True)
    assert zones.owners['horizontal'] == 'robot_02'
    assert hold == set()


def test_ambiguous_crossing_direction_conservatively_claims_each_touched_axis():
    tiny_diagonal = [(0.0, 0.0), (0.05, 0.05)]
    assert _path_uses_corridor_axis(tiny_diagonal, H, 'horizontal') is None
    assert _path_uses_corridor_axis(tiny_diagonal, V, 'vertical') is None
    zones = arbiter()
    hold = zones.update({'robot_01': (0.0, 0.0), 'robot_02': (-3.2, 0.0)},
                        routes={'robot_01': tiny_diagonal,
                                'robot_02': [(-3.2, 0.0), (2.0, 0.0)]},
                        body_radius=0.33)
    assert zones.owners == {'horizontal': 'robot_01', 'vertical': 'robot_01'}
    assert 'robot_02' in hold


def test_position_readiness_requires_all_robots_and_reports_after_existing_timeout():
    guard = PositionReadinessGuard(required={'robot_01', 'robot_02'})
    assert not guard.update({'robot_01'}, 10.0, 15.0)['ready']
    assert not guard.update({'robot_01'}, 24.9, 15.0)['report_intervention']
    overdue = guard.update({'robot_01'}, 25.0, 15.0)
    assert overdue['report_intervention'] and overdue['intervention_required']
    assert not guard.update({'robot_01'}, 30.0, 15.0)['report_intervention']
    recovered = guard.update({'robot_01', 'robot_02'}, 31.0, 15.0)
    assert recovered['ready'] and recovered['restored']


def test_collision_yield_regression_checks_safe_path_and_opposed_entry():
    path = [(-2.0, 0.0), (2.0, 0.0)]
    assert assess_path(path, (-2.0, 0.0), (2.0, 0.0), (0.0, 1.0),
                       0.9, 0.1, 0.1) is not None
    assert assess_path(path, (-2.0, 0.0), (2.0, 0.0), (0.0, 0.2),
                       0.9, 0.1, 0.1) is None
    options = [{'robot': 'robot_01', 'rear_turn': False,
                'length_m': 2.0, 'turn_rad': 0.1},
               {'robot': 'robot_02', 'rear_turn': True,
                'length_m': 1.0, 'turn_rad': 0.1}]
    assert choose_yield(options)['robot'] == 'robot_01'
    assert choose_yield([]) is None
    assert not passed_blocking_position((0.5, 0.0), (-2.0, 0.0), (0.0, 0.0), 0.9)
    assert passed_blocking_position((1.0, 0.0), (-2.0, 0.0), (0.0, 0.0), 0.9)
    assert reserved_winner_clear({'robot_01': (0.0, 0.0), 'robot_02': (4.0, 0.0)},
                                 'robot_01', 'robot_02', {'horizontal': H},
                                 ['horizontal'], 0.9, 0.33)
    assert not reserved_winner_clear({'robot_01': (0.0, 0.0), 'robot_02': (2.9, 0.0)},
                                     'robot_01', 'robot_02', {'horizontal': H},
                                     ['horizontal'], 0.9, 0.33)
    zones = {'horizontal': H}
    assert opposed_corridor_paths(
        {'robot_01': (-4.0, 0.0), 'robot_02': (4.0, 0.0)},
        {'robot_01': (4.0, 0.0), 'robot_02': (-4.0, 0.0)},
        {'robot_01': [(-4.0, 0.0), (4.0, 0.0)],
         'robot_02': [(4.0, 0.0), (-4.0, 0.0)]},
        zones) == ['horizontal']


def test_existing_robot_collision_detection_requires_peer_hold_or_mutual_detection():
    moving = {'robot_01': {'state': 'GOING_TABLE'},
              'robot_02': {'state': 'GOING_TABLE'}}
    blocked = {'class': 'robot', 'blocks_path': True}
    both_detect = {
        'robot_01': {'sensor_fresh': True, 'tracks': [blocked]},
        'robot_02': {'sensor_fresh': True, 'tracks': [blocked]},
    }
    assert mutual_peer_block(moving, both_detect, set())
    one_detect = {'robot_01': both_detect['robot_01'], 'robot_02': {'sensor_fresh': True, 'tracks': []}}
    assert not mutual_peer_block(moving, one_detect, set())
    assert mutual_peer_block(moving, one_detect, {'robot_02'})
