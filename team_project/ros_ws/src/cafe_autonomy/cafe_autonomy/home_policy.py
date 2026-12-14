"""Admission only: never changes navigation, cancellation or automatic return policy."""
import math


def home_refusal(robot, requests, supervisors, pose, home, tolerance, queued):
    work = [t for t in requests.values() if t['robot'] == robot and
            t['state'] not in ('SUCCEEDED', 'FAILED', 'CANCELED')]
    if any(t['mode'] == 'GO_HOME' for t in work):
        return 'ALREADY_RETURNING'
    supervisor = supervisors.get(robot, {})
    state = supervisor.get('state', 'UNKNOWN')
    if state == 'RETURNING_HOME':
        return 'ALREADY_RETURNING'
    canceled_idle = (state == 'CANCELED' and
                     supervisor.get('goal_execution_verified_idle') is True and
                     supervisor.get('nav_ready') is True and
                     supervisor.get('dynamic_hold') is False and
                     supervisor.get('nav_paused') is False)
    if work or queued or (state not in ('IDLE', 'COMPLETED') and not canceled_idle):
        return 'ROBOT_BUSY'
    if pose is None or not all(math.isfinite(float(v)) for v in (*pose[:2], *home[:2])):
        return 'NOT_LOCALIZED'
    if math.hypot(pose[0]-home[0], pose[1]-home[1]) <= tolerance:
        return 'ALREADY_HOME'
    return None
