"""Pure domain policies. No ROS dependencies; tested independently."""
import math
import time
from dataclasses import dataclass, field

ROBOT_IDS = ('robot_01', 'robot_02')
STATES = ('IDLE','GOING_PICKUP','WAIT_LOAD','GOING_TABLE','GOING_DIRECT',
          'WAIT_HANDOVER','WAIT_COLLECTION','RETURNING_HOME','GOING_KITCHEN','RECOVERY_WAIT','COMPLETED','CANCELED','ERROR')
ACTIVE = {'GOING_PICKUP','WAIT_LOAD','GOING_TABLE','GOING_DIRECT','WAIT_HANDOVER','WAIT_COLLECTION','RETURNING_HOME','GOING_KITCHEN','RECOVERY_WAIT'}
MAX_SPEED_MPS=0.25
MAX_YAW_RPS=0.80
GOAL_NAV_XY_M=0.10
ARRIVAL_DETECT_M=0.10
FINAL_PHYSICAL_M=0.10
PERSON_SLOW_M=1.5
PERSON_STOP_M=0.8
STATIONARY_PERSON_REPLAN_S=20.0


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def distance(a,b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def velocity_limit(v, w, max_speed=MAX_SPEED_MPS, max_yaw=MAX_YAW_RPS):
    if not all(math.isfinite(float(x)) for x in (v,w,max_speed,max_yaw)):return 0.0,0.0
    return max(0.0,min(max_speed,float(v))), max(-max_yaw,min(max_yaw,float(w)))


def person_factor(distance_m, stop_m=PERSON_STOP_M, slow_m=PERSON_SLOW_M):
    if distance_m is None: return 1.0
    if distance_m <= stop_m: return 0.0
    if distance_m >= slow_m: return 1.0
    return (distance_m-stop_m)/(slow_m-stop_m)


def may_confirm(command, state, mode):
    return ((command=='LOAD' and state=='WAIT_LOAD' and mode=='KITCHEN_PICKUP') or
            (command=='COMPLETE' and state=='WAIT_HANDOVER' and mode in ('KITCHEN_PICKUP','DELIVER_DIRECT')) or
            (command=='COLLECTED' and state=='WAIT_COLLECTION' and mode=='TABLE_COLLECT'))


def next_after_nav(state,mode):
    if state=='GOING_PICKUP' and mode=='KITCHEN_PICKUP':return 'WAIT_LOAD'
    if state in ('GOING_TABLE','GOING_DIRECT'):return 'WAIT_COLLECTION' if mode=='TABLE_COLLECT' else 'WAIT_HANDOVER'
    if state in ('RETURNING_HOME','GOING_KITCHEN'):return 'COMPLETED'
    raise ValueError('Unexpected successful goal in state '+state)


def should_return_home(*, state, mode, active, queued, ready, pose, home, tolerance):
    return (ready and state=='COMPLETED' and mode!='GO_HOME' and not active
            and not queued and pose is not None and distance(pose,home)>tolerance)


@dataclass
class Task:
    request_id:str
    table:str|None
    robot:str
    mode:str='KITCHEN_PICKUP'
    state:str='QUEUED'
    side:str='auto'
    assigned_side:str|None=None
    received_seq:int|None=None
    received_at:float|None=None
    active_request_id:str|None=None
    mission_phase:str|None=None
    auto_assign:bool=True
    requested_robot:str|None=None
    logical_id:str|None=None
    logical_role:str='order'
    parent_request_id:str|None=None
    attempted_robots:list=field(default_factory=list)
    retry_after:float=0.0
    recovery_started_at:float|None=None
    recovery_state:str='NONE'
    recovery_target:str|None=None
    recovery_return_request_id:str|None=None
    recovery_stage_started_at:float|None=None
    recovery_reason:str|None=None
    failure_reason:str|None=None
    manual_intervention:dict|None=None
    loaded:bool=False
    attempt_number:int=1
    last_progress_at:float|None=None
    last_progress_pose:list|None=None
    last_recover_command_at:float|None=None
    history:list=field(default_factory=list)

    def __post_init__(self):
        # Older Fleet SQLite rows predate logical-order identifiers.
        if self.logical_id is None:
            self.logical_id=self.request_id


@dataclass
class FleetCore:
    tasks:dict=field(default_factory=dict)
    queue:list=field(default_factory=list)
    active:dict=field(default_factory=dict)

    def submit(self,rid,table,robot,mode='KITCHEN_PICKUP',side='auto', *,
               auto_assign=True, requested_robot=None, logical_id=None,
               logical_role='order', parent_request_id=None):
        if not rid or not isinstance(rid,str): raise ValueError('Request ID required')
        if rid in self.tasks:
            old=self.tasks[rid]
            if (old.table,old.robot,old.mode,old.side,old.auto_assign,old.requested_robot,
                    old.logical_id,old.logical_role,old.parent_request_id)!=(table,robot,mode,side,
                    auto_assign,requested_robot,logical_id or rid,logical_role,parent_request_id):
                raise ValueError('request_id already assigned to different mission')
            return old,False
        if robot not in ROBOT_IDS:raise ValueError('Unknown robot: '+str(robot))
        if requested_robot is not None and requested_robot not in ROBOT_IDS:
            raise ValueError('Unknown robot: '+str(requested_robot))
        if mode not in ('KITCHEN_PICKUP','DELIVER_DIRECT','TABLE_COLLECT','GO_KITCHEN','GO_HOME'):
            raise ValueError('Unknown mission mode')
        receipt=max((t.received_seq or 0 for t in self.tasks.values()),default=0)+1
        task=Task(rid,table,robot,mode,side=side,received_seq=receipt,received_at=time.time(),
                  auto_assign=bool(auto_assign),requested_robot=requested_robot,
                  logical_id=logical_id or rid,logical_role=logical_role,
                  parent_request_id=parent_request_id)
        self.tasks[rid]=task
        self.queue.append(rid)
        return task,True

    def dispatch_next(self,available, kitchen_free=True, acceptable=None, now=None):
        now=time.time() if now is None else now
        for rid in sorted(self.queue,key=lambda rid:(
                0 if self.tasks[rid].logical_role=='recovery_return' and self.tasks[rid].mode=='GO_KITCHEN'
                else 2 if self.tasks[rid].logical_role=='idle_home' else 1)):
            t=self.tasks[rid]
            if t.state not in ('QUEUED','RECOVERY_REQUIRED') or now < (t.retry_after or 0.):continue
            if t.auto_assign:
                candidates=[r for r in available if r not in self.active and r not in t.attempted_robots]
                if not candidates and t.attempted_robots:
                    # Every eligible robot rejected before start; permit a later safe retry.
                    t.attempted_robots.clear()
                    candidates=[r for r in available if r not in self.active]
                if not candidates:continue
                loads={r:sum(x.robot==r and x.state in ('QUEUED','ASSIGNED','RUNNING','RECOVERY_REQUIRED')
                              for x in self.tasks.values()) for r in candidates}
                t.robot=min(candidates,key=lambda r:(loads[r],r))
            if t.robot not in available or t.robot in self.active:continue
            if t.mode in ('KITCHEN_PICKUP','GO_KITCHEN') and not kitchen_free:continue
            if acceptable is not None and not acceptable(t):continue
            self.queue.remove(rid); self.active[t.robot]=rid; t.state='ASSIGNED'
            return t
        return None

    def update(self,robot,state,request_id=None):
        rid=self.active.get(robot)
        if not rid or rid!=request_id:return
        t=self.tasks[rid]
        t.state=({'COMPLETED':'SUCCEEDED','CANCELED':'CANCELED','ERROR':'FAILED'}
                 .get(state,'RUNNING'))
        if state in ('COMPLETED','CANCELED','ERROR'):
            del self.active[robot]

    def snapshot(self):
        return {'active':dict(self.active),'queued':list(self.queue),
                'requests':{k:vars(v).copy() for k,v in self.tasks.items()}}


# Conservative fleet-owned zone grant. A robot already inside a zone keeps its lease
# until exiting. Robots approaching within 0.45 m queue behind its current owner.
ZONES={'kitchen_access':(-3.75,-0.90,0.72,2.35),
       'central_lane':(-0.60,0.60,-2.45,2.20)}


def in_bounds(xy,b,margin=0.0):
    return xy is not None and b[0]-margin<=xy[0]<=b[1]+margin and b[2]-margin<=xy[1]<=b[3]+margin


def _segment_bounds_interval(a,b,bounds):
    """Return the clipped segment interval in an axis-aligned rectangle."""
    lo,hi=0.0,1.0
    for axis in (0,1):
        lower,upper=sorted(bounds[axis*2:axis*2+2])
        delta=b[axis]-a[axis]
        if abs(delta)<1e-12:
            if not lower<=a[axis]<=upper:return None
            continue
        t0,t1=sorted(((lower-a[axis])/delta,(upper-a[axis])/delta))
        lo=max(lo,t0);hi=min(hi,t1)
        if lo>hi:return None
    return lo,hi


def _path_uses_corridor_axis(points,bounds,axis):
    """Classify actual path segments, so a perpendicular crossing is not a lease."""
    if not points or len(points)<2:return None
    used=set()
    ambiguous=False
    for a,b in zip(points,points[1:]):
        interval=_segment_bounds_interval(a,b,bounds)
        if interval is None:continue
        lo,hi=interval
        dx=abs((b[0]-a[0])*(hi-lo));dy=abs((b[1]-a[1])*(hi-lo))
        if max(dx,dy)<0.20:
            ambiguous=True
            continue
        if dx>=1.5*dy and dx>=0.20:used.add('horizontal')
        elif dy>=1.5*dx and dy>=0.20:used.add('vertical')
        elif dx>=0.20 and dy>=0.20:
            # A diagonal transition requests both corridor leases atomically.
            used.update(('horizontal','vertical'))
    if axis in used:return True
    if ambiguous:return None
    return False


@dataclass
class PositionReadinessGuard:
    required:set=field(default_factory=set)
    missing_since:float|None=None
    missing:tuple=()
    reported_missing:tuple=()

    def update(self,available,now,timeout_s):
        missing=tuple(sorted(set(self.required)-set(available)))
        if not missing:
            restored=self.missing_since is not None
            restored_missing=self.missing
            self.missing_since=None
            self.missing=()
            self.reported_missing=()
            return {'ready':True,'missing':(), 'report_intervention':False,
                    'intervention_required':False,'restored':restored,
                    'restored_missing':restored_missing}
        if self.missing_since is None:self.missing_since=now
        self.missing=missing
        overdue=now-self.missing_since>=timeout_s
        report=overdue and missing!=self.reported_missing
        if report:self.reported_missing=missing
        return {'ready':False,'missing':missing,'report_intervention':report,
                'intervention_required':overdue,'restored':False,
                'restored_missing':()}


@dataclass
class ZoneArbiter:
    owners:dict=field(default_factory=dict)
    zones:dict=field(default_factory=lambda:dict(ZONES))
    axes:dict=field(default_factory=dict)

    def update(self,poses,margin=0.45,routes=None,body_radius=0.0,priorities=None,
               all_registered_positions_ready=True):
        """Arbitrate legacy rectangles and directional aisle leases separately.

        A directional lease is selected from a robot's Nav2 route. A perpendicular
        path through the geometric overlap does not request the other aisle. A
        lease remains until the robot's footprint clears the aisle bounds.
        """
        routes=routes or {};priorities=priorities or {};hold=set()
        for zone,b in self.zones.items():
            axis=self.axes.get(zone)
            if axis not in ('horizontal','vertical'):
                inside=[r for r in ROBOT_IDS if in_bounds(poses.get(r),b)]
                candidates=[r for r in ROBOT_IDS if in_bounds(poses.get(r),b,margin)]
                owner=self.owners.get(zone)
                if owner not in inside:
                    if inside:owner=inside[0]
                    elif owner not in candidates:owner=(candidates or [None])[0]
                if owner is None:self.owners.pop(zone,None)
                else:self.owners[zone]=owner
                hold.update(r for r in candidates if owner and r!=owner)
                continue

            owner=self.owners.get(zone)
            # Keep a lease while the owner's complete footprint still touches it.
            # A missing/stale pose does not release a physical reservation.
            if owner is not None and owner in poses and not in_bounds(poses.get(owner),b,body_radius):
                self.owners.pop(zone,None);owner=None
            elif owner is not None and owner not in poses:
                owner=self.owners.get(zone)

            users=[]
            for robot in ROBOT_IDS:
                pose=poses.get(robot)
                if pose is None:continue
                use=_path_uses_corridor_axis(routes.get(robot),b,axis)
                footprint_inside=in_bounds(pose,b,body_radius)
                near=in_bounds(pose,b,margin+body_radius)
                # Unknown route at an occupied corridor is treated conservatively.
                if (use is True and near) or (use is None and footprint_inside):
                    users.append(robot)
            if owner is None and users:
                # Reconstruct an existing physical occupant before considering
                # route-only requests. With incomplete fleet localization, never
                # grant a new approach reservation to just the visible robot.
                physical_users=[r for r in users
                                if in_bounds(poses.get(r),b,body_radius)]
                candidates=physical_users or (users if all_registered_positions_ready else [])
                if not candidates:
                    hold.update(users)
                    continue
                owner=min(candidates,key=lambda r:(priorities.get(r) is None,
                                                    priorities.get(r,0) if priorities.get(r) is not None else 0,
                                                    ROBOT_IDS.index(r)))
                self.owners[zone]=owner
            if owner is not None:
                hold.update(r for r in users if r!=owner)
                if not all_registered_positions_ready:
                    hold.update(users)
        return hold
