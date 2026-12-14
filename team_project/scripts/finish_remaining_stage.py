from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/dynamic_obstacles.py'
s=p.read_text(encoding='utf-8')
a="            if covered and len(distances)>=expected and np.all(distances>required):return True"
b="""            # Each ray has its own far intersection with the old body.
            # Using centre+radius for every ray incorrectly treats a wall
            # beyond a tangential edge as an occluder of the whole person.
            delta=difference[selected]
            perpendicular=center_distance*np.sin(delta)
            far=center_distance*np.cos(delta)+np.sqrt(np.maximum(0.,tr.radius**2-perpendicular**2))
            required_per_ray=far+self.cfg['clear_ray_margin_m']
            clear=distances>required_per_ray
            if hasattr(tr,'id'):
                if not hasattr(self,'clearance_checks'):self.clearance_checks={}
                self.clearance_checks[tr.id]={'covered':bool(covered),'rays':len(distances),
                    'required_rays':expected,'blocked_rays':int(np.count_nonzero(~clear)),
                    'minimum_echo_m':float(np.min(distances)) if len(distances) else None,
                    'reason':'CLEAR' if covered and len(distances)>=expected and np.all(clear)
                             else 'OCCLUDED_OR_INSUFFICIENT_COVERAGE'}
            if covered and len(distances)>=expected and np.all(clear):return True"""
assert a in s
s=s.replace(a,b)
s=s.replace("            self.engine.tracks.age(now,self.verified_clear)","            self.clearance_checks={}\n            self.engine.tracks.age(now,self.verified_clear)")
s=s.replace("'contact_fresh':contact_fresh,'static_registration':", "'contact_fresh':contact_fresh,'uncertain_clearance':getattr(self,'clearance_checks',{}),'static_registration':")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_uncertainty_regressions.py'
with p.open('a',encoding='utf-8') as f:
    f.write('''

def test_wall_beyond_body_edge_is_clear_even_when_before_centre_far_plane():
    m=adapter_scan([1.25,1.4,1.4,1.4,1.25])
    assert DynamicObstacles.verified_clear(m,person())


def test_echo_inside_body_edge_still_withholds_clearance():
    m=adapter_scan([1.,1.4,1.4,1.4,1.])
    assert not DynamicObstacles.verified_clear(m,person())
''')
print('Ray-by-ray body clearance correction and diagnostic evidence added')
