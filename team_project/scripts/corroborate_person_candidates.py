from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/rgbd_projection.py';s=p.read_text(encoding='utf-8')+'''

def lidar_corroborates_person(candidate, centre, radius, fitted, count, association):
    """A lower-confidence camera candidate needs an actual foreground body arc.

    Linear walls, unmatched positions, and clusters without a supported circle
    fit never promote a camera candidate into a person.
    """
    import math
    return bool(fitted and count>=5 and .12<=radius<=.40
                and math.hypot(candidate[0]-centre[0],candidate[1]-centre[1])<=association)
''';p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/rgbd_people.py';s=p.read_text(encoding='utf-8')
s=s.replace("        self.out=self.create_publisher(PoseArray,'people_detected',10)","        self.out=self.create_publisher(PoseArray,'people_detected',10)\n        self.candidates_out=self.create_publisher(PoseArray,'people_candidates',10)")
s=s.replace('classes=[0],conf=self.confidence,','classes=[0],conf=min(.4,self.confidence),')
s=s.replace('                    detections=[]','                    detections=[];candidates=[]')
s=s.replace('                        detections.append(point.tolist())',"                        (detections if float(box.conf[0])>=self.confidence else candidates).append(point.tolist())")
s=s.replace("{'received':received,'detections':detections,'error':None}","{'received':received,'detections':detections,'candidates':candidates,'error':None}")
s=s.replace('        points=[]\n        if fresh:',"        points=[];candidate_points=[]\n        if fresh:")
s=s.replace('            self.out.publish(msg)',"""                for p in view.get('candidates',[]):
                    if not any(math.hypot(p[0]-q[0],p[1]-q[1])<.35 for q in candidate_points):candidate_points.append(p)
            self.out.publish(msg)
            candidates_msg=PoseArray();candidates_msg.header=msg.header
            for p in candidate_points:
                pose=Pose();pose.position.x=float(p[0]);pose.position.y=float(p[1]);pose.position.z=float(p[2]);pose.orientation.w=1.;candidates_msg.poses.append(pose)
            self.candidates_out.publish(candidates_msg)""")
s=s.replace("'count':len(points),'views':result", "'count':len(points),'candidate_count':len(candidate_points),'views':result")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/dynamic_obstacles.py';s=p.read_text(encoding='utf-8')
s=s.replace('from .rgbd_projection import conservative_person_geometry','from .rgbd_projection import conservative_person_geometry, lidar_corroborates_person')
s=s.replace('self.people_wall=0.;self.perception_fresh', 'self.people_wall=0.;self.person_candidates=[];self.candidates_wall=0.;self.corroborated_people_count=0;self.perception_fresh')
s=s.replace("        self.create_subscription(PoseArray,'people_detected',self.on_people,10)","        self.create_subscription(PoseArray,'people_detected',self.on_people,10)\n        self.create_subscription(PoseArray,'people_candidates',self.on_person_candidates,10)")
s=s.replace('    def on_perception(self,msg):',"    def on_person_candidates(self,msg):\n        if msg.header.frame_id!='map':return\n        self.person_candidates=[(p.position.x,p.position.y) for p in msg.poses if math.isfinite(p.position.x) and math.isfinite(p.position.y)]\n        self.candidates_wall=time.monotonic()\n    def on_perception(self,msg):")
s=s.replace('        objects=[]\n        for group in groups:',"        objects=[];self.corroborated_people_count=0\n        for group in groups:")
s=s.replace('            if len(group)>=5:\n                # Fit circular', '            body_fitted=False\n            if len(group)>=5:\n                # Fit circular')
s=s.replace('                        centre=candidate;radius=fitted','                        centre=candidate;radius=fitted;body_fitted=True')
needle="            known_people=[tr for tr in self.engine.tracks.items.values() if tr.label=='person'"
at=s.index(needle)
s=s[:at]+'''            if (time.monotonic()-self.candidates_wall<self.cfg['person_timeout_s']
                    and getattr(self,'static_alignment',{}).get('accepted')
                    and any(lidar_corroborates_person(p,centre,radius,body_fitted,len(group),self.cfg['person_lidar_merge_m']) for p in self.person_candidates)):
                people.append((float(centre[0]),float(centre[1]),max(radius,self.cfg['person_radius_m']),'person'))
                self.corroborated_people_count+=1
                continue
'''+s[at:]
s=s.replace("report.update({'robot_id':self.robot,'sensor_fresh'", "report.update({'person_lidar_corroborated_count':self.corroborated_people_count,'robot_id':self.robot,'sensor_fresh'")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'scripts/trial_manager_chain.py';s=p.read_text(encoding='utf-8')
s=s.replace("latest.get('perception_'+r,{}).get('count',0)>0", "(latest.get('perception_'+r,{}).get('count',0)+latest.get('perception_'+r,{}).get('candidate_count',0))>0")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_person_candidate_corroboration.py'
p.write_text('''from cafe_autonomy.rgbd_projection import lidar_corroborates_person

def test_lower_confidence_side_view_needs_supported_matching_body():
    assert lidar_corroborates_person((1.1,0.),(1.2,0.),.22,True,20,.5)

def test_walls_and_unsupported_or_unmatched_returns_do_not_promote():
    assert not lidar_corroborates_person((1.1,0.),(1.2,0.),.22,False,20,.5)
    assert not lidar_corroborates_person((1.1,0.),(1.2,0.),.22,True,3,.5)
    assert not lidar_corroborates_person((1.1,0.),(2.,0.),.22,True,20,.5)
    assert not lidar_corroborates_person((1.1,0.),(1.2,0.),.8,True,20,.5)
''',encoding='utf-8',newline='\n')
