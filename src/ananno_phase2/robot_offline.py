"""Configurable offline pick/place verifier, called during layout optimization."""
import json
import hashlib
import math
import time
import copy
from collections import OrderedDict
from pathlib import Path
import numpy as np
from .ec66_model import EC66Model, pose_matrix, _rotvec
from .robot_rrt import rrt_connect
from .robot_approach import OpenDirectionModel
from .robot_profiles import identify_robot,resolve_scene_resource
from .robot_validation_settings import planning_options
from .robot_grasp import placement_grasp,verifier_grasp_config
from .robot_motion import motion_options,placement_entry_pose
from .joint_trajectory import smooth_trajectory,evaluate_segment,TrajectoryValidationError
from .pallet_coordinates import INTERNAL_FRAME

class _BoxBudgetExpired(Exception):pass


class OfflineRobotVerifier:
    def __init__(self,scene_path):
        self.path=Path(scene_path).resolve()
        self.config=json.loads(self.path.read_text(encoding='utf-8-sig'))
        c=self.config;settings=planning_options(c);motion_options(c)
        self.prefer_short_motion=True
        self.report_guided=True
        from .report_search import search_options
        search_options(c)
        def file(key):return resolve_scene_resource(self.path,c[key])
        actual_robot=identify_robot(file('urdf'))
        if c.get('robot_id',actual_robot)!=actual_robot:raise ValueError('机械臂型号与URDF模型不一致')
        c.setdefault('robot_id',actual_robot)
        c.setdefault('robot_name','EC66' if actual_robot=='ec66' else 'FANUC R-2000iC/210L')
        self.robot=EC66Model(file('urdf'),file('srdf'),tip=c.get('tip_link','cup_link'),
            tool_definition=c.get('tool_definition'),touch_links=c.get('touch_links'))
        self.scale=float(c['length_scale_to_m'])
        self.distance=float(c.get('approach_distance_m',.05))
        self.resolution=float(c.get('joint_check_resolution_rad',.035))
        self.path_seconds=settings['path_budget_seconds']
        if not all(math.isfinite(v) and v>0 for v in [self.scale,self.distance,self.resolution,self.path_seconds]):raise ValueError('Robot scales, resolution and budgets must be positive')
        self.base_pallet=pose_matrix(c['base_T_pallet'])
        self.pick=pose_matrix(c['pick_tcp_pose'])
        self.grasp_rotation=pose_matrix(c['box_T_tcp_rotation'])[:3,:3]
        self.tcp_offset=np.asarray(c['tcp_offset_from_box_top_m'],dtype=float)
        if self.tcp_offset.shape!=(3,) or not np.all(np.isfinite(self.tcp_offset)):raise ValueError('TCP offset must be a finite three-vector')
        self.initial=np.asarray(c['initial_joints_rad'],dtype=float)
        if self.initial.shape!=(6,) or not np.all(np.isfinite(self.initial)) or np.any(self.initial<self.robot.lower) or np.any(self.initial>self.robot.upper):raise ValueError('Initial robot state is outside joint limits')
        self.obstacles=list(c.get('fixed_obstacles',[]))
        self.acceleration=np.asarray(c.get('joint_acceleration_limits_rad_s2',[.5]*6),dtype=float)
        if self.acceleration.shape!=(6,) or np.any(self.acceleration<=0) or not np.all(np.isfinite(self.acceleration)):raise ValueError('Invalid joint acceleration limits')
        self.calls=0;self.cache={};self.prefix_cache=OrderedDict()
        self.tiered_validation=settings['tiered_validation']
        digest=hashlib.sha256(self.path.read_bytes()+self.robot.urdf.read_bytes()+self.robot.srdf.read_bytes())
        for name,data in sorted(self.robot.assets.items()):digest.update(name.encode()+data)
        self.model_fingerprint=digest.hexdigest()

    def set_log_callback(self,callback):self.log_callback=callback

    def screen(self,placements,pallet,approach,*,cancelled=None):
        from .robot_screen import screen_sequence
        return screen_sequence(self,placements,pallet,approach,cancelled=cancelled)

    def screen_candidate(self,current,candidate,pallet,approach,**kwargs):
        from .robot_candidate_screen import screen_candidate
        return screen_candidate(self,current,candidate,pallet,approach,**kwargs)

    def configure_pallet_axes(self,input_pallet):
        """Map the new calculation frame into the existing physical pallet frame."""
        canonical=input_pallet.with_long_side_x()
        convention=self.config.get('pallet_frame_convention','input_length_width')
        if convention not in ('input_length_width','long_side_x'):
            raise ValueError('pallet_frame_convention必须为input_length_width或long_side_x')
        if not hasattr(self,'_scene_base_pallet'):
            self._scene_base_pallet=self.base_pallet.copy()
            self._scene_model_fingerprint=self.model_fingerprint
        old_T_new=np.eye(4)
        swapped=input_pallet.length<input_pallet.width
        if swapped and convention=='input_length_width':
            # X_new=+Y_old, Y_new=-X_old, O_new=(L_old,0,0): right handed.
            old_T_new[:3,:3]=[[0,-1,0],[1,0,0],[0,0,1]]
            old_T_new[0,3]=input_pallet.length*self.scale
        self.base_pallet=self._scene_base_pallet@old_T_new
        self.pallet_frame_mapping={'scene_convention':convention,'calculation_convention':'long_side_x',
            'input_dimensions':[input_pallet.length,input_pallet.width,input_pallet.max_height],
            'axes_swapped':swapped,'scene_pallet_T_calculation_pallet':old_T_new.tolist()}
        self.model_fingerprint=hashlib.sha256((self._scene_model_fingerprint+
            json.dumps(self.pallet_frame_mapping,sort_keys=True)).encode()).hexdigest()
        self.cache.clear();self.prefix_cache=OrderedDict();self.pallet_cache=OrderedDict()
        return canonical

    def _move(self,start,target,*,linear=False,cancelled=None):
        attempt=getattr(self,'_active_motion_attempt',{})
        number=attempt.get('number',0);random_seed=number+1
        details={'attempt':number+1,'random_seed':random_seed,'collision_pairs':[]}
        self._motion_details=details
        def valid(q):
            passed=self.robot.valid(q)
            if not passed:
                for pair in getattr(self.robot,'last_collision_pairs',[]):
                    if pair not in details['collision_pairs'] and len(details['collision_pairs'])<8:details['collision_pairs'].append(pair)
            return passed
        deadline=time.monotonic()+self.path_seconds
        if not linear and getattr(self,'prefer_short_motion',False):
            deadline=min(deadline,attempt.get('deadline') or deadline)
        if cancelled is not None and cancelled():raise InterruptedError("Robot planning cancelled")
        if not valid(start):return None,'motion_start_state_in_collision'
        if not linear and getattr(self,'prefer_short_motion',False):
            from .robot_transfer import plan_transfer
            return plan_transfer(self,start,target,valid,deadline,rrt_connect,cancelled)
        if not linear:
            remaining=deadline-time.monotonic()
            if remaining<=0:return None,'path_budget_exhausted'
            ik_seed=np.asarray(start).copy()
            if number:
                ik_seed=np.clip(ik_seed+np.random.default_rng(random_seed).normal(0,.65,len(ik_seed)),self.robot.lower,self.robot.upper)
            goal=self.robot.ik(target,ik_seed,seconds=max(.001,remaining*.45),random_seed=random_seed,
                exclude_solutions=copy.deepcopy(attempt.get('goals',())),cancelled=cancelled)
            details['ik']=copy.deepcopy(getattr(self.robot,'last_ik_diagnostics',{'status':'not_reported'}))
            if cancelled is not None and cancelled():raise InterruptedError('Robot planning cancelled')
            remaining=deadline-time.monotonic()
            if remaining<=0:return None,'path_budget_exhausted'
            # A target may have only one collision-free IK branch. Searching
            # for another branch must not suppress new RRT seeds on that one.
            if goal is None:
                previous_goals=attempt.get('goals',())
                if previous_goals:
                    offset=(number-1)%len(previous_goals)
                    for previous_goal in list(previous_goals)[offset:]+list(previous_goals)[:offset]:
                        if valid(previous_goal):
                            goal=np.asarray(previous_goal).copy();details['goal_source']='retained_verified_ik_branch';break
            if goal is None:
                return None,{'converged_in_collision':'ik_converged_in_collision','budget_exhausted':'ik_budget_exhausted',
                    'alternative_branch_not_found':'ik_alternative_branch_not_found'}.get(details['ik']['status'],'ik_search_exhausted')
            details.setdefault('goal_source','new_ik_search')
            if 'goals' in attempt and not any(np.allclose(goal,q,rtol=0,atol=1e-8) for q in attempt['goals']):
                attempt['goals'].append(np.asarray(goal).tolist())
            rrt_details={}
            path=rrt_connect(start,goal,self.robot.lower,self.robot.upper,valid,
                seconds=remaining,resolution=self.resolution,seed=random_seed,cancelled=cancelled,diagnostics=rrt_details)
            details['rrt']=rrt_details
            return path,('path_budget_exhausted' if rrt_details.get('status')=='budget_exhausted' else 'rrt_search_exhausted') if path is None else ''
        # Cartesian final approach is checked waypoint by waypoint, including joint edges.
        origin=self.robot.fk(start)
        rotvec=_rotvec(target[:3,:3]@origin[:3,:3].T);angle=float(np.linalg.norm(rotvec))
        axis=rotvec/angle if angle>1e-12 else np.zeros(3)
        cross=np.array([[0,-axis[2],axis[1]],[axis[2],0,-axis[0]],[-axis[1],axis[0],0]])
        refinement=number+1
        count=max(2,int(math.ceil(np.linalg.norm(target[:3,3]-origin[:3,3])/.005*refinement)),int(math.ceil(angle/.05*refinement)))
        path=[list(start)]
        for i in range(1,count+1):
            if cancelled is not None and cancelled():raise InterruptedError('Robot planning cancelled')
            if time.monotonic()>=deadline:return None,'cartesian_approach_budget_exhausted'
            fraction=i/count;pose=target.copy()
            pose[:3,3]=origin[:3,3]+(target[:3,3]-origin[:3,3])*fraction
            theta=angle*fraction
            pose[:3,:3]=(np.eye(3)+math.sin(theta)*cross+(1-math.cos(theta))*(cross@cross))@origin[:3,:3]
            q=self.robot.ik(pose,path[-1],restarts=0,seconds=max(.001,deadline-time.monotonic()),random_seed=random_seed,cancelled=cancelled)
            if q is None:
                details['ik']=copy.deepcopy(getattr(self.robot,'last_ik_diagnostics',{}));details['cartesian_waypoint']=i
                return None,'cartesian_ik_search_failed'
            a=np.asarray(path[-1]);n=max(1,int(math.ceil(np.max(np.abs(q-a))/self.resolution)))
            for t in range(1,n+1):
                if cancelled is not None and cancelled():raise InterruptedError('Robot planning cancelled')
                if time.monotonic()>=deadline:return None,'cartesian_approach_budget_exhausted'
                if not valid(a+(q-a)*t/n):return None,'cartesian_joint_edge_collision'
            path.append(q.tolist())
        return path,''

    def _timed(self,path,*,linear=False,cancelled=None):
        self._timing_details={}
        from .robot_transfer import path_cost,CostBudgetExpired
        cost_deadline=time.monotonic()+.08
        def edge_cost(route):
            try:return path_cost(route,self.robot,deadline=cost_deadline,cancelled=cancelled)
            except CostBudgetExpired:return None
        def cartesian_corridor(q,a,b):
            left,right,pose=self.robot.fk(a),self.robot.fk(b),self.robot.fk(q)
            delta=right[:3,3]-left[:3,3];length=float(delta@delta)
            fraction=float(np.clip((pose[:3,3]-left[:3,3])@delta/length,0,1)) if length>1e-16 else 0.
            if np.linalg.norm(pose[:3,3]-left[:3,3]-fraction*delta)>.001:return False
            # Each original Cartesian edge rotates by <=.05rad. Bound the
            # smoothed attitude to both endpoints to prevent wrist excursions.
            return max(np.linalg.norm(_rotvec(pose[:3,:3]@p[:3,:3].T)) for p in (left,right))<=.06
        return smooth_trajectory(path,self.robot.velocity,self.acceleration,self.robot.valid,
            lower=getattr(self.robot,'lower',np.full(6,-np.inf)),upper=getattr(self.robot,'upper',np.full(6,np.inf)),
            resolution=self.resolution,shortcut=not linear,cancelled=cancelled,
            segment_valid=cartesian_corridor if linear else None,diagnostics=self._timing_details,
            edge_cost=edge_cost if getattr(self,'prefer_short_motion',False) and not linear else None)

    def _plan_stage(self,start,target,*,linear=False,cancelled=None):
        """Retry only this operation; keep the same start, scene and attachment."""
        retries=planning_options(self.config)['local_motion_retries'];attempts=[];goals=[]
        previous=getattr(self,'_active_motion_attempt',None);blocked_transits=set()
        short=bool(getattr(self,'prefer_short_motion',False)) and not linear
        max_attempts=retries+1+(2 if short else 0);retry_round=0;attempt_deadline=None
        try:
            for number in range(max_attempts):
                if cancelled is not None and cancelled():raise InterruptedError('Robot planning cancelled')
                if short and attempt_deadline is None:attempt_deadline=time.monotonic()+self.path_seconds
                self._active_motion_attempt={'number':number,'goals':goals,'blocked_transits':blocked_transits,'deadline':attempt_deadline}
                self._motion_details={};self._timing_details={};began=time.monotonic()
                trajectory=None;curve_details={};path=None
                try:
                    path,reason=self._move(start,target,linear=linear,cancelled=cancelled)
                    if path is not None:
                        try:trajectory=self._timed(path,linear=linear or self._motion_details.get('path_kind','').startswith('cartesian_'),cancelled=cancelled)
                        except TrajectoryValidationError as exc:
                            reason='trajectory_smoothing_failed:'+str(exc);curve_details=exc.details
                        except ValueError as exc:reason='trajectory_smoothing_failed:'+str(exc)
                except _BoxBudgetExpired:reason='box_validation_budget_exhausted'
                record=dict(attempt=number+1,passed=trajectory is not None,reason=reason,
                            wall_seconds=time.monotonic()-began,planning=copy.deepcopy(self._motion_details),
                            smoothing=copy.deepcopy(curve_details or self._timing_details))
                if trajectory is None and path is not None:record['candidate_path']=copy.deepcopy(path)
                if trajectory is None and path is not None and self._motion_details.get('path_kind','').startswith('cartesian_'):
                    blocked_transits.add(self._motion_details['path_kind'])
                attempts.append(record)
                details={'start_joints_rad':np.asarray(start).tolist(),'target_tcp_pose':np.asarray(target).tolist(),
                         'linear':linear,'attempts':attempts,'original_path':path}
                self._last_failure_details=details
                if trajectory is not None:
                    callback=getattr(self,'log_callback',None)
                    if callback and self._motion_details.get('path_kind'):
                        callback('机器人运动路径：'+self._motion_details['path_kind'])
                    return path,trajectory,'',details
                callback=getattr(self,'log_callback',None)
                if callback:
                    summary={'ik':record['planning'].get('ik',{}).get('status'),
                        'rrt':record['planning'].get('rrt',{}).get('status'),
                        'collision_pairs':record['planning'].get('collision_pairs',[]),
                        'curve_failures':list(dict.fromkeys(f['category'] for f in record['smoothing'].get('failures',[])))}
                    callback(f'机器人局部重试：第 {number+1}/{max_attempts} 次未通过；原因 {reason}；摘要 '+json.dumps(summary,ensure_ascii=False))
                if reason in ('motion_start_state_in_collision','box_validation_budget_exhausted'):break
                if not (short and path is not None and self._motion_details.get('path_kind','').startswith('cartesian_')):
                    retry_round+=1;attempt_deadline=None
                    if retry_round>retries:break
            return None,None,reason,details
        finally:
            if previous is None:self.__dict__.pop('_active_motion_attempt',None)
            else:self._active_motion_attempt=previous

    def verify(self,placements,pallet,approach,*,cancelled=None):
        from .robot_verification_cache import verify_pallets
        from .run_control import PackingTimedOut
        from .packer import PackingCancelled
        self._live_snapshot=None
        try:
            if getattr(self,'incremental_mode',False):
                return self._verify_sequence(placements,pallet,approach.calculation_config(),cancelled=cancelled)
            return verify_pallets(self,placements,pallet,approach,cancelled=cancelled)
        except (PackingTimedOut,PackingCancelled,InterruptedError) as exc:
            snapshot=getattr(self,'_live_snapshot',None)
            if snapshot is not None:
                report,ordered=snapshot()
                exc.motion_report=report;exc.placements=ordered
            raise
        finally:self._live_snapshot=None

    def save_verified_pallet(self,key,placements,report):
        directory=getattr(self,'diagnostics_dir',None)
        if directory is None:return
        if not report.get('passed'):raise ValueError('Cannot checkpoint an unverified pallet')
        directory=Path(directory)/'robot_verified_pallets';directory.mkdir(parents=True,exist_ok=True)
        path=directory/(key+'.json')
        if not path.exists():
            payload={'schema_version':1,'status':'verified_independent_pallet','packing_completed':False,
                'coordinate_frame':INTERNAL_FRAME,'direction_coordinate_frame':INTERNAL_FRAME,
                'context_cache_key':key,'model_parameters_sha256':self.model_fingerprint,
                'placements':[{'box_id':p.box.id,'position':[p.point.x,p.point.y,p.point.z],
                    'original_size':[p.box.length,p.box.width,p.box.height],'orientation':p.orientation.code,
                    'oriented_size':[p.orientation.length,p.orientation.width,p.orientation.height],'order':p.order} for p in placements],
                'motion_verification':report}
            temporary=path.with_suffix('.json.tmp')
            temporary.write_text(json.dumps(payload,ensure_ascii=False,indent=2,default=lambda value:value.tolist()),encoding='utf-8');temporary.replace(path)
        if not hasattr(self,'_verified_pallet_files'):self._verified_pallet_files={}
        self._verified_pallet_files[key]=str(path.resolve())

    def save_pending_report(self,report):
        report['verified_pallet_checkpoints']=list(getattr(self,'_verified_pallet_files',{}).values())
        directory=getattr(self,'diagnostics_dir',None)
        if directory is None:return
        directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
        path=directory/'robot_validation_pending.json';report['diagnostic_file']=str(path.resolve())
        temporary=path.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(report,ensure_ascii=False,indent=2,default=lambda value:value.tolist()),encoding='utf-8');temporary.replace(path)

    def _verify_sequence(self,placements,pallet,approach,*,cancelled=None):
        if cancelled is not None and cancelled():raise InterruptedError('Robot planning cancelled')
        # Pallets are independently presented at the same workcell. Finish one
        # pallet before resetting to the configured state for the next pallet.
        ordered=sorted(placements,key=lambda p:(p.pallet_index,p.order))
        context=hashlib.sha256(json.dumps({'model':self.model_fingerprint,'config':self.config,
            'base_pallet':self.base_pallet.tolist(),'pick':self.pick.tolist(),'initial':self.initial.tolist(),
            'obstacles':self.obstacles,'scale':self.scale,'distance':self.distance,'resolution':self.resolution,
            'path_seconds':self.path_seconds,'acceleration':self.acceleration.tolist(),
            'grasp_rotation':self.grasp_rotation.tolist(),'tcp_offset':self.tcp_offset.tolist()},
            sort_keys=True,default=lambda v:v.tolist()).encode()).hexdigest()
        prefer_top=getattr(self,'prefer_top_placement',False)
        context=hashlib.sha256((context+'short_motion_cartesian_first_v5'+str(getattr(self,'prefer_short_motion',False))+
                               str(approach.outside_side)+str(prefer_top)).encode()).hexdigest()
        options=motion_options(self.config);grasp_config=verifier_grasp_config(self)
        signature=(context,pallet.length,pallet.width,pallet.max_height,approach.open_directions,approach.direction_policy,
            tuple((p.box.id,p.box.length,p.box.width,p.box.height,p.pallet_index,p.point.x,p.point.y,p.point.z,p.orientation.code,p.order,p.orientation.length,p.orientation.width,p.orientation.height) for p in ordered))
        if signature in self.cache:return copy.deepcopy(self.cache[signature])
        self.calls+=1;began=time.monotonic();stages=[];placed=[];active_pallet=None;current=self.initial.copy();failure_operation=None
        directions_by_box=[];previous_geometry=[];side_model=OpenDirectionModel(approach)
        budget=float(self.config.get('box_budget_seconds',self.config.get('sequence_budget_seconds',30.)))
        if not hasattr(self,'prefix_cache'):self.prefix_cache=OrderedDict()
        reused=0;prefix=context;box_began=began
        if not math.isfinite(budget) or budget<=0:raise ValueError('Per-box validation budget must be positive')
        thickness=float(self.config.get('pallet_thickness_m',.02))
        if not math.isfinite(thickness) or thickness<=0:raise ValueError('Pallet thickness must be positive')
        pallet_center=np.eye(4);pallet_center[:3,3]=[pallet.length*self.scale/2,pallet.width*self.scale/2,-thickness/2]
        environment=self.obstacles+[{'id':'pallet','size':[pallet.length*self.scale,pallet.width*self.scale,thickness],'pose':(self.base_pallet@pallet_center).tolist()}]
        def result(status,reason='',box_id=None):
            callback=getattr(self,'log_callback',None)
            if callback:callback(f'机器人验证结果：{status}；箱 {box_id or "全部"}；原因 {reason or "通过当前序列验证"}')
            duration=sum(s['trajectory'][-1]['time_from_start'] for s in stages)
            report={'passed':status=='verified','status':status,'reason':reason,'box_id':box_id,
                'coordinate_frame':INTERNAL_FRAME,'direction_coordinate_frame':INTERNAL_FRAME,
                'tcp_pose_coordinate_frame':'robot_base_right_handed',
                'backend':self.config.get('robot_id','ec66')+'_mujoco_rrt_connect','hardware_verified':False,
                'robot_id':self.config.get('robot_id','ec66'),'robot_name':self.config.get('robot_name','EC66'),
                'tool_definition':self.config.get('tool_definition'),'tool_status':self.config.get('tool_status','not_site_calibrated'),
                'model_parameters_sha256':self.model_fingerprint,'failed_operation':failure_operation,
                'scene_calibration_status':self.config.get('calibration_status','not_measured'),
                'pallet_frame_mapping':getattr(self,'pallet_frame_mapping',None),
                'open_directions':list(approach.open_directions),'direction_selection_policy':approach.direction_policy,
                'directions_by_box':list(directions_by_box),
                'ik_verified':status=='verified','joint_path_verified':status=='verified',
                'collision_geometry':'provided_mesh_convex_hulls',
                'collision_validation':'discrete_smoothed_joint_curves','joint_check_resolution_rad':self.resolution,
                'time_parameterization':'piecewise_quintic_c2','estimated_motion_seconds':duration,
                'trajectory_smoothing':'collision_checked_shortcut_and_c2_quintic',
                'trajectory_velocity_limits_rad_s':self.robot.velocity.tolist(),
                'trajectory_acceleration_limits_rad_s2':self.acceleration.tolist(),
                'motion_options':options,
                'wall_seconds':time.monotonic()-began,'joint_names':self.robot.names,
                'budget_scope':'per_box','box_budget_seconds':budget,'reused_prefix_boxes':reused,
                'collision_acceleration':'conservative_aabb_then_original_narrowphase',
                'collision_statistics':dict(getattr(self.robot,'collision_stats',{})),
                'ik_cache_hits':getattr(self.robot,'ik_cache_hits',0),
                'local_motion_retries':planning_options(self.config)['local_motion_retries'],
                'stages':stages,'final_joints_rad':current.tolist(),
                'assumptions':['No vacuum, payload dynamics or real controller verification',
                    'Each pallet independently starts at the configured robot state',
                    'Incoming box pose follows the configured pick TCP and grasp convention',
                    'Final approach Cartesian waypoints 5mm; joint edges discretely checked; no exact continuous-collision guarantee']}
            if status=='verified' and not getattr(self,'incremental_mode',False):
                if len(self.cache)>=16:self.cache.pop(next(iter(self.cache)))
                self.cache[signature]=copy.deepcopy(report)
            elif status!='verified':
                complete={d['box_id'] for d in directions_by_box}
                report['failure_diagnostics']=copy.deepcopy(getattr(self,'_last_failure_details',{}))
                report['verified_prefix_boxes']=len(complete)
                report['verified_prefix_stages']=[s for s in stages if s['box_id'] in complete]
                report['failure_scene']={'fixed_and_pallet_obstacles':environment,'placed_obstacles':placed,
                    'carrying_box':self.robot.attachment is not None,'current_joints_rad':current.tolist(),
                    'attachment':({'size_m':self.robot.attachment[0].tolist(),'tcp_T_box':self.robot.attachment[1].tolist()} if self.robot.attachment is not None else None),
                    'grasp':copy.deepcopy(getattr(self,'_current_grasp',None)),
                    'pallet':active_pallet+1 if active_pallet is not None else None,
                    'box_placements':[{'id':q.box.id,'position':[q.point.x,q.point.y,q.point.z],
                        'original_size':[q.box.length,q.box.width,q.box.height],'orientation':q.orientation.code,
                        'oriented_size':[q.orientation.length,q.orientation.width,q.orientation.height]} for q in ordered]}
                self.save_pending_report(report)
                if callback and report.get('diagnostic_file'):callback('机器人未完成诊断已保存：'+report['diagnostic_file'])
            return report
        def budget_expired():
            deadline=getattr(self,'incremental_box_deadline',None)
            return time.monotonic()-box_began>=budget or (deadline is not None and time.monotonic()>=deadline)
        def move(name,target,linear=False):
            nonlocal current,failure_operation
            failure_operation=name
            self._last_failure_details={'start_joints_rad':current.tolist(),'target_tcp_pose':target.tolist(),
                'linear':linear,'attempts':[],'original_path':None}
            callback=getattr(self,'log_callback',None)
            if callback:callback(f'机器人验证：箱 {box_number}/{len(ordered)}（{p.box.id}），托盘 {p.pallet_index+1}，动作 {name}')
            def box_cancelled():
                if cancelled is not None and cancelled():return True
                if budget_expired():raise _BoxBudgetExpired()
                return False
            if budget_expired():return 'box_validation_budget_exhausted'
            try:
                path,trajectory,reason,planning_details=self._plan_stage(current,target,linear=linear,cancelled=box_cancelled)
            except _BoxBudgetExpired:return 'box_validation_budget_exhausted'
            except ValueError as exc:return 'trajectory_smoothing_failed:'+str(exc)
            if budget_expired():return 'box_validation_budget_exhausted'
            if path is None:return reason
            samples=[]
            for a,b in zip(trajectory,trajectory[1:]):
                samples.extend(evaluate_segment(a,b,u)[0] for u in np.linspace(0,1,9)[:-1])
            samples.append(np.asarray(trajectory[-1]['positions']))
            stages.append({'box_id':p.box.id,'pallet':p.pallet_index+1,'operation':name,
                'trajectory':trajectory,'target_tcp_pose':target.tolist(),
                'planning_attempts':planning_details['attempts'],
                'path_mode':planning_details['attempts'][-1]['planning'].get('path_kind','cartesian_linear' if linear else 'joint_rrt_connect'),
                'joint_motion_rad':float(sum(np.sum(np.abs(b-a)) for a,b in zip(samples,samples[1:]))),
                'tcp_path_length_m':float(sum(np.linalg.norm(self.robot.fk(b)[:3,3]-self.robot.fk(a)[:3,3]) for a,b in zip(samples,samples[1:]))),
                'path_metrics':'sampled_smoothed_curve',
                'carrying_box':self.robot.attachment is not None})
            current=np.asarray(path[-1]);return ''
        self._live_snapshot=lambda:(result('unverified','job_interrupted',p.box.id),ordered)
        for box_number,p in enumerate(ordered,1):
            if cancelled is not None and cancelled():raise InterruptedError('Robot planning cancelled')
            if p.pallet_index!=active_pallet:
                active_pallet=p.pallet_index;placed=[];previous_geometry=[];current=self.initial.copy()
                prefix=hashlib.sha256(repr((context,pallet.length,pallet.width,pallet.max_height,
                    approach.open_directions,approach.direction_policy)).encode()).hexdigest()
            box_began=time.monotonic()
            self._last_failure_details={}
            self._current_grasp=None
            placement_key=(p.box.id,p.box.length,p.box.width,p.box.height,p.point.x,p.point.y,p.point.z,
                p.orientation.code,p.orientation.length,p.orientation.width,p.orientation.height)
            prefix=hashlib.sha256((prefix+repr(placement_key)+repr(current.tolist())).encode()).hexdigest()
            cached=self.prefix_cache.get(prefix)
            if cached is not None:
                current=cached['q'].copy();placed.append(copy.deepcopy(cached['obstacle']));previous_geometry.append(p)
                restored=copy.deepcopy(cached['stages'])
                for stage in restored:stage['pallet']=p.pallet_index+1
                stages.extend(restored)
                direction=copy.deepcopy(cached['direction']);direction['pallet']=p.pallet_index+1
                directions_by_box.append(direction);self.prefix_cache.move_to_end(prefix);reused+=1
                self.robot.attachment=None;self.robot.set_obstacles(environment+placed)
                callback=getattr(self,'log_callback',None)
                if callback:callback(f'机器人验证：箱 {box_number}/{len(ordered)}（{p.box.id}），复用完整已验证前缀')
                continue
            available=side_model.available_directions(p,previous_geometry)
            if not available:return result('rejected','all_allowed_open_sides_blocked',p.box.id)
            box_stage_start=len(stages)
            self.robot.attachment=None
            size=np.array([p.box.length,p.box.width,p.box.height])*self.scale
            oriented_size=np.array([p.orientation.length,p.orientation.width,p.orientation.height])*self.scale
            grasp=placement_grasp(p,previous_geometry,grasp_config,outside_side=approach.outside_side)
            self._current_grasp=grasp
            box_tcp=np.asarray(grasp['box_T_tcp'])
            center=np.eye(4);center[:3,3]=np.array([p.point.x,p.point.y,p.point.z])*self.scale+oriented_size/2
            angle=math.pi/2 if p.orientation.code=='Z90' else 0.
            rotation=np.array([[math.cos(angle),-math.sin(angle),0],[math.sin(angle),math.cos(angle),0],[0,0,1.]])
            center[:3,:3]=rotation
            surface=self.config.get('pick_surface')
            if surface is not None:
                surface_pose=pose_matrix(surface['pose']);source_pose=surface_pose.copy()
                source_pose[:3,3]+=surface_pose[:3,2]*size[2]/2
                pick=source_pose@box_tcp;pick_direction=surface_pose[:3,2]
            else:
                pick=self.pick;source_pose=pick@np.linalg.inv(box_tcp);pick_direction=np.array([0.,0,1.])
            source={'id':'pick_'+p.box.id,'size':size.tolist(),'pose':source_pose.tolist(),
                'allowed_touch_links':self.config.get('touch_links',['cup_link','link_base'])}
            self.robot.set_obstacles(environment+placed+[source])
            if not self.robot.valid(current):return result('rejected','start_state_in_collision',p.box.id)
            target=self.base_pallet@center@box_tcp
            pre_pick=pick.copy();pre_pick[:3,3]+=pick_direction*self.distance
            for name,pose,linear in [('approach_pick',pre_pick,False),('pick',pick,True)]:
                reason=move(name,pose,linear)
                if reason:return result('unverified',reason,p.box.id)
            self.robot.set_obstacles(environment+placed)
            self.robot.attachment=(size,np.linalg.inv(box_tcp))
            if not self.robot.valid(current):return result('rejected','carried_box_collision_at_pick',p.box.id)
            lift_pose=pick.copy();lift_pose[:3,3]+=np.array([0.,0.,options['pick_lift_m']]) if approach.direction_policy=='preplace_optimized' else pick_direction*self.distance
            reason=move('lift',lift_pose,True)
            if reason:return result('unverified',reason,p.box.id)
            held_state=current.copy();held_stage_count=len(stages);placed_count=len(placed);attempts=[]
            def entry_pose(chosen_direction):
                return placement_entry_pose(target,self.base_pallet,chosen_direction,policy=approach.direction_policy,
                    options=options,distance=self.distance,placement=p,pallet=pallet,scale=self.scale)
            if approach.direction_policy=='preplace_optimized':
                origin=self.robot.fk(held_state)[:3,3]
                routes=[(d,'joint_rrt_optimized') for d in sorted(available,
                    key=lambda d:float(np.linalg.norm(entry_pose(d)[:3,3]-origin)))]
            elif approach.direction_policy=='side_direct_first':
                origin=self.robot.fk(held_state)[:3,3]
                horizontal=sorted((d for d in available if d!='+Z'),key=lambda d:float(np.linalg.norm(entry_pose(d)[:3,3]-origin)))
                routes=[(d,'cartesian_direct') for d in horizontal]+[(d,'joint_rrt') for d in horizontal]
                routes.extend((d,'joint_rrt') for d in available if d=='+Z')
            else:routes=[(d,'joint_rrt') for d in available]
            if prefer_top:
                routes.sort(key=lambda route:route[0]!='+Z')
            best=None;reason='no_valid_preplacement_route'
            for chosen_direction,transfer_mode in routes:
                # Preserve a complete feasible route if the remaining budget
                # cannot afford another full candidate; never publish a prefix.
                if best is not None and budget-(time.monotonic()-box_began)<max(.01,3*self.path_seconds):break
                callback=getattr(self,'log_callback',None)
                if callback:callback(f'机器人验证：箱 {box_number}/{len(ordered)}（{p.box.id}），尝试方向 {chosen_direction}，路径 {transfer_mode}')
                if cancelled is not None and cancelled():raise InterruptedError('Robot planning cancelled')
                current=held_state.copy();del stages[held_stage_count:];del placed[placed_count:]
                self.robot.set_obstacles(environment+placed)
                self.robot.attachment=(size,np.linalg.inv(box_tcp))
                pre_place=entry_pose(chosen_direction)
                if prefer_top and chosen_direction=='+Z':
                    from .robot_transfer import overhead_tcp_height
                    self._top_transfer_height=overhead_tcp_height(placed,self.robot.attachment,
                                                                  self.robot.fk(current),pre_place)
                try:
                    reason=move('transfer',pre_place,transfer_mode=='cartesian_direct')
                finally:
                    self.__dict__.pop('_top_transfer_height',None)
                if not reason:reason=move('place',target,True)
                if not reason:
                    self.robot.attachment=None
                    placed.append({'id':'placed_'+p.box.id,'size':size.tolist(),'pose':(self.base_pallet@center).tolist()})
                    self.robot.set_obstacles(environment+placed)
                    reason=move('retreat',pre_place,True)
                if callback:callback(f'机器人验证：箱 {box_number}/{len(ordered)}（{p.box.id}），方向 {chosen_direction}/{transfer_mode}，'+('通过' if not reason else '未通过：'+reason))
                attempts.append({'open_direction':chosen_direction,'transfer_mode':transfer_mode,'passed':not bool(reason),'reason':reason})
                if not reason:
                    cost=sum(s['trajectory'][-1]['time_from_start'] for s in stages[held_stage_count:])
                    attempts[-1]['estimated_motion_seconds']=cost
                    if best is None or cost<best['cost']:
                        best={'cost':cost,'current':current.copy(),'stages':copy.deepcopy(stages[box_stage_start:]),
                              'obstacle':copy.deepcopy(placed[-1]),'direction':chosen_direction,
                              'mode':transfer_mode,'pre_place':pre_place.copy()}
                    if approach.direction_policy!='preplace_optimized' or getattr(self,'stop_after_first_feasible',False):break
                if time.monotonic()-box_began>=budget:break
            if best is None:return result('unverified',reason,p.box.id)
            current=best['current'];del stages[box_stage_start:];stages.extend(best['stages'])
            del placed[placed_count:];placed.append(best['obstacle']);self.robot.attachment=None;self.robot.set_obstacles(environment+placed)
            chosen_direction=best['direction'];pre_place=best['pre_place'];transfer_mode=best['mode']
            for stage in stages[box_stage_start:]:stage['open_direction']=chosen_direction
            directions_by_box.append({'box_id':p.box.id,'pallet':p.pallet_index+1,
                'open_direction':chosen_direction,'transfer_mode':transfer_mode,'grasp':grasp,
                'entry_tcp_pose':pre_place.tolist(),'attempts':attempts,
                'selection':'lowest_estimated_time_among_complete_checked_candidates' if approach.direction_policy=='preplace_optimized' else 'first_complete_checked_candidate'})
            previous_geometry.append(p)
            self.prefix_cache[prefix]={'q':current.copy(),'obstacle':copy.deepcopy(placed[-1]),
                'stages':copy.deepcopy(stages[box_stage_start:]),'direction':copy.deepcopy(directions_by_box[-1])}
            self.prefix_cache.move_to_end(prefix)
            if len(self.prefix_cache)>max(512,2*len(ordered)):self.prefix_cache.popitem(last=False)
        failure_operation=None
        return result('verified')
