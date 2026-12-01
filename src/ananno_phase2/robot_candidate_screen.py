"""Incremental endpoint evidence, never a complete-motion certificate."""
import math
import time
import numpy as np
from .packer import check_cancelled
from .robot_grasp import placement_grasp,verifier_grasp_config
from .robot_motion import motion_options,placement_entry_pose
from .robot_approach import OpenDirectionModel
from .ec66_model import pose_matrix


def screen_candidate(v,current,p,pallet,approach,*,cancelled=None,deadline=None,seed=None):
    approach=approach.calculation_config()
    deadline=min(deadline if deadline is not None else float('inf'),time.monotonic()+float(v.config.get('screen_budget_seconds',1.)))
    robot=v.robot;old_obstacles=robot.obstacles;old_attachment=robot.attachment
    evidence=dict(status='unknown',score=0.,requires_full_validation=True,joint_path_verified=False)
    try:
        check_cancelled(cancelled)
        if time.monotonic()>=deadline:return evidence
        scale=v.scale;cfg=verifier_grasp_config(v)
        size=np.array([p.box.length,p.box.width,p.box.height])*scale
        oriented=np.array([p.orientation.length,p.orientation.width,p.orientation.height])*scale
        grasp=placement_grasp(p,current,cfg,outside_side=approach.outside_side)
        box_tcp=np.asarray(grasp['box_T_tcp'])
        center=np.eye(4);center[:3,3]=np.array([p.point.x,p.point.y,p.point.z])*scale+oriented/2
        angle=math.pi/2 if p.orientation.code=='Z90' else 0.
        center[:3,:3]=[[math.cos(angle),-math.sin(angle),0],[math.sin(angle),math.cos(angle),0],[0,0,1]]
        target=v.base_pallet@center@box_tcp
        radius=getattr(robot,'kinematic_reach_bound_m',None)
        if radius is not None and np.linalg.norm(target[:3,3])>radius+1e-6:
            return dict(evidence,status='rejected',reason='outside_conservative_workspace',score=-1.)
        thickness=float(v.config.get('pallet_thickness_m',.02));base=np.eye(4)
        base[:3,3]=[pallet.length*scale/2,pallet.width*scale/2,-thickness/2]
        obstacles=list(v.obstacles)+[dict(id='pallet',size=[pallet.length*scale,pallet.width*scale,thickness],pose=(v.base_pallet@base).tolist())]
        for q in current:
            qpose=np.eye(4);qs=np.array([q.orientation.length,q.orientation.width,q.orientation.height])*scale
            qpose[:3,3]=np.array([q.point.x,q.point.y,q.point.z])*scale+qs/2
            # Same OBB orientation and original dimensions as the motion verifier.
            a=math.pi/2 if q.orientation.code=='Z90' else 0.
            qpose[:3,:3]=[[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]]
            obstacles.append(dict(id='placed_'+q.box.id,size=[q.box.length*scale,q.box.width*scale,q.box.height*scale],pose=(v.base_pallet@qpose).tolist()))
        surface=v.config.get('pick_surface')
        if surface:
            source=pose_matrix(surface['pose']).copy();source[:3,3]+=source[:3,2]*size[2]/2
            pick=source@box_tcp
        else:pick=v.pick;source=pick@np.linalg.inv(box_tcp)
        robot.attachment=None
        robot.set_obstacles(obstacles+[dict(id='pick_'+p.box.id,size=size.tolist(),pose=source.tolist(),
            allowed_touch_links=list(getattr(robot,'touch_links',v.config.get('touch_links',[]))))])
        seed=np.asarray(v.initial if seed is None else seed)
        def solve(pose,start):
            check_cancelled(cancelled)
            left=deadline-time.monotonic()
            if left<=0:return None
            return robot.ik(pose,start,restarts=0,iterations=40,seconds=min(.04,left))
        pick_q=solve(pick,seed)
        robot.set_obstacles(obstacles);robot.attachment=(size,np.linalg.inv(box_tcp))
        target_q=solve(target,pick_q if pick_q is not None else seed)
        pre_clear=0
        if target_q is not None:
            options=motion_options(v.config)
            for direction in OpenDirectionModel(approach).available_directions(p,current):
                pre=placement_entry_pose(target,v.base_pallet,direction,policy=approach.direction_policy,
                    options=options,distance=getattr(v,'distance',float(v.config.get('approach_distance_m',.05))),
                    placement=p,pallet=pallet,scale=scale)
                q=solve(pre,target_q)
                if q is not None:pre_clear+=1;break
                if time.monotonic()>=deadline:break
        evidence.update(score=float(pick_q is not None)+float(target_q is not None)+pre_clear,
            grasp=grasp,pick_endpoint_found=pick_q is not None,target_endpoint_found=target_q is not None,
            preplacement_endpoint_found=bool(pre_clear))
        if pick_q is not None and target_q is not None and pre_clear:evidence['status']='endpoint_clear'
        return evidence
    finally:
        robot.attachment=None
        robot.set_obstacles(old_obstacles)
        robot.attachment=old_attachment
