"""Bounded Cartesian transit and scored joint shortcuts; no unchecked motion output."""
import math
import time
import numpy as np


class CostBudgetExpired(TimeoutError):pass


def nearest_equivalent(q,seed,lower,upper):
    """Choose legal 2pi representatives of revolute joints, not blanket angle wrapping."""
    q,seed,lower,upper=map(lambda value:np.asarray(value,dtype=float),(q,seed,lower,upper))
    result=q.copy()
    for i,angle in enumerate(q):
        low=math.ceil((lower[i]-angle)/(2*math.pi)-1e-12)
        high=math.floor((upper[i]-angle)/(2*math.pi)+1e-12)
        if low>high:continue
        turn=int(np.clip(round((seed[i]-angle)/(2*math.pi)),low,high))
        value=angle+turn*2*math.pi
        if lower[i]<=value<=upper[i]:result[i]=value
    return result


def joint_cost(q,seed,velocity):
    change=np.abs(np.asarray(q)-np.asarray(seed));speed=np.maximum(np.asarray(velocity),1e-6)
    return float(np.max(change/speed)+.1*np.sum(change/speed))


def _check(cancelled):
    if cancelled is not None and cancelled():raise InterruptedError('Robot transfer cancelled')


def _rotvec(matrix):
    angle=math.acos(float(np.clip((np.trace(matrix)-1)/2,-1.,1.)))
    skew=np.array([matrix[2,1]-matrix[1,2],matrix[0,2]-matrix[2,0],matrix[1,0]-matrix[0,1]])
    if angle<1e-7:return skew/2
    if math.pi-angle<1e-5:
        values,vectors=np.linalg.eig(matrix);axis=np.real(vectors[:,np.argmin(abs(values-1))])
        return axis/max(np.linalg.norm(axis),1e-12)*angle
    return skew/(2*math.sin(angle))*angle


def cartesian_transit(robot,start,target,valid,*,deadline,resolution,cancelled=None,step=.04):
    start=np.asarray(start,dtype=float);origin=np.asarray(robot.fk(start));target=np.asarray(target)
    rotation=_rotvec(target[:3,:3]@origin[:3,:3].T);angle=float(np.linalg.norm(rotation))
    axis=rotation/angle if angle>1e-12 else np.zeros(3)
    cross=np.array([[0,-axis[2],axis[1]],[axis[2],0,-axis[0]],[-axis[1],axis[0],0]])
    count=max(1,int(math.ceil(np.linalg.norm(target[:3,3]-origin[:3,3])/step)),int(math.ceil(angle/.04)))
    path=[start.tolist()]
    _check(cancelled)
    if not valid(start):return None,'motion_start_state_in_collision'
    for i in range(1,count+1):
        _check(cancelled);remaining=deadline-time.monotonic()
        if remaining<=0:return None,'cartesian_transit_budget_exhausted'
        fraction=i/count;pose=target.copy();pose[:3,3]=origin[:3,3]+fraction*(target[:3,3]-origin[:3,3])
        theta=angle*fraction
        pose[:3,:3]=(np.eye(3)+math.sin(theta)*cross+(1-math.cos(theta))*(cross@cross))@origin[:3,:3]
        q=robot.ik(pose,path[-1],restarts=0,iterations=80,seconds=min(.05,remaining),cancelled=cancelled)
        if q is None:return None,'cartesian_ik_search_failed'
        q=np.asarray(q);a=np.asarray(path[-1])
        if np.max(np.abs(q-a))>.75:return None,'cartesian_joint_jump'
        reached=robot.fk(q)
        if np.linalg.norm(reached[:3,3]-pose[:3,3])>2e-4 or np.linalg.norm(reached[:3,:3]-pose[:3,:3])>1e-3:
            return None,'cartesian_pose_tolerance_failed'
        samples=max(1,int(math.ceil(np.max(np.abs(q-a))/resolution)))
        for t in range(1,samples+1):
            _check(cancelled)
            if time.monotonic()>=deadline:return None,'cartesian_transit_budget_exhausted'
            value=a+(q-a)*t/samples
            if np.any(value<robot.lower) or np.any(value>robot.upper) or not valid(value):return None,'cartesian_joint_edge_collision'
        path.append(q.tolist())
    return path,''


def via_transit(robot,start,target,valid,*,clearance,deadline,resolution,cancelled=None,minimum_height=None):
    origin=robot.fk(start);height=max(origin[2,3],target[2,3])+clearance
    if minimum_height is not None:
        height=max(height,minimum_height)
    up=origin.copy();up[2,3]=height;over=target.copy();over[2,3]=height
    path=[np.asarray(start).tolist()]
    for waypoint in (up,over,target):
        segment,reason=cartesian_transit(robot,path[-1],waypoint,valid,deadline=deadline,resolution=resolution,cancelled=cancelled)
        if segment is None:return None,reason
        path.extend(segment[1:])
    return path,''


def overhead_tcp_height(obstacles,attachment,source,target):
    """Estimate a TCP height that clears the placed boxes with the carried box."""
    if not obstacles:
        return None
    def upper_surface(obstacle):
        pose=np.asarray(obstacle['pose'],dtype=float)
        return pose[2,3]+np.abs(pose[2,:3])@np.asarray(obstacle['size'],dtype=float)/2
    size,tcp_to_box=attachment
    def extent_below_tcp(pose):
        rotation=pose[:3,:3]
        center=rotation@tcp_to_box[:3,3]
        box_rotation=rotation@tcp_to_box[:3,:3]
        return np.abs(box_rotation[2])@size/2-center[2]
    clearance=max(extent_below_tcp(source),extent_below_tcp(target),0.)
    return float(max(upper_surface(o) for o in obstacles)+clearance+.025)


def path_cost(path,robot,*,deadline=None,cancelled=None):
    def check():
        _check(cancelled)
        if deadline is not None and time.monotonic()>=deadline:raise CostBudgetExpired()
    check()
    path=np.asarray(path,dtype=float)
    if len(path)<2:return 0.
    joint=0.
    for a,b in zip(path,path[1:]):
        check();joint+=joint_cost(b,a,robot.velocity)
    check();length=0.;previous=robot.fk(path[0])[:3,3]
    for a,b in zip(path,path[1:]):
        count=max(4,min(64,int(math.ceil(np.max(abs(b-a))/.15))))
        for t in np.linspace(0,1,count+1)[1:]:
            check()
            position=robot.fk(a+(b-a)*t)[:3,3];length+=float(np.linalg.norm(position-previous));previous=position
    return float(joint+length)


def improve_path(path,robot,valid,*,resolution,deadline,cancelled=None,diagnostics=None):
    result=[list(q) for q in path];accepted=0;probes=0
    _check(cancelled)
    for gap in range(len(result)-1,1,-1):
        for i in range(max(0,len(result)-gap)):
            _check(cancelled)
            if time.monotonic()>=deadline or probes>=24:break
            j=min(i+gap,len(result)-1)
            if j<=i+1:continue
            probes+=1;a,b=np.asarray(result[i]),np.asarray(result[j])
            count=max(1,int(math.ceil(np.max(np.abs(b-a))/resolution)));clear=True
            for t in range(1,count+1):
                _check(cancelled)
                if time.monotonic()>=deadline:clear=False;break
                q=a+(b-a)*t/count
                if np.any(q<robot.lower) or np.any(q>robot.upper) or not valid(q):clear=False;break
            if not clear:continue
            try:
                before=path_cost(result[i:j+1],robot,deadline=deadline,cancelled=cancelled)
                after=path_cost([result[i],result[j]],robot,deadline=deadline,cancelled=cancelled)
            except CostBudgetExpired:break
            if time.monotonic()>=deadline:break
            if after<before-1e-8:result=result[:i+1]+result[j:];accepted+=1
        if time.monotonic()>=deadline or probes>=24:break
    if diagnostics is not None:diagnostics.update(probes=probes,accepted_shortcuts=accepted,original_knots=len(path),output_knots=len(result))
    return result


def plan_transfer(verifier,start,target,valid,deadline,rrt,cancelled=None):
    robot=verifier.robot;details=verifier._motion_details
    attempt=getattr(verifier,'_active_motion_attempt',{});seed=attempt.get('number',0)+1
    blocked=attempt.get('blocked_transits',set());probes=[]
    for kind,operation,share in (
        ('cartesian_direct',cartesian_transit,.2),('cartesian_via',via_transit,.2)):
        if kind in blocked:continue
        _check(cancelled)
        minimum_height=getattr(verifier,'_top_transfer_height',None) if kind=='cartesian_via' else None
        probe_time=min(.4,verifier.path_seconds*share)
        if minimum_height is not None:
            probe_time=min(.9,verifier.path_seconds*.35)
        limit=min(deadline,time.monotonic()+probe_time)
        kwargs=dict(deadline=limit,resolution=verifier.resolution,cancelled=cancelled)
        if kind=='cartesian_via':kwargs['clearance']=.10
        if minimum_height is not None:kwargs['minimum_height']=minimum_height
        path,reason=operation(robot,start,target,valid,**kwargs)
        probes.append({'kind':kind,'reason':reason})
        if path is not None:
            details.update(path_kind=kind,transit_probes=probes,ik=dict(getattr(robot,'last_ik_diagnostics',{})))
            return path,''
    details['transit_probes']=probes
    remaining=deadline-time.monotonic()
    if remaining<=0:return None,'path_budget_exhausted'
    goals=attempt.get('goals',[])
    goal=robot.ik(target,start,seconds=remaining*.4,random_seed=seed,prefer_near=True,
                  exclude_solutions=goals,cancelled=cancelled)
    details['ik']=dict(getattr(robot,'last_ik_diagnostics',{}))
    if goal is None:
        goal=next((np.asarray(q) for q in goals if valid(q)),None)
    if goal is None:return None,'ik_'+details['ik'].get('status','search_exhausted')
    if not any(np.allclose(goal,q) for q in goals):goals.append(np.asarray(goal).tolist())
    remaining=deadline-time.monotonic()
    if remaining<=0:return None,'path_budget_exhausted'
    reserve=min(.08,remaining*.1);rrt_details={}
    path=rrt(start,goal,robot.lower,robot.upper,valid,seconds=max(.001,remaining-reserve),
             resolution=verifier.resolution,seed=seed,cancelled=cancelled,diagnostics=rrt_details)
    details.update(rrt=rrt_details,path_kind='joint_rrt_shortened')
    if path is None:return None,'path_budget_exhausted' if rrt_details.get('status')=='budget_exhausted' else 'rrt_search_exhausted'
    optimization={}
    path=improve_path(path,robot,valid,resolution=verifier.resolution,
        deadline=min(deadline,time.monotonic()+reserve),cancelled=cancelled,diagnostics=optimization)
    details['route_optimization']=optimization
    return path,''
