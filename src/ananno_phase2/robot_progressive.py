"""Bounded first-result packing: verified pallets are immutable, failures stay visible."""
from collections import Counter
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path

from .constraints import EPS
from .models import PackingResult,Placement,Point3D,UnplacedItem
from .packer import PackingCancelled,check_cancelled
from .run_control import PackingTimedOut,RobotPlanningIncomplete
from .robot_approach import anchor_inside_out,executable_sequence

OPERATIONS=('approach_pick','pick','lift','transfer','place','retreat')


def verified_prefix(ordered,report,pallet,config,approach):
    """Only contiguous complete six-operation boxes may become a retained pallet."""
    # A rejected native report can be returned beside the original EP order.
    # Match the deterministic execution order used for the actual motion checks.
    ordered,_=executable_sequence(ordered,pallet,config,approach)
    if ordered is None:return [],None
    prefix=[];stages=report.get('verified_prefix_stages',report.get('stages',[]))
    for p,record in zip(ordered,report.get('directions_by_box',[])):
        if (record.get('box_id'),record.get('pallet'))!=(p.box.id,p.pallet_index+1):break
        actual=[s.get('operation') for s in stages if (s.get('box_id'),s.get('pallet'))==(p.box.id,p.pallet_index+1)]
        if tuple(actual)!=OPERATIONS:break
        prefix.append(p)
    if not prefix:return [],None
    checked,audit=executable_sequence(prefix,pallet,config,approach)
    if checked is None or [p.box.id for p in checked]!=[p.box.id for p in prefix]:return [],None
    from .robot_execution_constraints import RobotExecutionConstraintSet
    if not RobotExecutionConstraintSet(pallet,config).validate_pallet(prefix).feasible:return [],None
    ids={p.box.id for p in prefix};trimmed=deepcopy(report)
    trimmed['stages']=[deepcopy(s) for s in stages if s['box_id'] in ids]
    trimmed['directions_by_box']=deepcopy(report['directions_by_box'][:len(prefix)])
    trimmed.update(passed=True,status='verified',reason='',box_id=None,failed_operation=None,
        ik_verified=True,joint_path_verified=True,verified_prefix_boxes=len(prefix),
        scope='retained_complete_prefix',hardware_verified=False)
    trimmed.pop('failure_scene',None);trimmed.pop('failure_diagnostics',None)
    trimmed['estimated_motion_seconds']=sum(s['trajectory'][-1]['time_from_start'] for s in trimmed['stages'])
    if trimmed['stages']:trimmed['final_joints_rad']=trimmed['stages'][-1]['trajectory'][-1]['positions']
    return prefix,trimmed


class ProgressivePacking:
    def __init__(self,owner,boxes,progress=None,cancelled=None,log=None):
        self.owner=owner;self.boxes=list(boxes);self.progress=progress;self.cancelled=cancelled;self.log=log
        self.kept=[];self.reports=[];self.failures=[];self.reasons={};self.attempts=Counter()
        self.status='completed';self.stop_reason='';self.phase1={};self.active=[]

    def say(self,message):
        if self.log:self.log(message)

    def accept(self,items,report,source=''):
        if not items:return
        if not report or not report.get('passed'):raise ValueError('Cannot retain an unverified pallet')
        existing={p.box.id for p in self.kept}
        if existing.intersection(p.box.id for p in items):raise RuntimeError('Duplicate retained box')
        index=len(self.reports);offset=len(self.kept)
        self.kept.extend(replace(p,pallet_index=index,order=offset+i+1) for i,p in enumerate(items))
        report=deepcopy(report)
        for key in ('stages','verified_prefix_stages','directions_by_box'):
            for record in report.get(key,[]):record['pallet']=index+1
        self.reports.append(report)
        self.owner._sealed_pallet_indices.add(index)
        if self.progress:self.progress(len(self.kept),len(self.boxes))
        self.say(f'逐盘保留：托盘 {index+1} 已验证并封存 {len(items)} 箱；后续仅安排余箱，不再改变本盘。')
        self.checkpoint()

    def checkpoint(self,force=True):
        import time
        if not force and time.monotonic()-getattr(self,'_last_checkpoint',0.)<5.:return
        directory=getattr(self.owner.robot_verifier,'diagnostics_dir',None)
        if directory is not None:
            from .io import write_packing_plan_json
            from .pallet_coordinates import public_document
            remaining=[UnplacedItem(b,'计算进行中：尚未验证/分配') for b in self.boxes if b.id not in {p.box.id for p in self.kept}]
            doc=write_packing_plan_json(None,PackingResult(self.kept,remaining,self.owner.pallet))
            doc.update(packing_completed=False,completion_status='partial',algorithm='已验证装箱检查点（计算中）',
                       robot_diagnostics=self.diagnostics(True))
            target=Path(directory)/'current_partial_plan.json';target.parent.mkdir(parents=True,exist_ok=True)
            temp=target.with_suffix('.json.tmp');temp.write_text(json.dumps(public_document(doc),ensure_ascii=False,indent=2),encoding='utf-8');temp.replace(target)
            self._last_checkpoint=time.monotonic()

    def failure(self,items,report,reason=None):
        report=report or {};reason=reason or report.get('reason','unknown')
        failed=report.get('box_id');prefix_ids={d['box_id'] for d in report.get('directions_by_box',[])}
        record={'attempt':len(self.failures)+1,'source_pallet':items[0].pallet_index+1 if items else None,
                'box_id':failed,'operation':report.get('failed_operation'),'reason':reason,
                'verified_prefix_boxes':len(prefix_ids),'box_count':len(items)}
        directory=getattr(self.owner.robot_verifier,'diagnostics_dir',None)
        if directory is not None and items:
            from .io import write_packing_plan_json
            from .pallet_coordinates import public_document
            # Static diagnostic only: never put unchecked boxes in executable output.
            doc=write_packing_plan_json(None,PackingResult([replace(p,pallet_index=0,order=i+1) for i,p in enumerate(items)],[],self.owner.pallet))
            doc.update(packing_completed=False,completion_status='diagnostic',diagnostic_only=True,
                       diagnostic_failure=record.copy(),algorithm='失败垛型诊断（包含未验证箱子，不可执行）')
            doc['pallets'][0]['diagnostic_only']=True
            for item in doc['pallets'][0]['packed_items']:
                item['validation_status']='failed' if item['id']==failed else 'verified_prefix' if item['id'] in prefix_ids else 'not_verified'
                if item['id']==failed:doc['pallets'][0]['diagnostic_step']=item['sequence']
            doc['robot_diagnostics']={'ik_verified':False,'joint_trajectory_verified':False,
                'failure_details':report.get('failure_diagnostics',{}),'diagnostic_only':True}
            file=f'failed_layout_{len(self.failures)+1:03d}.json';target=Path(directory)/file
            target.parent.mkdir(parents=True,exist_ok=True)
            target.write_text(json.dumps(public_document(doc),ensure_ascii=False,indent=2),encoding='utf-8')
            record['file']=file
        self.failures.append(record)

    def candidate(self,boxes,index):
        """Single-pallet EP heuristic; unfilled space is allowed, no shipment-wide GA."""
        owner=self.owner;placed=[];points={Point3D(0,0,0)}
        for box in sorted(boxes,key=lambda b:(-b.volume,b.group,b.id)):
            check_cancelled(self.cancelled);accepted=None
            for point in sorted(points,key=lambda p:(p.z,p.x*p.x+p.y*p.y,p.x,p.y)):
                check_cancelled(self.cancelled)
                for orientation in box.orientations():
                    p=Placement(box,index,point,orientation,len(placed)+1)
                    if owner.constraints.validate(p,placed).feasible:accepted=p;break
                if accepted:break
            if accepted is None:continue
            placed.append(accepted);points.discard(accepted.point)
            points.update((Point3D(accepted.x2,accepted.point.y,accepted.point.z),
                Point3D(accepted.point.x,accepted.y2,accepted.point.z),Point3D(accepted.point.x,accepted.point.y,accepted.z2)))
            points={p for p in points if p.x<owner.pallet.length-EPS and p.y<owner.pallet.width-EPS and p.z<owner.pallet.max_height-EPS}
        return anchor_inside_out(placed,owner.pallet,owner.approach.outside_side)

    def defer(self,items,motion):
        self.failure(items,motion)
        prefix,confirmed=verified_prefix(items,motion,self.owner.pallet,self.owner.config,self.owner.approach)
        if prefix:self.accept(prefix,confirmed,'phase2_prefix')
        safe={p.box.id for p in prefix};remaining=[p.box.id for p in items if p.box.id not in safe]
        failed=motion.get('box_id')
        if failed not in remaining:failed=next(iter(remaining),None)
        if failed:
            self.attempts[failed]+=1
            if self.attempts[failed]>=2:
                self.reasons[failed]='两次独立余箱分配仍未通过：'+str(motion.get('reason','unknown'))
                self.say(f'箱 {failed} 转入未装箱清单，停止反复尝试；原因 {motion.get("reason","unknown")}。')

    def _interrupted(self,exc):
        report=getattr(exc,'motion_report',None)
        items=getattr(exc,'placements',None) or self.active
        if items:
            self.failure(items,report,reason=str(exc))
            prefix,confirmed=verified_prefix(items,report or {},self.owner.pallet,self.owner.config,self.owner.approach)
            if prefix:self.accept(prefix,confirmed,'interrupted')
        self.status='timed_out' if isinstance(exc,PackingTimedOut) else 'cancelled'
        self.stop_reason=str(exc)

    def run(self):
        from .robot_pipeline import _validated_sequence
        owner=self.owner;owner._progressive_state=self
        verifier=owner.robot_verifier;old_first=getattr(verifier,'stop_after_first_feasible',False)
        verifier.stop_after_first_feasible=True
        try:
            check_cancelled(self.cancelled)
            if len({b.id for b in self.boxes})!=len(self.boxes):raise ValueError('箱号不可重复')
            if self.progress:self.progress(0,len(self.boxes))
            self.say('逐盘保留模式：先获得完整可执行结果；每箱采用首条完整验证路径，允许不满盘。')
            phase1=owner._make_layer_builder(cancelled=self.cancelled,log=self.log).build(self.boxes)
            self.phase1=phase1.diagnostics
            # Builders without callbacks (e.g. legacy/custom implementations) need explicit verification.
            known={p.box.id for p in self.kept}
            for index in sorted({p.pallet_index for p in phase1.placements}):
                items=[p for p in phase1.placements if p.pallet_index==index and p.box.id not in known]
                if items:
                    self.active=items
                    ordered,audit,motion=_validated_sequence(items,owner.pallet,owner.config,owner.approach,verifier,self.cancelled)
                    if ordered is not None:self.accept(ordered,motion,'phase1')
            while True:
                check_cancelled(self.cancelled)
                kept_ids={p.box.id for p in self.kept}
                residual=[b for b in self.boxes if b.id not in kept_ids and b.id not in self.reasons]
                if not residual:break
                if len(self.reports)>=owner.config.max_pallets:
                    self.stop_reason='达到最大托盘数';break
                self.active=self.candidate(residual,len(self.reports))
                if not self.active:
                    for box in residual:self.reasons[box.id]='空托盘未找到满足几何、支撑或夹具约束的位置'
                    break
                self.say(f'逐盘分配：托盘 {len(self.reports)+1}，候选 {len(self.active)} 箱，未分配 {len(residual)} 箱。')
                try:
                    ordered,audit,motion=_validated_sequence(self.active,owner.pallet,owner.config,owner.approach,verifier,self.cancelled)
                except RobotPlanningIncomplete as problem:
                    motion=problem.motion_report or {};self.active=problem.placements or self.active
                    self.defer(self.active,motion)
                    continue
                if ordered is None:
                    if motion is not None:
                        self.defer(self.active,motion)
                        continue
                    self.failure(self.active,motion,audit.get('reason','sequence_failed'))
                    # Unknown static ordering is bounded as well; do not loop over an unchanged candidate.
                    for p in self.active:self.reasons[p.box.id]='候选顺序/静态约束未通过：'+audit.get('reason','unknown')
                    continue
                self.accept(ordered,motion,'phase2');self.active=[]
        except (PackingTimedOut,PackingCancelled,InterruptedError) as exc:
            self._interrupted(exc)
        finally:verifier.stop_after_first_feasible=old_first
        return self.finish()

    def requires_final_pattern(self,index):
        return True

    def finish(self):
        owner=self.owner;ids={p.box.id for p in self.kept}
        if len(ids)!=len(self.kept) or not ids.issubset({b.id for b in self.boxes}):raise RuntimeError('逐盘箱数守恒失败')
        from .robot_execution_constraints import RobotExecutionConstraintSet
        constraints=RobotExecutionConstraintSet(owner.pallet,owner.config)
        for index in range(len(self.reports)):
            if not constraints.validate_pallet([p for p in self.kept if p.pallet_index==index],
                    require_pattern=self.requires_final_pattern(index)).feasible:
                raise RuntimeError('已保留托盘最终静态复核未通过')
        unplaced=[UnplacedItem(b,self.reasons.get(b.id,self.stop_reason or '本次未验证完成，未计入已装箱')) for b in self.boxes if b.id not in ids]
        if unplaced and self.status=='completed':self.status='partial'
        owner.completion_status=self.status
        owner.diagnostics={'config':owner.config.to_dict(),'phase1':self.phase1,'ga_attempts':[],
                           'all_hard_constraints_pass':not unplaced,'residual_box_count':len(unplaced)}
        owner.robot_diagnostics=self.diagnostics(bool(unplaced))
        self.say(f'逐盘结果：已验证保留 {len(self.kept)}/{len(self.boxes)} 箱、{len(self.reports)} 盘；余箱 {len(unplaced)} 箱；状态 {self.status}。')
        return PackingResult(self.kept,unplaced,owner.pallet)

    def diagnostics(self,has_unplaced):
        owner=self.owner
        combined=dict(self.reports[-1]) if self.reports else {'passed':True,'status':'verified','assumptions':[]}
        combined.update(stages=[s for r in self.reports for s in r.get('stages',[])],
            directions_by_box=[d for r in self.reports for d in r.get('directions_by_box',[])],
            passed=True,status='verified',scope='verified_placed_subset',
            estimated_motion_seconds=sum(r.get('estimated_motion_seconds',0.) for r in self.reports))
        combined.pop('verified_prefix_stages',None)
        combined['validation_pallet_order']=list(range(1,len(self.reports)+1))
        result={'packing_completed':not has_unplaced and self.status=='completed','completion_status':'partial' if has_unplaced and self.status=='completed' else self.status,
            'verified_subset_only':has_unplaced,'ik_verified':bool(self.kept),'joint_trajectory_verified':bool(self.kept),
            'validation_strategy':'freeze_verified_pallets_then_allocate_residuals',
            'motion_verification':combined,'failure_layouts':self.failures,
            'stop_reason':self.stop_reason,'sealed_pallet_count':len(self.reports),
            'robot_id':getattr(owner.robot_verifier,'config',{}).get('robot_id','unknown'),
            'assumptions':['Each pallet is independently presented at the configured workcell',
                'First fully verified motion per box; no global packing or path optimality claim',
                'Unverified boxes only occur in unplaced_items and separate diagnostic layouts']}
        directory=getattr(owner.robot_verifier,'diagnostics_dir',None)
        if directory is not None and (Path(directory)/'robot_scene_snapshot.json').exists():result['scene_snapshot']='robot_scene_snapshot.json'
        return result
