"""Validate a single extension before committing its immutable pose and six motions."""
from copy import deepcopy
from dataclasses import replace
import json
import math
from pathlib import Path
import time
import uuid

from .constraints import EPS
from .models import Placement,Point3D
from .packer import PackingCancelled,check_cancelled
from .robot_approach import anchor_inside_out,executable_sequence
from .robot_progressive import ProgressivePacking,OPERATIONS
from .run_control import PackingTimedOut
from .pallet_coordinates import INTERNAL_FRAME


def same_pose(a,b):
    return (a.box.id,a.pallet_index,a.point,a.orientation,a.order)==(b.box.id,b.pallet_index,b.point,b.orientation,b.order)


class BoxwisePacking(ProgressivePacking):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.current=[];self.index=0;self.native_candidates=0;self.position_attempts=0
        self.run_id=uuid.uuid4().hex

    def candidate_priority(self,point,axis):
        return ((point.x,point.y)[axis],point.z,point.x*point.x+point.y*point.y,point.x,point.y)

    def candidates(self,box,*,constraints=None):
        owner=self.owner;pallet=owner.pallet
        if constraints is None:
            constraints=owner.constraints
        canonical=anchor_inside_out(self.current,pallet,owner.approach.outside_side)
        points={Point3D(0,0,0)}
        for p in canonical:
            points.update((Point3D(p.x2,p.point.y,p.point.z),Point3D(p.point.x,p.y2,p.point.z),Point3D(p.point.x,p.point.y,p.z2)))
        axis=0 if owner.approach.outside_side and owner.approach.outside_side.endswith('X') else 1
        choices=[]
        for orientation in box.orientations():
            available=set(points)
            if not self.current:
                available.update(Point3D(x,y,0) for x in (0,pallet.length-orientation.length) for y in (0,pallet.width-orientation.width))
            for point in available:
                if point.x<-EPS or point.y<-EPS or point.z<-EPS:continue
                p=Placement(box,self.index,point,orientation,len(self.current)+1)
                if p.x2>pallet.length+EPS or p.y2>pallet.width+EPS or p.z2>pallet.max_height+EPS:continue
                choices.append((self.candidate_priority(point,axis),orientation.code,p))
        for _,_,p in sorted(choices,key=lambda entry:(entry[0],entry[1])):
            check_cancelled(self.cancelled)
            candidate=anchor_inside_out([p],pallet,owner.approach.outside_side)[0]
            if constraints.validate(candidate,self.current).feasible:yield candidate

    def commit(self,items,report):
        self._commit_rejection='incomplete_six_operation_commit'
        if not report.get('passed') or len(items)!=len(self.current)+1:return False
        if any(not same_pose(a,b) for a,b in zip(self.current,items[:-1])):return False
        expected=[p.box.id for p in items]
        records=report.get('directions_by_box',[])
        if [d.get('box_id') for d in records]!=expected or any(d.get('pallet')!=self.index+1 for d in records):return False
        stages=report.get('stages',[])
        if self.current and stages[:len(self.current)*6]!=self.reports[self.index].get('stages',[]):
            self._commit_rejection='committed_trajectory_changed';return False
        for p in items:
            actual=[s.get('operation') for s in stages if (s.get('box_id'),s.get('pallet'))==(p.box.id,self.index+1)]
            if tuple(actual)!=OPERATIONS:return False
        added=items[-1]
        if added.box.id in {p.box.id for p in self.kept}:raise RuntimeError('重复提交箱子')
        self.current=list(items)
        self.kept.append(replace(added,order=len(self.kept)+1))
        saved=deepcopy(report)
        if self.index==len(self.reports):self.reports.append(saved)
        else:self.reports[self.index]=saved
        directory=getattr(self.owner.robot_verifier,'diagnostics_dir',None)
        if directory is not None:
            directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
            packet={'schema_version':1,'run_id':self.run_id,'status':'verified_box_commit','coordinate_frame':report.get('coordinate_frame',INTERNAL_FRAME),
                'pallet':self.index+1,'sequence':len(self.kept),'model_parameters_sha256':report.get('model_parameters_sha256'),
                'box':{'id':added.box.id,'original_size':[added.box.length,added.box.width,added.box.height],
                    'position':[added.point.x,added.point.y,added.point.z],'orientation':added.orientation.code},
                'direction':report['directions_by_box'][-1],
                'stages':[s for s in saved['stages'] if s['box_id']==added.box.id]}
            with (directory/'verified_boxes.jsonl').open('a',encoding='utf-8') as handle:
                handle.write(json.dumps(packet,ensure_ascii=False,default=lambda value:value.tolist())+'\n')
        if self.progress:self.progress(len(self.kept),len(self.boxes))
        self.say(f'逐箱固定：托盘 {self.index+1}，箱 {added.box.id} 完整动作已通过；固定第 {len(self.current)} 箱的位置和顺序，累计 {len(self.kept)}/{len(self.boxes)} 箱。')
        self.checkpoint(force=False)
        return True

    def try_box(self,box):
        owner=self.owner;verifier=owner.robot_verifier
        budget=float(verifier.config.get('box_budget_seconds',verifier.config.get('sequence_budget_seconds',30.)))
        if not math.isfinite(budget) or budget<=0:raise ValueError('Per-box validation budget must be positive')
        deadline=time.monotonic()+budget;attempted=0;last=None;last_geometry=None
        verifier.incremental_box_deadline=deadline
        try:
            for candidate in self.candidates(box):
                check_cancelled(self.cancelled)
                if attempted>=4 or time.monotonic()>=deadline:break
                trial=self.current+[candidate];self.position_attempts+=1
                ordered,audit=executable_sequence(trial,owner.pallet,owner.config,owner.approach,self.cancelled)
                if ordered is None:
                    last_geometry=(trial,audit.get('reason','static_sequence_failed'));continue
                # An extension may not reorder or move an already committed box.
                if [p.box.id for p in ordered]!=[p.box.id for p in trial]:
                    last_geometry=(trial,'candidate_would_reorder_committed_boxes');continue
                if any(not same_pose(a,b) for a,b in zip(self.current,ordered[:-1])):
                    last_geometry=(trial,'candidate_would_move_committed_boxes');continue
                attempted+=1;self.native_candidates+=1;self.active=ordered
                self.say(f'逐箱候选：托盘 {self.index+1}，箱 {box.id}，位置 {attempted}/4，姿态 {candidate.orientation.code}；只规划新增箱，前 {len(self.current)} 箱复用已验证轨迹。')
                report=verifier.verify(ordered,owner.pallet,owner.approach,cancelled=self.cancelled)
                if self.commit(ordered,report):self.active=[];return True
                if report.get('passed'):
                    report=dict(report,passed=False,status='unverified',box_id=box.id,reason=self._commit_rejection,failed_operation='commit')
                last=(ordered,report)
                self.say(f'箱 {box.id} 当前候选未通过：{report.get("reason","unknown")}；尝试其他位置或姿态，已固定箱不动。')
        finally:verifier.incremental_box_deadline=None
        if last:
            self.failure(*last);reason=last[1].get('reason','unknown')
        else:
            reason='未找到可追加且不改变已固定顺序的几何/支撑/夹具可行位置'
            if last_geometry:
                failed=dict(self.reports[self.index]) if self.current else {}
                failed.update(passed=False,status='rejected',box_id=box.id,failed_operation='geometry_sequence',reason=last_geometry[1])
                self.failure(last_geometry[0],failed)
        self._last_box_reason=reason;self.active=[]
        return False

    def close_pallet(self):
        if self.current:
            self.owner._sealed_pallet_indices.add(self.index)
            self.say(f'托盘 {self.index+1} 结束并封存 {len(self.current)} 个已验证箱；仅余箱进入下一盘。')
            self.checkpoint()
        self.current=[];self.index=len(self.reports)

    def _interrupted(self,exc):
        self.status='timed_out' if isinstance(exc,PackingTimedOut) else 'cancelled';self.stop_reason=str(exc)
        report=getattr(exc,'motion_report',None);items=getattr(exc,'placements',None) or self.active
        if items:self.failure(items,report,reason=str(exc))
        # Every previous success was already committed; do not append it again.
        self.say('计算已停止搜索，保留此前逐箱提交的位置与完整轨迹并输出部分结果。')

    def run(self):
        owner=self.owner;verifier=owner.robot_verifier;owner._progressive_state=self
        previous={name:getattr(verifier,name,None) for name in ('incremental_mode','stop_after_first_feasible','incremental_box_deadline')}
        verifier.incremental_mode=True;verifier.stop_after_first_feasible=True
        try:
            check_cancelled(self.cancelled)
            if len({b.id for b in self.boxes})!=len(self.boxes):raise ValueError('箱号不可重复')
            if any(not all(math.isfinite(v) for v in (b.length,b.width,b.height,b.weight)) for b in self.boxes):raise ValueError('箱体尺寸/重量必须有限')
            directory=getattr(verifier,'diagnostics_dir',None)
            if directory is not None:
                journal=Path(directory)/'verified_boxes.jsonl'
                if journal.exists():journal.rename(journal.with_name('verified_boxes_previous_'+self.run_id+'.jsonl'))
            if self.progress:self.progress(0,len(self.boxes))
            self.say('逐箱验证并固定：不先生成整盘垛型；每次新增一箱，通过完整抓取—搬运—放置—撤离后立即提交。')
            while True:
                check_cancelled(self.cancelled)
                known={p.box.id for p in self.kept}
                remaining=sorted((b for b in self.boxes if b.id not in known and b.id not in self.reasons),key=lambda b:(-b.volume,b.group,b.id))
                if not remaining:break
                if self.index>=owner.config.max_pallets:self.stop_reason='达到最大托盘数';break
                deferred=[]
                for box in remaining:
                    check_cancelled(self.cancelled)
                    was_empty=not self.current
                    if not self.try_box(box):
                        if was_empty:self.reasons[box.id]='空托盘有界位置/姿态搜索仍未验证通过：'+self._last_box_reason
                        else:deferred.append(box.id)
                if not self.current:break
                self.close_pallet()
                if deferred:self.say(f'{len(deferred)} 箱在当前盘未通过，保持已固定箱不动，改在下一盘继续尝试。')
        except (PackingTimedOut,PackingCancelled,InterruptedError) as exc:self._interrupted(exc)
        finally:
            for name,value in previous.items():
                if value is None:verifier.__dict__.pop(name,None)
                else:setattr(verifier,name,value)
        result=self.finish();self.checkpoint()
        return result

    def diagnostics(self,has_unplaced):
        result=super().diagnostics(has_unplaced)
        result.update(validation_strategy='candidate_box_full_motion_then_immutable_commit',
            packing_decision_unit='single_box',geometry_candidates=self.position_attempts,native_candidates=self.native_candidates,
            box_candidate_limit=4,box_position_budget_scope='shared_per_box_per_pallet')
        return result
