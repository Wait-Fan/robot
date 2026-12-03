"""Report 3.2-3.5: screen, rank, Top-K motion, lookahead, bounded rollback."""
from collections import Counter
from copy import deepcopy
from dataclasses import replace
from itertools import chain,islice,zip_longest
import json
import math
from pathlib import Path
import time

from .constraints import aabb_overlap
from .packer import check_cancelled,PackingCancelled
from .paper_layers import PaperLayerBuilder
from .run_control import PackingTimedOut
from .robot_boxwise import BoxwisePacking,same_pose
from .robot_execution_constraints import RobotExecutionConstraintSet,pattern_connected
from .robot_progressive import OPERATIONS
from .robot_approach import anchor_inside_out,OpenDirectionModel,row_priority
from .report_search import search_options,box_class,representatives,pose_key,trajectory_cost


class ReportGuidedPacking(BoxwisePacking):
    # Additional layout search is useful well before a pallet is nearly full.
    REPAIR_FILL_THRESHOLD = .70
    MAX_REPAIR_ROUNDS = 2

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.options=search_options(self.owner.robot_verifier.config)
        self.search_counts=Counter();self.tried=set();self.history=[];self.backtracks=0
        self.repair_tried=set()
        self._ahead_cache={};self._last_reason='有界候选尚未验证完成';self.best_pallet=None
        self.repair_rounds=0
        self.draft=[]
        self.draft_pallets=set()
        self.deferred_draft_slots=set()
        self.unconnected_result_pallets=[]

    def candidate_priority(self,point,axis):
        return point.z,(point.x,point.y)[axis],(point.y,point.x)[axis]

    def layout_priority(self,placement):
        along = placement.point.y if (self.owner.approach.outside_side or '').endswith('X') else placement.point.x
        return tuple(round(value,9) for value in (*row_priority(placement,self.owner.approach),along))

    def sequence(self,items):
        ordered=[replace(p,order=i) for i,p in enumerate(sorted(items,key=self.layout_priority),1)]
        placed=[]
        for p in ordered:
            check_cancelled(self.cancelled)
            if self.validate_append(p,placed) is None:
                return None,{'passed':False,'reason':'layer_row_order_constraints_failed'}
            placed.append(p)
        return ordered,{'passed':True}

    def requires_final_pattern(self,index):
        # Connectedness is checked on the whole draft. A retained prefix may
        # still have gaps while satisfying physical support and stability.
        return index not in self.draft_pallets

    def finish(self):
        self.unconnected_result_pallets=[
            index+1 for index in sorted(self.draft_pallets)
            if not pattern_connected([p for p in self.kept if p.pallet_index==index],self.owner.pallet)
        ]
        result=super().finish()
        if self.unconnected_result_pallets:
            self.owner.diagnostics['all_hard_constraints_pass']=False
            self.say('角点对齐未补齐的托盘：'+', '.join(map(str,self.unconnected_result_pallets))+
                     '；保留通过物理约束和完整路径验证的箱位。')
        return result

    def prepare_draft(self,remaining):
        self.deferred_draft_slots.clear()
        pallet=self.owner.pallet
        config=replace(self.owner.config,max_pallets=1)
        proposal=PaperLayerBuilder(pallet,config,cancelled=self.cancelled).build(remaining)
        anchored=anchor_inside_out(proposal.placements,pallet,self.owner.approach.outside_side)
        items=[replace(p,pallet_index=self.index) for p in anchored]
        items=[replace(p,order=i) for i,p in enumerate(sorted(items,key=self.layout_priority),1)]
        self.draft=items if items and pattern_connected(items,pallet,self.cancelled) else []
        if self.draft:
            self.draft_pallets.add(self.index)
            self.search_counts['draft_pallets']+=1
            volume=sum(p.box.volume for p in self.draft)
            self.say(f'托盘 {self.index+1} 整层草案 {len(self.draft)} 箱，预计填充率 {volume/pallet.volume:.1%}，开始逐箱验证。')

    def pending_draft(self,remaining):
        ids={box.id for box in remaining}
        return [p for p in self.draft if p.box.id in ids]

    def append_in_order(self,candidate):
        candidate=replace(candidate,order=len(self.current)+1)
        if self.current and self.layout_priority(candidate)<self.layout_priority(self.current[-1]):
            return None
        return self.validate_append(candidate,self.current)

    def validate_append(self,candidate,placed):
        if not self.owner.constraints.validate(candidate,placed,check_pattern=False).feasible:
            return None
        if not OpenDirectionModel(self.owner.approach).available_directions(candidate,placed):
            return None
        if not self.draft and not pattern_connected(placed+[candidate],self.owner.pallet,self.cancelled):
            return None
        return candidate if self.owner.constraints.stability(placed+[candidate])['feasible'] else None

    def ready_draft_positions(self,pending,state):
        for slot in pending:
            check_cancelled(self.cancelled)
            key=pose_key(slot)
            if key in self.deferred_draft_slots or (state,key) in self.tried:
                continue
            candidate=self.append_in_order(slot)
            if candidate is not None:
                yield candidate

    def state_key(self):
        report=self.reports[self.index] if self.current else {}
        joints=report.get('final_joints_rad')
        if joints is None:joints=(report.get('stages') or [{}])[-1].get('trajectory',[{}])[-1].get('positions',[])
        return (self.index,tuple((p.box.id,p.point,p.orientation) for p in self.current),tuple(joints))

    def legal(self,box,limit):
        for p in self.candidates(box):
            check_cancelled(self.cancelled)
            candidate=self.append_in_order(p)
            if candidate is None:continue
            yield candidate
            limit-=1
            if limit<=0:return

    def future_score(self,candidate,remaining):
        """Cheap finite tree: future EP, large-box space and open-side retention."""
        previous=self.current
        try:
            self.current=previous+[candidate]
            rest=[b for b in remaining if b.id!=candidate.box.id]
            return self._future(rest,self.options['lookahead_depth'])
        finally:self.current=previous

    def _future(self,remaining,depth):
        if not remaining or depth<=0:return (0.,0,0)
        signature=(tuple(pose_key(p) for p in self.current),tuple((box_class(g[0]),len(g)) for g in representatives(remaining)),depth)
        if signature in self._ahead_cache:return self._ahead_cache[signature]
        width=self.options['lookahead_width'];sides=0;branches=[]
        model=OpenDirectionModel(self.owner.approach)
        for group in representatives(remaining)[:width]:
            check_cancelled(self.cancelled)
            choices=list(self.legal(group[0],width))
            if choices:
                sides+=sum(len(model.available_directions(p,self.current)) for p in choices)
                branches.extend(choices[:1])
        best_volume=0.
        for p in branches[:width]:
            previous=self.current;self.current=previous+[p]
            try:
                future_volume=self._future([b for b in remaining if b.id!=p.box.id],depth-1)[0]
                best_volume=max(best_volume,p.box.volume+future_volume)
            finally:self.current=previous
        result=(best_volume,len(branches),sides)
        self._ahead_cache[signature]=result
        return result

    def pool(self,remaining):
        state=self.state_key();groups=representatives(remaining);limit=self.options['candidate_pool_limit']
        # Round-robin retains alternative box types before extra positions.
        streams=[iter(self.legal(group[0],min(4,limit))) for group in groups]
        choices=[]
        while streams and len(choices)<limit:
            again=[]
            for stream in streams:
                try:p=next(stream)
                except StopIteration:continue
                again.append(stream)
                key=pose_key(p)
                if key not in self.deferred_draft_slots and (state,key) not in self.tried:choices.append(p)
                else:self.search_counts['equivalent_candidates_reused']+=1
                if len(choices)>=limit:break
            streams=again
        self.search_counts['geometry_candidates']+=len(choices)
        return choices

    def complete(self,items,report,stable_prefix=True):
        if not report.get('passed'):return False
        if [d.get('box_id') for d in report.get('directions_by_box',[])]!=[p.box.id for p in items]:return False
        if any(d.get('pallet')!=self.index+1 for d in report['directions_by_box']):return False
        stages=report.get('stages',[])
        for p in items:
            if tuple(s.get('operation') for s in stages if (s.get('box_id'),s.get('pallet'))==(p.box.id,self.index+1))!=OPERATIONS:return False
        return not (stable_prefix and self.current and stages[:len(self.current)*6]!=self.reports[self.index].get('stages',[]))

    def decide(self,remaining):
        state=self.state_key()
        pending=self.pending_draft(remaining)
        preferred=next(self.ready_draft_positions(pending,state),None)
        if preferred is None:
            return self.decide_from_pool(remaining,self.pool(remaining),state,pending=pending)
        self.search_counts['geometry_candidates']+=1
        deadline=time.monotonic()+self.options['decision_seconds']
        self.say(f'按草案验证：托盘 {self.index+1}，箱 {preferred.box.id}，放置高度 {preferred.point.z:g}。')
        tried_before=self.native_candidates
        if self.decide_from_pool(remaining,[preferred],state,from_draft=True,
                                 deadline=time.monotonic()+.67*self.options['decision_seconds']):
            return True
        self.search_counts['draft_feedback_rounds']+=1
        preferred_key=pose_key(preferred)
        if (state,preferred_key) in self.tried:
            self.deferred_draft_slots.add(preferred_key)
        self.say(f'箱 {preferred.box.id} 草案位置暂缓，先验证其他箱位，封盘前可按新顺序复查。')
        # A single-choice round may still open one recovery trial. Both
        # rounds use the same remaining decision time.
        remaining_slots=max(1,self.options['top_k']-(self.native_candidates-tried_before))
        alternatives=[]
        seen={preferred_key}
        for candidate in self.ready_draft_positions(pending,state):
            key=pose_key(candidate)
            if key not in seen:
                alternatives.append(candidate)
                seen.add(key)
            if len(alternatives)>=remaining_slots:
                break
        self.search_counts['geometry_candidates']+=len(alternatives)
        choices=list(islice(chain(alternatives,(p for p in self.pool(remaining) if pose_key(p) not in seen)),
                            self.options['candidate_pool_limit']))
        return self.decide_from_pool(remaining,choices,state,pending=pending,
                                     deadline=deadline,top_k=remaining_slots)

    def decide_from_pool(self,remaining,choices,state,*,pending=(),deadline=None,top_k=None,from_draft=False):
        verifier=self.owner.robot_verifier
        if not choices:return False
        self._ahead_cache={}
        def layout_key(p):
            # A substitute should leave the other reserved cells usable.
            occupied=sum(slot.box.volume for slot in pending
                         if slot.box.id!=p.box.id and aabb_overlap(slot,p))
            height,row,along=self.layout_priority(p)
            return height,row,occupied,along
        layout_keys={(p.box.id,p.point,p.orientation):layout_key(p) for p in choices}
        def priority(p):
            return layout_keys[p.box.id,p.point,p.orientation]
        ranked=[]
        for p in choices:
            ahead=(0.,0,0) if from_draft else self.future_score(p,remaining)
            ranked.append((p,ahead,{'status':'unknown','score':0.}))
        ranked.sort(key=lambda r:(priority(r[0]),tuple(-v for v in r[1]),-r[0].box.volume))
        screen_deadline=time.monotonic()+float(verifier.config.get('screen_budget_seconds',1.))
        if deadline is not None:
            screen_deadline=min(screen_deadline,deadline)
        for i,(p,ahead,_) in enumerate(ranked[:self.options['candidate_screen_limit']] if getattr(verifier,'tiered_validation',True) else []):
            check_cancelled(self.cancelled)
            if time.monotonic()>=screen_deadline:break
            screening=verifier.screen_candidate(self.current,p,self.owner.pallet,self.owner.approach,
                cancelled=self.cancelled,deadline=screen_deadline,seed=state[2] if len(state[2])==6 else None)
            ranked[i]=(p,ahead,screening);self.search_counts['screened_candidates']+=1
            if screening.get('status')=='rejected':self.tried.add((state,pose_key(p)))
        ranked=[r for r in ranked if r[2].get('status')!='rejected']
        ranked.sort(key=lambda r:(priority(r[0]),-r[2].get('score',0.),tuple(-v for v in r[1]),-r[0].box.volume))
        top=ranked[:self.options['top_k'] if top_k is None else top_k]
        self.say(f'分层候选：托盘 {self.index+1}，已固定 {len(self.current)} 箱；几何候选 {len(choices)}，仅 Top-{len(top)} 进入完整路径验证；同类箱共享本轮搜索。')
        if deadline is None:
            deadline=time.monotonic()+self.options['decision_seconds']
        best=None
        previous_deadline=getattr(verifier,'incremental_box_deadline',None)
        verifier.incremental_box_deadline=deadline
        try:
            for position,(p,ahead,screen) in enumerate(top):
                check_cancelled(self.cancelled)
                if time.monotonic()>=deadline:break
                key=(state,pose_key(p));self.tried.add(key)
                items=self.current+[p];self.active=items;self.native_candidates+=1;self.search_counts['full_motion_candidates']+=1
                now=time.monotonic()
                verifier.incremental_box_deadline=now+(deadline-now)/(len(top)-position)
                report=verifier.verify(items,self.owner.pallet,self.owner.approach,cancelled=self.cancelled)
                if self.complete(items,report):
                    self.tried.discard(key)
                    quality=(priority(p),tuple(-v for v in ahead),-p.box.volume,trajectory_cost(report))
                    if best is None or quality<best[0]:best=(quality,items,report,p)
                else:
                    if report.get('passed'):report=dict(report,passed=False,box_id=p.box.id,reason='incomplete_or_changed_committed_motion',failed_operation='commit')
                    self.failure(items,report);self._last_reason=report.get('reason','本次未验证完成')
        except (PackingTimedOut,PackingCancelled,InterruptedError):
            # Comparing a backup must not discard an already certified option.
            if best is not None:self.accept_best(best,state,from_draft=from_draft)
            raise
        finally:verifier.incremental_box_deadline=previous_deadline
        self.active=[]
        if best is None:return False
        return self.accept_best(best,state,from_draft=from_draft)

    def accept_best(self,best,state,*,from_draft=False):
        _,items,report,p=best
        snapshot=(self.current[:],len(self.kept),self.reports[self.index] if self.current else None,(state,pose_key(p)))
        if not self.commit(items,report):return False
        self.remember_best()
        self.history.append(snapshot);self.history=self.history[-self.options['local_backtrack_depth']:] if self.options['local_backtrack_depth'] else []
        if from_draft:
            self.search_counts['draft_box_commits']+=1
            self.say(f'按草案固定：箱 {p.box.id} 的完整动作通过，继续验证草案。')
        else:
            self.search_counts['lookahead_decisions']+=1
            self.say(f'前瞻后固定：箱 {p.box.id}；保留后续空间与接近条件，完整动作通过。')
        return True

    def rewrite_journal(self):
        directory=getattr(self.owner.robot_verifier,'diagnostics_dir',None)
        if directory is None:return
        path=Path(directory)/'verified_boxes.jsonl'
        if not path.exists():return
        # Rebuild only on bounded rollback/order replacement, never every box.
        records=[]
        for p in self.kept:
            report=self.reports[p.pallet_index]
            r=dict(schema_version=1,run_id=self.run_id,status='verified_box_commit',
                coordinate_frame=report.get('coordinate_frame','internal_right_handed_long_side_x'),
                pallet=p.pallet_index+1,sequence=p.order,model_parameters_sha256=report.get('model_parameters_sha256'),
                box=dict(id=p.box.id,original_size=[p.box.length,p.box.width,p.box.height],
                    position=[p.point.x,p.point.y,p.point.z],orientation=p.orientation.code),
                direction=next(d for d in report['directions_by_box'] if d['box_id']==p.box.id),
                stages=[s for s in report['stages'] if s['box_id']==p.box.id])
            records.append(r)
        records.sort(key=lambda r:r['sequence'])
        temp=path.with_suffix('.rewrite.tmp');temp.write_text(''.join(json.dumps(r,ensure_ascii=False,default=lambda v:v.tolist())+'\n' for r in records),encoding='utf-8');temp.replace(path)

    def remember_best(self):
        quality=(sum(p.box.volume for p in self.current),len(self.current))
        if self.best_pallet is None or quality>self.best_pallet[0]:
            self.best_pallet=(quality,self.current[:],self.kept[:],self.reports[self.index])

    def restore_best(self):
        if self.best_pallet is None or self.best_pallet[0] <= (sum(p.box.volume for p in self.current),len(self.current)):return
        _,self.current,self.kept,report=self.best_pallet
        self.current=self.current[:];self.kept=self.kept[:]
        if len(self.reports)==self.index:self.reports.append(report)
        else:self.reports[self.index]=report
        self.rewrite_journal();self.checkpoint()
        if self.progress:self.progress(len(self.kept),len(self.boxes))
        self.say('局部回溯未改善，恢复本盘已验证装箱体积最大的分支。')

    def backtrack(self):
        if not self.history or self.backtracks>=self.options['local_backtrack_limit']:return False
        old,kept_count,report,key=self.history.pop()
        self.current=old;self.kept=self.kept[:kept_count]
        if report is None:self.reports=self.reports[:self.index]
        else:self.reports[self.index]=report
        self.tried.add(key);self.backtracks+=1;self.search_counts['local_backtracks']+=1
        self.rewrite_journal();self.checkpoint()
        if self.progress:self.progress(len(self.kept),len(self.boxes))
        self.say(f'当前盘局部回退 {self.backtracks}/{self.options["local_backtrack_limit"]}：回到 {len(self.current)} 箱，尝试备选位置/顺序；已封存盘保持不动。')
        return True

    def optimize_order(self):
        trials=0;verifier=self.owner.robot_verifier
        for i in range(len(self.current)-2,-1,-1):
            if trials>=self.options['sequence_optimization_trials']:break
            if self.layout_priority(self.current[i])!=self.layout_priority(self.current[i+1]):
                continue
            proposal=self.current[:];proposal[i],proposal[i+1]=proposal[i+1],proposal[i]
            proposal=[replace(p,order=n+1) for n,p in enumerate(proposal)]
            ordered,_=self.sequence(proposal)
            if ordered is None or [p.box.id for p in ordered]!=[p.box.id for p in proposal]:continue
            trials+=1;self.search_counts['sequence_optimization_trials']+=1
            self.active=ordered
            report=verifier.verify(ordered,self.owner.pallet,self.owner.approach,cancelled=self.cancelled)
            self.active=[]
            if not self.complete(ordered,report,stable_prefix=False) or trajectory_cost(report)>=trajectory_cost(self.reports[self.index]):continue
            self.replace_current(ordered,report)
            self.search_counts['sequence_improvements']+=1
            self.say('当前盘可行顺序代价改进：箱体位姿不变，调整顺序后已重新通过完整路径验证。')

    def replace_current(self,ordered,report):
        offset=len(self.kept)-len(self.current)
        self.current=ordered
        self.reports[self.index]=deepcopy(report)
        self.kept[offset:]=[replace(p,order=offset+n+1) for n,p in enumerate(ordered)]
        self.rewrite_journal()
        self.checkpoint()

    def repair_before_sealing(self,remaining):
        """Allow insertion into an earlier row of the current offline plan."""
        volume=sum(p.box.volume for p in self.current)
        pending=self.pending_draft(remaining)
        if not self.current or (not pending and volume >= self.REPAIR_FILL_THRESHOLD*self.owner.pallet.volume):
            return False
        if self.repair_rounds>=self.MAX_REPAIR_ROUNDS:
            return False
        self.repair_rounds+=1
        state=self.state_key()
        # Give every class a chance to contribute before considering more points.
        geometry=RobotExecutionConstraintSet(self.owner.pallet,self.owner.config)
        streams=[self.candidates(group[0],constraints=geometry) for group in representatives(remaining)]
        limit=self.options['candidate_pool_limit']
        ep=(p for row in zip_longest(*streams) for p in row if p is not None)
        candidates=islice(chain(pending,ep),len(pending)+4*limit)
        proposals=[]
        seen=set()
        for p in candidates:
            key=pose_key(p)
            if key in seen:
                continue
            seen.add(key)
            ordered,_=self.sequence(self.current+[replace(p,order=len(self.current)+1)])
            if ordered is None:
                continue
            shared=next((i for i,(a,b) in enumerate(zip(self.current,ordered)) if not same_pose(a,b)),
                        len(self.current))
            repair_key=(state,tuple(pose_key(item) for item in ordered[shared:]))
            if repair_key in self.repair_tried or (shared==len(self.current) and (state,key) in self.tried):
                continue
            proposals.append((p,ordered,shared,repair_key))
            if len(proposals)>=limit:
                break
        proposals.sort(key=lambda item:(pose_key(item[0]) in self.deferred_draft_slots and item[2]==len(self.current),
                                       self.layout_priority(item[0])[:2],-item[0].box.volume,-item[2]))
        if not proposals:
            return False
        self.say(f'托盘 {self.index+1} 填充率 {volume/self.owner.pallet.volume:.1%}，封盘前检查补位候选 {len(proposals)} 个。')
        verifier=self.owner.robot_verifier
        previous_deadline=getattr(verifier,'incremental_box_deadline',None)
        deadline=time.monotonic()+self.options['decision_seconds']
        verifier.incremental_box_deadline=deadline
        tries=0
        try:
            for position,(p,ordered,shared,repair_key) in enumerate(proposals):
                check_cancelled(self.cancelled)
                if tries>=self.options['top_k'] or time.monotonic()>=deadline:
                    break
                if getattr(verifier,'tiered_validation',True):
                    prefix=ordered[:shared]
                    first_changed=ordered[shared]
                    stages=self.reports[self.index]['stages']
                    seed=stages[6*shared-1]['trajectory'][-1]['positions'] if shared else None
                    quick=verifier.screen_candidate(prefix,first_changed,self.owner.pallet,self.owner.approach,
                                                    cancelled=self.cancelled,deadline=deadline,seed=seed)
                    self.search_counts['screened_candidates']+=1
                    if quick.get('status')=='rejected':
                        self.repair_tried.add(repair_key)
                        continue
                if time.monotonic()>=deadline:
                    break
                tries+=1
                self.repair_tried.add(repair_key)
                self.search_counts['pallet_repair_trials']+=1
                self.search_counts['full_motion_candidates']+=1
                self.native_candidates+=1
                self.active=ordered
                available_trials=min(self.options['top_k']-tries+1,len(proposals)-position)
                now=time.monotonic()
                verifier.incremental_box_deadline=now+(deadline-now)/available_trials
                report=verifier.verify(ordered,self.owner.pallet,self.owner.approach,cancelled=self.cancelled)
                self.active=[]
                if not self.complete(ordered,report,stable_prefix=False):
                    if report.get('passed'):
                        report=dict(report,passed=False,box_id=p.box.id,reason='incomplete_repair_motion',
                                    failed_operation='commit')
                    self.failure(ordered,report)
                    continue
                self.replace_current(ordered,report)
                self.history.clear()
                self.remember_best()
                self.search_counts['pallet_repairs_accepted']+=1
                if self.progress:
                    self.progress(len(self.kept),len(self.boxes))
                self.say(f'托盘 {self.index+1} 补入箱 {p.box.id}，更新后的顺序已通过完整验证，继续填充当前盘。')
                return True
        finally:
            verifier.incremental_box_deadline=previous_deadline
        return False

    def run(self):
        verifier=self.owner.robot_verifier;self.owner._progressive_state=self
        previous={name:getattr(verifier,name,None) for name in ('incremental_mode','stop_after_first_feasible',
                                                               'incremental_box_deadline','prefer_top_placement')}
        verifier.incremental_mode=True;verifier.stop_after_first_feasible=True;verifier.prefer_top_placement=True
        try:
            if len({b.id for b in self.boxes})!=len(self.boxes):raise ValueError('箱号不可重复')
            if any(not all(math.isfinite(v) for v in (b.length,b.width,b.height,b.weight)) for b in self.boxes):raise ValueError('箱体尺寸/重量必须为有限数')
            directory=getattr(verifier,'diagnostics_dir',None)
            if directory is not None:
                journal=Path(directory)/'verified_boxes.jsonl'
                if journal.exists():journal.rename(journal.with_name('verified_boxes_previous_'+self.run_id+'.jsonl'))
            layout_step=('先生成整层垛型草案' if self.owner.use_layout_draft else '整层垛型草案已关闭，直接逐箱搜索箱位')
            self.say(f'{layout_step}。按层、里外和沿排坐标排序。逐箱验证，开放 +Z 时优先尝试上方放置。')
            if self.progress:self.progress(0,len(self.boxes))
            draft_index=None
            while True:
                check_cancelled(self.cancelled)
                known={p.box.id for p in self.kept};remaining=[b for b in self.boxes if b.id not in known and b.id not in self.reasons]
                if not remaining:break
                if self.index>=self.owner.config.max_pallets:self.stop_reason='达到最大托盘数';break
                if self.owner.use_layout_draft and draft_index!=self.index:
                    self.prepare_draft(remaining)
                    draft_index=self.index
                if self.decide(remaining):continue
                if self.backtrack():continue
                self.restore_best()
                if self.current:
                    known={p.box.id for p in self.kept}
                    remaining=[b for b in self.boxes if b.id not in known and b.id not in self.reasons]
                    if self.repair_before_sealing(remaining):continue
                    fill=sum(p.box.volume for p in self.current)/self.owner.pallet.volume
                    self.say(f'托盘 {self.index+1} 填充率 {fill:.1%}，本轮搜索未验证到可追加的箱位。')
                    self.optimize_order();self.close_pallet();self.history=[];self.backtracks=0;self.best_pallet=None
                    self.repair_rounds=0
                else:
                    for b in remaining:self.reasons[b.id]='本轮有限候选未验证完成（不代表不可达）：'+self._last_reason
                    break
            if self.current:self.optimize_order();self.close_pallet()
        except (PackingTimedOut,PackingCancelled,InterruptedError) as exc:
            self.restore_best();self._interrupted(exc)
        finally:
            for name,value in previous.items():
                if value is None:verifier.__dict__.pop(name,None)
                else:setattr(verifier,name,value)
        result=self.finish();self.checkpoint();return result

    def diagnostics(self,has_unplaced):
        result=super().diagnostics(has_unplaced)
        approach=self.owner.approach
        use_layout_draft=self.owner.use_layout_draft
        result.update(validation_strategy='report_guided_tiered_incremental',tiered_search=dict(self.search_counts),
            report_search_options=self.options,packing_decision_unit='ranked_incremental_candidate',
            open_directions=list(approach.open_directions),direction_selection_policy=approach.direction_policy,
            sequencing_policy={'name':'layer_rows','outside_side':approach.outside_side,
                               'monotonic_layer_row_order':True},
            use_layout_draft=use_layout_draft,
            draft_strategy='homogeneous_layer_draft_with_motion_feedback' if use_layout_draft else 'incremental_ep',
            unconnected_result_pallets=self.unconnected_result_pallets,
            geometry_candidates=self.search_counts['geometry_candidates'],box_candidate_limit=self.options['top_k'],
            box_position_budget_scope='shared_draft_and_fallback_time' if use_layout_draft else 'shared_top_k_per_decision',
            single_choice_recovery_trials=1 if use_layout_draft else 0,
            layout_priority='base_height_then_inner_to_outer_rows',
            low_fill_repair_threshold=self.REPAIR_FILL_THRESHOLD,low_fill_repair_round_limit=self.MAX_REPAIR_ROUNDS,
            candidate_uncertainty_policy='bounded_failure_defers_equivalent_candidate_until_scene_or_state_changes')
        return result
