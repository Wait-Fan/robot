"""Bounded candidate search policy; geometry and uncertainty remain distinct."""
import json
import math


def search_options(config):
    defaults=dict(candidate_pool_limit=24,candidate_screen_limit=8,lookahead_depth=2,lookahead_width=3,
        local_backtrack_depth=2,local_backtrack_limit=2,sequence_optimization_trials=1)
    result={}
    for key,default in defaults.items():
        value=config.get(key,default)
        minimum=1 if key in ('candidate_pool_limit','candidate_screen_limit','lookahead_width') else 0
        maximum=128 if key in ('candidate_pool_limit','candidate_screen_limit') else 3 if key=='lookahead_depth' else 10
        if isinstance(value,bool) or not isinstance(value,int) or not minimum<=value<=maximum:
            raise ValueError(key+' 超出允许的有限搜索范围')
        result[key]=value
    result['top_k']=config.get('full_validation_batch_size',3)
    if isinstance(result['top_k'],bool) or not isinstance(result['top_k'],int) or result['top_k']<1:
        raise ValueError('Top-K必须为正整数')
    result['top_k']=min(result['top_k'],result['candidate_pool_limit'])
    result['decision_seconds']=float(config.get('box_budget_seconds',config.get('sequence_budget_seconds',30.)))
    if not math.isfinite(result['decision_seconds']) or result['decision_seconds']<=0:raise ValueError('候选验证时限必须为有限正数')
    return result


def box_class(box):
    provenance={'source_row','worksheet','source_format','source_file','source_id','box_id','id'}
    metadata={k:v for k,v in box.metadata.items() if k not in provenance}
    return (box.length,box.width,box.height,box.weight,box.group,json.dumps(metadata,sort_keys=True,ensure_ascii=False,default=str))


def representatives(boxes):
    groups={}
    for box in sorted(boxes,key=lambda b:(-b.volume,b.group,b.id)):
        groups.setdefault(box_class(box),[]).append(box)
    return list(groups.values())


def pose_key(p):
    return (box_class(p.box),p.point,p.orientation)


def trajectory_cost(report):
    stages=report.get('stages',[])
    return (sum(s.get('trajectory',[{}])[-1].get('time_from_start',0.) for s in stages),
            sum(s.get('joint_motion_rad',0.) for s in stages),sum(s.get('tcp_path_length_m',0.) for s in stages))
