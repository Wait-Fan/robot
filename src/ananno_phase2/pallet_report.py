"""Final verified pallets and failed candidates, without double-counting boxes."""
import csv

def pallet_outcomes(document):
    audit=document.get('robot_diagnostics',{});verified=audit.get('joint_trajectory_verified',False)
    rows=[dict(status='verified' if verified else 'candidate',pallet=p['pallet_index'],box_count=p.get('box_count',len(p.get('packed_items',[]))),box_id='',operation='',reason='',file=None) for p in document.get('pallets',[])]
    unplaced={str(item['id']):item for item in document.get('unplaced_items',[])};final={}
    for record in audit.get('failure_layouts',[]):
        box_id=str(record.get('box_id',''))
        if box_id in unplaced:final[box_id]=record
    for box_id,record in final.items():
        rows.append(dict(status='failed',pallet=record.get('source_pallet'),box_count=record.get('box_count',0),box_id=box_id,operation=record.get('operation') or '',reason=record.get('reason') or unplaced[box_id]['reason'],file=record.get('file')))
    for box_id,item in unplaced.items():
        if box_id not in final:rows.append(dict(status='unplaced',pallet=None,box_count=1,box_id=box_id,operation='',reason=item.get('reason','尚未安排'),file=None))
    return rows

def annotate_outcomes(document,status):
    document['computation_finished']=status in ('completed','partial')
    document['pallet_outcomes']=pallet_outcomes(document)

def write_pallet_report(path,document):
    with path.open('w',encoding='utf-8-sig',newline='') as handle:
        writer=csv.writer(handle);writer.writerow(['状态','托盘/候选来源','候选箱数','失败/余箱编号','失败动作','原因','诊断文件'])
        labels={'verified':'验证通过','candidate':'几何候选','failed':'验证未通过的候选','unplaced':'未安排余箱'}
        for row in document.get('pallet_outcomes',pallet_outcomes(document)):
            writer.writerow([labels[row['status']],row['pallet'],row['box_count'],row['box_id'],row['operation'],row['reason'],row['file'] or ''])
