"""Post-run extraction; immutable physical slots, no selective replacement."""
from pathlib import Path
from decimal import Decimal
import csv,json,sys,hashlib,math
from trajectory_protocol_v2 import tum_rows,stable_first_gt,evaluate,tracking_coverage
from read_work_v2 import parse_work
from noninferiority_gate import assess

def read(p):
 with open(p) as f:return list(csv.DictReader(f))
def extract(directory,association,gt_path,mode,budget,exitcode):
 d=Path(directory);planned=[Decimal(l.split()[0]) for l in Path(association).read_text().splitlines() if l.strip() and not l.startswith('#')]
 out={'status':'FAILED','actual_work':'NA' if mode=='OFF' else None,'process_exit':exitcode}
 if exitcode!=0:return out
 states=read(d/'tracking_status.csv');coverage=tracking_coverage(planned,states)
 gt,excluded=stable_first_gt(tum_rows(gt_path));accuracy=evaluate(planned,gt,tum_rows(d/'CameraTrajectory.txt'))
 rt=read(d/'runtime_breakdown.csv');assert len(rt)==len(planned)
 calls=sum(int(r['pose_optimization_calls']) for r in rt);assert calls>0
 solver=sum(float(r['solver_core_seconds']) for r in rt);po=sum(float(r['pose_optimization_seconds']) for r in rt)
 assert solver>=0 and po>=0
 out.update(status='SUCCESS' if coverage['full_submission'] else 'FAILED',ATE_RMSE_m=accuracy['ATE_m']['rmse'],RPE_translation_m=accuracy['RPE_translation_m']['rmse'],RPE_rotation_deg=accuracy['RPE_rotation_deg']['rmse'],Tracking_percent=coverage['OK_per_submitted_percent'],GT_coverage_percent=accuracy['GT_coverage_percent'],solver_seconds_per_PO_call=solver/calls,full_PO_seconds_per_call=po/calls,PO_calls=calls,tracking=coverage,accuracy=accuracy,GT_excluded=excluded)
 if mode=='COUNT_ONLY':
  out['actual_work']=parse_work(d,d.name,budget,calls,True)
  if not out['actual_work']['decision_eligible']:out['status']='FAILED_WORK_RECORD'
 else:assert not (d/'realized_work.csv').exists(),'OFF unexpected work table'
 return out

def main(return_dir,protocol_dir,dest):
 root=Path(return_dir);proto=Path(protocol_dir);dest=Path(dest);dest.mkdir(exist_ok=False)
 for line in (root/'SHA256SUMS').read_text().splitlines():
  expected,name=line.split('  ',1);file=root/name
  assert not Path(name).is_absolute() and '..' not in Path(name).parts
  h=hashlib.sha256()
  with file.open('rb') as stream:
   for block in iter(lambda:stream.read(1048576),b''):h.update(block)
  assert h.hexdigest()==expected,('RETURN_HASH',name)
 order=read(proto/'OFF_COUNT_ONLY_12_FROZEN_ORDER.csv');status=json.loads((root/'FINAL_STATUS.json').read_text());by={x['slot']:x for x in status['runs']};results=[];pairs={}
 for row in order:
  slot=row['planned_slot'];result={'status':'NOT_RUN'}
  if slot in by:
   try:result=extract(root/(slot+'_output')/row['planned_run_id'],proto/(row['sequence']+'_association.txt'),proto/(row['sequence']+'_GT_STABLE_FIRST.txt'),row['mode'],10,by[slot].get('exit_code'))
   except Exception as ex:result={'status':'FAILED_EXTRACTION','error':repr(ex)}
  if result.get('status')=='SUCCESS':
   gate=json.loads((root/(slot+'_active_resources.json')).read_text())
   host=json.loads((root/(slot+'_host_during.json')).read_text())
   if not gate.get('passed') or not host or any('error' in h for h in host):result['status']='FAILED_ENGINEERING_EVIDENCE'
   limits=[('ATE_RMSE_m',.05),('RPE_translation_m',.02),('RPE_rotation_deg',1)]
   if any(result.get(k) is None or result[k]>v for k,v in limits) or any(result.get(k) is None or result[k]<95 for k in ('Tracking_percent','GT_coverage_percent')):result['status']='FAILED_ABSOLUTE_QUALITY'
  result.update(slot=slot,run_id=row['planned_run_id'],sequence=row['sequence'],mode=row['mode']);results.append(result)
  key=row['sequence']+'_'+row['pair'];pairs.setdefault(key,{'pair_id':key})[row['mode']]=result
 gate=assess(list(pairs.values()),model_appropriate=True)
 gate['model_note']='Approved paired-t model assumed; six pairs provide limited evidence, no proof of distributional adequacy or strict equivalence.'
 (dest/'RUN_METRICS.json').write_text(json.dumps(results,indent=2,default=str));(dest/'NONINFERIORITY.json').write_text(json.dumps(gate,indent=2))
 with (dest/'RUN_METRICS.csv').open('w') as f:
  fields=['slot','run_id','sequence','mode','status','ATE_RMSE_m','RPE_translation_m','RPE_rotation_deg','Tracking_percent','GT_coverage_percent','solver_seconds_per_PO_call','full_PO_seconds_per_call','PO_calls'];w=csv.DictWriter(f,fields,extrasaction='ignore');w.writeheader();w.writerows(results)
 print(json.dumps({'physical_started':status['formal_started'],'physical_completed':status['completed'],'NI_gate':gate['status'],'prospective_runs':0}))
if __name__=='__main__':main(*sys.argv[1:])
