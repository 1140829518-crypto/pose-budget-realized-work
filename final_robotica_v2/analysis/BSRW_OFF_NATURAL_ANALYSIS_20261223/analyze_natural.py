from pathlib import Path
import json,csv,hashlib,sys,statistics as st,collections
P=Path(__file__).resolve().parent
R=Path(__import__('os').environ['BSRW_NATURAL_RETURN_DIR'])
B=P.parent/'BSRW_SYNC27_RETURN_RECOVERY_20261223_28';sys.path.insert(0,str(B/'BUNDLE'))
from evaluate_runs import extract
from trajectory_protocol_v2 import tum_rows

def save(n,rows):
 keys=list(dict.fromkeys(k for r in rows for k in r))
 with (P/n).open('w',newline='')as f:w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
checks=[]
for l in (R/'SHA256SUMS').read_text().splitlines():
 h,n=l.split(maxsplit=1);assert not Path(n).is_absolute() and '..' not in Path(n).parts
 f=R/n;assert not f.is_symlink();assert hashlib.sha256(f.read_bytes()).hexdigest()==h,n;checks.append({'path':str(f),'sha256':h,'status':'PASS'})
save('EVIDENCE_HASH_VERIFICATION.csv',checks)
final=json.loads((R/'FINAL_STATUS.json').read_text());order=list(csv.DictReader((P.parent/'BSRW_FIXED_REPLAY_RESULTS_20261223/OFF_NATURAL_BATCH/OFF_NATURAL_ORDER.csv').open()));assert len(final['runs'])==12
expected={'/input/'+x['relative']:x['sha256']for x in json.loads((B/'PROTOCOL/FULL_INPUT_MANIFEST.json').read_text())}
for x in json.loads((B/'PROTOCOL/FORMAL_DEPENDENCY_LOCK.json').read_text()):expected['/app/rgbd_tum' if x['role']=='main' else x['source']]=x['sha256']
assert {x['sandbox_path']:x['sha256']for x in json.loads((R/'RUNTIME_MANIFEST.json').read_text())}==expected
metrics=[];full=[];audit=[];episodes=[];host=[]
for row,run in zip(order,final['runs']):
 slot=row['planned_slot'];scene=row['sequence'];assert slot==run['slot'];assert run['mode']=='OFF' and not run['formal'] and run['exit_code']==0 and not run['timed_out'];cfg=json.loads((R/(slot+'_config.json')).read_text());env=cfg['env'];assert env['ORB_SLAM2_REALIZED_WORK_MODE']=='OFF' and env['ORB_SLAM2_POSE_BUDGET_MODE']=='B10';assert not any(k in env for k in ['LD_DEBUG','LD_PRELOAD','LD_AUDIT','BSRW_EXACT_SNAPSHOT']);assert cfg['run_id']==row['planned_run_id']
 stdout=(R/(slot+'.stdout')).read_text();ident=next(json.loads(l)for l in stdout.splitlines()if l.startswith('{') and json.loads(l).get('phase')=='FINAL_UID_IDENTITY_VERIFIED');assert {x['path']:x['sha256']for x in ident['checks']}==expected
 res=json.loads((R/(slot+'_active_resources.json')).read_text());assert res['passed'];assert res['kernel']['memory_bytes']['value']=='2684354560' and res['kernel']['tasks']['value']=='64';assert res['kernel']['cpu_quota_us']['value']=='200000' and res['kernel']['cpu_period_us']['value']=='100000'
 for suffix in ['host_pre','release_host_pre']:
  h=json.loads((R/(slot+'_'+suffix+'.json')).read_text());assert h['cpu_percent']<=20 and h['available_memory_bytes']>=2147483648
 for suffix in ['timestamp_parse','release_timestamp_parse']:assert 0<=json.loads((R/(slot+'_'+suffix+'.json')).read_text())['age_seconds']<=45
 for x in json.loads((R/(slot+'_host_during.json')).read_text()):
  if 'value' in x:host.append({'slot':slot,'observed':x['observed_utc'],'cpu_percent':x['value']['cpu_percent'],'free_bytes':x['value']['available_memory_bytes'],'above_start_cpu':x['value']['cpu_percent']>20,'below_start_memory':x['value']['available_memory_bytes']<2147483648})
  else:host.append({'slot':slot,'error':str(x)})
 d=R/(slot+'_output')/row['planned_run_id'];m=extract(d,B/'PROTOCOL'/(scene+'_association.txt'),B/'PROTOCOL'/(scene+'_GT_STABLE_FIRST.txt'),'OFF',10,0);m.update(slot=slot,sequence=scene,run_id=row['planned_run_id'],mode='OFF',batch='OFF_NATURAL_DIAGNOSTIC',repeat=int(row['pair']));full.append(m)
 states=list(csv.DictReader((d/'tracking_status.csv').open()));assert len(states)==int(row['planned_frames']);vals=[int(x['tracking_state'])for x in states];lost=[i for i,v in enumerate(vals)if v==3];runs=[];i=0
 while i<len(vals):
  if vals[i]!=3:i+=1;continue
  start=i
  while i<len(vals)and vals[i]==3:i+=1
  recovery=next((j for j in range(i,len(vals))if vals[j]==2),None)
  e={'batch':'OFF_NATURAL_DIAGNOSTIC','slot':slot,'scene':scene,'start_frame':start,'end_frame':i-1,'lost_frames':i-start,'start_timestamp':states[start]['input_timestamp'],'end_timestamp':states[i-1]['input_timestamp'],'next_OK_frame':recovery if recovery is not None else 'NA'};runs.append(e);episodes.append(e)
 fail=[k for k,bound in [('ATE_RMSE_m',.05),('RPE_translation_m',.02),('RPE_rotation_deg',1)] if m[k] is None or m[k]>bound]+[k for k in ['Tracking_percent','GT_coverage_percent']if m[k] is None or m[k]<95]
 out={k:m.get(k)for k in ['slot','run_id','sequence','repeat','mode','batch','status','actual_work','process_exit','ATE_RMSE_m','RPE_translation_m','RPE_rotation_deg','Tracking_percent','GT_coverage_percent','solver_seconds_per_PO_call','full_PO_seconds_per_call','PO_calls']};out.update(m['tracking']);out.update(GT_eligible_frames=m['accuracy']['GT_eligible_frames'],GT_matched_frames=m['accuracy']['GT_matched_output_frames'],trajectory_rows=len(tum_rows(d/'CameraTrajectory.txt')),keyframe_rows=len(tum_rows(d/'KeyFrameTrajectory.txt')),first_lost_frame=lost[0]if lost else 'NA',lost_frames=len(lost),lost_episodes=len(runs),longest_lost_streak=max([e['lost_frames']for e in runs]or[0]),absolute_quality='PASS' if not fail else 'FAIL',absolute_quality_failed_metrics=';'.join(fail),source_output=str(d));metrics.append(out)
 cleanup=list(R.glob('cleanup_*'+slot.lower()+'.service.stderr'));assert len(cleanup)==1;stderr=cleanup[0].read_text();assert 'not loaded' in stderr
 audit.append({'slot':slot,'process_exit':0,'full_submission':m['tracking']['full_submission'],'resources':'PASS_ACTIVE_EVIDENCE','identity':'PASS','shutdown_evidence':'normal process exit and both trajectory save messages' if stdout.count('trajectory saved!')>=2 else 'NOT_VERIFIED','cleanup_stderr':stderr.strip(),'cleanup_live_state':'PENDING_LIVE_QUERY'})
save('OFF_FULL_RUN_METRICS.csv',metrics);save('RUN_ENGINEERING_AUDIT.csv',audit);save('HOST_DURING_OBSERVATIONS.csv',host)
if episodes:save('LOST_EPISODES.csv',episodes)
else:(P/'LOST_EPISODES.csv').write_text('batch,slot,scene,start_frame,end_frame,lost_frames,next_OK_frame\n')
(P/'RUN_METRICS_DETAIL.json').write_text(json.dumps(full,indent=2,default=str));
old=list(csv.DictReader((P.parent/'BSRW_WAIT28_FORMAL_ANALYSIS_20261223/FULL_RUN_METRICS.csv').open()));old=[dict(x,batch='WAIT28_FORMAL_OFF')for x in old if x['mode']=='OFF'];save('CROSS_BATCH_OFF_DESCRIPTIVE.csv',old+metrics)
fields=['ATE_RMSE_m','RPE_translation_m','RPE_rotation_deg','Tracking_percent','GT_coverage_percent','solver_seconds_per_PO_call','full_PO_seconds_per_call','PO_calls'];summary=[]
for batch,data in [('OFF_NATURAL_DIAGNOSTIC',metrics),('WAIT28_FORMAL_OFF',old)]:
 for scene in ['fr1_xyz','fr1_desk','fr3_walking_xyz']:
  xs=[x for x in data if x['sequence']==scene]
  for k in fields:
   a=[float(x[k])for x in xs];summary.append({'batch':batch,'scene':scene,'metric':k,'n_runs':len(a),'mean':st.mean(a),'sample_sd':st.stdev(a),'median':st.median(a),'min':min(a),'max':max(a)})
save('SEQUENCE_DESCRIPTIVE_STATISTICS.csv',summary)
print('hashes',len(checks))
for x in metrics:print(x['slot'],x['sequence'],*(round(x[k],6)for k in ['ATE_RMSE_m','RPE_translation_m','RPE_rotation_deg','Tracking_percent']),x['lost_frames'],x['first_lost_frame'],x['longest_lost_streak'],x['absolute_quality'])
