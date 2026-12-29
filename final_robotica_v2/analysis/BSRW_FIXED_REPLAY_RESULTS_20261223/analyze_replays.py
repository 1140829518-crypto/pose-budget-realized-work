from pathlib import Path
import csv,json,hashlib,collections,statistics,math
P=Path(__file__).resolve().parent;B=P/'RETURN/BSRW_FIXED_REPLAY_20261223_B';A=P/'RETURN/BSRW_FIXED_REPLAY_20261223_A'
status=json.loads((B/'FINAL_STATUS.json').read_text());assert len(status['results'])==144
refs=list(csv.DictReader((P/'SNAPSHOT_ROUND_REFERENCES.csv').open()));ref={(r['scene'],int(r['frame']),int(r['round'])):r for r in refs}
inventory=list(csv.DictReader((P/'SNAPSHOT_INVENTORY.csv').open()));byproblem={(r['scene'],int(r['frame'])):r for r in inventory}
def save(n,rows):
 with (P/n).open('w',newline='')as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
runs=[];rounds=[];counts=[]
for v in status['results']:
 if v['reused']:so=A/'P01_OFF_R1.stdout';se=A/'P01_OFF_R1.stderr'
 else:so=B/Path(v['path']).name/'stdout';se=B/Path(v['path']).name/'stderr'
 reference=Path(byproblem[(v['scene'],v['frame'])]['source']);assert so.read_bytes()==reference.read_bytes();assert v['exit']==0 and not v['timed_out'];assert 'EXACT_REFERENCE_MATCH mode='+v['mode'] in se.read_text()
 rr=[]
 for line in se.read_text().splitlines():
  if not line.startswith('ROUND_REFERENCE '):continue
  tok=line.split();i=int(tok[1]);vals=dict(x.split('=',1) for x in tok[2:]);r=ref[(v['scene'],v['frame'],i)]
  I=int(vals['independent_post']);L=int(vals['independent_native_trials']);assert I==int(r['outer_reference'])==int(vals['independent_pre']);assert L==int(r['lm_trials_reference']);assert int(vals['native_stop'])==int(r['native_stop']);J=int(r['J_reference']);R=int(r['R_reference'])
  item={'scene':v['scene'],'frame':v['frame'],'mode':v['mode'],'rep':v['rep'],'round':i,'outer_independent':I,'LM_trials_independent':L,'J_independent_path_reference':J,'R_independent_path_reference':R,'native_stop':int(vals['native_stop']),'initial_cost':float(vals['initial_fixed_active_robust_cost']),'final_cost':float(vals['final_fixed_active_robust_cost']),'solver_ms_with_observer':float(vals['ms']),'raw_stderr':str(se)};rr.append(item);rounds.append(item)
  counts.append({'scene':v['scene'],'frame':v['frame'],'mode':v['mode'],'rep':v['rep'],'round':i,'outer_reference':I,'LM_trials_reference':L,'J_reference':J,'R_reference':R,'outer_counter_difference':0 if v['mode']=='COUNT_ONLY' else 'NA','LM_counter_difference':0 if v['mode']=='COUNT_ONLY' else 'NA','J_counter_difference':0 if v['mode']=='COUNT_ONLY' else 'NA','R_counter_difference':0 if v['mode']=='COUNT_ONLY' else 'NA','evidence':'runtime C++ equality checks; raw counter values not separately serialized' if v['mode']=='COUNT_ONLY' else 'independent observer only; BSRW counter fields NA'})
 assert len(rr)==4
 runs.append({'scene':v['scene'],'frame':v['frame'],'mode':v['mode'],'rep':v['rep'],'exit':v['exit'],'timed_out':v['timed_out'],'reference_byte_match':True,'native_optimize_calls':len(rr),'outer_total':sum(x['outer_independent']for x in rr),'LM_trials_total':sum(x['LM_trials_independent']for x in rr),'J_reference_total':sum(x['J_independent_path_reference']for x in rr),'R_reference_total':sum(x['R_independent_path_reference']for x in rr),'solver_ms_with_observer':sum(x['solver_ms_with_observer']for x in rr),'wall_seconds_auxiliary':v['wall_seconds'],'raw_stdout':str(so),'raw_stderr':str(se)})
assert len({(x['scene'],x['frame'],x['mode'],x['rep'])for x in runs})==144
pairs=[];summary=[];objective=[]
for scene,frame in byproblem:
 for rep in [1,2,3]:
  a=next(x for x in runs if (x['scene'],x['frame'],x['mode'],x['rep'])==(scene,frame,'OFF',rep));b=next(x for x in runs if (x['scene'],x['frame'],x['mode'],x['rep'])==(scene,frame,'COUNT_ONLY',rep));assert Path(a['raw_stdout']).read_bytes()==Path(b['raw_stdout']).read_bytes()
  pairs.append({'scene':scene,'frame':frame,'rep':rep,'all_state_bytes_equal':True,'translation_difference_m':0,'rotation_difference_rad':0,'outlier_difference_count':0,'outer_difference':b['outer_total']-a['outer_total'],'LM_trials_difference':b['LM_trials_total']-a['LM_trials_total'],'J_reference_difference':b['J_reference_total']-a['J_reference_total'],'R_reference_difference':b['R_reference_total']-a['R_reference_total'],'OFF_solver_ms_with_observer':a['solver_ms_with_observer'],'COUNT_solver_ms_with_observer':b['solver_ms_with_observer'],'timing_difference_ms':b['solver_ms_with_observer']-a['solver_ms_with_observer'],'timing_ratio_descriptive':b['solver_ms_with_observer']/a['solver_ms_with_observer']})
 for r in range(4):
  xs=[x for x in rounds if (x['scene'],x['frame'],x['round'])==(scene,frame,r)];assert len(xs)==6;assert len({(x['initial_cost'],x['final_cost'])for x in xs})==1
  objective.append({'scene':scene,'frame':frame,'round':r,'initial_fixed_active_robust_cost':xs[0]['initial_cost'],'final_fixed_active_robust_cost':xs[0]['final_cost'],'six_replays_cost_equal':True,'cost_input':'native cloned edges at identical reference poses; production cached errors not overwritten'})
 for mode in ['OFF','COUNT_ONLY']:
  xs=[x for x in runs if (x['scene'],x['frame'],x['mode'])==(scene,frame,mode)];ts=[x['solver_ms_with_observer']for x in xs];assert len(xs)==3
  summary.append({'scene':scene,'frame':frame,'mode':mode,'repeats':3,'state_sha256_unique':len({hashlib.sha256(Path(x['raw_stdout']).read_bytes()).hexdigest()for x in xs}),'solver_ms_mean':statistics.mean(ts),'solver_ms_sd':statistics.stdev(ts),'solver_ms_min':min(ts),'solver_ms_max':max(ts),'interpretation':'DESCRIPTIVE_OBSERVER_INCLUDED_NOT_ONLINE_OVERHEAD'})
save('FULL_REPLAY_METRICS.csv',runs);save('ROUND_REPLAY_METRICS.csv',rounds);save('INDEPENDENT_COUNTER_COMPARISON.csv',counts);save('OFF_COUNT_PAIR_COMPARISON.csv',pairs);save('THREE_REPEAT_STABILITY.csv',summary);save('OBJECTIVE_FUNCTION_COMPARISON.csv',objective)
stop=[]
for code,n in sorted(collections.Counter(x['native_stop']for x in rounds).items()):stop.append({'stop_code':code,'stop_name':{1:'LM_MAX_TRIALS',2:'LM_ZERO_GAIN',3:'LM_SMALL_IMPROVEMENT'}[code],'replay_rounds':n,'unique_original_rounds':n//6})
save('STOP_REASON_DISTRIBUTION.csv',stop)
result={'independent_problems':24,'full_replays':len(runs),'native_optimize_calls':len(rounds),'actual_outer_iterations':sum(x['outer_total']for x in runs),'LM_trials':sum(x['LM_trials_total']for x in runs),'J_reference_total':sum(x['J_reference_total']for x in runs),'R_reference_total':sum(x['R_reference_total']for x in runs),'COUNT_rounds_counter_checks':sum(x['mode']=='COUNT_ONLY'for x in rounds),'raw_state_mismatches':0,'objective_mismatches':0,'timeouts':0,'failed_runs':0,'wall_sum_seconds':sum(x['wall_seconds_auxiliary']for x in runs),'solver_sum_ms_with_observer':sum(x['solver_ms_with_observer']for x in runs),'status':'PASS_SCOPED_FIXED_GRAPH_COUNTER_CORE','online_NI':'NOT_ESTABLISHED','OFF_natural_variation':'ELIGIBLE_FOR_SEPARATE_BATCH_NOT_RUN','count_value_evidence':'instrumented C++ runtime equality checks, not separately dumped raw counter values'}
(P/'MECHANISM_RESULT.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
