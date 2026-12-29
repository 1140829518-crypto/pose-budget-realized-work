"""Read-only historical-data analysis. Never invokes SLAM, replay, build or remote tools."""
from pathlib import Path
import csv,json,hashlib,sys,platform,ast,math
import numpy as np
import pandas as pd
from scipy.optimize import nnls
import scipy
ROOT=Path(__file__).resolve().parents[3]
OUT=Path(__file__).resolve().parents[1]
A=ROOT/'BSRW_ADAPTIVE_BUDGET_FEASIBILITY_20261223'
# ROOT is artifacts (parents[3] of artifacts/<stage>/SCRIPTS/file).
if not A.exists():
 ROOT=Path(__import__('os').environ['BSRW_EVIDENCE_ROOT']);A=ROOT/'BSRW_ADAPTIVE_BUDGET_FEASIBILITY_20261223'
D=ROOT/'BSRW_BUDGET_RESPONSE_EXECUTION_20261223';H=ROOT/'BSRW_FINAL_INDEPENDENT_RESULTS_20261224';F=ROOT/'BSRW_FIXED_REPLAY_RESULTS_20261223';N=ROOT/'BSRW_OFF_NATURAL_ANALYSIS_20261223'
T=OUT/'TABLES';EVID=OUT/'EVIDENCE'
ledger={}; checks=[]; manifests={}
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def manifest(p):
 if p not in manifests:
  m={}
  for line in p.read_text().splitlines():
   try:h,n=line.split(maxsplit=1)
   except ValueError:continue
   if len(h)==64:m[n.lstrip('*')[2:] if n.lstrip('*').startswith('./') else n.lstrip('*')]=h
  manifests[p]=m
 return manifests[p]
def checkfile(p,expected=None):
 p=Path(p); key=str(p)
 if key in ledger:
  if expected:assert ledger[key]['sha256']==expected
  return p
 assert p.is_file(),('MISSING',key)
 h=sha(p);mf='explicit source identity' if expected else ''
 if expected is None:
  for parent in p.parents:
   f=parent/'SHA256SUMS'
   if f.is_file():
    m=manifest(f);want=m.get(str(p.relative_to(parent)),m.get(key))
    if want:expected=want;mf=str(f);break
 if expected is not None:assert h==expected,('HASH_MISMATCH',key,h,expected)
 ledger[key]=dict(path=key,bytes=p.stat().st_size,sha256=h,expected_sha256=expected or '',manifest=mf,status='PASS' if expected else 'HASH_RECORDED_NO_FROZEN_ENTRY')
 return p
def load(p,**kw):return pd.read_csv(checkfile(p),**kw)
def save(name,x):
 if not isinstance(x,pd.DataFrame):x=pd.DataFrame(x)
 x.to_csv(T/name,index=False,float_format='%.17g')
 return x
def jwrite(name,x):
 def conv(a):
  if isinstance(a,np.generic):return a.item()
  if isinstance(a,Path):return str(a)
  raise TypeError(type(a).__name__)
 (EVID/name).write_text(json.dumps(x,ensure_ascii=False,indent=2,default=conv))
def verify(label,condition,detail=''):
 checks.append(dict(check=label,status='PASS' if bool(condition) else 'FAIL',detail=str(detail)))
 assert condition,(label,detail)
def close(a,b):return np.allclose(np.asarray(a,float),np.asarray(b,float),rtol=0,atol=1e-9,equal_nan=True)
def refparse(text,prefix):
 ans={}
 for line in text.splitlines():
  if line.startswith(prefix+' '):
   a=line.split();ans[int(a[1])]=dict(s.split('=',1) for s in a[2:])
 return ans
def nativeparse(text):
 rr={};cur=None;out={}
 for line in text.splitlines():
  a=line.split()
  if not a:continue
  if a[0]=='ROUND':cur=int(a[1]);rr[cur]={'requested':int(a[2]),'init':int(a[3])}
  elif a[0]=='ACTIVE':rr[cur]['E']=int(a[1]);rr[cur]['active']=a[2:]
  elif a[0]=='BEFORE':rr[cur]['before']=a[1:]
  elif a[0]=='SOLVED':rr[cur].update(result=int(a[1]),stop=int(a[2]),pre=int(a[3]),post=int(a[4]))
  elif a[0]=='INITIAL':out['initial']=a[1:]
  elif a[0]=='FINAL':out['final']=a[1:]
  elif a[0]=='OUTLIERS':out['outliers']=a[1]
 out['rounds']=rr;return out
names={0:'NO_LM_TERMINATION',1:'LM_MAX_TRIALS',2:'LM_ZERO_GAIN',3:'LM_SMALL_IMPROVEMENT'}
# The source and inference protocol are hashed before any statistical work.
checkfile(OUT/'ANALYSIS_PLAN.md')
for x in load(A/'SOURCE_CODE_IDENTITIES.csv').itertuples():checkfile(x.path,x.sha256)
stop_identity=json.loads(checkfile(H/'STOP_ENUM_SOURCE_IDENTITY.json').read_text());checkfile(stop_identity['path'],stop_identity['sha256'])
for directory in [D,H]:
 for n in ['analyze_budget.py' if directory==D else 'analyze_independent.py','PROBLEMS.json','COUNT_REFERENCE_COMPARISON.csv','B10_BRIDGE_AUDIT.csv','FINAL_INDEPENDENT_CHECKS.json']:checkfile(directory/n)
checkfile(N/'MODEL_ANALYSIS_SPECIFICATION.md');checkfile(N/'analyze_lm.py');checkfile(A/'analyze_existing_work.py')

# 1. Reconstruct the 160 fixed-problem cells from original scalar/event logs.
cells=[]; rounds=[]; pairs=[]; rawcheck=[]; poses={}
for dataset,dr,cn,rn,pn in [('development',D,'BUDGET_RESPONSE_96_CELLS.csv','ROUND_RESPONSE_384.csv','PAIRED_BUDGET_RESPONSE_72.csv'),('heldout',H,'INDEPENDENT_64_CELLS.csv','INDEPENDENT_256_ROUNDS.csv','INDEPENDENT_48_BUDGET_PAIRS.csv')]:
 c=load(dr/cn);r=load(dr/rn);p=load(dr/pn)
 for df in [c,r,p]:df.insert(0,'dataset',dataset)
 common={};label=None
 for line in checkfile(dr/'RETURN/offline/COMMON_OBJECTIVES.stdout').read_text().splitlines():
  if line.startswith('OFFLINE_CASE '):label=line.split()[1]
  if line.startswith('COMMON '):common[label]=dict(s.split('=',1) for s in line.split()[1:])
 for x in c.itertuples():
  so=checkfile(x.raw_stdout);se=checkfile(x.raw_stderr);raw=nativeparse(so.read_text());ref=refparse(se.read_text(),'ROUND_REFERENCE');counter=refparse(se.read_text(),'RAW_WORK')
  rr=r[(r.problem_id==x.problem_id)&(r.budget==x.budget)].sort_values('round')
  verify('fixed_round_count',len(ref)==len(rr)==4,f'{dataset}/{x.problem_id}/B{x.budget}')
  poses[dataset,x.problem_id,x.budget]=raw
  for v in rr.itertuples():
   z=ref[int(v.round)];n=raw['rounds'][int(v.round)]
   got=[int(z['independent_post']),int(z['independent_native_trials']),n['E']*int(z['independent_post']),n['E']*(int(z['independent_post'])+int(z['independent_native_trials']))]
   verify('raw_fixed_counts',got==[v.I,v.L,v.J,v.R] and n['requested']==x.budget and n['before']==raw['initial'] and n['post']==n['pre']==v.I and names[n['stop']]==v.native_stop,f'{dataset}/{x.problem_id}/B{x.budget}/r{v.round}')
   verify('raw_fixed_timing',close(float(z['ms']),v.solver_ms_observer))
   if counter:
    cc=counter[int(v.round)];verify('raw_counter_reference',list(map(int,[cc['completed'],cc['L'],cc['J'],cc['R']]))==got)
   rawcheck.append(dict(dataset=dataset,problem_id=x.problem_id,budget=x.budget,round=v.round,status='PASS',direct_counter_dump=bool(counter),independent_event_reference=True,stdout=str(so),stderr=str(se)))
  for k in ['I','L','J','R','P','requested_total']:
   want=rr['requested'].sum() if k=='requested_total' else rr[k].sum();verify('cell_sum_'+k,getattr(x,k)==want)
  cf=common[x.problem_id+'_B'+str(x.budget)];verify('common_objective_csv',close([x.common_initial,x.common_final],[float(cf['initial']),float(cf['final'])]))
  verify('derived_BRR_BAR',close([x.BRR,x.BAR],[rr.I.sum()/rr.requested.sum(),(rr.I==rr.requested).mean()]))
 for x in p.itertuples():
  a=c[(c.problem_id==x.problem_id)&(c.budget==x.budget_a)].iloc[0];b=c[(c.problem_id==x.problem_id)&(c.budget==x.budget_b)].iloc[0]
  verify('pair_deltas',all(getattr(x,'delta_'+k)==b[k]-a[k] for k in ['I','L','J','R','P']))
  pa=poses[dataset,x.problem_id,x.budget_a];pb=poses[dataset,x.problem_id,x.budget_b]
  verify('pair_pose_outlier_identity',(pa['final']==pb['final'])==bool(x.pose_bits_equal) and sum(u!=v for u,v in zip(pa['outliers'],pb['outliers']))==x.outlier_hamming)
  verify('pair_common_objective',close(x.common_improvement,a.common_final-b.common_final))
 cells.append(c);rounds.append(r);pairs.append(p)
cells=pd.concat(cells,ignore_index=True);rounds=pd.concat(rounds,ignore_index=True);pairs=pd.concat(pairs,ignore_index=True)
verify('fixed_shapes',len(cells)==160 and len(rounds)==640 and len(pairs)==120)
save('FIXED_RAW_RECONSTRUCTION.csv',rawcheck);save('FIXED_160_CELLS.csv',cells);save('FIXED_640_ROUNDS.csv',rounds)
# Copy no original input files; record snapshot identities from frozen inventory.
for dr in [D,H]:
 probs=json.loads((dr/'PROBLEMS.json').read_text())
 for q in probs:
  path=q.get('local_path',q.get('source_snapshot',q.get('snapshot')));expected=q.get('sha256',q.get('snapshot_sha256'))
  if path and expected:checkfile(path,expected)

# 2. Online V2 data: re-read 18 original CSVs; compare every parsed value with the old exploratory tables.
source_index=load(N/'REUSED_ONLINE_RAW_HASH_RECHECK.csv')
for x in source_index.itertuples():checkfile(x.path,x.sha256)
on=[];fr=[];callframes=[];online_id=[]
run_scene={'NI02':'fr1_xyz','NI03':'fr1_xyz','NI05':'fr1_desk','NI08':'fr1_desk','NI09':'fr3_walking_xyz','NI12':'fr3_walking_xyz'}
for run,scene in run_scene.items():
 def path(suffix):return Path(next(p for p in source_index.path if '/'+run+'_output/' in p and p.endswith('/'+suffix)))
 rr=pd.read_csv(path('realized_work.csv.rounds.csv'));cc=pd.read_csv(path('realized_work.csv'));rt=pd.read_csv(path('runtime_breakdown.csv'))
 verify('online_B10_schema',set(rr.requested)=={10} and set(rr.executed)=={1} and set(cc.status)=={'OK'},run)
 mapping={'frame_id':'frame','optimizer_invocation_id':'call','outer_completed':'I','active_edges':'E','jacobian_edge_evaluations':'J','residual_edge_evaluations':'R','lm_trials':'L','optimize_ms':'solver_ms','cap_reached':'cap','linear_solve_failures':'linear_fail','initial_robust_chi2':'initial_cost','final_robust_chi2':'final_cost','sparse_stop_reason':'sparse_stop','lm_stop_reason':'lm_stop'}
 x=rr.rename(columns=mapping)[['frame','call','round','I','E','J','R','L','solver_ms','cap','linear_fail','initial_cost','final_cost','sparse_stop','lm_stop']].copy();x['run']=run;x['scene']=scene;x['P']=x.J+x.R;x['EI']=x.E*x.I;x['requested']=rr.requested;x['active_vertices']=rr.active_vertices;x['hessian_dimension']=rr.hessian_dimension;x['accepted_trials']=rr.accepted_trials;x['rejected_trials']=rr.rejected_trials;x['residual_sweeps']=rr.residual_sweeps;x['jacobian_builds']=rr.jacobian_builds;x['schema_version']=rr.schema_version
 verify('online_processing_identities',(x.J==x.E*x.I).all() and (x.R==x.E*(x.I+x.L)).all() and (rr.linear_solve_attempts==rr.lm_trials).all(),run)
 verify('online_count_modes_consistent',(rr.outer_started==rr.outer_completed).all() and (rr.lm_trials==rr.accepted_trials+rr.rejected_trials).all(),run)
 c=cc.rename(columns={'frame_id':'frame','optimizer_invocation_id':'call','total_outer_completed':'I','total_lm_trials':'L','total_jacobian_edge_evaluations':'J','total_residual_edge_evaluations':'R','total_solver_core_ms':'counter_solver_ms','pose_optimization_total_ms':'counter_PO_ms'}).copy();c['P']=c.J+c.R;c['run']=run;c['scene']=scene
 sums=x.groupby('call')[['I','L','J','R']].sum();verify('online_round_call_sums',np.array_equal(sums.sort_index().values,c.set_index('call').sort_index()[['I','L','J','R']].values),run)
 for v in rt.itertuples():
  cs=c[c.frame==v.frame_index];verify('runtime_call_count',len(cs)==v.pose_optimization_calls,f'{run}/{v.frame_index}')
  if cs.empty:continue
  row=dict(run=run,scene=scene,frame=v.frame_index,calls=len(cs),**{k:cs[k].sum() for k in ['I','J','R','L','P']},solver_ms=1000*v.solver_core_seconds,full_PO_ms=1000*v.pose_optimization_seconds,call_status=';'.join(sorted(cs.status.unique())))
  fr.append(row)
 on.append(x);callframes.append(c)
 online_id.append(dict(run=run,scene=scene,calls=len(cc),rounds=len(rr),planned_frames=len(rt),submitted_PO_frames=rt.pose_optimization_calls.gt(0).sum(),I=x.I.sum(),L=x.L.sum(),J=x.J.sum(),R=x.R.sum(),P=x.P.sum(),schema=';'.join(map(str,rr.schema_version.unique())),variables=';'.join(map(str,x.hessian_dimension.unique())),status='PASS'))
on=pd.concat(on,ignore_index=True);fr=pd.DataFrame(fr);calls=pd.concat(callframes,ignore_index=True)
verify('online_31508_7877',len(on)==31508 and len(calls)==7877)
for name,new,keys in [('ROUND_WORK_EXPLORATORY.csv',on,['run','frame','call','round']),('FRAME_WORK_COMMON_TIMING.csv',fr,['run','frame'])]:
 old=load(A/name);a=old.sort_values(keys).reset_index(drop=True);b=new.sort_values(keys).reset_index(drop=True);verify('derived_row_count_'+name,len(a)==len(b))
 for col in old.columns:
  verify('derived_column_'+col,close(a[col],b[col]) if pd.api.types.is_numeric_dtype(a[col]) else (a[col].astype(str)==b[col].astype(str)).all(),name)
save('ONLINE_RUN_IDENTITIES.csv',online_id);save('ONLINE_ROUNDS_RECONSTRUCTED.csv',on);save('ONLINE_FRAME_COMMON_TIMING.csv',fr)

# 3. Mechanism dataset remains nested, observer timing is not online timing.
fix=load(F/'ROUND_REPLAY_METRICS.csv');ref=load(F/'SNAPSHOT_ROUND_REFERENCES.csv');fm=load(F/'FULL_REPLAY_METRICS.csv')
for p in [F/'MECHANISM_RESULT.json',F/'OFF_COUNT_PAIR_COMPARISON.csv',F/'THREE_REPEAT_STABILITY.csv',F/'PRODUCTION_REPLAY_CONSISTENCY.csv']:checkfile(p)
for x in fm.itertuples():
 so=checkfile(x.raw_stdout);se=checkfile(x.raw_stderr);r=refparse(se.read_text(),'ROUND_REFERENCE');rows=fix[(fix.scene==x.scene)&(fix.frame==x.frame)&(fix['mode']==x.mode)&(fix.rep==x.rep)]
 verify('mechanism_four_rounds',len(r)==len(rows)==4)
 for v in rows.itertuples():
  z=r[v.round];verify('mechanism_reference_csv',int(z['independent_post'])==v.outer_independent and int(z['independent_native_trials'])==v.LM_trials_independent and int(z['native_stop'])==v.native_stop and close(float(z['ms']),v.solver_ms_with_observer))
fix=fix.rename(columns={'outer_independent':'I','LM_trials_independent':'L','J_independent_path_reference':'J','R_independent_path_reference':'R','solver_ms_with_observer':'solver_ms'})
fix=fix.merge(ref[['scene','frame','round','active_edges']],on=['scene','frame','round'],validate='many_to_one').rename(columns={'active_edges':'E'});fix['P']=fix.J+fix.R;fix['problem']=fix.scene+':'+fix.frame.astype(str)
verify('mechanism_totals',list(fix[['I','L','J','R']].sum())==[2682,5778,774342,2399766])
verify('mechanism_proxy_ids',(fix.J==fix.E*fix.I).all() and (fix.R==fix.E*(fix.I+fix.L)).all())

# Experiment 1: same problems, component response (only I elasticity is E_W).
aggs=[];responses=[]
for ds,c in cells.groupby('dataset'):
 for scene in ['ALL']+sorted(c.scene.unique()):
  sub=c if scene=='ALL' else c[c.scene==scene]
  for b,g in sub.groupby('budget'):
   r=rounds[(rounds.dataset==ds)&(rounds.budget==b)];r=r if scene=='ALL' else r[r.scene==scene]
   aggs.append(dict(dataset=ds,scene=scene,budget=b,problems=len(g),eligible_rounds=len(r),**{k:int(g[k].sum()) for k in ['requested_total','I','L','J','R','P']},W=g.I.sum()/len(g),BRR=g.I.sum()/g.requested_total.sum(),BAR=(r.I==r.requested).mean(),unknown=int(g.C_unknown.sum()),failed=int(g.C_failed.sum()),zero=int(g.C_zero.sum())))
  for a,b in [(1,3),(3,5),(5,10)]:
   ga=sub[sub.budget==a];gb=sub[sub.budget==b]
   for k in ['requested_total','I','L','J','R','P']:
    va=ga[k].sum();vb=gb[k].sum();rel=(vb-va)/va if va else np.nan
    responses.append(dict(dataset=ds,scene=scene,budget_a=a,budget_b=b,component=k,total_a=va,total_b=vb,delta=vb-va,relative_change=rel,change_percent=rel*100,component_elasticity=rel/((b-a)/a),interpretation='E_W_EQUAL_PROBLEM_KNOWN_CALL_SCOPE' if k=='I' else 'DESCRIPTIVE_COMPONENT_ELASTICITY_NOT_NEW_METRIC'))
aggs=save('E1_BUDGET_COMPONENT_TOTALS.csv',aggs);responses=save('E1_ADJACENT_COMPONENT_RESPONSE.csv',responses)
pr=[]
for (ds,q),g in cells.groupby(['dataset','problem_id']):
 for a,b in [(1,3),(3,5),(5,10)]:
  x=g[g.budget==a].iloc[0];y=g[g.budget==b].iloc[0]
  for k in ['I','L','J','R','P']:
   pr.append(dict(dataset=ds,scene=x.scene,problem_id=q,budget_a=a,budget_b=b,component=k,value_a=x[k],value_b=y[k],relative_change=(y[k]-x[k])/x[k] if x[k] else np.nan,elasticity=((y[k]-x[k])/x[k])/((b-a)/a) if x[k] else np.nan))
save('E1_PER_PROBLEM_RESPONSE.csv',pr)

# Experiment 2: no outcome-driven trimming; fixed edge bins inherited from previous analysis.
on['edge_bin']=pd.cut(on.E,[0,100,300,500,np.inf],right=False).astype(str)
def groupstats(data,keys,fields):
 ans=[]
 for key,g in data.groupby(keys,observed=True):
  key=key if isinstance(key,tuple) else (key,);r=dict(zip(keys,key));r.update(n=len(g),physical_runs=g.run.nunique())
  for col in fields:
   v=g[col];r.update({col+'_min':v.min(),col+'_q25':v.quantile(.25),col+'_median':v.median(),col+'_q75':v.quantile(.75),col+'_max':v.max(),col+'_mean':v.mean(),col+'_sd':v.std(ddof=1),col+'_unique':v.nunique()})
  ans.append(r)
 return pd.DataFrame(ans)
fields=['E','L','J','R','P','solver_ms']
byi=save('E2_SAME_ITERATION_DISTRIBUTIONS.csv',groupstats(on,['I'],fields))
save('E2_ITERATION_EDGE_BIN_DISTRIBUTIONS.csv',groupstats(on,['I','edge_bin'],fields))
save('E2_RUN_ITERATION_EDGE_BIN.csv',groupstats(on,['run','I','edge_bin'],fields))
exact=save('E2_EXACT_RUN_I_E_GROUPS.csv',groupstats(on,['run','I','E'],['L','J','R','P','solver_ms']))
eligible=exact[exact.n>=2];var=eligible[eligible.L_unique>1]
# Every observed case is retained; example selection is deterministic, not a significance filter.
examples=var.sort_values(['n','run','I','E'],ascending=[False,True,True,True]).head(12)
save('E2_LARGEST_EXACT_GROUP_EXAMPLES.csv',examples)
# Counter semantics and algebraic redundancy, including scale-free identities where defined.
jwrite('ALGEBRA_AND_GROUP_CHECKS.json',dict(online_rounds=len(on),online_calls=len(calls),online_frames_with_PO=len(fr),I_total=int(on.I.sum()),L_total=int(on.L.sum()),J_total=int(on.J.sum()),R_total=int(on.R.sum()),P_total=int(on.P.sum()),extra_trials=int((on.L-on.I).sum()),ALM=float(on.L.sum()/on.I.sum()),Rretry=float((on.L.sum()-on.I.sum())/on.L.sum()),exact_same_run_I_E_groups=len(exact),replicated_exact_groups=len(eligible),replicated_exact_groups_variable_L=len(var),rows_in_replicated_exact_groups=int(eligible.n.sum()),rows_in_variable_L_groups=int(var.n.sum()),J_identity_error=int(abs(on.J-on.E*on.I).max()),R_identity_error=int(abs(on.R-on.E*(on.I+on.L)).max()),EL_identity_error=int(abs(on.E*on.L-(on.R-on.J)).max()),linear_failures=int(on.linear_fail.sum()),zero_I=int((on.I==0).sum()),zero_L=int((on.L==0).sum()),hessian_dimensions=sorted(map(int,on.hessian_dimension.unique())),cost_counter_warning='P is an edge-processing proxy, not independent FLOP measurement. Timing is descriptive and contains OS/scheduling effects.'))

# Experiment 3: mutually exclusive cap cross-tab plus non-exclusive retry frequency.
stops=[];plats=[];trans=[]
for ds,dr in rounds.groupby('dataset'):
 for scene in ['ALL']+sorted(dr.scene.unique()):
  rs=dr if scene=='ALL' else dr[dr.scene==scene]
  for b,g in rs.groupby('budget'):
   cap=g.I==g.requested;native=g.native_stop!='NO_LM_TERMINATION';retry=g.native_stop=='LM_MAX_TRIALS'
   stops.append(dict(dataset=ds,scene=scene,budget=b,rounds=len(g),cap_rounds=int(cap.sum()),pure_budget_rounds=int((cap&~native).sum()),cap_native_cooccurrence=int((cap&native).sum()),native_before_cap=int((~cap&native).sum()),other_no_native_before_cap=int((~cap&~native).sum()),retry_limited_total=int(retry.sum()),retry_at_cap=int((retry&cap).sum()),BAR=cap.mean(),retry_rate=retry.mean()))
 for scene in ['ALL']+sorted(dr.scene.unique()):
  cs=cells[(cells.dataset==ds)];cs=cs if scene=='ALL' else cs[cs.scene==scene]
  for a,b in [(1,3),(3,5),(5,10)]:
   counts=dict(dataset=ds,scene=scene,budget_a=a,budget_b=b,problems=cs.problem_id.nunique(),same_I=0,exact_work_plateau=0,exact_work_plateau_with_retry=0,more_I=0,more_P=0,same_pose=0,same_outliers=0,same_common=0)
   for q,g in cs.groupby('problem_id'):
    x=g[g.budget==a].iloc[0];y=g[g.budget==b].iloc[0];exact_work=all(x[k]==y[k] for k in ['I','L','J','R'])
    pa=poses[ds,q,a];pb=poses[ds,q,b]
    counts['same_I']+=int(x.I==y.I);counts['exact_work_plateau']+=exact_work;counts['exact_work_plateau_with_retry']+=int(exact_work and (x.LM_retry_limited_rounds>0 or y.LM_retry_limited_rounds>0));counts['more_I']+=int(y.I>x.I);counts['more_P']+=int(y.P>x.P);counts['same_pose']+=int(pa['final']==pb['final']);counts['same_outliers']+=int(pa['outliers']==pb['outliers']);counts['same_common']+=int(x.common_final==y.common_final)
   plats.append(counts)
 for q,g in dr.groupby('problem_id'):
  for a,b in [(1,3),(3,5),(5,10)]:
   for ri in range(4):
    x=g[(g.budget==a)&(g['round']==ri)].iloc[0];y=g[(g.budget==b)&(g['round']==ri)].iloc[0]
    trans.append(dict(dataset=ds,problem_id=q,budget_a=a,budget_b=b,round=ri,stop_a=x.native_stop,stop_b=y.native_stop,cap_a=bool(x.cap_reached),cap_b=bool(y.cap_reached),delta_I=int(y.I-x.I),delta_L=int(y.L-x.L)))
stops=save('E3_CAP_STOP_CROSSTAB.csv',stops);plats=save('E3_EXACT_WORK_PLATEAUS.csv',plats);save('E3_ALL_STOP_TRANSITIONS.csv',trans)
save('E3_STOP_STATE_DISTRIBUTIONS.csv',rounds.groupby(['dataset','scene','budget','native_stop']).size().reset_index(name='rounds'))
save('E3_ONLINE_NATIVE_STOPS.csv',on.groupby(['run','scene','sparse_stop','lm_stop']).size().reset_index(name='rounds'))

# Experiment 4: expose actual loss of information, without assigning truth labels to convergence.
col=[]
for (ds,b,I),g in cells.groupby(['dataset','budget','I']):
 if len(g)<2:continue
 col.append(dict(dataset=ds,budget=b,I=I,problems=len(g),problem_ids=';'.join(g.problem_id),distinct_BAR=g.BAR.nunique(),distinct_L=g.L.nunique(),distinct_P=g.P.nunique(),distinct_stop_patterns=g.native_stops.nunique(),L_min=g.L.min(),L_max=g.L.max(),P_min=g.P.min(),P_max=g.P.max()))
save('E4_EQUAL_I_OBSERVABILITY_COLLISIONS.csv',col)
reconstruct=[]
for (ds,q),g in cells.groupby(['dataset','problem_id']):
 for a,b in [(1,3),(3,5),(5,10)]:
  x=g[g.budget==a].iloc[0];y=g[g.budget==b].iloc[0]
  wx=x.BRR*x.requested_total/x.C_known;wy=y.BRR*y.requested_total/y.C_known
  actual=((y.I/x.I)-1)/((b-a)/a);rec=((wy/wx)-1)/((b-a)/a)
  verify('BRR_recovers_EW_fixed_denominators',abs(rec-actual)<1e-12)
  reconstruct.append(dict(dataset=ds,problem_id=q,budget_a=a,budget_b=b,W_a_reconstructed=wx,W_b_reconstructed=wy,E_W_reconstructed=rec,E_W_from_raw=actual,absolute_difference=abs(rec-actual)))
save('E4_BRR_TO_EW_RECONSTRUCTION.csv',reconstruct)

# Experiment 5: exact frozen grouped NNLS, no new hyperparameters or data-dependent exclusions.
models={'I':['I'],'I_J':['I','J'],'I_J_L':['I','J','L'],'I_J_R':['I','J','R'],'P':['P'],'P_L':['P','L']}
folds=[];coefrows=[];preds=[];rankrows=[]
def cv(data,group,target,label):
 cols_all=sorted(set(k for f in models.values() for k in f))
 verify('model_no_missing_'+label+target,np.isfinite(data[cols_all+[target]].to_numpy(float)).all())
 for held in sorted(data[group].unique()):
  tr=data[data[group]!=held];te=data[data[group]==held]
  verify('group_disjoint',held not in set(tr[group]),label+'/'+str(held))
  weight=1/np.sqrt(tr.groupby(group)[group].transform('size').to_numpy())
  for model,cols in models.items():
   x=tr[cols].to_numpy(float);z=te[cols].to_numpy(float);scale=np.sqrt((x*x).mean(axis=0));scale[scale==0]=1
   x=np.column_stack([np.ones(len(x)),x/scale]);z=np.column_stack([np.ones(len(z)),z/scale]);beta=nnls(x*weight[:,None],tr[target].to_numpy()*weight)[0];prediction=z@beta;err=prediction-te[target].to_numpy()
   folds.append(dict(dataset=label,target=target,heldout=held,model=model,n_train=len(tr),n_test=len(te),train_groups=tr[group].nunique(),MAE_ms=np.mean(abs(err)),RMSE_ms=np.sqrt(np.mean(err**2)),sum_absolute_error=float(abs(err).sum()),sum_squared_error=float((err**2).sum()),test_mean_ms=te[target].mean()))
   coefrows.append(dict(dataset=label,target=target,heldout=held,model=model,feature_order='intercept;'+';'.join(cols),training_scale=json.dumps(scale.tolist()),scaled_coefficients=json.dumps(beta.tolist()),training_groups=';'.join(map(str,sorted(tr[group].unique()))),rank=int(np.linalg.matrix_rank(x)),columns=x.shape[1],condition_number=float(np.linalg.cond(x))))
   if label in ['online_round','online_frame']:
    tmp=te[[k for k in ['run','scene','frame','call','round'] if k in te]].copy();tmp['dataset']=label;tmp['target']=target;tmp['model']=model;tmp['actual_ms']=te[target];tmp['predicted_ms']=prediction;tmp['error_ms']=err;preds.append(tmp)
cv(on,'run','solver_ms','online_round');cv(fr,'run','solver_ms','online_frame');cv(fr,'run','full_PO_ms','online_frame');cv(fix,'problem','solver_ms','fixed_round_observer')
folds=save('E5_GROUPED_HELDOUT_FOLDS.csv',folds);save('E5_MODEL_COEFFICIENTS_AND_SPLITS.csv',coefrows)
pd.concat(preds,ignore_index=True).to_csv(T/'E5_OUT_OF_RUN_PREDICTIONS.csv.gz',index=False,compression='gzip',float_format='%.17g')
summary=[]
for key,g in folds.groupby(['dataset','target','model']):
 summary.append(dict(zip(['dataset','target','model'],key),groups=len(g),observations=int(g.n_test.sum()),mean_group_MAE_ms=g.MAE_ms.mean(),sd_group_MAE_ms=g.MAE_ms.std(ddof=1),min_group_MAE_ms=g.MAE_ms.min(),max_group_MAE_ms=g.MAE_ms.max(),mean_group_RMSE_ms=g.RMSE_ms.mean(),sd_group_RMSE_ms=g.RMSE_ms.std(ddof=1),pooled_MAE_ms=g.sum_absolute_error.sum()/g.n_test.sum(),pooled_RMSE_ms=np.sqrt(g.sum_squared_error.sum()/g.n_test.sum())))
summary=save('E5_COST_MODEL_SUMMARY.csv',summary)
old=load(N/'LM_INCREMENTAL_HELDOUT_FOLDS.csv');keys=['dataset','target','heldout','model'];comp=folds.merge(old,on=keys,suffixes=('_new','_old'),validate='one_to_one');verify('old_fold_count',len(comp)==len(folds)==len(old))
for metric in ['MAE_ms','RMSE_ms']:
 comp[metric+'_absolute_difference']=abs(comp[metric+'_new']-comp[metric+'_old']);verify('historical_'+metric+'_reproduction',comp[metric+'_absolute_difference'].max()<1e-9,comp[metric+'_absolute_difference'].max())
save('E5_PREVIOUS_RESULT_REPRODUCTION.csv',comp)
comparisons=[]
for ds,tar in summary[['dataset','target']].drop_duplicates().itertuples(index=False):
 for a,b in [('I','I_J'),('I_J','I_J_L'),('I','P'),('P','P_L'),('I_J_L','P')]:
  x=summary[(summary.dataset==ds)&(summary.target==tar)&(summary.model==a)].iloc[0];y=summary[(summary.dataset==ds)&(summary.target==tar)&(summary.model==b)].iloc[0]
  f1=folds[(folds.dataset==ds)&(folds.target==tar)&(folds.model==a)].set_index('heldout');f2=folds[(folds.dataset==ds)&(folds.target==tar)&(folds.model==b)].set_index('heldout')
  for metric in ['MAE','RMSE']:
   k='mean_group_'+metric+'_ms';diff=f2[metric+'_ms']-f1[metric+'_ms']
   comparisons.append(dict(dataset=ds,target=tar,baseline=a,candidate=b,metric=metric,baseline_equal_group_error=x[k],candidate_equal_group_error=y[k],absolute_error_change=y[k]-x[k],relative_error_reduction_percent=100*(x[k]-y[k])/x[k],folds_better=int((diff<0).sum()),folds_equal=int((diff==0).sum()),folds_worse=int((diff>0).sum()),total_folds=len(diff),claim='PREDICTION_ERROR_CHANGE_NOT_RUNTIME_SAVING'))
save('E5_PAIRED_MODEL_ERROR_CHANGES.csv',comparisons)
# Severe algebraic dependence is disclosed rather than hidden through feature selection.
for label,df in [('online_round',on),('online_frame',fr),('fixed_round_observer',fix)]:
 for feats in [['I','J','L'],['J','R','P'],['I','J','R','L','P']]:
  x=df[feats].to_numpy(float);sc=np.sqrt((x*x).mean(axis=0));xx=np.column_stack([np.ones(len(x)),x/np.where(sc==0,1,sc)])
  rankrows.append(dict(dataset=label,features=';'.join(feats),columns=xx.shape[1],rank=int(np.linalg.matrix_rank(xx)),scaled_condition_number=np.linalg.cond(xx),note='J+R=P is exact; E varies so I,J,L may correlate without global exact linear dependence'))
save('E5_COLLINEARITY_AUDIT.csv',rankrows)
save('E5_WITHIN_RUN_CORRELATIONS.csv',on.groupby('run')[['I','E','J','R','L','P','solver_ms']].corr(method='spearman').reset_index().rename(columns={'level_1':'feature'}))

# Source and derived evidence are not silently altered during analysis.
for path,row in ledger.items():verify('source_unchanged',sha(path)==row['sha256'],path)
pd.DataFrame(ledger.values()).to_csv(EVID/'SOURCE_IDENTITIES_AND_HASH_RECHECK.csv',index=False)
pd.DataFrame(checks).to_csv(EVID/'NUMERIC_AND_SEMANTIC_CHECKS.csv',index=False)
jwrite('EXECUTION_SCOPE.json',dict(new_SLAM_runs=0,new_fixed_problem_solves=0,WAIT28='NOT_ESTABLISHED',new_prospective_runs=0,source_or_paper_modifications=0,hash_files=len(ledger),checks=len(checks),failed_checks=sum(r['status']!='PASS' for r in checks),python=sys.version,numpy=np.__version__,pandas=pd.__version__,scipy=scipy.__version__,platform=platform.platform(),fixed_data_aggregation='development and heldout separate; never merge with V1',models='historical frozen NNLS; complete physical run / whole fixed problem leave-one-out'))
print(summary.to_string(index=False));print('COMPLETED offline statistics',len(ledger),'files',len(checks),'checks',flush=True)
