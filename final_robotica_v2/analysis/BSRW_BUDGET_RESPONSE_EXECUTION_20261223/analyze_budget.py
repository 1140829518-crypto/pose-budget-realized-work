from pathlib import Path
import csv,json,hashlib,struct,math,collections
import numpy as np
from scipy.spatial.transform import Rotation
P=Path(__file__).resolve().parent;R=P/'RETURN/qualification';O=P/'RETURN/offline';DES=P.parent/'BSRW_STOP_STATE_BUDGET_RESPONSE_DESIGN_20261223';OLD=P.parent/'BSRW_FIXED_REPLAY_RESULTS_20261223'
def read(p):return list(csv.DictReader(p.open()))
def save(n,rows):
 keys=list(dict.fromkeys(k for r in rows for k in r))
 with (P/n).open('w',newline='')as f:w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def verify(root):
 rows=[]
 for l in (root/'SHA256SUMS').read_text().splitlines():
  h,n=l.split(maxsplit=1);assert '..' not in Path(n).parts and not Path(n).is_absolute();assert sha(root/n)==h;rows.append(dict(root=str(root),path=n,sha256=h,status='PASS'))
 return rows
hashes=verify(R)+verify(O);save('RETURN_HASH_VERIFICATION.csv',hashes)
state=json.loads((R/'FINAL_STATUS.json').read_text());assert state['started']==85 and state['observed_optimize']==308 and state['response_completed']==72 and state['boundary_completed']==10 and state['bridge_completed']==3
assert not state['remaining_own_diagnostic_pids'];assert all(x['exit']==0 and not x['timed_out']for x in state['runs'])
plan=read(DES/'BUDGET_RESPONSE_96_CELL_PLAN.csv');oldmetrics=read(OLD/'FULL_REPLAY_METRICS.csv')
common={};label=None
for l in (O/'COMMON_OBJECTIVES.stdout').read_text().splitlines():
 if l.startswith('OFFLINE_CASE '):label=l.split()[1]
 if l.startswith('COMMON '):common[label]=dict(s.split('=',1)for s in l.split()[1:])
assert len(common)==96 and json.loads((O/'EXIT.json').read_text())['exit']==0
names={0:'NO_LM_TERMINATION',1:'LM_MAX_TRIALS',2:'LM_ZERO_GAIN',3:'LM_SMALL_IMPROVEMENT'}
def bitsfloat(x):return struct.unpack('d',struct.pack('Q',int(x)))[0]
def pose(bits):
 a=[bitsfloat(x)for x in bits];assert len(a)==7 and np.isfinite(a).all();return np.array(a)
def parsed(text):
 rr={};r=None
 for l in text.splitlines():
  t=l.split()
  if not t:continue
  if t[0]=='INITIAL':initial=t[1:]
  elif t[0]=='GRAPH':edges=int(t[1])
  elif t[0]=='ROUND':r=int(t[1]);rr[r]={'requested':int(t[2]),'init':int(t[3]),'before':None,'after':[]}
  elif t[0]=='BEFORE':rr[r]['before']=t[1:]
  elif t[0]=='ACTIVE':rr[r]['E']=int(t[1]);rr[r]['active']=list(map(int,t[2:]));assert len(rr[r]['active'])==rr[r]['E']
  elif t[0]=='AFTER':rr[r]['after'].append(t[1:])
  elif t[0]=='SOLVED':rr[r].update(result=int(t[1]),native=int(t[2]),pre=int(t[3]),post=int(t[4]),pose=t[5:])
  elif t[0]=='FINAL':final=t[1:]
  elif t[0]=='OUTLIERS':outliers=t[1]
 return dict(initial=initial,final=final,edges=edges,rounds=rr,outliers=outliers)
def stderr_rows(text,prefix):
 ans={}
 for l in text.splitlines():
  if l.startswith(prefix+' '):t=l.split();ans[int(t[1])]=dict(x.split('=',1)for x in t[2:])
 return ans
cells=[];rounds=[];rawcounts=[];poses={};nativebytes={};outliers={};actives={};snapinitial={}
for cell in plan:
 q=cell['problem_id'];b=int(cell['budget']);scene=cell['scene'];frame=int(cell['frame']);snapshot=Path(cell['source_snapshot']);assert sha(snapshot)==cell['snapshot_sha256']
 if b==10:
  so=Path(cell['old_stdout']);se=Path(cell['old_stderr']);assert sha(so)==cell['old_stdout_sha256']==cell['snapshot_sha256'];assert sha(se)==cell['old_stderr_sha256'];source='REUSED_COUNT_ONLY_REP1';run=next(x for x in oldmetrics if x['scene']==scene and int(x['frame'])==frame and x['mode']=='COUNT_ONLY'and x['rep']=='1');wall=float(run['wall_seconds_auxiliary'])
 else:
  run=next(x for x in state['runs']if x['phase']=='response'and x['fixture']['problem_id']==q and int(x['command'][3])==b);so=R/run['label']/'stdout';se=R/run['label']/'stderr';source='NEW_COUNT_ONLY';wall=run['wall_seconds_auxiliary']
 text=so.read_text();data=parsed(text);nativebytes[q,b]=data['final'];poses[q,b]=pose(data['final']);outliers[q,b]=data['outliers'];snapinitial[q]=data['initial'];stderr=se.read_text();refs=stderr_rows(stderr,'ROUND_REFERENCE');raw=stderr_rows(stderr,'RAW_WORK');assert len(data['rounds'])==len(refs)==4
 assert text.split('ROUND ',1)[0]==snapshot.read_text().split('ROUND ',1)[0]
 I=L=J=Residual=cap=0;cost=0;stops=[]
 for r,d in data['rounds'].items():
  v=refs[r];i=int(v['independent_post']);l=int(v['independent_native_trials']);e=d['E'];j=e*i;res=e*(i+l);stop=int(v['native_stop']);assert d['pre']==d['post']==int(v['independent_pre'])==i;assert d['requested']==b and d['before']==data['initial'];assert d['native']==stop and d['result']==int(v['result'])==i;assert e>0 and d['init']==1 and 0<i<=b
  if b!=10:
   rawv=raw[r];assert int(rawv['completed'])==int(rawv['started'])==i and int(rawv['L'])==l and int(rawv['J'])==j and int(rawv['R'])==res and int(rawv['requested'])==b and int(rawv['cap'])==(i==b) and int(rawv['linear_fail'])==0
   rawcounts.append(dict(problem_id=q,budget=b,round=r,**rawv,evidence='RAW_SCALARS_AND_INDEPENDENT_EVENTS'))
  else:rawcounts.append(dict(problem_id=q,budget=b,round=r,evidence='LEGACY_RUNTIME_EQUALITY_CHECK_PLUS_SERIALIZED_INDEPENDENT_REFERENCES',completed=i,L=l,J=j,R=res))
  I+=i;L+=l;J+=j;Residual+=res;cap+=i==b;cost+=float(v['ms']);stops.append(names[stop]);after=d['after'];assert len(after)==data['edges'];support=sum(int(x[1])==0 for x in after);actives[q,b,r]=d['active']
  rounds.append(dict(problem_id=q,scene=scene,frame=frame,budget=b,round=r,requested=b,I=i,L=l,extra_trials=l-i,E=e,J=j,R=res,P=j+res,cap_reached=i==b,native_stop=names[stop],classification='LM_RETRY_LIMITED'if stop==1 else 'BUDGET_REACHED_NO_LM_TERMINATION'if stop==0 else 'NATIVE_STOP_CANDIDATE',post_round_active=support,native_initial_cost=float(v['initial_fixed_active_robust_cost']),native_final_cost=float(v['final_fixed_active_robust_cost']),solver_ms_observer=float(v['ms']),evidence=source))
 cf=common[q+'_B'+str(b)];c0=float(cf['initial']);c1=float(cf['final']);assert math.isfinite(c0+c1)
 finalsupport=sum(int(x[1])==0 for x in data['rounds'][3]['after'])
 cells.append(dict(problem_id=q,scene=scene,frame=frame,budget=b,source=source,mode='COUNT_ONLY',rounds=4,requested_total=4*b,I=I,L=L,extra_trials=L-I,J=J,R=Residual,P=J+Residual,BRR=I/(4*b),BAR=cap/4,W_iterations_per_known_PO=I,C_known=1,C_eligible=1,C_zero=0,C_failed=0,C_unknown=0,common_initial=c0,common_final=c1,common_reduction=c0-c1,common_initial_active=int(cf['initial_active']),final_active_support=finalsupport,outlier_bitmap_ones=data['outliers'].count('1'),solver_ms_with_observer=cost,wall_seconds_auxiliary=wall,LM_retry_limited_rounds=stops.count('LM_MAX_TRIALS'),native_stops=';'.join(stops),raw_stdout=str(so),raw_stderr=str(se),input_sha256=cell['snapshot_sha256']))
save('BUDGET_RESPONSE_96_CELLS.csv',cells);save('ROUND_RESPONSE_384.csv',rounds);save('COUNT_REFERENCE_COMPARISON.csv',rawcounts)
pairs=[];trans=[]
for q in sorted({x['problem_id']for x in cells}):
 for a,b in [(1,3),(3,5),(5,10)]:
  x=next(x for x in cells if x['problem_id']==q and x['budget']==a);y=next(x for x in cells if x['problem_id']==q and x['budget']==b);pa=poses[q,a];pb=poses[q,b];ra=Rotation.from_quat(pa[:4]);rb=Rotation.from_quat(pb[:4]);dr=rb*ra.inv();translation=pb[4:]-dr.apply(pa[4:]);equal=nativebytes[q,a]==nativebytes[q,b];angle=0 if equal else math.degrees(dr.magnitude());td=0 if equal else float(np.linalg.norm(translation));od=sum(u!=v for u,v in zip(outliers[q,a],outliers[q,b]));improvement=x['common_final']-y['common_final'];deltaI=y['I']-x['I'];deltaP=y['P']-x['P'];retry=x['LM_retry_limited_rounds']>0 or y['LM_retry_limited_rounds']>0
  c='EXACT_WORK_AND_SOLUTION_PLATEAU'if deltaI==0 and deltaP==0 and equal and od==0 and improvement==0 else 'MORE_OUTER_WORK'if deltaI>0 else 'FEWER_OUTER_WORK'if deltaI<0 else 'SAME_OUTER_DIFFERENT_INTERNAL_OR_SOLUTION'
  pairs.append(dict(problem_id=q,scene=x['scene'],frame=x['frame'],budget_a=a,budget_b=b,I_a=x['I'],I_b=y['I'],delta_I=deltaI,L_a=x['L'],L_b=y['L'],delta_L=y['L']-x['L'],delta_J=y['J']-x['J'],delta_R=y['R']-x['R'],P_a=x['P'],P_b=y['P'],delta_P=deltaP,E_W=((y['I']-x['I'])/x['I'])/((b-a)/a),common_a=x['common_final'],common_b=y['common_final'],common_improvement=improvement,relative_common_improvement=improvement/x['common_final']if x['common_final'] else 'NA',translation_delta_m=td,rotation_delta_deg=angle,pose_bits_equal=equal,outlier_hamming=od,delta_support=y['final_active_support']-x['final_active_support'],response_class=c,retry_limited_either_budget=retry,improvement_per_extra_P=improvement/deltaP if deltaP>0 else 'NA'))
  for r in range(4):
   ar=next(z for z in rounds if (z['problem_id'],z['budget'],z['round'])==(q,a,r));br=next(z for z in rounds if (z['problem_id'],z['budget'],z['round'])==(q,b,r));trans.append(dict(problem_id=q,budget_a=a,budget_b=b,round=r,stop_a=ar['native_stop'],cap_a=ar['cap_reached'],stop_b=br['native_stop'],cap_b=br['cap_reached'],delta_I=br['I']-ar['I'],delta_L=br['L']-ar['L'],active_sets_equal=actives[q,a,r]==actives[q,b,r],note='DIFFERENT_NATIVE_OBJECTIVES_NOT_DIRECTLY_COMPARED'))
save('PAIRED_BUDGET_RESPONSE_72.csv',pairs);save('STOP_TRANSITIONS_288.csv',trans)
summary=[]
for scene in ['ALL','fr1_xyz','fr1_desk','fr3_walking_xyz']:
 for b in [1,3,5,10]:
  xs=[x for x in cells if x['budget']==b and (scene=='ALL'or x['scene']==scene)];n=len(xs);s={k:sum(x[k]for x in xs)for k in ['I','L','J','R','P','requested_total']};summary.append(dict(scene=scene,budget=b,problems=n,**s,W=s['I']/n,BRR=s['I']/s['requested_total'],BAR=sum(x['BAR']*4 for x in xs)/(4*n),mean_common_final=np.mean([x['common_final']for x in xs]),LM_retry_limited_rounds=sum(x['LM_retry_limited_rounds']for x in xs)))
save('BUDGET_AGGREGATES.csv',summary)
phen=[]
for a,b in [(1,3),(3,5),(5,10)]:
 xs=[x for x in pairs if x['budget_a']==a and x['budget_b']==b]
 for c in sorted(set(x['response_class']for x in xs)):
  for retry in [False,True]:
   sub=[x for x in xs if x['response_class']==c and x['retry_limited_either_budget']==retry]
   if sub:phen.append(dict(a=a,b=b,classification=c,retry_limited=retry,n=len(sub),denominator=24,percent=len(sub)/24*100,problem_ids=';'.join(x['problem_id']for x in sub),representative_first_id=sub[0]['problem_id']))
save('RESPONSE_PHENOMENA_COUNTS.csv',phen)
bridge=[];boundary=[]
for x in state['runs']:
 if x['phase']=='bridge':
  q=x['fixture'];f=next(c['source_snapshot']for c in plan if c['problem_id']==q['problem_id']);assert (R/x['label']/'stdout').read_bytes()==Path(f).read_bytes();bridge.append(dict(label=x['label'],byte_match=True,optimize=4,stdout_sha=sha(R/x['label']/'stdout')))
 if x['phase']=='boundary':boundary.append(dict(label=x['label'],exit=x['exit'],optimize=x['observed_optimize'],stdout=(R/x['label']/'stdout').read_text() if x['label'].startswith(('E0','F0','F1')) else 'native snapshot preserved in RETURN',stderr_path=str(R/x['label']/'stderr'),interpretation='SYNTHETIC_BOUNDARY_NOT_REAL_NUMERICAL_FAILURE'))
save('B10_BRIDGE_AUDIT.csv',bridge);save('BOUNDARY_RESULTS.csv',boundary)
key=[x for x in pairs if x['budget_a']==5];report=dict(status='FIXED_DEVELOPMENT_GRAPH_DESCRIPTIVE_RESULTS',new_processes=85,new_optimize=308,reused_B10=24,response_cells=96,cell_outer_total=sum(x['I']for x in cells),five_to_ten=dict(extra_outer=sum(x['delta_I']>0 for x in key),same_outer=sum(x['delta_I']==0 for x in key),fewer_outer=sum(x['delta_I']<0 for x in key),extra_P=sum(x['delta_P']>0 for x in key),exact_plateau=sum(x['response_class']=='EXACT_WORK_AND_SOLUTION_PLATEAU'for x in key),objective_improved_sign_only=sum(x['common_improvement']>0 for x in key),objective_worsened_sign_only=sum(x['common_improvement']<0 for x in key),objective_equal=sum(x['common_improvement']==0 for x in key),changed_outliers=sum(x['outlier_hamming']>0 for x in key),changed_pose_bits=sum(not x['pose_bits_equal']for x in key)),WAIT28='NOT_ESTABLISHED',new_online_runs=0)
(P/'SCIENTIFIC_RESULT.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));print(summary[:4])
