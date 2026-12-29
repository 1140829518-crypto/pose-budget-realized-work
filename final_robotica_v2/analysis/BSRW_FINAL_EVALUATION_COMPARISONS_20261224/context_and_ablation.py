from pathlib import Path
import hashlib,json,ast
import pandas as pd,numpy as np
P=Path(__file__).resolve().parents[1];ROOT=P.parents[1];T=P/'TABLES';R=P/'REPORTS';V=P/'EVIDENCE'
h=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
# Read the already frozen explicit hashes without importing/running the historical audit script.
s=ROOT/'artifacts/BSRW_FINAL_SUBMISSION_READINESS_20261216/final_audit.py'
ids={}
for node in ast.walk(ast.parse(s.read_text())):
 if isinstance(node,ast.Dict):
  try:v=ast.literal_eval(node)
  except (ValueError,TypeError,SyntaxError):continue
  if isinstance(v,dict):
   for k,val in v.items():
    if isinstance(k,str) and isinstance(val,str) and len(val)==64 and k.endswith('.csv'):ids[k]=val
wanted=['artifacts/v5_sivp_online_resource_finalization_20261028/ESM_1/formal/FORMAL_RUN_INPUT.csv','artifacts/v5_sivp_online_resource_finalization_20261028/ESM_1/formal/FORMAL_INVOCATION_INPUT.csv','artifacts/PAPER2_CES_THREE_POINT_ENHANCEMENT_20261104/analysis_effective60/EFFECTIVE_60_RUN_RESULTS.csv','artifacts/PAPER2_CES_THREE_POINT_ENHANCEMENT_20261104/analysis_effective60/EFFECTIVE_60_INVOCATION_RECORDS.csv','CERES_VALIDATION_NEW_20261111/artifacts/CERES_VALIDATION_NEW_20261111/FORMAL_RUN_RESULTS.csv','CERES_VALIDATION_NEW_20261111/artifacts/CERES_VALIDATION_NEW_20261111/FORMAL_CALL_RESULTS.csv','CERES_VALIDATION_NEW_20261111/artifacts/CERES_VALIDATION_NEW_20261111/FORMAL_ROUND_RESULTS.csv']
log=[];data={}
for n in wanted:
 p=ROOT/n;actual=h(p);assert actual==ids[n],('HISTORICAL_HASH_MISMATCH',n)
 data[n]=pd.read_csv(p);log.append(dict(path=str(p),sha256=actual,expected_sha256=ids[n],status='PASS',rows=len(data[n]),source_manifest=str(s)))
pd.DataFrame(log).to_csv(V/'LEGACY_SELECTED_HASH_RECHECK.csv',index=False)
orig=data[wanted[0]];ext=data[wanted[2]];back=data[wanted[4]]
assert len(orig)==len(ext)==60 and len(data[wanted[1]])==len(data[wanted[3]])==9480
assert len(back)==50 and len(data[wanted[5]])==7590 and len(data[wanted[6]])==30360
hist=[]
for name,d,scene,br,bar,work,cap in [('V1_historical',orig,'sequence','realization_ratio','cap_hit_rate','realized_total','requested_total'),('V1_extension',ext,'scene','BRR','cap_hit_rate','realized_total','requested_total')]:
 for (sc,b),g in d.groupby([scene,'budget']):hist.append(dict(batch=name,scene=sc,backend='g2o_historical',budget=b,run_records=len(g),mean_reported_BRR=g[br].mean(),mean_reported_BAR=g[bar].mean(),mean_reported_logical_work=g[work].mean(),mean_reported_requested_capacity=g[cap].mean(),scope='LEGACY_V1_ONLY_NOT_RECOMPUTED_AS_V2'))
for (be,b),g in back.groupby(['backend','budget']):hist.append(dict(batch='CHAINED_OFFLINE_REPLAY_V1',scene='five_frozen_input_blocks',backend=be,budget=b,run_records=len(g),mean_reported_BRR=g.BRR.mean(),mean_reported_BAR=g.cap_hit_rate.mean(),mean_reported_logical_work=g.logical_outer_work.mean(),mean_reported_requested_capacity=g.requested_capacity.mean(),scope='CHAINED_V1_NATIVE_COUNTER_SEMANTICS_NOT_POOLED_WITH_V2'))
pd.DataFrame(hist).to_csv(T/'HISTORICAL_V1_SEPARATE_CONTEXT.csv',index=False)
proto=ROOT/'CERES_VALIDATION_NEW_20261111/artifacts/CERES_VALIDATION_NEW_20261111/REPLAY_VALIDATION_REPORT.md'
assert 'CHAINED_OFFLINE_REPLAY_V1' in proto.read_text()
(V/'LEGACY_PROTOCOL_REFERENCE.json').write_text(json.dumps({'path':str(proto),'sha256':h(proto),'interpretation':'prior-round output pose feeds next round, unlike production reset-to-initial V2; no reinterpretation or pooling'},indent=2))
# Explicit visibility contracts. Metrics alone vs metric+primitive views are not disguised algorithm ablations.
configs=[
 ('A1_BRR','BRR',False,False,False,False),
 ('A2_BRR_BAR','BRR+BAR',True,False,False,False),
 ('A3_BRR_EW','BRR+E_W',False,False,False,False),
 ('A4_THREE','BRR+BAR+E_W',True,False,False,False),
 ('A5_MULTILEVEL','Three + I/L/J/R/P records',True,True,False,False),
 ('A6_STOPS','Three + joint native-stop/cap records',True,False,True,False),
 ('A7_FULL','Joint work + stops + result pairing',True,True,True,True),
 ('A8_NATIVE_REFERENCE','Complete native logs + paired analysis',True,True,True,True)]
features=['budget_utilisation','call_mean_I_and_cross_budget_response','cap_frequency','internal_trial_and_edge_work','exact_I_L_J_R_plateau','cap_native_stop_cooccurrence','retry_limited_plateau','common_objective_pose_outlier_comparison']
rows=[];defs=[]
for id,label,bar,multi,stop,results in configs:
 statuses=['DIRECT','DERIVABLE_WITH_KNOWN_DENOMINATORS','DIRECT' if bar else 'ENDPOINT_ONLY_OTHERWISE_UNAVAILABLE','DIRECT' if multi else 'UNAVAILABLE','DERIVABLE' if multi else 'I_ONLY_INSUFFICIENT','DIRECT' if stop else 'UNAVAILABLE','DERIVABLE' if stop and multi else 'UNAVAILABLE','DIRECT' if results else 'UNAVAILABLE']
 rows.append(dict(configuration=id,label=label,**dict(zip(features,statuses))))
 defs.append(dict(configuration=id,shared_metadata='problem/dataset/scene IDs; budget; eligible executed round count; requested sum; known call count; paired budget IDs',metric_view=label,additional_primitives=('per-round I,E,L,J,R,P; ' if multi else '')+('per-round native stop AND cap indicator joined by round; ' if stop else '')+('final pose/outlier and common fixed-objective paired records' if results else ''),warning='No accuracy score; access contracts explicitly differ; deterministic derivation is permitted. A8 is information upper reference, not inferior baseline.'))
pd.DataFrame(rows).to_csv(T/'E4_INFORMATION_ABLATION_MATRIX.csv',index=False)
pd.DataFrame(defs).to_csv(T/'E4_VIEW_INPUT_CONTRACTS.csv',index=False)
# Actual per-configuration metric extracts allow review of the ablation rather than only an opinion table.
c=pd.read_csv(T/'FIXED_160_CELLS.csv');rr=pd.read_csv(T/'FIXED_640_ROUNDS.csv');ew=pd.read_csv(T/'E4_BRR_TO_EW_RECONSTRUCTION.csv')
meta=['dataset','scene','problem_id','budget','rounds','requested_total','C_known','BRR']
for id,label,bar,multi,stop,results in configs:
 pd.DataFrame(c[meta+(['BAR'] if bar else [])]).to_csv(T/(id+'_METRIC_VIEW.csv'),index=False)
 if id not in ['A1_BRR','A2_BRR_BAR']:ew.to_csv(T/(id+'_PAIRED_EW_VIEW.csv'),index=False)
 if multi:rr[['dataset','scene','problem_id','budget','round','requested','I','E','L','J','R','P']].to_csv(T/(id+'_MULTILEVEL_VIEW.csv'),index=False)
 if stop:rr[['dataset','scene','problem_id','budget','round','cap_reached','native_stop']].to_csv(T/(id+'_JOINT_STOP_VIEW.csv'),index=False)
# Algebra and endpoint constraints are data checked, not asserted novelty.
coll=pd.read_csv(T/'E4_EQUAL_I_OBSERVABILITY_COLLISIONS.csv')
summary=[]
for ds,g in coll.groupby('dataset'):
 summary.append(dict(dataset=ds,equal_I_groups=len(g),equal_I_groups_different_BAR=int((g.distinct_BAR>1).sum()),equal_I_groups_different_L=int((g.distinct_L>1).sum()),equal_I_groups_different_P=int((g.distinct_P>1).sum()),equal_I_groups_different_stop_pattern=int((g.distinct_stop_patterns>1).sum()),inference='Descriptive observability; groups overlap budgets and are not independent subjects'))
pd.DataFrame(summary).to_csv(T/'E4_ACTUAL_INFORMATION_LOSS_COUNTS.csv',index=False)
# Source locations for cost boundaries and event semantics, not new instrumentation.
src=ROOT/'artifacts/BSRW_APPROVED_MEASUREMENT_BUILD_20261222_17/source_candidate'
notes=[('src/Optimizer.cc','ScopedRealizedWorkInvocation',977,'COUNT_ONLY-specific PO timer stops before Store; not identical to common full-PO wrapper'),('src/Optimizer.cc','Optimizer::PoseOptimization',1562,'Common full-PO timer surrounds Body and includes Store/body cleanup; per-frame runtime_breakdown is the common target'),('src/Optimizer.cc','ExperimentTimingAggregate',1603,'Common solver-core aggregation; frame totals may contain multiple PO calls'),('Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.cpp','native LM control',132,'Independent control states must retain audited implementation version; not generic convergence certificates')]
pd.DataFrame([dict(path=str(src/f),sha256=h(src/f),function=fun,line=line,interpretation=note) for f,fun,line,note in notes]).to_csv(T/'SOURCE_TIMING_AND_STATE_LOCATIONS.csv',index=False)
print('Historical selected files verified:',len(log),'Ablation configurations:',len(configs))
print(pd.DataFrame(summary).to_string(index=False))
