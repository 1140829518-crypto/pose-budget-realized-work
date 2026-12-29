from pathlib import Path
import pandas as pd,numpy as np,json
from scipy.optimize import nnls
P=Path(__file__).resolve().parent; A=P.parent/'BSRW_ADAPTIVE_BUDGET_FEASIBILITY_20261223'; F=P.parent/'BSRW_FIXED_REPLAY_RESULTS_20261223'
on=pd.read_csv(A/'ROUND_WORK_EXPLORATORY.csv'); fr=pd.read_csv(A/'FRAME_WORK_COMMON_TIMING.csv'); fix=pd.read_csv(F/'ROUND_REPLAY_METRICS.csv'); ref=pd.read_csv(F/'SNAPSHOT_ROUND_REFERENCES.csv')
fix=fix.rename(columns={'outer_independent':'I','LM_trials_independent':'L','J_independent_path_reference':'J','R_independent_path_reference':'R','solver_ms_with_observer':'solver_ms'})
fix=fix.merge(ref[['scene','frame','round','active_edges']],on=['scene','frame','round'],validate='many_to_one').rename(columns={'active_edges':'E'})
fix['P']=fix.J+fix.R; fix['problem']=fix.scene+':'+fix.frame.astype(str)
models={'I':['I'],'I_J':['I','J'],'I_J_L':['I','J','L'],'I_J_R':['I','J','R'],'P':['P'],'P_L':['P','L']}
(P/'MODEL_ANALYSIS_SPECIFICATION.md').write_text('离线探索性增量分析：预先固定NNLS非负线性模型+截距；模型I、I+J、I+J+L、I+J+R、P、P+L；不调参。在线按六个物理run留一验证；固定问题按24个problem整体留一，六个重复不得拆分训练测试。训练按组等权，训练内RMS缩放。报告各组MAE与等组平均，不作确认性显著性检验。诊断观察器计时不能估计在线非劣效。\n')
folds=[]
def cv(d,group,target,dataset):
 for held in sorted(d[group].unique()):
  tr=d[d[group]!=held];te=d[d[group]==held];weights=1/np.sqrt(tr.groupby(group)[group].transform('size').to_numpy())
  for model,cols in models.items():
   x=tr[cols].to_numpy(float); z=te[cols].to_numpy(float);scale=np.sqrt((x*x).mean(axis=0));scale[scale==0]=1
   x=np.column_stack([np.ones(len(x)),x/scale]);z=np.column_stack([np.ones(len(z)),z/scale]);coef=nnls(x*weights[:,None],tr[target].to_numpy()*weights)[0]
   err=z@coef-te[target].to_numpy();folds.append(dict(dataset=dataset,target=target,heldout=held,model=model,n_test=len(te),MAE_ms=np.mean(abs(err)),RMSE_ms=np.sqrt(np.mean(err**2))))
cv(on,'run','solver_ms','online_round');cv(fr,'run','solver_ms','online_frame');cv(fr,'run','full_PO_ms','online_frame');cv(fix,'problem','solver_ms','fixed_round_observer')
f=pd.DataFrame(folds);f.to_csv(P/'LM_INCREMENTAL_HELDOUT_FOLDS.csv',index=False);f.groupby(['dataset','target','model']).agg(mean_group_MAE_ms=('MAE_ms','mean'),sd_group_MAE_ms=('MAE_ms','std'),groups=('heldout','size')).reset_index().to_csv(P/'LM_INCREMENTAL_COST_SUMMARY.csv',index=False)
rows=[]
for label,d in [('online',on),('fixed_unique',fix[(fix['mode']=='OFF')&(fix['rep']==1)])]:
 assert np.allclose(d.J,d.E*d.I) and np.allclose(d.R,d.E*(d.I+d.L))
 d=d.copy();d['edge_bin']=pd.cut(d.E,[0,100,300,500,np.inf],right=False).astype(str);stop='lm_stop' if label=='online' else 'native_stop'
 for dimension in ['all','scene',stop,'edge_bin']:
  groups=[('all',d)] if dimension=='all' else d.groupby(dimension)
  for key,g in groups:
   I=g.I.sum();L=g.L.sum();rows.append(dict(dataset=label,dimension=dimension,group=key,rounds=len(g),I=I,L=L,extra=L-I,J=g.J.sum(),R=g.R.sum(),A_LM=L/I if I else None,R_retry=(L-I)/L if L else None,mean_I=g.I.mean(),mean_L=g.L.mean(),mean_edges=g.E.mean(),mean_solver_ms=g.solver_ms.mean()))
pd.DataFrame(rows).to_csv(P/'LM_STATE_GRAPH_SUMMARY.csv',index=False)
checks=dict(online_rounds=len(on),fixed_replays=len(fix)/4,fixed_optimize=len(fix),fixed_totals={k:float(fix[k].sum()) for k in ['I','L','J','R']},online_identity_max_error_J=float(abs(on.J-on.E*on.I).max()),online_identity_max_error_R=float(abs(on.R-on.E*(on.I+on.L)).max()),online_linear_failures=float(on.linear_fail.sum()),zero_outer_rounds=int((on.I==0).sum()),zero_LM_rounds=int((on.L==0).sum()))
(P/'LM_ALGEBRA_AND_TOTAL_CHECKS.json').write_text(json.dumps(checks,indent=2));print(f.groupby(['dataset','target','model']).MAE_ms.mean().to_string())
