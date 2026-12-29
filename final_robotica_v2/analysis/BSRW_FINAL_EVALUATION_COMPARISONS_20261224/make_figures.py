from pathlib import Path
import os,json
os.environ.setdefault('MPLCONFIGDIR','/tmp/bsrw_comparison_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np,pandas as pd
P=Path(__file__).resolve().parents[1];T=P/'TABLES';F=P/'FIGURES'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.top':False,'axes.spines.right':False,'savefig.facecolor':'white','svg.fonttype':'none','pdf.fonttype':42})
colors=['#0072B2','#E69F00','#009E73','#CC79A7','#D55E00','#56B4E9'];ledger=[]
def out(fig,name,caption,sources):
 for ext in ['png','pdf','svg']:fig.savefig(F/(name+'.'+ext),dpi=600,bbox_inches='tight')
 ledger.append(dict(figure=name,caption=caption,data_sources=';'.join(sources)));plt.close(fig)
a=pd.read_csv(T/'E1_BUDGET_COMPONENT_TOTALS.csv');on=pd.read_csv(T/'ONLINE_ROUNDS_RECONSTRUCTED.csv')
fig,axs=plt.subplots(1,2,figsize=(9,3.6))
for ax,ds,title in zip(axs,['development','heldout'],['Development: 24 fixed problems','Held-out: 16 fixed problems']):
 g=a[(a.dataset==ds)&(a.scene=='ALL')].sort_values('budget')
 for k,color,marker in zip(['requested_total','I','L','J','R','P'],['#666666']+colors,['x','o','s','^','D','v']):
  ax.plot(g.budget,g[k]/g[k].iloc[0],marker=marker,color=color,label='Requested capacity' if k=='requested_total' else k,linestyle='--' if k=='requested_total' else '-',markersize=4,linewidth=1.3)
 ax.set(title=title,xlabel='Requested per-round budget',ylabel='Total component / its B1 total');ax.set_xticks([1,3,5,10]);ax.grid(alpha=.2)
axs[1].legend(loc='upper left',bbox_to_anchor=(1,1),frameon=False);fig.tight_layout()
out(fig,'F01_NOMINAL_AND_MULTILEVEL_RESPONSE','Each component is normalised to its own B1 total. I,L,J,R,P have different physical units; normalisation does not make them interchangeable. No runtime saving is inferred.',['E1_BUDGET_COMPONENT_TOTALS.csv'])
# Full observed distributions: all outliers included, time and larger processing counts use log scale.
fig,axs=plt.subplots(2,3,figsize=(11,6.8));ivals=sorted(on.I.unique())
for ax,k in zip(axs.ravel(),['E','L','J','R','P','solver_ms']):
 groups=[on[on.I==i][k].values for i in ivals]
 b=ax.boxplot(groups,labels=[str(int(i)) for i in ivals],showfliers=True,patch_artist=True,flierprops=dict(marker='.',markersize=1.2,alpha=.25),medianprops=dict(color='#111111'))
 for box in b['boxes']:box.set_facecolor('#86bbd8')
 if k in ['J','R','P','solver_ms']:ax.set_yscale('log')
 ax.set_xlabel('Completed outer iterations I');ax.set_ylabel('optimize time (ms, log)' if k=='solver_ms' else k+(' (log)' if k in ['J','R','P'] else ''));ax.grid(axis='y',alpha=.2)
fig.suptitle('31,508 online rounds; six physical runs (descriptive, nested observations)',y=1.01);fig.tight_layout()
out(fig,'F02_SAME_I_WORK_DISTRIBUTIONS','Box: quartiles, median; whiskers: 1.5 IQR; every outlying observation remains plotted and stored. I=10 has one observation, not a population distribution. Log axes retain full tails.',['ONLINE_ROUNDS_RECONSTRUCTED.csv','E2_SAME_ITERATION_DISTRIBUTIONS.csv'])
fig,axs=plt.subplots(1,2,figsize=(10,4))
s=axs[0].scatter(on.I,on.P,c=on.E,cmap='viridis',s=3,alpha=.35,rasterized=True);axs[0].set(xlabel='Completed outer iterations I',ylabel='P = J + R',title='Iteration count leaves internal effort unresolved');fig.colorbar(s,ax=axs[0],label='Active edges E')
s=axs[1].scatter(on.P,on.solver_ms,c=on.L/on.I,cmap='plasma',s=3,alpha=.35,rasterized=True);axs[1].set(xlabel='P = J + R',ylabel='optimize time (ms, log)',title='Processing proxy and elapsed time');axs[1].set_yscale('log');fig.colorbar(s,ax=axs[1],label='L / I (descriptive ratio)');fig.tight_layout()
out(fig,'F03_OBSERVED_SCATTER','All 31,508 real rounds are shown without downsampling. Shared I is not shared graph size. Colour and association do not establish causal timing effects.',['ONLINE_ROUNDS_RECONSTRUCTED.csv'])
# Exact within-run I/E groups chosen by size before examining direction, not selected for favourable effect.
examples=pd.read_csv(T/'E2_LARGEST_EXACT_GROUP_EXAMPLES.csv').head(4)
fig,axs=plt.subplots(2,2,figsize=(9,6.8))
for ax,ex in zip(axs.ravel(),examples.itertuples()):
 g=on[(on.run==ex.run)&(on.I==ex.I)&(on.E==ex.E)];s=ax.scatter(g.L,g.solver_ms,c=g.P,cmap='viridis',s=25,alpha=.7)
 ax.set(title=f'{ex.run}: I={int(ex.I)}, E={int(ex.E)}, n={len(g)}',xlabel='LM trials L',ylabel='optimize time (ms, log)');ax.set_yscale('log');ax.grid(alpha=.2);fig.colorbar(s,ax=ax,label='P = J + R')
fig.tight_layout();out(fig,'F04_EXACT_I_E_WITHIN_RUN','The four largest same-run exact-(I,E) groups with varying L. Selection: descending group size then run/I/E. All groups are in CSV. Large timing tails are retained and cannot be attributed to LM trials alone.',['E2_LARGEST_EXACT_GROUP_EXAMPLES.csv','ONLINE_ROUNDS_RECONSTRUCTED.csv'])
st=pd.read_csv(T/'E3_CAP_STOP_CROSSTAB.csv');pl=pd.read_csv(T/'E3_EXACT_WORK_PLATEAUS.csv')
fig,axs=plt.subplots(1,3,figsize=(12,3.8))
for ax,ds in zip(axs[:2],['development','heldout']):
 g=st[(st.dataset==ds)&(st.scene=='ALL')].sort_values('budget');x=np.arange(4);bottom=np.zeros(4)
 for k,color,label in [('pure_budget_rounds','#D55E00','Cap; no LM termination'),('cap_native_cooccurrence','#E69F00','Cap + native termination'),('native_before_cap','#0072B2','Native stop before cap')]:
  v=g[k].values;ax.bar(x,v,bottom=bottom,color=color,label=label);bottom+=v
 ax.set_xticks(x);ax.set_xticklabels(['B1','B3','B5','B10']);ax.set(title=ds.capitalize(),ylabel='Rounds');ax.set_ylim(0,105 if ds=='development' else 70)
g=pl[(pl.scene=='ALL')&(pl.budget_a==5)&(pl.budget_b==10)].set_index('dataset').loc[['development','heldout']]
axs[2].bar([0,1],g.exact_work_plateau_with_retry,color='#D55E00',label='Contains LM trial-limit stop');axs[2].bar([0,1],g.exact_work_plateau-g.exact_work_plateau_with_retry,bottom=g.exact_work_plateau_with_retry,color='#cccccc',label='No trial-limit stop recorded');axs[2].set_xticks([0,1]);axs[2].set_xticklabels(['Development','Held-out']);axs[2].set(title='Exact B5/B10 work plateaus',ylabel='Problems')
for i,row in enumerate(g.itertuples()):axs[2].text(i,row.exact_work_plateau+.4,f'{row.exact_work_plateau_with_retry}/{row.exact_work_plateau} with trial limit',ha='center',fontsize=7)
axs[0].legend(loc='upper center',bbox_to_anchor=(1.05,-.17),ncol=1,frameon=False,fontsize=8);axs[2].legend(loc='upper center',bbox_to_anchor=(.5,-.17),frameon=False,fontsize=8);fig.tight_layout()
out(fig,'F05_CAP_AND_STOPPING_CONTEXT','First two panels use mutually exclusive cap/native-stop categories. Trial-limit frequency can overlap cap attainment and is not summed again. Plateau requires identical I,L,J,R. Native labels are not convergence proofs.',['E3_CAP_STOP_CROSSTAB.csv','E3_EXACT_WORK_PLATEAUS.csv'])
su=pd.read_csv(T/'E5_COST_MODEL_SUMMARY.csv');fo=pd.read_csv(T/'E5_GROUPED_HELDOUT_FOLDS.csv');mods=['I','I_J','I_J_L','I_J_R','P','P_L'];labels=['I','I+J','I+J+L','I+J+R','P','P+L']
fig,axs=plt.subplots(2,3,figsize=(12,6.5))
for col,(ds,tar,title) in enumerate([('online_round','solver_ms','Round optimize time'),('online_frame','solver_ms','Frame common solver-core'),('online_frame','full_PO_ms','Frame common full PO')]):
 g=su[(su.dataset==ds)&(su.target==tar)].set_index('model').loc[mods]
 for row,metric in enumerate(['MAE','RMSE']):
  ax=axs[row,col];ax.bar(np.arange(6),g['mean_group_'+metric+'_ms'],color=colors,alpha=.85)
  for j,m in enumerate(mods):
   f=fo[(fo.dataset==ds)&(fo.target==tar)&(fo.model==m)].sort_values('heldout');ax.scatter(j+np.linspace(-.12,.12,len(f)),f[metric+'_ms'],color='black',s=10,zorder=4)
  ax.set_xticks(np.arange(6));ax.set_xticklabels(labels,rotation=35,ha='right');ax.set_ylabel(metric+' (ms)');ax.set_title(title);ax.grid(axis='y',alpha=.15)
fig.suptitle('Frozen NNLS; leave-one-physical-run-out; bars = equal-run mean, dots = six folds',y=1.01);fig.tight_layout()
out(fig,'F06_COST_MAE_RMSE','Same samples, target, model family, weighting and splits within each panel. Dots are folds, not confidence intervals. Frame targets can sum multiple PO calls. Mean fold RMSE differs from pooled RMSE, both supplied.',['E5_COST_MODEL_SUMMARY.csv','E5_GROUPED_HELDOUT_FOLDS.csv'])
pr=pd.read_csv(T/'E5_OUT_OF_RUN_PREDICTIONS.csv.gz');fig,axs=plt.subplots(1,3,figsize=(11,3.6))
for ax,model,label in zip(axs,['I','I_J_L','P'],['I only','I + J + L','P = J + R']):
 g=pr[(pr.dataset=='online_round')&(pr.model==model)];ax.scatter(g.actual_ms,g.predicted_ms,s=2,alpha=.15,rasterized=True,color='#0072B2');hi=max(g.actual_ms.max(),g.predicted_ms.max());ax.plot([0,hi],[0,hi],'--',color='#888888',lw=1);ax.set(xlabel='Observed optimize time (ms)',ylabel='Out-of-run predicted time (ms)',title=label,xlim=(0,hi),ylim=(0,hi));ax.set_aspect('equal')
fig.tight_layout();out(fig,'F07_PREDICTION_TAILS','All held-out predictions, no trimming. The longest timing observations remain poorly explained by count-only proxies. This is prediction, not causal attribution or acceleration.',['E5_OUT_OF_RUN_PREDICTIONS.csv.gz'])
ab=pd.read_csv(T/'E4_INFORMATION_ABLATION_MATRIX.csv');cols=list(ab.columns[2:]);codes={'DIRECT':3,'DERIVABLE_WITH_KNOWN_DENOMINATORS':2,'DERIVABLE':2,'ENDPOINT_ONLY_OTHERWISE_UNAVAILABLE':1,'UNAVAILABLE':0,'I_ONLY_INSUFFICIENT':0};val=np.array([[codes[x] for x in row] for row in ab[cols].values]);sym={0:'—',1:'C',2:'G',3:'D'}
fig,ax=plt.subplots(figsize=(11,5.4));ax.imshow(val,cmap=ListedColormap(['#eeeeee','#f6d58a','#acd5cb','#7da9c4']),vmin=0,vmax=3,aspect='auto')
ax.set_yticks(range(8));ax.set_yticklabels(ab.configuration);ax.set_xticks(range(8));ax.set_xticklabels(['Utilisation','W and E_W','Cap frequency','Trial/edge work','Exact work\nplateau','Cap/stop\nco-occurrence','Trial-limited\nplateau','Common result\ncomparison'],rotation=35,ha='right')
for i in range(8):
 for j in range(8):ax.text(j,i,sym[val[i,j]],ha='center',va='center')
ax.set_title('Information visibility, not classifier accuracy or independent-module performance');fig.text(.02,.01,'D: directly retained   G: deterministically derivable   C: endpoint-conditional only   —: insufficient in this view',fontsize=9);fig.tight_layout(rect=(0,.04,1,1))
out(fig,'F08_INFORMATION_ABLATION','Visibility contracts are published in E4_VIEW_INPUT_CONTRACTS.csv. Known denominators let BRR reconstruct W and E_W. A7 matches, not exceeds, complete native logs plus paired analysis (A8).',['E4_INFORMATION_ABLATION_MATRIX.csv','E4_VIEW_INPUT_CONTRACTS.csv'])
pd.DataFrame(ledger).to_csv(F/'FIGURE_CAPTIONS_AND_DATA.csv',index=False)
print('Created',len(ledger),'figures, each PNG/PDF/SVG')
