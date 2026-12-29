from pathlib import Path
import pandas as pd,numpy as np,hashlib,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
P=Path(__file__).resolve().parent;m=pd.read_csv(P/'OFF_FULL_RUN_METRICS.csv');stats=pd.read_csv(P/'SEQUENCE_DESCRIPTIVE_STATISTICS.csv');h=pd.read_csv(P/'HOST_DURING_OBSERVATIONS.csv');a=pd.read_csv(P/'RUN_ENGINEERING_AUDIT.csv');raw=(P/'RAW_LOGS/natural_readonly.stdout').read_text()
assert raw.count('LoadState=not-found')==12 and raw.count('MainPID=0')==12 and raw.count('ControlGroup=\n')==12
assert 'FAILED' not in raw and raw.count(': OK')==len(pd.read_csv(P/'EVIDENCE_HASH_VERIFICATION.csv'))
a['cleanup_live_state']='not-found/inactive/dead/MainPID0/ControlGroup empty; RAW_LOGS/natural_readonly.stdout';a.to_csv(P/'RUN_ENGINEERING_AUDIT.csv',index=False)
# Establish analysis-input identities, including previously generated tables; no claims of new raw instrumentation.
files=list((P.parent/'BSRW_SYNC27_RETURN_RECOVERY_20261223_28/BUNDLE').glob('*.py'))
for folder,names in [('BSRW_ADAPTIVE_BUDGET_FEASIBILITY_20261223',['ROUND_WORK_EXPLORATORY.csv','FRAME_WORK_COMMON_TIMING.csv','analyze_existing_work.py']),('BSRW_FIXED_REPLAY_RESULTS_20261223',['ROUND_REPLAY_METRICS.csv','FULL_REPLAY_METRICS.csv','SNAPSHOT_ROUND_REFERENCES.csv']),('BSRW_WAIT28_FORMAL_ANALYSIS_20261223',['FULL_RUN_METRICS.csv'])]:
 files += [P.parent/folder/n for n in names]
ident=[]
for f in files:
 digest=hashlib.sha256(f.read_bytes()).hexdigest(); manifests=[f.parent/'SHA256SUMS',f.parent.parent/'SHA256SUMS'];verified=False
 for manifest in manifests:
  if manifest.exists():
   for line in manifest.read_text().splitlines():
    parts=line.split(maxsplit=1)
    if len(parts)==2 and (manifest.parent/parts[1].lstrip('*')).resolve()==f.resolve():
     assert parts[0]==digest;verified=True
 ident.append(dict(path=str(f),sha256=digest,historical_manifest_match=verified))
pd.DataFrame(ident).to_csv(P/'ANALYSIS_SOURCE_IDENTITIES.csv',index=False)
scenes=['fr1_xyz','fr1_desk','fr3_walking_xyz'];cols=['ATE_RMSE_m','RPE_translation_m','RPE_rotation_deg','Tracking_percent','GT_coverage_percent','solver_seconds_per_PO_call','full_PO_seconds_per_call']
fig,axes=plt.subplots(2,4,figsize=(16,8));old=pd.read_csv(P.parent/'BSRW_WAIT28_FORMAL_ANALYSIS_20261223/FULL_RUN_METRICS.csv');old=old[old['mode']=='OFF']
for ax,col in zip(axes.flat,cols):
 for i,s in enumerate(scenes):
  new=m[m.sequence==s][col];prev=old[old.sequence==s][col];factor=1000 if 'seconds_per' in col else 1
  ax.scatter(np.full(len(new),i)+np.linspace(-.1,.1,len(new)),new*factor,label='New OFF diagnostic' if i==0 else None)
  ax.scatter(np.full(len(prev),i)+.23,prev*factor,marker='x',color='red',label='WAIT28 OFF' if i==0 else None)
 ax.set_xticks(range(3),['xyz','desk','walking']);ax.set_title(col.replace('seconds_per','ms_per'));ax.grid(alpha=.2)
axes.flat[-1].axis('off');axes.flat[0].legend(fontsize=8);fig.suptitle('Separate batches; descriptive comparison only');fig.tight_layout();fig.savefig(P/'OFF_NATURAL_COMPARISON.png',dpi=180);fig.savefig(P/'OFF_NATURAL_COMPARISON.pdf');plt.close(fig)
cost=pd.read_csv(P/'LM_INCREMENTAL_COST_SUMMARY.csv');fig,axs=plt.subplots(1,3,figsize=(13,4))
for ax,(ds,t) in zip(axs,[('online_round','solver_ms'),('online_frame','full_PO_ms'),('fixed_round_observer','solver_ms')]):
 d=cost[(cost.dataset==ds)&(cost.target==t)];ax.bar(d.model,d.mean_group_MAE_ms);ax.set_title(ds+' / '+t);ax.set_ylabel('Grouped held-out MAE (ms)');ax.tick_params(axis='x',rotation=45)
fig.tight_layout();fig.savefig(P/'LM_INCREMENTAL_COST.png',dpi=180);fig.savefig(P/'LM_INCREMENTAL_COST.pdf');plt.close(fig)
rows=[]
for scene,g in m.groupby('sequence',sort=False):
 rows.append(f"|{scene}|{sum(g.absolute_quality=='PASS')}/4|{g.ATE_RMSE_m.mean():.6f} ± {g.ATE_RMSE_m.std():.6f}|{g.ATE_RMSE_m.min():.6f}–{g.ATE_RMSE_m.max():.6f}|{g.Tracking_percent.min():.2f}–{g.Tracking_percent.max():.2f}|{sum(g.lost_frames>0)}/4|")
(P/'01_OFF_NATURAL_RESULTS.md').write_text('''# OFF自然波动结果

12次进程成功不等于12次质量通过。本批全部8768计划帧提交，OFF工作量保持NA。复用冻结extract与SE(3)无尺度ATE、相邻计划输入RPE、稳定保留首条重复GT协议。GT资格帧xyz790、desk573、walking826；百分比分母见完整表。

|场景|原绝对质量通过|ATE均值±样本SD(m)|ATE范围(m)|Tracking范围(%)|出现失跟|
|---|---|---|---|---|---|
'''+ '\n'.join(rows)+'''

所有指标均值、样本SD、中位数、范围见SEQUENCE_DESCRIPTIVE_STATISTICS.csv；逐运行关键帧、PO调用、共同计时见OFF_FULL_RUN_METRICS.csv；原始数值和GT排除信息见RUN_METRICS_DETAIL.json。ATE只反映有效匹配轨迹，不能掩盖缺失轨迹造成的低覆盖。

xyz四次全部100%跟踪且原绝对质量通过。desk三次长段失跟：DOFF05 169–304后305恢复，306–307再失跟；DOFF08 169–307后308恢复；DOFF11 163–304后305恢复，并有短暂其他失跟。与NI07的169–307高度重合，支持基础OFF在相同输入区段也会严重失跟。帧号为0起始记录顺序，完整时间戳及恢复位置见LOST_EPISODES.csv。不能仅凭区段重合确定是观测退化、调度、地图或重定位中的哪一机制。

walking四次均ATE与平移RPE超界、Tracking/GT覆盖不足；旋转RPE仍低于1度。DOFF06/09/12末段失跟至序列结束，DOFF03两段失跟后恢复。关闭COUNT_ONLY并未使基础系统满足该动态场景原质量要求。

CROSS_BATCH_OFF_DESCRIPTIVE.csv清楚标注旧正式OFF与新诊断OFF。图中红叉为旧OFF，不与新OFF合并正式检验、不与旧COUNT配对。不替换NI07。新批次环境时间/调度可能不同，跨批比较仅探索性。四次重复不能精确估计失跟概率；未发现失跟也不是可靠性保证。

三层证据：固定图机制限定通过；在线正式WAIT28仍NOT_ESTABLISHED；新增OFF证明基础系统自身存在明显波动。后两者不能据此分解COUNT的因果贡献或宣布在线非干扰通过。
''')
(P/'02_EVIDENCE_AND_ENGINEERING_AUDIT.md').write_text(f'''# 证据与工程核验

Windows返回清单{len(pd.read_csv(P/'EVIDENCE_HASH_VERIFICATION.csv'))}项逐字节SHA通过，客户机原始清单同数逐项OK。主程序/依赖/输入由每次最终UID核验记录与冻结manifest逐项对照；B10/OFF、独立运行ID及原顺序一致。主程序身份沿用e51a455aead01e9320d725dae11eae39f0c80ad74414485f10b58ff5ea543d0c。

12项活跃内核cgroup记录核验内存2684354560字节、Tasks64、CPU quota/period200000/100000；启动和Tracking放行前CPU≤20%、可用内存≥2GiB、样本年龄0–45秒均通过。运行期有{len(h)}条宿主观测，其中CPU高于启动阈值{int(h.above_start_cpu.sum())}条、可用内存低于启动阈值{int(h.below_start_memory.sum())}条，见HOST_DURING_OBSERVATIONS.csv。启动门禁与运行期观测不得混淆；离散采样不能证明采样间绝无竞争，也不证明不同批次计时可直接比较。

全部exit0无timeout、提交完整、两份轨迹保存消息齐全。12个cleanup stderr明确Unit not loaded；当前客户机全部not-found/inactive/dead、MainPID0、空ControlGroup，无UID998进程，见RAW_LOGS/natural_readonly.stdout。查询整体退出1来自末尾ps无匹配用户进程，不是SHA失败，不以此伪报测试全局exit0。

本次未执行任何SLAM、未新增采集/重放/自然波动实验，仅离线评价及一次只读客户机清理状态查询。未修改旧原始资料。分析依赖身份见ANALYSIS_SOURCE_IDENTITIES.csv；historical_manifest_match=False表示只建立当前文件身份，不能声称其历史清单复核通过。
''')
