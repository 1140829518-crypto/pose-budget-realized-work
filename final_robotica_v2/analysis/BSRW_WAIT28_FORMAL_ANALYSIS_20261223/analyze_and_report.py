from pathlib import Path
import json,csv,hashlib,sys,math,statistics as st
from fractions import Fraction
import numpy as np
from scipy.stats import t
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
P=Path(__file__).resolve().parent
R=Path(__import__('os').environ['BSRW_WAIT28_RETURN_DIR'])
B=P.parent/'BSRW_SYNC27_RETURN_RECOVERY_20261223_28'
sys.path.insert(0,str(B/'BUNDLE'));from noninferiority_gate import SPECS
runs=json.loads((P/'RUN_METRICS.json').read_text());order=list(csv.DictReader((B/'PROTOCOL/OFF_COUNT_ONLY_12_FROZEN_ORDER.csv').open()));final=json.loads((R/'FINAL_STATUS.json').read_text())
def csvout(name,rows):
 keys=list(dict.fromkeys(k for r in rows for k in r))
 with (P/name).open('w') as f:
  w=csv.DictWriter(f,keys);w.writeheader();w.writerows(rows)
checks=[]
for l in (R/'SHA256SUMS').read_text().splitlines():
 h,n=l.split('  ',1);assert not Path(n).is_absolute() and '..' not in Path(n).parts
 f=R/n;actual=hashlib.sha256(f.read_bytes()).hexdigest();assert actual==h
 checks.append({'file':str(f),'sha256':h,'status':'PASS'})
csvout('EVIDENCE_HASH_VERIFICATION.csv',checks)
manifest=json.loads((R/'RUNTIME_MANIFEST.json').read_text());expected={ '/input/'+x['relative']:x['sha256'] for x in json.loads((B/'PROTOCOL/FULL_INPUT_MANIFEST.json').read_text())}
for d in json.loads((B/'PROTOCOL/FORMAL_DEPENDENCY_LOCK.json').read_text()):expected['/app/rgbd_tum' if d['role']=='main' else d['source']]=d['sha256']
assert {x['sandbox_path']:x['sha256'] for x in manifest}==expected
assert [x['slot'] for x in final['runs']]==[x['planned_slot'] for x in order]
audit=[];full=[];pairs={};hostrows=[]
for row,r,fr in zip(order,runs,final['runs']):
 slot=r['slot'];cfg=json.loads((R/(slot+'_config.json')).read_text());env=cfg['env'];meta=json.loads((R/(slot+'.json')).read_text());res=json.loads((R/(slot+'_active_resources.json')).read_text())
 assert cfg['run_id']==row['planned_run_id'] and env['ORB_SLAM2_REALIZED_WORK_MODE']==row['mode'] and env['ORB_SLAM2_POSE_BUDGET_MODE']=='B10'
 assert not any(x in env for x in ['LD_DEBUG','LD_PRELOAD','LD_AUDIT'])
 assert cfg['args']==['/input/ORBvoc.txt','/input/'+row['sequence']+'/camera.yaml','/input/'+row['sequence'],'/input/'+row['sequence']+'/association.txt']
 stdout=(R/(slot+'.stdout')).read_text(errors='replace');identity=[]
 for line in stdout.splitlines():
  if line.startswith('{'):
   try:
    v=json.loads(line)
    if v.get('phase')=='FINAL_UID_IDENTITY_VERIFIED':identity.append(v)
   except json.JSONDecodeError:pass
 assert len(identity)==1
 got={x['path']:x['sha256'] for x in identity[0]['checks']};assert got==expected
 start=[]
 for name in [slot+'_host_pre.json',slot+'_release_host_pre.json']:
  v=json.loads((R/name).read_text());parse=json.loads((R/name.replace('_host_pre','_timestamp_parse')).read_text());start.append(v['cpu_percent']<=20 and v['available_memory_bytes']>=2**31 and 0<=parse['age_seconds']<=45)
 host=json.loads((R/(slot+'_host_during.json')).read_text());violations=0
 for h in host:
  v=h.get('value',{});bad=v.get('cpu_percent',math.inf)>20 or v.get('available_memory_bytes',0)<2**31;violations+=bad
  hostrows.append({'slot':slot,'observed_utc':h.get('observed_utc'),'cpu_percent':v.get('cpu_percent'),'available_memory_bytes':v.get('available_memory_bytes'),'outside_prestart_threshold':bad,'note':'during-run descriptive; original contract logs rather than aborts'})
 out=R/(slot+'_output')/r['run_id'];traj=out/'CameraTrajectory.txt';kf=out/'KeyFrameTrajectory.txt'
 audit.append({'slot':slot,'order_mode_budget_identity':'PASS','actual_UID_manifest':'PASS','resource_gate_passed':res.get('passed'),'both_prestart_host_gates':all(start),'exit_code':meta['exit_code'],'timed_out':meta['timed_out'],'reaped':meta['reaped'],'wall_seconds_auxiliary':meta['elapsed'],'submitted':r['tracking']['submitted'],'planned':r['tracking']['planned'],'tracking_OK':r['tracking']['tracking_OK'],'trajectory_rows':sum(bool(l.strip()) and not l.startswith('#') for l in traj.read_text().splitlines()),'keyframe_rows':sum(bool(l.strip()) and not l.startswith('#') for l in kf.read_text().splitlines()),'host_during_samples':len(host),'host_during_outside_prestart_threshold':violations,'quality_status':r['status'],'shutdown_evidence':'exit0, reaped, trajectory files, cleanup; internal joins not independently traced'})
 f={k:v for k,v in r.items() if not isinstance(v,(dict,list))};f.update({k:r['tracking'][k] for k in ['planned','submitted','tracking_OK']});f.update({'GT_eligible_frames':r['accuracy']['GT_eligible_frames'],'GT_matched_frames':r['accuracy']['GT_matched_output_frames'],'wall_seconds_auxiliary':meta['elapsed']})
 w=r['actual_work']
 for k in ['T_run','W_call','BRR','BAR']:f[k]='NA' if w=='NA' else float(Fraction(str(w['primary'][k])))
 for k in ['C_known','C_eligible','C_zero','C_failed','C_unknown','R_eligible','eligible_completed','eligible_requested']:f[k]='NA' if w=='NA' else w[k]
 f['E_W']='NA_SINGLE_BUDGET_B10';full.append(f)
 pairs.setdefault(row['sequence']+'_'+row['pair'],{})[r['mode']]=r
csvout('RUN_COMPLETENESS_AND_ENGINEERING_AUDIT.csv',audit);csvout('HOST_DURING_OBSERVATIONS.csv',hostrows);csvout('FULL_RUN_METRICS.csv',full)
summary=[];pairrows=[];stats=[];metrics=list(dict.fromkeys(x[0] for x in SPECS))
for scene in sorted(set(r['sequence'] for r in runs)):
 for mode in ['OFF','COUNT_ONLY']:
  rr=[r for r in runs if r['sequence']==scene and r['mode']==mode]
  for k in metrics:summary.append({'sequence':scene,'mode':mode,'metric':k,'n':len(rr),'mean':st.mean(r[k] for r in rr),'sample_sd':st.stdev(r[k] for r in rr),'inclusion':'all runs including quality failures'})
csvout('SEQUENCE_MODE_MEAN_SD.csv',summary)
for pid,v in pairs.items():
 for k in metrics:
  a,b=v['OFF'][k],v['COUNT_ONLY'][k];pairrows.append({'pair':pid,'metric':k,'OFF':a,'COUNT_ONLY':b,'difference_COUNT_minus_OFF':b-a,'relative_change_percent':100*(b/a-1) if a else 'NA_ZERO_BASELINE','pair_quality_eligible':all(x['status']=='SUCCESS' for x in v.values())})
csvout('SIX_PAIR_RAW_DIFFERENCES.csv',pairrows)
for k,margin,mode in SPECS:
 vals=[math.log(v['COUNT_ONLY'][k]/v['OFF'][k]) if mode=='ratio' else (v['OFF'][k]-v['COUNT_ONLY'][k] if mode=='loss' else v['COUNT_ONLY'][k]-v['OFF'][k]) for v in pairs.values()]
 mean=st.mean(vals);sd=st.stdev(vals);upper=mean+t.ppf(.95,5)*sd/math.sqrt(6);natural_upper=math.exp(upper) if mode=='ratio' else upper
 stats.append({'metric':k,'comparison':mode,'n_pairs':6,'analysis_scale':'log_ratio' if mode=='ratio' else 'raw_difference_or_loss','mean_on_analysis_scale':mean,'sample_sd_on_analysis_scale':sd,'upper_one_sided_95_analysis_scale':upper,'reported_mean':math.exp(mean) if mode=='ratio' else mean,'reported_upper95':natural_upper,'preset_margin':margin,'numeric_bound_met':bool(natural_upper<=margin),'formal_gate_status':'NOT_ESTABLISHED','reason':'Absolute quality prerequisite failed; these all-pair intervals are supplementary descriptive calculations, not a bypass of the frozen evaluator'})
csvout('NONINFERIORITY_LIMITS_SUPPLEMENTARY.csv',stats)
fig,axes=plt.subplots(2,4,figsize=(17,8));colors={'OFF':'#4477aa','COUNT_ONLY':'#ee6677'}
for ax,k in zip(axes.flat,metrics):
 for i,(pid,v) in enumerate(pairs.items()):
  a,b=v['OFF'][k],v['COUNT_ONLY'][k];factor=1000 if 'seconds' in k else 1
  ax.plot([i-.14,i+.14],[a*factor,b*factor],color='gray',lw=.7)
  for x,mode in [(i-.14,'OFF'),(i+.14,'COUNT_ONLY')]:ax.scatter(x,v[mode][k]*factor,c=colors[mode],label=mode if i==0 else None)
 ax.set_title(k.replace('_seconds','_ms') if 'seconds' in k else k,fontsize=9);ax.set_xticks(range(6));ax.set_xticklabels(list(pairs),rotation=70,fontsize=7);ax.grid(alpha=.2)
axes.flat[-1].axis('off');axes.flat[0].legend();fig.suptitle('All 12 runs retained, including absolute-quality failures');fig.tight_layout();fig.savefig(P/'METRIC_PAIR_COMPARISONS.png',dpi=300);fig.savefig(P/'METRIC_PAIR_COMPARISONS.pdf');plt.close(fig)
fig,axes=plt.subplots(2,4,figsize=(16,7))
for ax,s in zip(axes.flat,stats):
 ax.axhline(s['preset_margin'],color='#cc3311',ls='--',label='Preset margin');ax.scatter([0],[s['reported_upper95']],color='#4477aa',label='One-sided 95% upper');ax.scatter([0],[s['reported_mean']],marker='x',color='black',label='Mean / geometric ratio');ax.set_title(s['metric']+'\n'+s['comparison'],fontsize=9);ax.set_xticks([]);ax.grid(alpha=.2)
axes.flat[0].legend(fontsize=7);fig.suptitle('Supplementary intervals only: overall NI NOT ESTABLISHED (quality prerequisite failed)');fig.tight_layout();fig.savefig(P/'NI_UPPER_LIMITS.png',dpi=300);fig.savefig(P/'NI_UPPER_LIMITS.pdf');plt.close(fig)
fail=[r['slot'] for r in runs if r['status']!='SUCCESS'];during=sum(x['host_during_outside_prestart_threshold'] for x in audit)
cn=f'''# WAIT28正式非干扰实验结论\n\n12次独立进程完成，8768计划帧全部提交；原始证据{len(checks)}项SHA256通过。顺序、模式、B10、197项依赖加输入运行清单与UID998最终身份记录一致，12项活跃资源核验及24次启动/放行前宿主门禁通过。无超时，最终remaining_uid998为空。\n\n总体非劣效：NOT_ESTABLISHED。失败于绝对质量前提的运行：{', '.join(fail)}。NI07 OFF的Tracking/GT覆盖约75.74%；fr3_walking_xyz四次运行ATE约0.60–1.01m、平移RPE约0.030–0.033m、Tracking约61–81%，不满足原定ATE<=0.05m、平移RPE<=0.02m、Tracking/GT>=95%的绝对门禁。7次满足完整冻结质量条件，5次不满足；正常退出不能等同质量通过。\n\n冻结评价器在质量前提失败后返回空criteria，未执行正式指标级检验。为透明报告，本目录另按同一单侧95%配对t公式（6个run pair，df=5；比值在log尺度）给出全部六对的补充区间，保留全部失败运行，不修改任何原始status。表中numeric_bound_met仅是算术比较；正式各项状态仍NOT_ESTABLISHED，不把补充区间用于绕过前提。每场景每模式仅两次，标准差不稳定；总体配对模型适用性是预注册假设，不能由此证明分布假设或严格等效。\n\n运行中宿主样本有{during}次超出启动前CPU/内存阈值。原执行器对运行中负载仅记录、不按此中断；逐项见HOST_DURING_OBSERVATIONS.csv，不能把它们隐藏，也不能事后改为新删样规则。资源限制证据为启动前活跃cgroup快照，缺少连续运行峰值/OOM取证时不宣称已全面核验整个运行期资源行为。Shutdown由exit0、回收状态、轨迹文件及清理证据支持，内部每次join未独立跟踪。\n\nCOUNT_ONLY六次工作量可提取；OFF实际迭代始终NA。本批只有B10，不能计算B5→B10的E_W、不能证明预算饱和。完整进程wall时间仅作辅助，主要耗时为共同solver-core和PO每调用计时。\n\n不允许进入32次前瞻实验：非干扰前提未建立，C项未归档使用声明仍需作者确认。本结果不证明记录模块必然导致精度下降：OFF和COUNT_ONLY都有动态场景失败，也不能从部分COUNT_ONLY更优推断算法提升。保留不利结果，不补跑替换，不修改论文。\n\n源证据：{R}\n冻结程序：{B/'BUNDLE/evaluate_runs.py'}\n表图：FULL_RUN_METRICS.csv、SEQUENCE_MODE_MEAN_SD.csv、SIX_PAIR_RAW_DIFFERENCES.csv、NONINFERIORITY_LIMITS_SUPPLEMENTARY.csv、两组PNG/PDF。\n'''
(P/'ANALYSIS_ZH.md').write_text(cn)
(P/'ANALYSIS_EN.md').write_text(f'''# Formal OFF/COUNT_ONLY evaluation\n\nTwelve independent B10 processes completed without timeout and submitted all 8,768 planned inputs across three sequences. All {len(checks)} evidence hashes verified. The frozen evaluator returned NOT_ESTABLISHED: five runs failed the prespecified absolute-quality prerequisites. NI07 (OFF, fr1/desk) achieved approximately 75.74% tracking and GT coverage. All four fr3/walking_xyz runs exceeded the ATE and translational RPE limits and fell below the coverage requirements. All failures are retained.\n\nThe frozen gate short-circuits when a run fails a quality prerequisite. Supplementary all-six-pair one-sided 95% paired-t bounds are supplied for transparency only, using log ratios for timing ratios and df=5. They do not override the failed prerequisite and must not be reported as formal noninferiority success. Two runs per mode per scene and six heterogeneous pairs provide limited precision; model adequacy is assumed, not established.\n\nDuring-run host observations included {during} samples outside the prestart thresholds. The frozen protocol logs these observations rather than aborting runs; no retrospective sample exclusion was applied. Active cgroup snapshots support prestart resource-limit checks, not continuous peak/OOM verification. Normal exits and trajectory outputs support lifecycle completion but do not constitute independent tracing of every thread join.\n\nWorkload counts are available only for COUNT_ONLY. OFF remains NA. A single B10 budget does not identify marginal budget elasticity or establish budget saturation. Wall time is auxiliary; shared solver-core and full PoseOptimization timing remain the prespecified endpoints. These findings neither establish measurement noninterference nor prove that instrumentation causes the observed failures. The 32 prospective runs remain blocked; no paper text was modified.\n''')
(P/'AUDIT_SUMMARY.json').write_text(json.dumps({'hashes_verified':len(checks),'formal_completed':12,'full_submitted_frames':sum(r['tracking']['submitted'] for r in runs),'quality_successes':12-len(fail),'quality_failures':fail,'host_during_threshold_exceedances':during,'NI':'NOT_ESTABLISHED','prospective_permission':False},indent=2))
print((P/'AUDIT_SUMMARY.json').read_text());print(json.dumps(stats,indent=2))
