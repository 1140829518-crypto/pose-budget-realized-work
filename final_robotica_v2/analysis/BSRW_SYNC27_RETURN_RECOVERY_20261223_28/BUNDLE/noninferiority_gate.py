"""Approved six-pair gate. Consumes run-level frozen metrics, never frame replicates.
No authority to run experiments; missing/failed/model-unsuitable => NOT_ESTABLISHED.
"""
import math,json,csv,sys
import numpy as np
from scipy.stats import t
SPECS=[('ATE_RMSE_m',.001,'difference'),('RPE_translation_m',.0005,'difference'),('RPE_rotation_deg',.01,'difference'),('Tracking_percent',.5,'loss'),('GT_coverage_percent',.5,'loss'),('solver_seconds_per_PO_call',1.05,'ratio'),('full_PO_seconds_per_call',1.10,'ratio'),('full_PO_seconds_per_call',.0002,'difference')]
def assess(pairs,model_appropriate):
 result={'status':'NOT_ESTABLISHED','pairs':len(pairs),'criteria':[],'method':'one-sided 95% paired t; run unit; log ratios; all gates intersection','model_appropriate':model_appropriate}
 if len(pairs)!=6 or not model_appropriate:return result
 if len({p['pair_id'] for p in pairs})!=6:return result
 if any(p['OFF']['status']!='SUCCESS' or p['COUNT_ONLY']['status']!='SUCCESS' for p in pairs):return result
 for key,margin,mode in SPECS:
  vals=[]
  for p in pairs:
   a=p['OFF'].get(key);b=p['COUNT_ONLY'].get(key)
   if a is None or b is None or not math.isfinite(a) or not math.isfinite(b):return result
   if mode=='ratio':
    if a<=0 or b<=0:return result
    vals.append(math.log(b/a))
   else:vals.append(a-b if mode=='loss' else b-a)
  mean=float(np.mean(vals));sd=float(np.std(vals,ddof=1));upper=mean+float(t.ppf(.95,5))*sd/math.sqrt(6)
  limit=math.log(margin) if mode=='ratio' else margin
  result['criteria'].append({'metric':key,'scale':mode,'values':vals,'mean':mean,'upper_one_sided_95':upper,'limit':limit,'passed':upper<=limit})
 if all(x['passed'] for x in result['criteria']):result['status']='PASS_LIMITED_NONINFERIORITY'
 return result
