"""Approved protocol arithmetic, no runner. Identity/exit audit is separate.
Input rows: (Decimal timestamp, 4x4 SE3 pose). Never modifies input files.
"""
from bisect import bisect_left, bisect_right
from decimal import Decimal
import math
import numpy as np

GT_THRESHOLD = Decimal('0.02')
OUTPUT_THRESHOLD = Decimal('0.000001')

def tum_rows(path):
    rows=[]
    with open(path) as f:
        for number,line in enumerate(f,1):
            if not line.strip() or line.lstrip().startswith('#'):continue
            fields=line.split()
            if len(fields)!=8:raise ValueError(('invalid TUM row',number))
            stamp=Decimal(fields[0]);v=np.array([float(x) for x in fields[1:]])
            if not stamp.is_finite() or not np.isfinite(v).all():raise ValueError('nonfinite TUM data')
            q=v[3:];norm=np.linalg.norm(q)
            if norm==0:raise ValueError('zero quaternion')
            x,y,z,w=q/norm
            rotation=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
            pose=np.eye(4);pose[:3,:3]=rotation;pose[:3,3]=v[:3]
            rows.append((stamp,pose))
    return rows

def stable_first_gt(rows):
    selected=[];excluded=[];first={}
    for index,(stamp,pose) in enumerate(rows):
        if stamp in first:excluded.append({'excluded_source_index':index,'kept_source_index':first[stamp],'timestamp':str(stamp)})
        else:first[stamp]=index;selected.append((stamp,pose))
    return selected,excluded

def planned_gt_mapping(planned, gt):
    if len(set(planned))!=len(planned) or any(b<=a for a,b in zip(planned,planned[1:])):
        raise ValueError('planned timestamps must be unique/increasing')
    if len({t for t,_ in gt})!=len(gt):raise ValueError('apply approved stable-first GT view first')
    ordered=sorted((t,j) for j,(t,_) in enumerate(gt));timestamps=[t for t,j in ordered]
    candidates=[]
    for i,stamp in enumerate(planned):
        for k in range(bisect_left(timestamps,stamp-GT_THRESHOLD),bisect_right(timestamps,stamp+GT_THRESHOLD)):
            time,j=ordered[k];delta=abs(stamp-time)
            if delta<GT_THRESHOLD:candidates.append((delta,i,j))
    mapping={};used=set()
    for delta,i,j in sorted(candidates):
        if i not in mapping and j not in used:mapping[i]=j;used.add(j)
    return mapping

def estimate_mapping(planned, estimate):
    mapping={};seen=set()
    for stamp,pose in estimate:
        if stamp in seen:raise ValueError('duplicate estimated timestamp')
        seen.add(stamp)
        start=bisect_left(planned,stamp-OUTPUT_THRESHOLD)
        end=bisect_right(planned,stamp+OUTPUT_THRESHOLD)
        matches=[i for i in range(start,end) if abs(planned[i]-stamp)<=OUTPUT_THRESHOLD]
        if len(matches)!=1 or matches[0] in mapping:raise ValueError('ambiguous/unmapped estimated timestamp')
        mapping[matches[0]]=pose
    return mapping

def describe(values):
    if not values:return {'count':0,'rmse':None,'mean':None,'median':None,'sample_sd':None}
    a=np.asarray(values,dtype=float)
    return {'count':len(a),'rmse':float(np.sqrt(np.mean(a*a))),
        'mean':float(np.mean(a)),'median':float(np.median(a)),
        'sample_sd':float(np.std(a,ddof=1)) if len(a)>1 else None}

def evaluate(planned,gt,estimate):
    mapping=planned_gt_mapping(planned,gt);estimated=estimate_mapping(planned,estimate)
    ids=sorted(set(mapping)&set(estimated))
    out={'planned_frames':len(planned),'output_frames':len(estimated),
         'GT_eligible_frames':len(mapping),'GT_matched_output_frames':len(ids),
         'GT_coverage_percent':100*len(ids)/len(mapping) if mapping else None,
         'ATE_status':'NA_INSUFFICIENT_OR_DEGENERATE','ATE_m':describe([])}
    if len(ids)>=3:
        x=np.array([estimated[i][:3,3] for i in ids]);y=np.array([gt[mapping[i]][1][:3,3] for i in ids])
        xc=x-x.mean(0);yc=y-y.mean(0)
        if np.linalg.matrix_rank(xc)>=2 and np.linalg.matrix_rank(yc)>=2:
            u,s,vt=np.linalg.svd(xc.T@yc);fix=np.eye(3)
            fix[2,2]=np.linalg.det(vt.T@u.T)
            rotation=vt.T@fix@u.T
            aligned=xc@rotation.T+y.mean(0)
            out['ATE_m']=describe(np.linalg.norm(aligned-y,axis=1).tolist());out['ATE_status']='VALID_SE3_NO_SCALE'
    eligible=[i for i in range(max(0,len(planned)-1)) if i in mapping and i+1 in mapping]
    actual=[i for i in eligible if i in estimated and i+1 in estimated]
    translations=[];rotations=[]
    for i in actual:
        delta_gt=np.linalg.inv(gt[mapping[i]][1])@gt[mapping[i+1]][1]
        delta_est=np.linalg.inv(estimated[i])@estimated[i+1]
        error=np.linalg.inv(delta_gt)@delta_est
        translations.append(float(np.linalg.norm(error[:3,3])))
        rotations.append(float(math.degrees(math.acos(float(np.clip((np.trace(error[:3,:3])-1)/2,-1,1))))))
    out.update(RPE_translation_m=describe(translations),RPE_rotation_deg=describe(rotations),
        RPE_eligible_intervals=len(eligible),RPE_valid_intervals=len(actual),RPE_input_start_indices=actual,
        RPE_interval_coverage_percent=100*len(actual)/len(eligible) if eligible else None)
    return out

def tracking_coverage(planned, states):
    if len(states)!=len(planned):raise ValueError('state table must include all planned slots')
    for i,row in enumerate(states):
        if int(row['frame_index'])!=i or abs(Decimal(row['input_timestamp'])-planned[i])>OUTPUT_THRESHOLD:
            raise ValueError('state/input identity mismatch')
    values=[int(r['tracking_state']) for r in states]
    # Native Tracking::eTrackingState: SYSTEM_NOT_READY=-1, NO_IMAGES_YET=0,
    # NOT_INITIALIZED=1, OK=2, LOST=3; -999 is explicit NOT_SUBMITTED.
    if any(v not in (-999,-1,0,1,2,3) for v in values):raise ValueError('unknown Tracking enum')
    submitted=sum(v!=-999 for v in values);ok=values.count(2)
    return {'planned':len(planned),'submitted':submitted,'tracking_OK':ok,
            'OK_per_submitted_percent':100*ok/submitted if submitted else None,
            'OK_per_planned_percent':100*ok/len(planned) if planned else None,
            'submitted_per_planned_percent':100*submitted/len(planned) if planned else None,
            'full_submission':submitted==len(planned)}
