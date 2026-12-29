"""Draft reference arithmetic on normalised synthetic records. No SLAM runner,
no authorisation authority, and not yet a raw-CSV evidence validator.
"""
from fractions import Fraction
NORMAL_STOPS={'REQUESTED_MAXIMUM','ALGORITHM_TERMINATE'}
NORMAL_CALLS={'OK','GRAPH_EDGE_BREAK','INSUFFICIENT_CORRESPONDENCES'}

def summarise(calls, *, external_run_ok=True):
    seen=set();requested=completed=cap=eligible_rounds=0
    total=known=eligible_calls=zero=failed=unknown=0
    for c in calls:
        key=(c['run_id'],c['invocation_id'],c['call_source'])
        if key in seen: raise ValueError('duplicate invocation')
        seen.add(key)
        if not c.get('complete',False): unknown+=1; continue
        rounds=c['rounds']
        if len(rounds)!=4 or sorted(r['round_index']for r in rounds)!=list(range(4)):
            raise ValueError('four explicit round slots required')
        is_bad=c['status'] not in NORMAL_CALLS; call_total=0; this_eligible=[]
        for r in rounds:
            a=r['completed'];n=r['requested']
            if type(a)is not int or type(n)is not int or a<0 or n<0:
                raise ValueError('invalid counters')
            if not r['executed']:
                if a or n: raise ValueError('unexecuted slot must not invent capacity/work')
                continue
            if a>n:raise ValueError('completed exceeds request')
            call_total+=a
            # A failed LM trial is not by itself final solver failure.
            if r['stop']=='EMPTY_ACTIVE_GRAPH' and a==0:
                continue
            good=n>0 and r['initialize_ok'] and r['active_edges']>0 and r['active_vertices']>0 and r['stop'] in NORMAL_STOPS
            if not good:is_bad=True
            else:this_eligible.append((a,n))
        total+=call_total
        if is_bad:failed+=1;continue
        known+=1;zero+=call_total==0
        eligible_calls+=bool(this_eligible)
        for a,n in this_eligible:
            requested+=n;completed+=a;cap+=(a==n);eligible_rounds+=1
    valid=external_run_ok and failed==0 and unknown==0
    primary={'BRR':Fraction(completed,requested)if requested else None,
             'BAR':Fraction(cap,eligible_rounds)if eligible_rounds else None,
             'T_run':total,'W_call':Fraction(total,known)if known else None}if valid else None
    return {'primary':primary,'decision_eligible':valid and requested>0,
            'diagnostic_known_iterations':total,'C_known':known,'C_eligible':eligible_calls,
            'C_zero':zero,'C_failed':failed,'C_unknown':unknown,'R_eligible':eligible_rounds,
            'eligible_completed':completed,'eligible_requested':requested}

def elasticity(w5,w10):
    if w5 is None or w10 is None or w5<=0:return None
    return Fraction(w10)/Fraction(w5)-1
