"""Native V2 CSV structural validator and approved arithmetic adapter.
Input authenticity and run outcome must first be independently verified.
This module grants no execution permission and does not calculate ATE/RPE.
"""
import csv
from collections import defaultdict
from pathlib import Path
from metric_v2_reference import summarise

def integer(row, name):
    text=row[name]
    if not text or text.strip()!=text or any(c not in '0123456789' for c in text):
        raise ValueError('invalid nonnegative integer: '+name)
    return int(text)

def boolean(row, name):
    value=integer(row,name)
    if value not in (0,1):raise ValueError('invalid boolean: '+name)
    return bool(value)

def read_rows(path):
    with Path(path).open(newline='') as f:
        reader=csv.DictReader(f)
        if not reader.fieldnames or len(set(reader.fieldnames))!=len(reader.fieldnames):
            raise ValueError('missing or duplicate header')
        rows=list(reader)
    if any(None in r or any(v is None for v in r.values()) for r in rows):
        raise ValueError('truncated or extra CSV fields')
    return rows

def parse_work(directory, run_id, budget, expected_PO_calls, external_run_ok):
    if budget not in (5,10):raise ValueError('unsupported contract budget')
    p=Path(directory)
    status=read_rows(p/'realized_work.csv.status.csv')
    expected={'schema_version':'REALIZED_LM_WORK_STATUS_V2','mode':'COUNT_ONLY',
              'complete':'1','fixed_store_overflow':'0','path_mismatch':'0','transport_failure':'0'}
    if status != [expected]:raise ValueError('incomplete collector; retain failed evidence')
    calls=read_rows(p/'realized_work.csv')
    rounds=read_rows(p/'realized_work.csv.rounds.csv')
    io=read_rows(p/'realized_work.csv.io.csv')
    if len(calls)!=expected_PO_calls:raise ValueError('common PO counter/record count mismatch')
    def key(r):
        return (integer(r,'frame_id'),integer(r,'optimizer_invocation_id'),r['call_source'])
    keys=[key(r) for r in calls]
    if len(set(keys))!=len(keys) or len({k[1] for k in keys})!=len(keys):
        raise ValueError('duplicate invocation identity')
    io_keys=[(integer(r,'frame_id'),integer(r,'optimizer_invocation_id')) for r in io]
    if len(io_keys)!=len(set(io_keys)) or set(io_keys)!={(k[0],k[1]) for k in keys}:
        raise ValueError('I/O receipt keys do not match calls')
    if any(r['schema_version']!='REALIZED_LM_WORK_V2' or not boolean(r,'write_ok') for r in io):
        raise ValueError('I/O receipt failure')
    grouped=defaultdict(list)
    for r in rounds:
        if r['schema_version']!='REALIZED_LM_WORK_V2':raise ValueError('not V2 rounds')
        grouped[key(r)].append(r)
    if set(grouped)!=set(keys):raise ValueError('orphan or missing round group')
    normalised=[]
    for c,k in zip(calls,keys):
        if c['schema_version']!='REALIZED_LM_WORK_V2':raise ValueError('not V2 calls')
        rr=grouped[k]
        if sorted(integer(r,'round') for r in rr)!=[0,1,2,3]:raise ValueError('four unique round slots required')
        converted=[]
        for r in rr:
            executed=boolean(r,'executed');requested=integer(r,'requested')
            completed=integer(r,'outer_completed');started=integer(r,'outer_started')
            if executed and requested!=budget:raise ValueError('request contradicts frozen budget')
            if not executed and (requested or completed or started):raise ValueError('unexecuted slot has work/capacity')
            if completed>started or completed>requested:raise ValueError('impossible iteration counters')
            edges=integer(r,'active_edges');vertices=integer(r,'active_vertices')
            if r['sparse_stop_reason']=='EMPTY_ACTIVE_GRAPH' and (completed or (edges>0 and vertices>0)):
                raise ValueError('contradictory empty graph evidence')
            converted.append({'round_index':integer(r,'round'),'executed':executed,
                'requested':requested,'completed':completed,'initialize_ok':boolean(r,'initialize_ok'),
                'active_edges':edges,'active_vertices':vertices,'stop':r['sparse_stop_reason']})
        sums={'executed_rounds':sum(r['executed'] for r in converted),
              'total_requested_outer_iterations':sum(r['requested'] for r in converted),
              'total_outer_completed':sum(r['completed'] for r in converted),
              'total_outer_started':sum(integer(r,'outer_started') for r in rr)}
        if any(integer(c,name)!=value for name,value in sums.items()):raise ValueError('call/round totals disagree')
        if c['status']=='INSUFFICIENT_CORRESPONDENCES' and sums['executed_rounds']:
            raise ValueError('insufficient-correspondence status contradicts executed rounds')
        normalised.append({'run_id':run_id,'invocation_id':k[1],'call_source':k[2],
            'complete':c['status'] not in ('UNKNOWN','STARTED'),'status':c['status'],'rounds':converted})
    return summarise(normalised,external_run_ok=external_run_ok)
