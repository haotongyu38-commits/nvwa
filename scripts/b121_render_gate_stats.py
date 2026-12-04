#!/usr/bin/env python3
"""Read one recording session; compare the same completed single-tower frames.
Old logs may reconstruct the gate from existing evidence, never from a guess.
"""
import argparse
from collections import Counter
import gzip
import json


def number(row, key):
    try:
        return int(row[key])
    except (ValueError, KeyError, TypeError):
        return None


def gate(row):
    direct = row.get('b121_strict_gate_first_fail')
    if direct:
        return direct, 'DIRECT'
    ident = row.get('tower_display_id', '')
    bits = dict(s.split('=', 1) for s in row.get('b121_draw_gate_'+ident, '').split() if '=' in s)
    if bits.get('source_match') == '0' or number(row, 'b121_accepted') == 0:
        return 'NO_TRACKED_EXTENT', 'RECONSTRUCTED'
    if bits.get('source_match') == '1':
        for key, reason in (('held','HELD'), ('history_structure','HISTORY_STRUCTURE'),
                            ('projected_unconfirmed','PROJECTED_UNCONFIRMED'),
                            ('partial_supported','PARTIAL_SUPPORTED'),
                            ('remembered_full','REMEMBERED_FULL'), ('projected_history','PROJECTED_HISTORY')):
            if bits.get(key) not in ('0','1'):
                return 'UNKNOWN', 'UNAVAILABLE'
            if bits[key] == '1':
                return reason, 'RECONSTRUCTED'
        if bits.get('slots_match') in ('0','1'):
            return ('PASS' if bits['slots_match']=='1' else 'SLOT_ID_MISMATCH'), 'RECONSTRUCTED'
    return 'UNKNOWN', 'UNAVAILABLE'


def load(path):
    frames = {}
    opener = gzip.open if path.endswith('.gz') else open
    with opener(path, 'rt', encoding='utf-8') as f:
        for line in f:
            e = json.loads(line)
            if e.get('topic') != '/br/diagnostics/b54_trace':
                continue
            rows = [(r['name'], dict(r['values'])) for r in e.get('rows', [])]
            meta = next((r for n,r in rows if n=='b54/trace/geometry'), None)
            frame = next((r for n,r in rows if n=='b53/frame'), None)
            if meta is not None and frame is not None and number(meta,'sequence') is not None:
                frames.setdefault(int(meta['sequence']), frame)
    return frames


def summarize(frames):
    single = {s:r for s,r in frames.items() if number(r,'tower_display_count')==1}
    full = {s:r for s,r in single.items() if r.get('tower_display_metric_full_current')=='true'}
    fail, provenance, stage, optimizer, acceptance, missing, consistency, modes, transitions = [Counter() for _ in range(9)]
    table_by_gate = {}
    query_by_gate = {}
    table_lookup = Counter()
    admission_common = Counter()
    previous = None
    pairs = flips = 0
    for seq,r in sorted(full.items()):
        reason, source = gate(r)
        fail[reason]+=1; provenance[source]+=1
        ident=r.get('tower_display_id','')
        mode=r.get('b121_render_mode_'+ident,'UNKNOWN')
        modes[mode]+=1
        size=number(r,'b121_track_table_size')
        query=r.get('b121_track_query_key',r.get('b121_render_source_'+ident,'UNKNOWN'))
        raw_keys=r.get('b121_track_table_keys')
        table_by_gate.setdefault(reason,Counter())[str(size) if size is not None else 'UNAVAILABLE']+=1
        query_by_gate.setdefault(reason,Counter())[query]+=1
        if reason=='NO_TRACKED_EXTENT':
            if size is None:
                table_lookup['UNAVAILABLE']+=1
            elif size==0:
                table_lookup['EMPTY_TABLE']+=1
            elif raw_keys is None:
                table_lookup['NONEMPTY_KEYS_UNAVAILABLE']+=1
            elif query in raw_keys.split(','):
                table_lookup['QUERY_PRESENT_INCONSISTENT']+=1
            elif size<=4:
                table_lookup['NONEMPTY_QUERY_MISSING']+=1
            else:
                table_lookup['NONEMPTY_QUERY_NOT_IN_FIRST_FOUR']+=1
            if number(r,'b121_attempts')==0:
                common=r.get('tower_common_model_'+query,'NOT_RECORDED')
                admission_common['OK' if common.startswith('OK ') else common]+=1
            stage[r.get('b121_accept_stage','UNKNOWN')]+=1
            acceptance[r.get('b121_accept_reject_reason','UNKNOWN')]+=1
            source_id=r.get('b121_render_source_'+ident,'')
            optimizer[r.get('b121_optimizer_reason_'+source_id,'NO_SAME_SOURCE_ATTEMPT')]+=1
            if r.get('b121_tracking_enabled')=='false': sub='TRACKING_DISABLED'
            elif number(r,'b121_attempts')==0: sub='NO_ATTEMPT_BUDGET' if (number(r,'b121_budget_skips') or 0)>0 else 'NO_ATTEMPT_OTHER'
            elif (number(r,'b121_accepted') or 0)>0: sub='OTHER_SOURCE_ACCEPTED_OR_EXTENT_ABSENT'
            elif r.get('b121_accept_stage')=='SEED_ONLY': sub='SEED_ONLY'
            elif (number(r,'b121_optimizer_accepted') or 0)>0: sub='POST_OPTIMIZER_REJECTED'
            elif number(r,'b121_optimizer_accepted')==0: sub='OPTIMIZER_REJECTED'
            else: sub='UNKNOWN'
            missing[sub]+=1
        drawn=number(r,'b121_drawn')
        if reason!='UNKNOWN' and drawn is not None and ((reason=='PASS') != (drawn>0)):
            consistency[reason]+=1
        if previous and seq==previous[0]+1 and ident and ident==previous[1] and mode!='UNKNOWN' and previous[2]!='UNKNOWN':
            pairs+=1
            if mode!=previous[2]:
                flips+=1; transitions[previous[2]+' -> '+mode]+=1
        previous=(seq,ident,mode)
    return {'completed_frames':len(frames),'single_tower_frames':len(single),
            'metric_full_single_tower_frames':len(full),
            'tracked_drawn_all_frames':sum((number(r,'b121_drawn') or 0)>0 for r in frames.values()),
            'tracked_drawn_metric_full_frames':sum((number(r,'b121_drawn') or 0)>0 for r in full.values()),
            'gate_first_fail':dict(fail),'gate_provenance':dict(provenance),
            'no_extent_breakdown':dict(missing),'no_extent_accept_stage':dict(stage),
            'no_extent_frame_accept_reason':dict(acceptance),'no_extent_same_source_optimizer_reason':dict(optimizer),
            'gate_draw_inconsistency':dict(consistency),'render_modes_metric_full':dict(modes),
            'table_size_by_gate':{k:dict(v) for k,v in table_by_gate.items()},
            'query_key_by_gate':{k:dict(v.most_common(20)) for k,v in query_by_gate.items()},
            'query_key_unique_count_by_gate':{k:len(v) for k,v in query_by_gate.items()},
            'no_extent_table_lookup':dict(table_lookup),
            'no_attempt_same_source_common_model':dict(admission_common),
            'consecutive_full_same_id_pairs':pairs,'render_mode_flips':flips,
            'render_mode_flip_rate':flips/pairs if pairs else None,'render_mode_transitions':dict(transitions)}


def self_test():
    base={'tower_display_count':'1','tower_display_metric_full_current':'true','tower_display_id':'7',
          'b121_tracking_enabled':'true','b121_render_source_7':'42'}
    rows={1:{**base,'b121_strict_gate_first_fail':'NO_TRACKED_EXTENT','b121_attempts':'0','b121_budget_skips':'1','b121_accepted':'0','b121_drawn':'0','b121_render_mode_7':'BASELINE'},
          2:{**base,'b121_strict_gate_first_fail':'PASS','b121_drawn':'1','b121_render_mode_7':'HORIZONTAL_ONLY'},
          3:{**base,'b121_accepted':'0','b121_attempts':'1','b121_optimizer_accepted':'1','b121_drawn':'0','b121_render_mode_7':'BASELINE'}}
    x=summarize(rows)
    assert x['gate_first_fail']=={'NO_TRACKED_EXTENT':2,'PASS':1}
    assert x['no_extent_breakdown']=={'NO_ATTEMPT_BUDGET':1,'POST_OPTIMIZER_REJECTED':1}
    assert x['render_mode_flips']==2 and x['gate_draw_inconsistency']=={}
    # Distinguish an empty table from a wrong key; never infer truncated keys.
    for i, size, keys, query in ((1,'0','EMPTY','42'),(3,'1','17','42')):
        rows[i].update(b121_track_table_size=size,b121_track_table_keys=keys,b121_track_query_key=query)
    rows[1]['tower_common_model_42']='REJECTED'
    y=summarize(rows)
    assert y['no_extent_table_lookup']=={'EMPTY_TABLE':1,'NONEMPTY_QUERY_MISSING':1}
    assert y['no_attempt_same_source_common_model']=={'REJECTED':1}
    assert y['query_key_by_gate']['NO_TRACKED_EXTENT']=={'42':2}
    assert gate({'tower_display_id':'7','b121_draw_gate_7':'source_match=1 held=0'})==('UNKNOWN','UNAVAILABLE')
    assert gate({'tower_display_id':'7','b121_draw_gate_7':'source_match=1 held=0 history_structure=1'})==('HISTORY_STRUCTURE','RECONSTRUCTED')
    print('PASS render gate statistics fixtures')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('log',nargs='?')
    p.add_argument('--self-test',action='store_true')
    args=p.parse_args()
    if args.self_test:
        self_test()
    elif args.log:
        frames=load(args.log)
        if not frames: p.error('No completed geometry trace frames')
        print(json.dumps(summarize(frames),indent=2,ensure_ascii=False))
    else: p.error('provide a recording or --self-test')
