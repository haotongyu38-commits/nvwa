#!/usr/bin/env python3
"""Replay saved raw Seg/depth plus OLD current geometry; no TRT re-inference.

Usage: python3 scripts/b132_observed_replay.py /path/to/extracted/debug_session
Sparse captures do not establish continuous hardware recall or ID-switch rates.
"""
import argparse
import gzip
import json
import pathlib
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=pathlib.Path)
    args = parser.parse_args()
    root = pathlib.Path(__file__).resolve().parents[1]
    frames = args.session / 'frames'
    samples = sorted((p for p in frames.glob('frame_*') if (p/'COMPLETE').is_file()),
                     key=lambda p: int(p.name.split('_')[-1]))
    if not samples:
        parser.error('No COMPLETE raw frame captures')
    wanted = {int(p.name.split('_')[-1]): p for p in samples}
    records = {}
    for trace in sorted((frames/'trace').glob('*.jsonl.gz')):
        with gzip.open(trace, 'rt') as stream:
            for line in stream:
                obj = json.loads(line)
                rows = obj.get('rows', [])
                header = next((dict(r['values']) for r in rows if r['name']=='b53/frame'), {})
                seq = int(header.get('sequence', -1))
                if seq not in wanted:
                    continue
                records[seq] = rows
    with tempfile.TemporaryDirectory(prefix='b132_observed_replay_') as tmp:
        tmp = pathlib.Path(tmp)
        for seq, frame in wanted.items():
            if seq not in records:
                raise RuntimeError(f'Missing original trace for {frame}')
            rows = records[seq]
            inputs = {dict(r['values'])['id']: dict(r['values']) for r in rows
                      if r['name']=='b54/trace/tower_input'}
            with (tmp/f'{seq}.tsv').open('w') as output:
                for row in rows:
                    if row['name']!='b54/trace/tower_drawn':
                        continue
                    v = dict(row['values'])
                    if v['held']=='true':
                        continue
                    source = inputs.get(v['current_source_id'])
                    if not source:
                        raise RuntimeError(f'Missing current source {seq}: {v}')
                    if source.get('anchor_valid')!='true':
                        raise RuntimeError(f'Invalid old geometric anchor {seq}')
                    code = v['type'].split()[0]
                    print(v['id'], v['current_source_id'], code, *v['box'].split(','),
                          *source['anchor'].split(','), file=output)
        binary = tmp/'replay'
        subprocess.run(['g++', '-std=c++17', '-O2', '-I'+str(root/'nvwa_common/include'),
                        str(root/'nvwa_common/test/b132_observed_replay.cpp'), '-o', str(binary)], check=True)
        subprocess.run([str(binary), str(tmp), *map(str,samples)], check=True)


if __name__ == '__main__':
    main()
