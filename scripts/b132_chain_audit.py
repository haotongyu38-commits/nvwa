#!/usr/bin/env python3
"""Count acquisition-stamped pipeline stages, never equate counts with recall.
Input: a debug tar.gz or extracted debug root. Only canonical session/previous
traces are read; alias files and duplicate diagnostic publications are ignored.
"""
import argparse
import collections
import gzip
import json
from pathlib import Path
import re
import tarfile


def audit(source, first=0, last=2**63):
    frames = {}
    shadows = {}
    versions = set()
    def consume(stream):
        for line in stream:
            record = json.loads(line)
            if record.get('kind') == 'session':
                versions.add(record.get('git_commit', 'UNKNOWN'))
            for row in record.get('rows', []):
                values = dict(row.get('values', []))
                sequence = int(values.get('sequence', '-1'))
                if not first <= sequence <= last:
                    continue
                key = (record.get('stamp_ns'), sequence)
                name = row['name']
                if name in ('b53/frame', 'b128/zoom/frame'):
                    frames.setdefault(key, {})[name] = values
                elif name.startswith('b123/shadow/instance/'):
                    shadows[(key, name)] = values
    def canonical(name):
        return name == 'previous.jsonl.gz' or bool(re.fullmatch(r'session_.*\.jsonl\.gz', name))
    if source.is_dir():
        for path in sorted(source.rglob('*.jsonl.gz')):
            if canonical(path.name):
                with gzip.open(path, 'rt') as stream:
                    consume(stream)
    else:
        with tarfile.open(source, 'r:gz') as archive:
            for member in archive.getmembers():
                if member.isfile() and canonical(Path(member.name).name):
                    with archive.extractfile(member) as raw, gzip.open(raw, 'rt') as stream:
                        consume(stream)
    geometry = [v['b53/frame'] for v in frames.values() if 'b53/frame' in v]
    zoom = [v['b128/zoom/frame'] for v in frames.values() if 'b128/zoom/frame' in v]
    def counts(rows, keys):
        return {key: dict(collections.Counter(r.get(key, 'MISSING') for r in rows)) for key in keys}
    return {
        'versions': sorted(versions), 'sequence_bounds': [first, last],
        'geometry_frames': len(geometry), 'zoom_frames': len(zoom),
        'warning': 'No annotated ground truth. These are stage counts, not distance-specific recall. Missing fields are not zero.',
        'stages': counts(geometry, ['rgbd_sync', 'b131_proposal', 'b132_observed_pair_count',
            'b131_result', 'b132_last_failed_layer', 'b132_last_failed_check',
            'b131_pair_volume_reason', 'b132_pair_lower_confirmation', 'b132_pair_fixed_grid_retry',
            'b132_rgbd_pair_top_contact', 'b132_rgbd_pair_top_proposal', 'b132_measured_pair_layers_reused',
            'tower_display_count', 'tower_debug_structure', 'b132_metric_chains_before_display',
            'tower_current_full_three_layer',
            'b132_pair_static_depth_state', 'b132_pair_static_depth_samples',
            'b132_pair_motion_depth_retry', 'b132_pair_motion_depth_samples',
            'tower_display_complete', 'tower_pose_valid_count']),
        'discovery': counts(zoom, ['global_pose', 'global_seg', 'pose_reason', 'seg_reason',
            'b132_pose_top_added', 'b132_top_search']),
        'instance_checks': counts(shadows.values(), ['b123_roi_stage', 'b123_pnp_reject_reason']),
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--first', type=int, default=0)
    parser.add_argument('--last', type=int, default=2**63)
    args = parser.parse_args()
    print(json.dumps(audit(args.source, args.first, args.last), ensure_ascii=False, indent=2))
