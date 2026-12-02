#!/usr/bin/env python3
"""Recompute archived experiment evidence. Standard library; no hardware I/O."""
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def csv_rows(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def events(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]


def one(rows, event, color=None):
    matches = [r for r in rows if r['event'] == event and (color is None or r.get('color') == color)]
    if len(matches) != 1:
        raise ValueError(f'Expected one {event}/{color}, got {len(matches)}')
    return matches[0]


def require(condition, message):
    if not condition:
        raise ValueError(message)


def verify():
    pilot = ROOT / 'results/simulation/pilot_20261110_185704_458186'
    original = csv_rows(pilot / 'all_trial_results.csv')
    retries = sorted(pilot.glob('retry20_*/all_trial_results.csv'))
    require(len(retries) == 1, 'Expected the archived retry dataset')
    patched = csv_rows(retries[0])
    key = lambda row: (row['GlobalTrialID'], row['Method'])
    require(len({key(r) for r in original}) == len(original), 'Duplicate original result key')
    require(len({key(r) for r in patched}) == len(patched), 'Duplicate retry result key')
    merged = {key(r): r for r in original}
    fixed = 0
    for row in patched:
        k = key(row)
        require(k in merged, 'Retry introduced an extra session/method')
        if merged[k]['Status'] == 'completed':
            require(row['CenterError_mm'] == merged[k]['CenterError_mm'], 'Existing completed result changed')
        elif row['Status'] == 'completed':
            merged[k] = row
            fixed += 1
    rows = list(merged.values())
    require(len(rows) == 1400, 'Expected 1400 method results')
    require(all(r['Status'] == 'completed' for r in rows), 'Some results remain incomplete')
    sessions = defaultdict(set)
    conditions = set()
    for row in rows:
        sessions[row['GlobalTrialID']].add(row['Method'])
        conditions.add(row['ConditionID'])
        require(math.isfinite(float(row['CenterError_mm'])), 'Nonfinite error')
    require(len(sessions) == 350 and all(len(v) == 4 for v in sessions.values()), 'Invalid session/method count')
    require(len(conditions) == 70, 'Expected 70 conditions')
    require(fixed == 80, 'Expected 20 repaired sessions x 4 methods')
    print('PASS: 70 conditions, 350 sessions, 1400 completed method rows; 20 sessions repaired.')
    groups = defaultdict(list)
    for row in rows:
        if row['Family'] == 'SpeedTime':
            groups[(row['Mode'], row['Method'])].append(float(row['CenterError_mm']))
    expected = {
        ('steady', 'M0 Last observation'): 22.380,
        ('steady', 'M1 Linear regression'): 2.544,
        ('steady', 'M2 Alpha-beta'): 2.486,
        ('steady', 'M3 Kalman'): 2.161,
        ('varying', 'M0 Last observation'): 26.036,
        ('varying', 'M1 Linear regression'): 4.806,
        ('varying', 'M2 Alpha-beta'): 3.530,
        ('varying', 'M3 Kalman'): 4.472,
    }
    for k, values in sorted(groups.items()):
        require(len(values) == 45, f'Invalid main-study size: {k}')
        rmse = math.sqrt(sum(v*v for v in values)/len(values))
        require(abs(rmse-expected[k]) < .00051, f'RMSE differs from report: {k}')
        print(f'  {k[0]:7} | {k[1]:22} | RMSE {rmse:.6f} mm | n={len(values)}')

    logs = ROOT / 'results/robot/last-success'
    seq = events(logs / 'sequence.jsonl')
    start = one(seq, 'sequence_started')
    committed = one(seq, 'sequence_committed')
    done = one(seq, 'sequence_complete')
    sid = start['sequence_id']
    require(all(r['sequence_id'] == sid for r in seq), 'Sequence ID mismatch')
    require(done['completed'] == ['red', 'blue', 'green'], 'Sequence order mismatch')
    total = done['host_s']-start['host_s']
    after_p = done['host_s']-committed['host_s']
    print(f'PASS: complete sequence {sid}; start {total:.2f}s; after P {after_p:.2f}s')
    require(abs(total-208.46) < .005 and abs(after_p-164.55) < .005, 'Sequence duration differs')
    for color in ('red', 'blue', 'green'):
        request = json.loads((logs / f'{color}_request.json').read_text())
        receipt = json.loads((logs / f'{color}_complete.json').read_text())
        selected = one(seq, 'target_selected', color)
        robot_start = one(seq, 'robot_started', color)
        robot_done = one(seq, 'robot_completed', color)
        for item in (request, receipt):
            require(item['sequence_id'] == sid and item['color'] == color, 'Receipt identity mismatch')
            require(item['request_id'] == selected['request_id'] == robot_start['request_id'], 'Request ID mismatch')
        require(receipt['status'] == 'CYCLE_COMPLETE', 'Incomplete receipt')
        detail = events(logs / f'{color}_detail.jsonl')
        require(one(detail, 'trial_exit')['success'] is True, 'Robot trial failed')
        require(one(detail, 'trial_started')['build_id'] == start['build_id'], 'Build mismatch')
        close = one(detail, 'close_command')
        contact = one(detail, 'contact_candidate')
        dispatch = one(detail, 'contact_to_lift_dispatch')
        model = request['circle_model']
        print(f"  {color:5} | radius {model['radius_mm']:.2f}mm | abs omega {abs(model['omega_rad_s']):.4f}rad/s"
              f" | cycle {robot_done['host_s']-robot_start['host_s']:.2f}s"
              f" | close/contact {contact['candidate_s']-close['command_done_s']:.3f}s"
              f" | candidate offset {contact['candidate_s']-contact['expected_contact_s']:+.3f}s"
              f" | lift dispatch {dispatch['elapsed_s']:.3f}s")
    print('PASS: archived measurements agree. No MATLAB or robot execution performed.')


if __name__ == '__main__':
    verify()
