"""Offline recovery-action retrieval from expert-reviewed flight recorder windows."""
import argparse
from collections import Counter, deque
import csv
import json
import math
from pathlib import Path


ACTIONS = ('wait_tf', 'yield', 'replan', 'stop', 'continue')


def goal(sample):
    return sample.get('explore', {}).get('target') or sample.get('nav', {}).get('goal')


def observation(history):
    first, last = history[0], history[-1]
    pose = last.get('pose')
    d = last['diagnostics']

    def distance(point):
        if pose and point:
            return round(math.dist(pose[:2], point[:2]), 3)

    return dict(start=first['timestamp'], end=last['timestamp'], ros_time=last.get('ros_time'),
                moved_m=distance(first.get('pose')) if len(history) > 1 else None,
                goal_m=distance(goal(last)), pose_missing=int(not pose),
                tf_errors=sum(s.get('event') == 'tf_error' for s in history),
                collision_predictions=sum(s.get('event') == 'collision_prediction' for s in history),
                front_clear_m=d.get('front_clear_m'), min_scan_m=d.get('min_scan_m'),
                person_m=d.get('nearest_person_m'), cmd_vx=d.get('cmd_vx'), cmd_wz=d.get('cmd_wz'))


def collect(scene, directory, output):
    cases = {}
    for path in sorted(directory.glob('flight_*.jsonl')):
        history = deque()
        with path.open(encoding='utf-8') as f:
            for line, sample in enumerate(map(json.loads, f), 1):
                t = sample['timestamp']
                event = sample.get('event')
                if event in ('goal_sent', 'goal_complete') or (history and (
                        history[-1].get('mode') != sample.get('mode') or t < history[-1]['timestamp'])):
                    history.clear()
                while history and t - history[0]['timestamp'] > 2:
                    history.popleft()
                if event == 'failure':
                    key = sample.get('event_id') or f"{t}:{sample['failure']}"
                    # Overlapping snapshots may contain a truncated copy of the same incident.
                    if key not in cases or len(history) > cases[key]['samples']:
                        cases[key] = dict(scene=scene, action='', event_id=key, source=path.name,
                                          line=line, failure=sample['failure'], timestamp=t,
                                          samples=len(history), **(observation(history) if history else {}))
                    history.clear()
                elif 'diagnostics' in sample and event != 'goal_complete':
                    # Older exploration logs only carry the target on sampled observations.
                    if history and goal(sample) != goal(history[-1]):
                        history.clear()
                    history.append(sample)
    if not cases:
        raise ValueError(f'no failure events in {directory}')
    with output.open('x', encoding='utf-8-sig', newline='') as f:
        columns = dict.fromkeys(key for row in cases.values() for key in row)
        writer = csv.DictWriter(f, fieldnames=columns)
        writer.writeheader()
        writer.writerows(cases.values())


def features(row):
    # Fixed physical scales, not fitted to the held-out scene. Missing range != zero.
    values = [float(int(row[k]) > 0) for k in ('pose_missing', 'tf_errors', 'collision_predictions')]
    for name, scale in [('front_clear_m', 1.), ('min_scan_m', 1.), ('person_m', 2.),
                        ('goal_m', 3.), ('moved_m', 1.), ('cmd_vx', .65), ('cmd_wz', 1.5)]:
        x = row[name]
        values.extend((float(not x), max(-1., min(1., float(x or 0)/scale))))
    return values


def evaluate(holdout, files):
    seen, train, test = set(), [], []
    for path in files:
        with path.open(encoding='utf-8-sig', newline='') as f:
            for row in csv.DictReader(f):
                key, action = row['event_id'], row['action']
                if key in seen:
                    raise ValueError(f'duplicate event: {key}')
                seen.add(key)
                if action and action not in ACTIONS:
                    raise ValueError(f'{key}: action must be one of {ACTIONS}')
                if not int(row['samples']):
                    continue
                if row['scene'] == holdout:
                    test.append((key, features(row), action))
                elif action:
                    train.append((key, features(row), action))
    if not train or not test:
        raise ValueError('need labelled training cases and observations in a separate holdout scene')
    majority = Counter(a for _, _, a in train).most_common(1)[0][0]
    cases = []
    for key, x, action in test:
        match, _, prediction = min(train, key=lambda item: math.dist(x, item[1]))
        cases.append(dict(event_id=key, match=match, prediction=prediction, expert=action))
    return dict(holdout=holdout, train=len(train), scored=sum(bool(c['expert']) for c in cases),
                correct=sum(c['prediction'] == c['expert'] for c in cases), majority=majority,
                majority_correct=sum(majority == c['expert'] for c in cases), cases=cases)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    collect_args = commands.add_parser('collect')
    collect_args.add_argument('scene')
    collect_args.add_argument('directory', type=Path)
    collect_args.add_argument('output', type=Path)
    evaluate_args = commands.add_parser('evaluate')
    evaluate_args.add_argument('holdout')
    evaluate_args.add_argument('files', type=Path, nargs='+')
    args = parser.parse_args()
    try:
        if args.command == 'collect':
            collect(args.scene, args.directory, args.output)
        else:
            print(json.dumps(evaluate(args.holdout, args.files), indent=2))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
