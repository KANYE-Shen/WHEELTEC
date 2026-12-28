import csv

import pytest

from .failure_learning import collect, evaluate
from .recorder import Recorder


def observe(front, **extra):
    return dict(mode='mapping', pose=[0, 0, 0], explore={'target': [1, 0, 0]},
                diagnostics=dict(front_clear_m=front, cmd_vx=.3), **extra)


def sample(directory, scene, distances):
    recorder = Recorder()
    for i, front in enumerate(distances):
        recorder.add(observe(front), i*3)
        recorder.add(dict(observe(.99), event='failure', failure='clear',
                          event_id=f'{scene}-{i}'), i*3+.1)
        recorder.snapshot(directory, now=i*3+.1)
    path = directory/'review.csv'
    collect(scene, directory, path)
    return path


def label(path, actions):
    with path.open(encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    with path.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        for row, action in zip(rows, actions, strict=True):
            writer.writerow(dict(row, action=action))


def test_overlapping_snapshots_pre_failure_observations_only(tmp_path):
    r = Recorder()
    r.add(observe(2., event='tf_error'), 1)
    r.add(observe(.1, event='tf_error'), 4)
    r.add(observe(.1, event='collision_prediction'), 4.2)
    r.add(dict(observe(.2), pose=[.3, 0, 0]), 4.5)
    r.add(observe(.9, event='failure', event_id='abc', failure='clear'), 5)
    r.snapshot(tmp_path, now=5)
    r.add(observe(.8, event='tf_error'), 6)
    r.snapshot(tmp_path, now=6)
    path = tmp_path/'review.csv'
    collect('lab', tmp_path, path)
    with path.open(encoding='utf-8-sig') as f:
        row, = csv.DictReader(f)
    assert row['action'] == '' and row['event_id'] == 'abc'
    assert row['tf_errors'] == '1' and row['front_clear_m'] == '0.2'
    assert row['collision_predictions'] == '1'
    assert row['moved_m'] == '0.3' and row['goal_m'] == '0.7'
    with pytest.raises(FileExistsError):
        collect('lab', tmp_path, path)


def test_explore_goal_change_excludes_previous_warnings_but_not_current_goal(tmp_path):
    r = Recorder()
    r.add(observe(.1, event='collision_prediction'), 2.)
    target = dict(target=[3., 0., 0.])
    r.add(dict(observe(.2, event='tf_error'), explore=target), 2.5)
    r.add(dict(observe(.3), explore=target, pose=[.5, 0., 0.]), 2.8)
    # The explorer drops its target on failure. Never use that row to infer a new goal.
    r.add(dict(observe(.9, event='failure', failure='wait tf'), explore={'target': None}), 3.)
    r.snapshot(tmp_path, now=3.)
    path = tmp_path/'review.csv'
    collect('lab', tmp_path, path)
    with path.open(encoding='utf-8-sig') as f:
        row, = csv.DictReader(f)
    assert row['samples'] == '2' and row['collision_predictions'] == '0'
    assert row['tf_errors'] == '1' and row['goal_m'] == '2.5' and row['moved_m'] == '0.5'


def test_held_out_predictions_use_only_other_scenes_expert_labels(tmp_path):
    a = sample(tmp_path/'a', 'a', [.11, .47, .5, .41])
    b = sample(tmp_path/'b', 'b', [.12, .48])
    with pytest.raises(ValueError, match='train'):
        evaluate('b', [a, b])
    label(a, ['yield', 'replan', 'replan', ''])
    label(b, ['yield', 'replan'])
    result = evaluate('b', [a, b])
    assert result['train'] == 3 and result['scored'] == 2
    assert result['correct'] == 2 and result['majority_correct'] == 1
    label(b, ['replan', ''])
    result = evaluate('b', [a, b])
    assert result['correct'] == 0 and result['scored'] == 1
    assert [p['prediction'] for p in result['cases']] == ['yield', 'replan']
    with pytest.raises(ValueError, match='duplicate'):
        evaluate('b', [a, b, b])
    label(b, ['clear', ''])
    with pytest.raises(ValueError, match='action'):
        evaluate('b', [a, b])


def test_legacy_log_and_missing_history(tmp_path):
    r = Recorder()
    r.add(observe(.3), 1.)
    r.add(observe(.2, event='failure', failure='clear'), 4.)
    r.add(observe(.4, event='goal_sent'), 5.)
    r.add(observe(.5, event='failure', failure='goal rejected'), 5.1)
    r.snapshot(tmp_path, now=5.1)
    path = tmp_path/'review.csv'
    collect('new', tmp_path, path)
    with path.open(encoding='utf-8-sig') as f:
        missing, rejected = csv.DictReader(f)
    assert missing['samples'] == '0' and missing['front_clear_m'] == ''
    assert rejected['samples'] == '1' and rejected['front_clear_m'] == '0.4'
    train = sample(tmp_path/'training', 'training', [.2])
    label(train, ['replan'])
    result = evaluate('new', [train, path])
    assert len(result['cases']) == 1 and result['scored'] == 0
