"""Select confirmation cases from an exact single-round exploratory screen."""
import argparse
import json
from pathlib import Path

from measure_parallel_backends import publish_json, sha256


def select(screen, baseline):
    cases = {case['name']: case for case in screen['cases']}
    if screen['protocol']['rounds'] != 1 or len(cases) != 12:
        raise ValueError('Expected one exploratory round over all twelve cases')
    if not screen['hashes']['unchanged']:
        raise ValueError('The exploratory driver or inputs changed during the run')
    trials = {trial['backend']: trial for trial in screen['raw_trials']}
    if trials.keys() != cases.keys() or len(screen['raw_trials']) != len(cases):
        raise ValueError('One exploratory trial per case is required')
    if any(not (trial['exact'] and trial['timing_valid']) for trial in trials.values()):
        raise ValueError('All exploratory cases must pass exactness and timing checks')
    if baseline not in trials:
        raise ValueError(f'The screen is missing baseline {baseline}')
    groups = {
        'cpu_process': [name for name, case in cases.items()
                        if case['backend'] == 'cpu' and case.get('executor') == 'process'],
        'cpu_thread': [name for name, case in cases.items()
                       if case['backend'] == 'cpu' and case.get('executor') == 'thread'],
        'normal_gpu': [name for name, case in cases.items() if case['backend'] == 'gpu'],
    }
    winners = {}
    for group, names in groups.items():
        if {cases[name]['workers'] for name in names} != {1, 2, 4, 8}:
            raise ValueError(f'{group}: incomplete worker counts')
        by_export = sorted(names, key=lambda name: trials[name]['raw']['wall_seconds'])
        by_pure = sorted(names, key=lambda name: trials[name]['raw']['pure_batch_seconds'])
        winners[group] = {
            'pure_winner': by_pure[0], 'export_winner': by_export[0],
            'screen': {name: {key: trials[name]['raw'][key] for key in ('wall_seconds', 'pure_batch_seconds')}
                       for name in by_export},
        }
    finalists = [baseline]
    for group in winners.values():
        finalists.extend((group['pure_winner'], group['export_winner']))
    names = dict.fromkeys(finalists)
    return [cases[name] for name in names], winners


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--screen', type=Path, required=True)
    parser.add_argument('--out-cases', type=Path, required=True)
    parser.add_argument('--decision', type=Path, required=True)
    parser.add_argument('--baseline', default='process_1')
    args = parser.parse_args()
    cases, winners = select(json.loads(args.screen.read_text()), args.baseline)
    publish_json(args.out_cases, cases)
    publish_json(args.decision, {'screen_sha256': sha256(args.screen), 'baseline': args.baseline,
                                 'selection_metric': 'pure wall time primary; also retain differing export wall winner',
                                 'qualification': 'Exploratory selection only; repeat in confirmation.',
                                 'groups': winners})
    print(json.dumps({key: [group['pure_winner'], group['export_winner']] for key, group in winners.items()}))


if __name__ == '__main__':
    main()
