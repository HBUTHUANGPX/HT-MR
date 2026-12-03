"""Summarize additive native phase timings; never add nested parents twice."""
import argparse
import json
import math
from pathlib import Path
import statistics


def summarize(report):
    assert report['complete'] and len(report['trials']) == 3
    assert report['hashes'] == report['postrun_hashes']
    n = report['protocol']['frames']
    trials = report['trials']
    profiles = [t['detailed']['profile']['stages'] for t in trials]
    names = set(profiles[0])
    assert all(set(p) == names for p in profiles)
    for t in trials:
        for mode in ('clean', 'detailed'):
            assert t[mode]['golden_parity']['exact'] and t[mode]['repeat_parity']['exact']
    mean = lambda key: statistics.mean(p[key]['seconds'] for p in profiles)
    calls = {key: profiles[0][key]['calls'] for key in names}
    assert all(p[key]['calls'] == calls[key] for p in profiles for key in names)
    total = statistics.mean(t['detailed']['pure_seconds'] for t in trials)
    frame_names = sorted(key for key in names if key.startswith('frame_'))
    rows = {key: mean(key) for key in frame_names}
    rows.update({key: mean(key) for key in ('trajectory_frame_input', 'trajectory_direction_selection', 'trajectory_filter', 'qp_assembly', 'qp_solver_initialize', 'qp_solver_solve')})
    rows['qp_other'] = mean('qp_step_total') - sum(mean(k) for k in ('qp_assembly', 'qp_solver_initialize', 'qp_solver_solve'))
    rows['frame_unattributed'] = mean('solve_frames') - sum(mean(k) for k in frame_names) - mean('qp_step_total')
    rows['trajectory_unattributed'] = mean('trajectory_solve_and_selection') - mean('solve_frames') - mean('trajectory_frame_input') - mean('trajectory_direction_selection')
    rows['pure_unattributed'] = total - mean('trajectory_solve_and_selection') - mean('trajectory_filter')
    assert all(v >= -1e-8 for v in rows.values()), rows
    assert math.isclose(sum(rows.values()), total, rel_tol=1e-10)
    groups = {
        'frame_input_and_setup': ['trajectory_frame_input', 'frame_setup'],
        'fk_slot_setup_and_final_cleanup': ['frame_fk_slot_setup', 'frame_final_fk'],
        'surface_residual_jacobian_rows': ['frame_surface_rows'],
        'self_contact_rows': ['frame_self_contact_rows'],
        'ground_contact_anchor_rows': ['frame_ground_contact_rows'],
        'object_contact_and_collision': ['frame_object_contact_rows', 'frame_object_collision_rows', 'frame_object_constraints'],
        'self_collision': ['frame_self_collision_rows', 'frame_self_constraints'],
        'temporal_smoothing_rows': ['frame_smooth_rows'],
        'bounds_and_ground_constraints': ['frame_bounds_setup', 'frame_ground_constraints', 'frame_constraint_finalize'],
        'qp_assembly': ['qp_assembly'],
        'qp_initialize': ['qp_solver_initialize'],
        'qp_solve': ['qp_solver_solve'],
        'integration_cost_iteration_cleanup': ['frame_integrate_cost_cleanup'],
        'direction_selection_and_filter': ['trajectory_direction_selection', 'trajectory_filter'],
        'unattributed_and_qp_cleanup': ['qp_other', 'frame_unattributed', 'trajectory_unattributed', 'pure_unattributed'],
    }
    assert sorted(k for v in groups.values() for k in v) == sorted(rows)
    def record(seconds):
        return {'mean_seconds_per_complete_trajectory': seconds,
                'mean_ms_per_output_frame': seconds / n * 1000,
                'percent_of_profiled_pure': seconds / total * 100}
    return {
        'scope': 'Means over three full detailed trials; additive partition of instrumented pure time. Clean median is separate. Do not subtract observed timing difference as exact instrumentation cost.',
        'protocol': report['protocol'], 'clean_and_detailed_summary': report['summary'],
        'profiled_mean_pure_seconds': total,
        'profiled_mean_ms_per_output_frame': total / n * 1000,
        'profiled_mean_ms_per_frame_solve_call': mean('solve_frames') / calls['solve_frames'] * 1000,
        'profiled_mean_ms_per_qp_call': mean('qp_step_total') / calls['qp_step_total'] * 1000,
        'grouped': {k: {**record(sum(rows[x] for x in members)), 'members': members} for k, members in groups.items()},
        'exclusive_rows': {k: {**record(v), 'calls': calls.get(k)} for k, v in rows.items()},
        'all_stages_including_nested': {k: {'mean_seconds': mean(k), 'calls': calls[k], 'mean_ms_per_call': mean(k)/calls[k]*1000 if calls[k] else None} for k in sorted(names)},
        'warnings': ['Some disabled features retain tiny conditional/timer costs; nonzero duration does not prove collision queries ran.', 'Lazy kinematics misses belong to the consuming surface/contact phase.', 'frame_final_fk also includes frame-exit cleanup.', 'Detailed phases do not partition clean timings; profiling changes wall time.'],
    }

if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('report', type=Path)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    r = summarize(json.loads(a.report.read_text()))
    a.out.write_text(json.dumps(r, indent=2)+'\n')
    print(json.dumps({'total':r['profiled_mean_pure_seconds'],'clean':r['clean_and_detailed_summary'],'groups':r['grouped']},indent=2))
