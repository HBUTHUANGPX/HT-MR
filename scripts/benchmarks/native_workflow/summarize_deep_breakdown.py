"""Validate G1 nv=35 binary64 diagnostics without adding inclusive scopes."""
import argparse
import json
import math
import statistics
from pathlib import Path
from summarize_frame_breakdown import summarize


def deep_summary(report):
    coarse = summarize(report)
    profiles = [t['detailed']['profile'] for t in report['trials']]
    n = report['protocol']['frames']
    assert report['protocol']['deep_profile']
    for p in profiles:
        d, c = p['deep_stages'], p['deep_counters']
        assert p['deep_cpp_new_observer_enabled']
        assert d['kin_mj_jac']['calls'] == c['kin_jacobian_cache_misses']
        assert c['kin_jacobian_buffer_size_requests'] == 2*c['kin_jacobian_cache_misses']
        assert c['kin_jacobian_buffer_payload_bytes'] == 6*35*8*c['kin_jacobian_cache_misses']
        assert c['kin_jacobian_requests'] >= c['kin_jacobian_cache_misses']
        assert d['kin_jacobians']['calls'] == c['kin_jacobian_requests']
        assert c['kin_normal_jacobian_requests'] >= c['kin_normal_jacobian_cache_misses']
        assert d['kin_normal_jacobian']['calls'] == c['kin_normal_jacobian_requests']
        assert c['kin_normal_jacobian_output_size_requests'] == c['kin_normal_jacobian_cache_misses']
        assert d['kin_normal_jacobian_matmul_with_output']['calls'] == c['kin_normal_jacobian_cache_misses']
        assert c['kin_normal_jacobian_output_payload_bytes'] == 3*35*8*c['kin_normal_jacobian_cache_misses']
        assert d['clarabel_setup']['calls'] == report['protocol']['expected_qp_calls']
        assert d['clarabel_solve']['calls'] == report['protocol']['expected_qp_calls']
        assert sum(c['clarabel_backend_'+k+'_creates'] for k in ('qdldl','faer','other')) == report['protocol']['expected_qp_calls']
        assert p['deep_cpp_new_total']['calls'] > 0
        for v in d.values():
            assert v['calls'] >= 0 and math.isfinite(v['seconds']) and v['seconds'] >= -1e-9
        rust = sum(v['seconds'] for k,v in d.items() if k.startswith('clarabel_'))
        assert rust <= p['stages']['qp_solver_initialize']['seconds'] + p['stages']['qp_solver_solve']['seconds']
    for p in profiles[1:]:
        assert p['deep_counters'] == profiles[0]['deep_counters']
        assert p['deep_cpp_new_total'] == profiles[0]['deep_cpp_new_total']
        assert p['deep_cpp_new_by_stage'] == profiles[0]['deep_cpp_new_by_stage']
        assert set(p['deep_stages']) == set(profiles[0]['deep_stages'])
        assert all(v['calls'] == profiles[0]['deep_stages'][k]['calls'] for k,v in p['deep_stages'].items())
    stages = {}
    for k,v in profiles[0]['deep_stages'].items():
        seconds = statistics.mean(p['deep_stages'][k]['seconds'] for p in profiles)
        stages[k] = dict(mean_seconds=seconds,calls=v['calls'],mean_ms_per_output_frame=seconds/n*1000,
                         mean_us_per_call=seconds/v['calls']*1e6 if v['calls'] else None)
    rust = {k:v for k,v in stages.items() if k.startswith('clarabel_')}
    total = sum(v['mean_seconds'] for v in rust.values())
    for v in rust.values(): v['percent_of_exclusive_clarabel'] = v['mean_seconds']/total*100
    return dict(scope='Deep scopes cover solve_trajectory only, excluding preparation and LQR. Clarabel timings are EXCLUSIVE; kinematics timings/allocations are INCLUSIVE. Do not add nested kinematics. Allocation observer counts successful intercepted C++ new on this thread only; no direct malloc/Rust/worker-thread/peak-memory coverage.',
                coarse=coarse,clarabel_exclusive_total_seconds=total,clarabel_exclusive=rust,
                kinematics_inclusive={k:v for k,v in stages.items() if k.startswith('kin_')},
                logical_counters=profiles[0]['deep_counters'],
                cpp_new_inclusive_by_stage=profiles[0]['deep_cpp_new_by_stage'],
                cpp_new_total=profiles[0]['deep_cpp_new_total'])


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('report',type=Path)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    result=deep_summary(json.loads(a.report.read_text()))
    a.out.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'clean':result['coarse']['clean_and_detailed_summary'],
                      'clarabel':result['clarabel_exclusive'],
                      'counts':result['logical_counters'],
                      'cpp_new_total':result['cpp_new_total']},indent=2))
