"""Offline FP64 normal-Jacobian feasibility; never imported by production.

Input NPZ: normals [slots,3], jrot/expected [slots,3,nv], provenance scalar.
Use export_warp_fixture.py to capture native results at an actual trajectory pose.
Repeated batches replicate independent operator inputs, NOT future dependent frames.
--blas-library must be the same ILP64 OpenBLAS used by the frozen native binary.
"""
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import statistics
import subprocess
import tempfile
import time

for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
import numpy as np
import warp as wp

CPU_SOURCE = r'''
#include <cstdint>
extern "C" void cblas_dgemm64_(int,int,int,int64_t,int64_t,int64_t,double,const double*,int64_t,const double*,int64_t,double,double*,int64_t);
extern "C" void batch(const double* a,const double* b,double* c,int64_t slots,int64_t nv) {
 for(int64_t s=0;s<slots;++s) {
  // Same row-major dispatch and alpha/beta as native numerics.cpp for 3x3 @ 3xnv.
  cblas_dgemm64_(101,111,111,3,nv,3,1.,a+s*9,3,b+s*3*nv,nv,0.,c+s*3*nv,nv);
 }
}
'''


def compare(a, b):
    ua, ub = a.view(np.uint64), b.view(np.uint64)
    return dict(bit_exact=bool(np.array_equal(ua, ub)),
                differing_elements=int(np.count_nonzero(ua != ub)),
                max_abs=float(np.max(np.abs(a-b))),
                signed_zero_mismatches=int(np.count_nonzero((a == 0) & (b == 0) & (np.signbit(a) != np.signbit(b)))))


def timing(fn, repeats):
    samples = []
    for _ in range(repeats):
        start = time.perf_counter(); fn(); samples.append(time.perf_counter()-start)
    return dict(median_seconds=statistics.median(samples), min_seconds=min(samples), samples_seconds=samples)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--fixture', type=Path, required=True)
    p.add_argument('--blas-library', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--device', default='cuda:0')
    p.add_argument('--kernel-cache', type=Path, required=True, help='New empty directory to ensure cold compilation')
    p.add_argument('--batches', type=int, nargs='+', default=[1,32])
    p.add_argument('--repeats', type=int, default=100)
    args = p.parse_args()
    assert args.repeats > 0 and all(x > 0 for x in args.batches)
    args.kernel_cache.mkdir(parents=True, exist_ok=False)
    wp.config.kernel_cache_dir = str(args.kernel_cache.resolve())
    @wp.kernel
    def normal_jac(a: wp.array3d(dtype=wp.float64), b: wp.array3d(dtype=wp.float64), c: wp.array3d(dtype=wp.float64)):
        s, r, col = wp.tid()
        # Explicit ordered products; do not omit the zero term/sign.
        x = a[s,r,0] * b[s,0,col]
        x = x + a[s,r,1] * b[s,1,col]
        x = x + a[s,r,2] * b[s,2,col]
        c[s,r,col] = x
    wp.set_module_options({'fuse_fp': False, 'fast_math': False}, module=normal_jac.module)
    started = time.perf_counter(); wp.init(); wp.set_device(args.device)
    initialization = time.perf_counter()-started
    with np.load(args.fixture, allow_pickle=False) as f:
        n, j, expected = [np.ascontiguousarray(f[k]) for k in ('normals','jrot','expected')]
        provenance = str(f['provenance'].item())
    assert n.dtype == j.dtype == expected.dtype == np.float64
    assert j.shape == expected.shape and j.shape[:2] == n.shape[:1] + (3,)
    assert n.shape[1] == 3 and j.shape[2] > 1
    assert all(np.isfinite(x).all() for x in (n,j,expected))
    skew = np.zeros((len(n),3,3), dtype=np.float64)
    skew[:,0,1]=-n[:,2]; skew[:,0,2]=n[:,1]
    skew[:,1,0]=n[:,2]; skew[:,1,2]=-n[:,0]
    skew[:,2,0]=-n[:,1]; skew[:,2,1]=n[:,0]
    skew = -skew  # Native creates +0 diagonal, then negates all entries.
    report = dict(scope='isolated normal-Jacobian operator; no full-pipeline speed claim',
                  provenance=provenance, warp_version=wp.__version__, device=str(wp.get_device(args.device)),
                  settings=dict(fuse_fp=False,fast_math=False), initialization_seconds=initialization,
                  fixture_sha256=hashlib.sha256(args.fixture.read_bytes()).hexdigest(),
                  blas_sha256=hashlib.sha256(args.blas_library.read_bytes()).hexdigest(), workloads=[])
    start=time.perf_counter()
    wp.load_module(module=normal_jac.module, device=args.device)
    wp.synchronize_device(args.device)
    report['cold_module_compile_load_seconds']=time.perf_counter()-start
    report['kernel_cache']=str(args.kernel_cache.resolve())
    with tempfile.TemporaryDirectory(prefix='umr-warp-cpu-') as td:
        src=Path(td)/'batch.cpp'; lib=Path(td)/'batch.so'; src.write_text(CPU_SOURCE)
        start=time.perf_counter()
        subprocess.run(['c++','-O2','-shared','-fPIC',str(src),str(args.blas_library.resolve()),'-Wl,-rpath,'+str(args.blas_library.resolve().parent),'-o',str(lib)],check=True)
        report['cpu_helper_compile_seconds']=time.perf_counter()-start
        dll=ctypes.CDLL(str(lib)); cpu=dll.batch
        cpu.argtypes=[ctypes.c_void_p]*3+[ctypes.c_int64]*2
        for batches in args.batches:
            a=np.tile(skew,(batches,1,1)); b=np.tile(j,(batches,1,1)); ref=np.tile(expected,(batches,1,1))
            c=np.zeros_like(b)
            def run_cpu(): cpu(a.ctypes.data,b.ctypes.data,c.ctypes.data,len(a),b.shape[2])
            run_cpu()
            parity=compare(ref,c)
            if not parity['bit_exact']: raise RuntimeError('Pinned BLAS helper differs from native fixture: '+str(parity))
            da=wp.array(a,dtype=wp.float64,device=args.device); db=wp.array(b,dtype=wp.float64,device=args.device)
            dc=wp.empty(b.shape,dtype=wp.float64,device=args.device)
            wp.synchronize_device(args.device)
            def launch(): wp.launch(normal_jac,dim=b.shape,inputs=[da,db,dc],device=args.device)
            start=time.perf_counter(); launch(); wp.synchronize_device(args.device)
            first=time.perf_counter()-start
            # Module compilation/loading was measured separately above.
            for _ in range(10): launch()
            wp.synchronize_device(args.device)
            got=dc.numpy()
            # Host wall-clock launch+sync is reported separately from GPU event time.
            def resident(): launch(); wp.synchronize_device(args.device)
            def roundtrip():
                wp.copy(da,ha); wp.copy(db,hb); launch(); wp.copy(hc,dc); wp.synchronize_device(args.device)
            ha=wp.array(a,dtype=wp.float64,device='cpu'); hb=wp.array(b,dtype=wp.float64,device='cpu'); hc=wp.empty(b.shape,dtype=wp.float64,device='cpu')
            roundtrip()
            item=dict(independent_replicated_batches=batches,slots=len(a),nv=b.shape[2],native_cpu_parity=parity,
                      gpu_parity=compare(ref,got),roundtrip_parity=compare(ref,hc.numpy()),
                      first_launch_seconds=first,
                      cpu_preallocated_blas=timing(run_cpu,args.repeats),
                      gpu_resident_launch_sync=timing(resident,args.repeats),
                      gpu_transfer_launch_sync=timing(roundtrip,args.repeats))
            if wp.get_device(args.device).is_cuda:
                samples=[]
                for _ in range(args.repeats):
                    begin=wp.Event(args.device,enable_timing=True); end=wp.Event(args.device,enable_timing=True)
                    wp.record_event(begin); launch(); wp.record_event(end); wp.synchronize_event(end)
                    samples.append(wp.get_event_elapsed_time(begin,end)*1e-3)
                item['gpu_kernel_events']=dict(median_seconds=statistics.median(samples),samples_seconds=samples)
            report['workloads'].append(item)
    report['timing_notes']='Preallocated CPU/GPU buffers; CPU helper includes one ctypes crossing per batch. Roundtrip includes host-to-device inputs and device-to-host output plus synchronization; excludes initial allocations/skew construction equally. Kernel events include GPU execution only. Module compilation/load uses a new empty cache and is timed separately; first launch is also excluded from warmed timings.'
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

if __name__ == '__main__': main()
