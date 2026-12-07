# Native CUDA normal Jacobian

The operator accepts independent packed rotation Jacobians and slot normals. Each problem has a contiguous `3 × nv` row-major slice, and the output preserves that slice and its order. One CUDA block computes one slot matrix. The coordinator can combine ready slots from different trajectories and route results by the original offsets. CPU FK, QP assembly, Clarabel, and integration remain outside this operator.

`GpuBatchContext` submits H2D, kernel, and D2H in one nonblocking stream and records completion after D2H. Input spans can be released when submission returns because the context has copied them into retained pinned staging. One submission can be pending per context. Waiting consumes its event token and returns an independent output vector. The context reuses pinned and device buffers at or below the prior allocation size. Kernels, driver errors, and memory ownership remain in C++. CUDA Driver and the CUBIN are the GPU runtime dependencies. NVRTC is used to build the CUBIN offline.

## Exact arithmetic on RTX 4060

The oracle is the pinned OpenBLAS ILP64 library on the RTX 4060 host, reporting `Haswell`. For the standard geometry path, native kinematics sends the pre-negated skew matrix to `cblas_dgemm64_` with row-major NN, alpha 1, and beta 0. GDB on a real G1 slot hit `cblas_dgemm64_ → dgemm_nn → dgemm_kernel_HASWELL` with packed `M=35, N=3, K=3`. The loaded kernel disassembly uses `vfmadd`. The alternative Haswell small beta-zero kernel has separate `vmulsd` and `vaddsd` instructions and the breakpoint for it did not fire for that slot.

CUDA mode 1 initializes the accumulator to positive zero and explicitly applies three round-to-nearest FMAs in ascending inner-index order, including the signed-zero diagonal term. The module is compiled with automatic contraction disabled. This reproduces both rounding and signed zero for the declared gate. The test's synthetic inputs use `nv` 2, 3, 4, 5, 7, 8, 15, 16, 17, 29, 35, 37, 128 and 129, all combinations of signs for zero-valued normal and rotation axes, and input scales from `2^-1000` to `2^1000`. A mixed-size batch, an empty batch, a single trailing problem after buffer reuse, and stale completion-token rejection are exercised.

The frozen oracle provides 4,163 slot problems. These comprise 1,667 sampled bound slots from G1 frames 77, 640, 1000 and 2609, 1,248 positive-weight active slots from three previously captured G1 frame inputs, and 1,248 positive-weight active slots from three PiPlus soccer frame inputs. The PiPlus capture used the first nine frames as source context and CPU SMPL-X preprocessing. The frozen native kinematics binary produced both model families' expected non-legacy outputs. The test also regenerates each frozen result with pinned OpenBLAS before running CUDA.

| CUDA arithmetic | Bit differences, all 516,612 elements | Frozen bit differences | Signed-zero differences |
| --- | ---: | ---: | ---: |
| Ordered separate products, first product as initial value | 112,446 | 95,998 | 89,317 |
| Ordered FMA, positive zero as initial value | 0 | 0 | 0 |
| Ordered separate products, positive zero as initial value | 23,129 | 17,121 | 0 |
| FMA after the first product | 89,317 | 78,877 | 89,317 |

Two successive native executable runs reproduced the counts. `UMR_GPU_OPERATOR_DIFF` exports every mismatched mode, problem, cell, and pair of binary64 bit patterns as CSV. The accepted arithmetic depends on the pinned BLAS dispatch. This gate covers the non-legacy operator on this host and these inputs. Legacy geometry, other BLAS kernels, non-finite input behavior and full trajectory acceptance require separate evidence.

## Reproduction

On the RTX 4060 host, files are staged under `/home/sunteng/HPXLoco_ht/gpu_parallel_20261203`. Device compute capability was 8.9 and driver was 580.178.04. The installed CUDA 11.7 includes supplied the driver header and the environment's NVRTC 13 supplied build-only compiler headers and library.

```sh
root=/home/sunteng/HPXLoco_ht
nvrtc_dir=$root/UMR/.venv/lib/python3.12/site-packages/nvidia/cu13
bundle=$root/native_full_20261201/bundle10/lib
blas=$bundle/libopenblas64_p-r0-0cf96a72.3.23.dev.so
cd "$root/gpu_parallel_20261203"
c++ -O2 -std=c++20 -I"$nvrtc_dir/include" native/cuda/build_cubin.cpp \
  "$nvrtc_dir/lib/libnvrtc.so.13" -Wl,-rpath,"$nvrtc_dir/lib" -o build_cubin
./build_cubin native/cuda/normal_jacobian.cu sm_89 normal_jacobian.cubin
c++ -O2 -std=c++20 -Wall -Wextra -I/usr/local/cuda-11.7/include -Inative/include \
  native/src/gpu_batch.cpp native/tests/gpu_operator.cpp -lcuda "$blas" \
  -Wl,-rpath,"$bundle" -o gpu_operator
LD_LIBRARY_PATH="$bundle" OPENBLAS_NUM_THREADS=1 \
  UMR_GPU_OPERATOR_DIFF=mismatches_all.csv ./gpu_operator normal_jacobian.cubin \
  1 retained.bin g1_extra.bin g1_active.bin piplus_active.bin
```

Run the native executable with no fixture arguments for the synthetic suite. The fixture files concatenate little-endian records of one `uint32` width, three float64 normal components, `3 × nv` float64 rotation-Jacobian values, and `3 × nv` expected float64 values in row-major storage. The sampled inputs came from `export_warp_fixture.py`. For active inputs, take `ids[normal_costs[ids] > 0]` from each frame capture and run the frozen `umr-test-kinematics` with the selected IDs and matching captured model. Pack each returned `normals[i], jr{i}, jn{i}` triple. The PiPlus capture, source command and logs are in the isolated directory.

| Artifact | SHA-256 |
| --- | --- |
| Loaded OpenBLAS | `3e071096e015e0ddfb9e6aad5373570214dfc6cfcc58155866c74b13475c3060` |
| Frozen kinematics executable | `604c97e09f26abfad38d045d3013753160fd0607844a3968e91f73bf5bb5203b` |
| CUDA source | `3497118393c91fedf79c77e5a0eff271542b7aa9f07a30a8727c29b239f00f75` |
| CUBIN, sm_89, C++17, fmad=false, ftz=false | `0ae01b1458fbc043e02460e2d248c8694a7893c08eef28012dcae1f5bf85b454` |
| Native operator test | `429e53705a97ff8c381374d1e15cc76492cd0b25c307757f737b3379b754aa5c` |
| Retained sampled G1 fixture | `6b45dc22206e913b72a1cf2527c93ee99406f27412cf3f368ecce7223cfb0e1a` |
| Additional sampled G1 fixtures | `1765a591d3685104d4f74e79249b24b3e302ecb639ca81f387c835ac878e0396` |
| Active G1 fixture | `1033adec7b38b5ca9601883c4d0456424eb221b00aa0539a77ce4c75e3343f5f` |
| Active PiPlus fixture | `0fd40a302890ceec1d11b742e883e0d97cba2480491bb9981a3e286060b95e4e` |
| Element-level mismatch CSV | `c17a8595459923c7605fa6b1ee9e9b3a0b7772e578c969c12d49a5083f592a95` |

`ldd` on `gpu_operator` confirmed the driver and pinned OpenBLAS dependencies and no Python or NVRTC. This verification did not measure latency or throughput.

## MPS capability smoke

A native probe loaded the same CUBIN, ran one known 3 × 2 problem, verified the output, and held its CUDA context until released. A non-root MPS daemon ran with private mode-0700 pipe and log directories under the isolated remote workspace. It exposed only the RTX 4060 by UUID to the server. Both probes used the same private pipe and inherited the server's device selection. [NVIDIA MPS control and pipe documentation](https://docs.nvidia.com/deploy/mps/latest/appendix-tools-and-interface-reference.html)

The successful run used daemon PID 460527, server PID 460536, and clients 460530 and 460531. The daemon's live `get_client_list 460536` returned both client PIDs after both probes completed their kernel. The process snapshot showed 30 MiB on the MPS server and 94 MiB on each client. These are process readings during a capability test with other GPU work active. Both client contexts exited before private daemon shutdown. The private control reported an empty client list, and process checks after `quit` confirmed the private daemon and server had exited. The run retained `mps_smoke_report_final.txt` and `mps_probe.uBqyuU/log/{control,server}.log` under the isolated remote workspace. Throughput and matched MPS on/off profiling remain unmeasured here.
