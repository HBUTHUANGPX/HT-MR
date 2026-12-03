# CUDA waiting observation

Read-only sample: see `wait_thread_snapshot.log`. During mixed8 correctness, the
single GPU service thread accumulated 11m31s CPU in 11m43s elapsed (98.3%). The
trajectory threads spent most time waiting on futexes. This is compatible with
CUDA synchronization spinning, but a function-level profile has not established
the exact cause.

V4 uses `cuDevicePrimaryCtxRetain`, creates a nonblocking stream, queues H2D,
kernel, D2H, then calls `cuStreamSynchronize`. It does not set primary-context
scheduling flags. The sample did not modify context flags or other processes.

Independent candidate: create one event with `CU_EVENT_BLOCKING_SYNC |
CU_EVENT_DISABLE_TIMING`, record it on the same stream after D2H, and wait with
`cuEventSynchronize`. Same-stream completion preserves the output-read boundary;
the blocking event affects host waiting, not kernel arithmetic. No context-wide
scheduling mutation is required. Keep this as a separately named case/artifact
and measure process CPU time plus wall time, independently of v5 cooperation.
It has not been implemented or tested here.

CUDA Driver API event semantics:
https://docs.nvidia.com/cuda/cuda-driver-api/cuda_driver_api/group__CUDA__EVENT.html
