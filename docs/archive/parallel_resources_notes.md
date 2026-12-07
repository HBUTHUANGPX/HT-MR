# Parallel benchmark resource diagnostics

Run the sampler as a separate Linux invocation with the same command, environment
and workload used in the benchmark. The JSON command file contains an argv array
such as `["python3", "-c", "import time; time.sleep(1)"]`. The sampler inherits the
working directory and environment and starts the command in its own session and
process group.

```sh
python3 scripts/benchmarks/native_workflow/measure_parallel_resources.py \
  --command-json /path/to/command.json --out /path/to/resources.json --interval 0.2
```

Pass `--no-gpu` to skip NVIDIA polling. Repeat `--mps-server-pid PID` to include
known NVIDIA MPS servers. Those PIDs affect GPU samples only. Supply PIDs from the
same PID namespace as `nvidia-smi` and `/proc`.

- **Host memory.** Each sample sums per-process RSS and, when available for all
  visible processes in the sample, PSS. RSS counts shared pages in each process.
  PSS apportions shared pages among mappings, giving a better estimate of the
  group's footprint for joblib, mmap and shared templates. Fields use bytes.
  The JSON records unreadable process samples and PSS coverage. A missing complete
  PSS sum is null.
- **CPU.** The cumulative estimate sums the latest observed own user and system
  CPU counters for each lifetime, keyed by PID and start ticks. Counters for
  observed workers remain in the total after exit. Waited-for-child CPU counters
  are excluded to avoid double counting. Short-lived workers and work performed
  between the last sample and exit can be missed, so the result is a sampled
  lower bound in CPU seconds.
- **I/O.** Per-process cumulative `rchar`, `wchar`, `read_bytes` and `write_bytes`
  are shown in bytes when readable. Linux can fold waited-for children's I/O
  into a parent's counters, so the file leaves these values unaggregated.
- **GPU.** Each query records compute-app rows for tracked PIDs and explicitly
  included MPS servers, in MiB per process and device. MPS memory may cover
  other clients sharing a server. An empty or unavailable reading is null.
- **Coverage.** Samples are sequential reads and can miss transient peaks.
  The sampler tracks the original session, reachable descendants and previously
  observed identities. A process that detaches and becomes unreachable before
  its first sample can be missed. On stop, the sampler terminates the original
  command process group and escalates to SIGKILL if it persists. A detached
  process group is outside that cleanup operation.
- **Duration.** The observed duration includes command startup and sampling
  overhead through exit detection, with cleanup outside the estimate. PSS reads
  and GPU queries can delay sampling. Use the uninstrumented benchmark for
  formal timing.

The dataset-free checks run with
`python3 scripts/benchmarks/native_workflow/check_parallel_resources.py`.
The live `/proc` check runs only on Linux.
