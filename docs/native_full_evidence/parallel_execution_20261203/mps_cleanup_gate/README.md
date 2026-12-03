# Real MPS cleanup validation

Both gates ran on the RTX4060 under the exclusive machine lock, using independent copies of the frozen MPS/parallel helpers (hashes in `hardware_release.json`). Original inputs and goldens were not modified.

- Failure: two distinct two-frame native CPU/GPU jobs matched all12 output fields and executed64 real CUDA normal requests. A newly created oracle copy was deliberately changed at one qpos element, the mismatch was detected, and the benchmark child exited17. Both clients and the private MPS service exited; its pipe directory was removed.
- Parent-only SIGTERM: the same two-frame/64-request precondition passed and both native PIDs were verified in the MPS server's client list. SIGTERM was sent only to the wrapper after the warm handshake; it exited143 and the production benchmark-process/private-mode cleanup removed its child group, clients, service and pipe directory. This checks interruption with attached warmed clients, not interruption inside a running GPU kernel or fatal-device recovery.

The test uses a task-local two-frame CPU reference; it does not replace the independent original-Python full-trajectory gates. No timing or speed claim is made. The host-only evidence validator also passed5 negative tests.

`hardware_release.json` records a final exclusive-lock acquisition, idle CUDA/MPS check, no surviving owned executing processes, removed private directories, and the copied helper hashes.
