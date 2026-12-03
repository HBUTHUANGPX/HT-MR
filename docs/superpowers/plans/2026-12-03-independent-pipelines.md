# Independent pipelines implementation plan

Goal: static trajectory ownership and complete native pipeline per worker, process and thread variants.
Architecture: explicit independent batch mode, unchanged original full-source numerics, parent supervision only.
Tech stack: C++20 / existing Rust Clarabel / LibTorch source path.
Spec: ../specs/2026-12-03-independent-pipelines-design.md

## Global constraints
No shared source production, no cross-worker cache handoff, no frame parallelization. Preserve original device, batch and arithmetic. No silent fallback. Existing staged mode remains compatible.

## Review focus
Empty/uneven assignments; CUDA visibility and hidden device overrides; cache/stage options accidentally selecting old numerics; worker failures and duplicate tasks; source batch shrinking under concurrency.

## Tasks
- [x] 1. Independent design review, resolve blockers before implementation.
- [x] 2. Add static allocator tests (800/8, 9/8, 3/8, empty, invalid worker count), demonstrate missing API then implement deterministic partitions.
- [x] 3. Add full pipeline thread entry and persistent process command; preserve full-source arguments and thread FP/profile isolation. Test cancellation/error paths.
- [x] 4. Integrate independent dispatch and explicit conflict checks; persist assignment manifest before launching, worker/task accounting and source audit. No source producers.
- [x] 5. Compile on Ubuntu; run CTest and focused process/thread multi-task parity against original outputs, validate ownership and actual source batches.
- [x] 6. Full trajectory comparison with fixed resources; independent code review; fix important findings; document only completed evidence.

Review rulings: preserve original full-source math with atomic publisher by reference_full_source=true plus saved native_batch_source flag; reject cached/capture bypass at shared entry. CLI workers0 must be rejected before legacy truthy defaults. Resource-exhaustion thread-start final accounting remains a disclosed limitation; normal failure and cancellation remain task-accounted.

Final scope: complete8 trajectories /38,793frames; process2/thread2 multiple-task acceptance on pre-lifetime binary, process8/thread8 warmup plus one measured trial on final storage-lifetime binary. No800-motion runtime or final32-motion speed claim. No five-round or serial-speedup claim.
