# Native CPU Visualization Implementation Plan

**Goal:** Replace locomotion/HOI visualization forwarding with native CPU rendering and stream video output; establish two consecutive stable eval regression runs.

**Spec:** User Step 3A and pinned reference vis/render.py, vis/robot.py, vis/video.py and scripts/visualize/{locomotion,hoi}.py.

**Architecture:** Eigen-based deterministic CPU rasterizer, existing MuJoCo RobotModel geometry, native dataset/result loading, and a bounded-memory ffmpeg pipe. Reuse registry paths and evaluation source reconstruction. Separate render, robot, video and CLI components under native/emr/vis.

**Constraints:** No goal mode/background loops, Python production dependency, OpenGL/EGL, remote push or intermediate commits. One local commit on release/htmr-native-v1.0. Preserve legacy unrelated visualize commands. User explicitly authorizes implementation of this detailed contract.

**Review focus:** depth ties/near plane/transparency, camera/world handedness, per-vertex normal and text raster semantics, empty/bad frame selections, ffmpeg pipe errors/reaping, multipart/table poses and source-frame selection.

- [x] Step 0: diagnose original failed CTest from preserved evidence; guard immutable deterministic oracle and shared workspace; run the existing 94 tests twice with -j4 and record each complete result.
- [x] Implement render.hpp/.cpp and reference pixel kernels including glyphs and panels.
- [x] Implement robot.hpp/.cpp from MuJoCo visual/evaluation geometry, checkerboard and aligned human skeleton.
- [x] Implement video.hpp/.cpp streaming MP4, PNG/GIF and odd-size edge padding with decode checks.
- [x] Implement locomotion/HOI CLIs with exact defaults, source reconstruction, streaming frames, still image and direct dispatcher/CMake linkage.
- [x] Build and run new kernel/CLI regression tests, compare four same-argument Python/native short render cases, inspect representative images, write evidence and update parity map.
- [x] Review implementation and evidence; all required tests pass.
- Final action: one local commit on the requested branch, verify clean status, report SHA and measured limits.
