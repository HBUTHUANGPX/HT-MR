# Source-object follow-up regression

Shared source stable: 2026-12-04 20:04:10 +08:00. No further shared writes planned.
Changes in this follow-up: view_workflow.cpp explicit algorithm/set headers only; view_qpos_mapping.cpp adds checked mkdtemp, nonthrowing error_code cleanup, explicit algorithm/cstdlib includes and object combination regression. No CMake changes in this follow-up. No production behavior changes were needed.

Commands (cwd /home/ubuntu/HPX_LOCO_2):
```
python3 htmr-oracle/view-qpos-p2/build.py --fixed > htmr-oracle/view-qpos-p2/build-objects.log 2>&1
htmr-oracle/view-qpos-p2/test /home/ubuntu/HPX_LOCO_2/HT-MR /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/g1-objects.mp4 > htmr-oracle/view-qpos-p2/objects.log 2>&1
git -C HT-MR diff --check -- native/src/view_workflow.cpp native/tests/view_qpos_mapping.cpp
```
Build and execution exit0, diff check exit0. 60 checks passed (previous17 plus43 object checks). ffprobe confirmed H264,64x64,2 frames. EGL warnings present; video successfully generated.

Object fixture: original XML free7+ball4+hinge1+slide1 (nq13); object XML body without freejoint receives synthesized freejoint. Original model loaded independently by production, then normalized object scene loaded again by test. One source copy nq20 or source+robot copies nq27. Test obtains actual freejoint IDs/types and qposadr from generated MJCF. All tensor comparisons exact (at::equal), no tolerances.
Eight combinations: source-only/both roles, retarget-frame/source-frame IDs, reordered/absent robot names. Select frame1 exclusively; source frame_ids=[1,0] selects CSV row0, retarget-frame selects CSV row1. Distinct translation/quaternion rows, source offset [8,16,32], robot offset zero. Entire original robot block asserted, including preserved free/ball coordinates and remapped scalar joints. Additional widths12,14,20 rejected against original nq13 even when an object could otherwise absorb the extra coordinates.

Limitations: this targeted extension tests XML object import with a single body and synthesized freejoint, not OBJ mesh import, HiPHI metadata resolution, XML include/relative mesh assets, preexisting object freejoints, or multi-body articulated objects. In particular importer currently remembers only first freejoint per object fragment; no claim of full multi-body motion support. Static/missing trajectory fallback is not exercised. G1 video contains robot only; object checks exercise prepared qpos/model, not rendered object pixels. Parent's21/21 result predates these added checks and is not claimed as our rerun. No EMR tests run or EMR status changed.

Isolation: object/test compilation and linking outputs are external. Existing parent dependency archives read only. No parent build or build-emr writes, no packaging, commit or push. Source snapshots below preserve exact tested inputs.

## SHA256
dc453256704532fecef7f7f143bab39489d4a2f23f808070b4acb7b52e8b1557  /home/ubuntu/HPX_LOCO_2/HT-MR/native/src/view_workflow.cpp
29f32d4304234b782335d5ca097efff62036f4f9e7b929bb6e35a20df24b0a1b  /home/ubuntu/HPX_LOCO_2/HT-MR/native/tests/view_qpos_mapping.cpp
36140243c501c36a72a467b823cf6a8c313323c67734ac6248d913cafe9fdbb9  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/build.py
bc59509fca819af098799032754753bdbee2be965e7979ee3a3f68f4a72d6cdd  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/build-objects.log
88d71565f73cfb9fdac7d102c5d89172fd4dab48f217341e9132265566cadced  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/objects.log
d5d00b23417bd68299d5cdcac376f6805743ae08d32c910d27378f23af431c9a  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/test
46d933185415b45dec27a301e8d81e50a42c3c3b103f5009a4e728b520994dab  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/g1-objects.mp4
dc453256704532fecef7f7f143bab39489d4a2f23f808070b4acb7b52e8b1557  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/source-object-snapshot/view_workflow.cpp
29f32d4304234b782335d5ca097efff62036f4f9e7b929bb6e35a20df24b0a1b  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/source-object-snapshot/view_qpos_mapping.cpp
