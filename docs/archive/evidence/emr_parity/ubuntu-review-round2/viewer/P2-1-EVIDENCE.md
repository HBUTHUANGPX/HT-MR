# P2-1 Viewer named qpos mapping
Scope: native/src/view_workflow.cpp, native/tests/view_qpos_mapping.cpp, three registration lines in native/CMakeLists.txt. Existing unrelated modifications preserved. No emr source/build, acceptance document, commit, push, or packaging.

Original behavior inspected in frozen reference scripts/visualize_robot_retarget_result.py (trim_qpos_to_model/expand_qpos_to_model, lines1613 onward): positional trim/expansion, no robot_joint_names lookup. This fix intentionally tightens validation rather than asserting original viewer already remapped names.
Original result writer exports full MuJoCo qpos and names for hinge/slide joints only. Native writer native/src/retarget.cpp lines328 onward confirms jnt_qposadr and same unnamed joint fallback.

Contract:
- qpos must be 2D and exactly selected original robot XML nq before source-object extension.
- Missing metadata: legacy model order retained.
- Present metadata: 1D object/unicode/byte string array; exactly every scalar joint, unique, known; free/ball names rejected.
- Input scalar slots follow ordered scalar qpos addresses and supplied names; destinations use model jnt_qposadr. Free/ball blocks preserved as complete blocks at original XML addresses.
- No assumption that every mjJoint has one qpos, or that scalar coordinates start at7.
- Source-object insertion remains after robot mapping; normalized model cannot silently truncate.
- This format cannot describe remapping free/ball blocks across incompatible robot XML layouts; those blocks require the same layout.

Red/green:
python3 htmr-oracle/view-qpos-p2/build.py
external test before fix exited1: reordered named qpos was not mapped (red.log).
python3 htmr-oracle/view-qpos-p2/build.py --fixed
htmr-oracle/view-qpos-p2/test /home/ubuntu/HPX_LOCO_2/HT-MR /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/g1.mp4
Exit0: 17 qpos mapping checks passed (final.log).
Synthetic actual MuJoCo model: free7 + ball4 + hinge1 + slide1. Tests exercise object/Unicode metadata, reversed/default/absent names, missing/duplicate/unknown/non-scalar names, rank/type errors and short/extra qpos widths. Real G1 default and reversed names exact.
ffprobe: h264, width64, height64, nb_frames2. EGL driver warnings occurred but recording succeeded.
git diff --check for scoped files passed.

Build isolation: compiled test and current workflow source into this external directory and linked read-only existing build-umr dependency archives. Full commands saved in build-final.log and build.py. Did not write build-umr or build-emr.
CTest registered as umr.view_qpos_mapping; main CMake reconfigure/CTest invocation has not been run here. This report claims the direct standalone test, not full suite or full video trajectories. Source-object motion regression not rerun in this narrow task.

## SHA256
ff13549ccb37301d4d4f4b1b92c10bdfcf03f422d358e8e572faf81f0bc9c7ec  /home/ubuntu/HPX_LOCO_2/HT-MR/native/src/view_workflow.cpp
46115b27eb56a406f9e0d0b3a91ded905cf986cde33e885825375d4000d6965e  /home/ubuntu/HPX_LOCO_2/HT-MR/native/tests/view_qpos_mapping.cpp
994414bc9cb4413da7bf1193fd608213fe97c51a42f6a2a91589261ec7a0ad44  /home/ubuntu/HPX_LOCO_2/HT-MR/native/CMakeLists.txt
6dc660f68e0a6121c6d72f8be56935c1b9956f551bb8945decac68a0aa90f65c  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/red.log
8a3807e76ebefbe7cb7e92079a53ac41c9b64e1e47f8b14aaa82842da8bcfa9b  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/final.log
46d933185415b45dec27a301e8d81e50a42c3c3b103f5009a4e728b520994dab  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/g1.mp4
36140243c501c36a72a467b823cf6a8c313323c67734ac6248d913cafe9fdbb9  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/build.py
42cd0bfb4ee21759cc0dc7ae6453c1def739b6a5f600869ce25a832c3e328aa0  /home/ubuntu/HPX_LOCO_2/htmr-oracle/view-qpos-p2/test
