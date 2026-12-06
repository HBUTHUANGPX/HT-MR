# Step 6A visualization tests

The eight Python test/generator entrypoints are replaced by C++. CTest does not
invoke Python; ffmpeg, ffprobe and sha256sum remain test dependencies. This
mapping describes implemented coverage, not a claim that final full-suite
validation has passed.

## Assertion coverage

| Former entrypoint | C++ replacement and coverage |
| --- | --- |
| test_cli.py | test_cli.cpp: seven command spellings, help flags, missing/unknown/truncated arguments, error exits, and absence of legacy view delegation. |
| test_video.py | test_video_decode.cpp: existing lifecycle checks; odd-size padding, h264/yuv420p, frame count/FPS/CRF10, RGB and frame order, exact decoded concat, destructor flush, PNG pattern, GIF colors/count/loop/delays. |
| test_edges.py | test_edges.cpp: negative start and source-frame indices against original outputs; input/source/environment integrity, exact shape and 28 title rows, RGB MAE <= .025. |
| test_robot_config_path.py | test_robot_config_path.cpp: single/bimanual commands, exactly one video, successful exits, and byte-identical named versus explicit robot JSON configuration output. |
| test_batch3a_parity.py | test_batch3a_parity.cpp + test_parity.hpp: four cases; frozen inventories, matching arguments/environment/inputs, locks/deadlines, successful canonical/raw runs, six contiguous RGB frames, exact FPS/shape/title strips, decoded per-frame MAE <= .25 and raw <= .025, still/encoding-delta measurements, post-run reference integrity. |
| test_batch3b_parity.py | test_batch3b_parity.cpp + test_parity.hpp: six cases covering methods, active anchors, paired concat and sheet-only; frozen inputs, exact artifact inventory and video metadata, JSON/TXT equality, decoded per-frame MAE <= .25 and PNG/raw <= .025, contiguous raw frames, still clamping, annotation image effects and original gate/hover calls; jobs1/jobs2 decoded equality and skip-existing mtime/hash/empty-queue checks. |
| generate_render_oracle.py | generate_render_oracle.cpp + oracle_import.hpp: pinned original bundle, 12 scenes, 3 cameras, 5 text cases, 600 bitwise camera arithmetic cases, 27 sizes x 114 glyph records and optional frozen font insertion. test_render.cpp retains scene construction, geometry, projection, render/tensor/text/panel comparisons. |
| generate_robot_oracle.py | generate_robot_oracle.cpp + oracle_import.hpp: pinned original bundle and assets, 4 hulls, 3 floors, 4 skeleton selections, seven synthetic models x two views, no-visual constructor error, 3 poses/worlds and six robot/human images per valid view. test_robot.cpp retains geometry/world/skeleton/image comparisons. |

Behavior verification reruns jobs1 in a unique temporary directory and compares
jobs2 against those fresh outputs, including combined.mp4. It does not reuse
canonical native artifacts or assume CTest DEPENDS implies success. Binary
hashes must match across runs; jobs1/jobs2/skip-existing records are separate,
and a previous success report is removed before verification.

## Frozen reference boundary

The generator replacements are audited bundle importers, not general reference
implementations or generators for new scenes/assets. Expected data comes from
the independent original implementation, never native output. Pinned manifest
hashes and full file inventories reject unreviewed bundles.

Original generation logic is preserved outside the repository in `source/*.py`
and bundle `original_generator.py` files. Original implementation sources,
synthetic robot configurations/assets, camera inputs/expected bits and font data
are hashed. Batch3b preparation inputs retain active contacts, repeated clips
and synthetic evaluation annotations.

The edges bundle contains original `scripts/visualize/hoi.py` commands, modified
NPZ/JSON, expected images/videos, logs and producer source. Its manifest covers
all ten files and has SHA-256
`0280e8a50f6b2ea0fbe6317cd6ab4f058b64e4bfd023ab2bdd5853f9947c9071`.

Importer options:

- `--frozen DIR --output NEW_DIR`: verify and import an approved bundle.
- `--check`: verify without copying; `--reference ORIGINAL`: check source hashes.
- Render `--embed-font FILE`: insert the frozen original Pillow font block.
- Robot `--images` / `--robot NAME`: validate cases already in the approved bundle.

New reference cases require independent original generation, review and an
updated pinned manifest. CTest never launches the archived Python producers.

## Configuration

```text
-DHTMR_EMR_VIS_EDGES_ORACLE=/home/ubuntu/HPX_LOCO_2/htmr-full-closure/step6a-vis-reference/edges
-DHTMR_EMR_VIS_RENDER_BUNDLE=/home/ubuntu/HPX_LOCO_2/htmr-full-closure/step6a-vis-reference/render
-DHTMR_EMR_VIS_ROBOT_BUNDLE=/home/ubuntu/HPX_LOCO_2/htmr-full-closure/step6a-vis-reference/robot
```

Other reference settings are `HTMR_EMR_VIS_PARITY_ROOT`,
`HTMR_EMR_VIS_BATCH3B_ROOT`, `HTMR_EMR_VIS_REFERENCE_ROOT`,
`HTMR_EMR_VIS_RENDER_ORACLE` and `HTMR_EMR_VIS_ROBOT_ORACLE`.
`HTMR_EMR_VIS_ORACLE_PYTHON` is unused. The visualization CTest selection is
`^emr\.vis_`; behavior shares the batch3b resource lock and ordering dependency.
