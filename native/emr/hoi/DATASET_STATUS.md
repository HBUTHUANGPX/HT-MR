# Native dataset inputs

## GRAB body public API

`grab_body.hpp`, namespace `htmr::emr::hoi`:

```cpp
SmplxParams read_grab_body(const std::filesystem::path& sequence,
                          const std::filesystem::path& grab_root,
                          std::optional<double> target_fps = 30.);
HumanMotion load_grab_body(const std::filesystem::path& sequence,
                          const std::filesystem::path& grab_root,
                          std::optional<double> target_fps,
                          const std::filesystem::path& model_root);
```

Link `htmr-emr-hoi-grab-body`. It is added when `htmr-emr-smplx` and
`umr-body-model` exist. It does not depend on locomotion, dexterous, MANO,
or the object trajectory/Qhull target. It uses existing native storage,
ATen and SMPL-X. No Python runtime or oracle installation path is linked.
`nullopt` retains source FPS; source paths may omit `.npz`.
Empty roots use `EMR_GRAB_DIR` / `EMR_BODY_MODELS_DIR`.

The original GRAB fullpose supplies all 55 joint axis-angles with
`flat_hand_mean=true`, zero beta coefficients, subject template and optional
expression. The original source frame stride and metadata are retained.
`read_grab_body` returns parameters without needing a model asset.
Template files support unprocessed OBJ vertices and ASCII / little-endian /
big-endian PLY vertices. Declared PLY float precision is preserved.

External test configuration: `HTMR_HOI_GRAB_FIXTURE=/tmp/hoi-grab-oracle`,
`HTMR_HOI_HUMAN_MODEL_ROOT=/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets`.
Tests `emr.hoi_grab_body_formula_reference` and
`emr.hoi_grab_body_exact_reference` independently check the original
`read_grab_body` / `load_grab_body`. Initial 119,795 values have zero differing
values/bytes and zero maximum error. These are constructed GRAB-format inputs
with the real neutral SMPL-X model, **not real GRAB capture acceptance**.
Invalid FPS/stride and outside-root sequence paths are tested.
`emr.hoi_raw_mesh_boundaries` also checks declared ASCII scalar precision,
truncation, duplicate OBJ vertices and original vertex order.

## MANO

`mano.hpp` exports `NativeManoModel`, `NativeManoSequence`, `NativeManoRest`.
Link `htmr-emr-hoi-mano` (requires existing `umr-body-model`).
The safe native pickle decoder handles dense arrays, simple Chumpy `Ch.x`,
and CSC/CSR matrices without executing Python. NPZ model arrays are supported.
The original float32 asset roundtrip, float64 template override, PCA expansion,
mean pose, Rodrigues, LBS, joint order, tip vertices and skinning argmax are
preserved. Default precision is the original `ManoAdapter` float32; outputs are
converted to double. `ManoPrecision::Float64` explicitly selects an injected
float64 model profile. Model/input shapes and nonfinite poses are rejected explicitly.

Seven external original `smplx.MANO(dtype=torch.float64)` cases compare 83,454 doubles exactly:
mean, flat, PCA6, PCA45, template, CSC and CSR. All have zero differing values,
zero differing bytes and zero maximum absolute error. Configure
`HTMR_HOI_MANO_FIXTURE=/tmp/hoi-mano-oracle`; independent formula / exact CTests
remain separate. **The model coefficients are synthetic. Real MANO models
are not present in the supplied asset directory.**

Locke's `dexterous/hand_labels.hpp` consumes the exported flat rest and motion
for original regions/palmar/apex and `NativeHumanHandInput`. Triangle proximity,
contact processing and anchors belong to that adapter; the HOI nearest-vertex
object tree is not substituted for triangle proximity.

## Remaining integration

`grab_input.hpp` now exports `load_grab_hoi_input(sequence, grab_root,
model_root, mano_root, options)` and `GrabHoiInput`. Link
`htmr-emr-hoi-grab-input`. It loads source MANO hands, raw integer contact
labels, original-order object/table meshes, poses, common cropped source
frames and real SMPL-X body FK. Both hands and flat rests are returned in
the original world frame, right index 0 and left index 1; mirrored left
MANO parameters are separately retained for reposing. It preserves original
float32 mirror-translation offset computation and transposed object rotations.
Three original `load_grab_sequence` / `body_on_frames` cases (mean/subject/window)
compare 68,896 values with zero differing values/bytes and zero max error.
The fixture `/tmp/hoi-grab-input-oracle` is constructed data and synthetic MANO,
not a real capture. It contains raw labels, **not contact anchors**.

Triangle contacts, hand solves and whole-body cascade integration remain. Existing `human_object` handles scene/object stages after
solved floating hands; it is not a complete HOI cascade. Actual captured
GRAB/ARCTIC/HUMOTO files and real MANO assets remain unavailable. Existing
verified core/object/human-object fixtures were not changed.

## Execution profile and integration regression

All HOI CTests explicitly record `OMP_NUM_THREADS=1`, `MKL_NUM_THREADS=1`,
`OPENBLAS_NUM_THREADS=1`, matching the frozen original oracle. A full rebuild
without that environment reproduced 31,425 differences in the 3945-frame
human-derived arm/head values (45,592 differing bytes, max 1.1695214255369457e-8),
while its object trajectory values remained exact. The same rebuilt executable
and unchanged fixture pass exactly with the original single-thread profile.
No shared human source, tolerance or frozen expected values were changed.
Product integrations must select and record this execution profile when claiming
byte parity; this module does not silently change process-wide thread settings.

`hand_input.hpp` / target `htmr-emr-hoi-hand-input` adds `grab_hand_inputs`
when `htmr-emr-dexterous-human-preparation` exists. It calls Locke's native
`mano_hand_input`, preserving flat-rest regions/palmar/apex. Independent tests
`emr.hoi_grab_bindings_{formula,exact}_reference` compare these against the
original adapter. `emr.hoi_grab_optional_{formula,exact}_reference` covers
no contact, `table=None`, absent subject templates and mean-shape fallback.
These additional tests passed; full capture/cascade acceptance remains pending.

`ldd` of the integrated GRAB test executable resolves all libraries without
Python or oracle-env paths (record `/tmp/hoi-grab-input-ldd.txt`).
