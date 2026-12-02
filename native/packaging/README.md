# Native runtime packaging

Build `umr-native` with all required CMake features first. Packaging runs on the
pinned Linux host and uses Bash, binutils, rsync and patchelf (tested 0.14.3).
The installed program itself is the C++ ELF executable, not a shell/Python wrapper.

```sh
PATCHELF=/path/to/patchelf ./native/packaging/install_bundle.sh \
  /path/to/build/umr-native /path/to/native \
  /path/to/warp-native-root /path/to/lib_coacd.so \
  /path/to/openusd-prefix /path/to/pinned-ffmpeg /fresh/install/path
/fresh/install/path/bin/umr-native retarget --root PROJECT --config CONFIG --out RESULT
```

The Warp input contains `bin/warp.so`, `bin/warp-clang.so` and `native/` headers.
The installer copies native ELF dependencies, cuDNN/NVRTC dynamic components,
CoACD, Warp, USD plugin resources and Viser. It rejects Python payloads and missing
linked libraries, detects colliding library basenames, rewrites development RPATHs
to relative paths, and writes source hashes and installed file hashes under `audit`.
`READY` means packaging finished; it is not a full-workflow acceptance certificate.
Never rewrite the ELF interpreter's own RPATH: an initial packaging experiment
segfaulted before strace startup; preserving the interpreter bytes fixed it.

FFmpeg resolves from `IMAGEIO_FFMPEG_EXE`, then the executable's sibling `ffmpeg`,
then PATH. Viser retains its explicit override and project resource lookup, with
an installed `share/umr/viser-1.1.1` fallback. Warp and CoACD already resolve their
installed native resource paths. User model assets and robot/config/data files
are supplied separately. NVIDIA kernel/graphics drivers stay host-owned.

`native/tests/run_isolated_bundle.sh` relocates the installed tree to `/opt/umr`
and mounts only an explicit TSV allowlist of input/output assets. It exposes the
host's native GPU driver closure and strace tooling, not a Python installation.
Its trace rejects successful Python/venv file access. `check_bundle_viser.sh`
uses this environment for the public folder capture differential suite.

Measured deployment checks (correctness, not performance):

- Cold 256-point dataset, three CUDA training epochs, 12 frames: all six dataset,
  checkpoint, slots and output artifacts match the original.
- Complete 3945-frame G1 with raw SMPL-X input preprocessing: all 12 result fields
  match; 7890 directional solver calls complete without Python visible.
- Complete 5771-frame PiPlus soccer: all 12 fields match.
- Complete 3945-frame raw LAFAN BVH conversion: all five fields match.
- Eight folder screenshot/recording/concurrency/failure scenarios match the
  original wire responses and encoded downloads.
- Four-frame G1 EGL render and FFmpeg MP4 export complete without a configured
  FFmpeg environment override. This check makes no new pixel-equality claim.

Evidence is in `docs/native_full_evidence/deployment`. Cold/capture evidence uses
the first bundle; the full G1 check also includes the later NPZ member fix.
Final batch/other-source bundle acceptance and complete clean speed trials remain
open. Preserve version/ABI pins from `native/dependencies.json`; the bundle is
not a claim of arbitrary-host or arbitrary-driver numerical equivalence.
