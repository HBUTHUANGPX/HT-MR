# Second-review fixes — 2026-12-04

Overall acceptance remains incomplete. This evidence follows the unchanged
original audit snapshot and first supplement; it records actual source changes.

## Configuration profile

The original runner chose arithmetic by omitted CLI arguments. The new runner
compares fixed SHA256 identities of resolved configuration (only metadata path
cleared), ordered robot config, four geometry assets and URDF bytes. The bundle
includes the alternate collision-geometry asset conservatively. It does not
claim equivalence for arbitrary changed configuration, formatting changes in raw
assets, other frame rates, robots, collision shapes or CPU profiles.

`config-profile-red.log` records the explicit-default failure before the fix.
`profile-identity-red.log` records a second failing regression that prevented
modified repository defaults from comparing to themselves. The fixed hashes
and their extraction method are in `profile-identity.json`; normalized inputs
and `dump-profile-identity.cpp` allow independent reproduction. All eight raw
inputs were byte-compared to the original offline audit snapshot.

`round2-final-cli-comparison.json` records two full production CLI runs:
explicit relative config, and explicit absolute config plus EMR_ASSETS_DIR
pointing to copied assets. Both compare all 3945x36 q values against the original
frozen NPY by uint64 bits: zero differences, zero nonfinite. No fixture changed.
The registered default and new explicit-config full-trajectory CTests also pass.

## Other fixes and boundaries

`blas/` records independent EMR SciPy provider loading, mixed-profile/EMR-only
builds, exact reference outputs, namespace inspection and wrong-provider
rejection. This closes the demonstrated configure conflict, not full relocation:
absolute paths and process-wide OPENBLAS_CORETYPE still matter.

`viewer/` records named scalar-joint mapping, invalid metadata rejection and
free/ball block preservation. Missing names preserve model order. This intentionally
changes the old viewer's permissive positional truncation, and does not claim
free/ball remapping across differently laid-out models or complete GUI acceptance.

## Main validation

`round2-final-ctest.log`: EMR 181/185, four existing strict failures remain.
`round2-umr-final-ctest.log`: CPU UMR 21/21 after the source-object extension,
including registered viewer mapping (59 checks without video); external run
with robot video adds one check (60). See viewer/SOURCE-OBJECT-EVIDENCE.md.
Single-thread numerical settings do not close the separate 16-thread ATen issue.
No CUDA, full hand/HOI production trajectory, full deployment or performance claim.
`results.json` records scope and exits; logs are included even though git ignores
.log files. The first supplement and its historical failures remain unchanged.

Evidence-placement check: copying external Python diagnostic scripts into docs
triggered repository.no_python (evidence-placement-red-ctest.log). The scripts
were removed from the repository and kept only in the offline package external
audit-tools directory. The unmodified no_python gate and final UMR 21/21 pass.
