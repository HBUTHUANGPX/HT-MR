#!/usr/bin/env bash
# Usage: run_isolated.sh BUNDLE executable [args ...]
# HTMR_BUNDLE_TEST_DATA is mounted read-only at /opt/inputs.
# HTMR_BUNDLE_TEST_OUTPUT is mounted writable at /opt/output for retained evidence.
set -euo pipefail
bundle=$(realpath "$1"); shift
executable=$1; shift
command -v bwrap >/dev/null || { echo 'bwrap is required for deployment isolation evidence' >&2; exit 1; }
args=(--die-with-parent --ro-bind / / --tmpfs /opt --dir /opt/inputs --dir /opt/output --ro-bind "$bundle" /opt/htmr --tmpfs /home --tmpfs /tmp --tmpfs /root --proc /proc --dev /dev --chdir /opt/htmr)
if [[ -n ${HTMR_BUNDLE_TEST_DATA:-} ]]; then args+=(--ro-bind "$(realpath "$HTMR_BUNDLE_TEST_DATA")" /opt/inputs); fi
if [[ -n ${HTMR_BUNDLE_TEST_OUTPUT:-} ]]; then
 mkdir -p "$HTMR_BUNDLE_TEST_OUTPUT"
 args+=(--bind "$(realpath "$HTMR_BUNDLE_TEST_OUTPUT")" /opt/output)
fi
exec bwrap "${args[@]}" /usr/bin/env -i PATH=/usr/bin:/bin HOME=/tmp LANG=C OMP_NUM_THREADS=16 MKL_NUM_THREADS=16 OPENBLAS_NUM_THREADS=16 "/opt/htmr/bin/$executable" "$@"
