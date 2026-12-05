#!/usr/bin/env bash
# Run against a sealed probe executable; every failure below must fail closed.
set -euo pipefail
exe=$(realpath "$1"); id=$2; staging=$3
staging=$(mktemp -d "${staging}.XXXXXX")
mkdir -p "$staging/moved/bin" "$staging/moved/lib"
cp "$exe" "$staging/moved/bin/probe"
row=$(awk -F '\t' -v id="$id" '$1==id {print;exit}' "$exe.runtime")
IFS=$'\t' read -r identity hash relative <<< "$row"
[[ $identity == "$id" ]] || { echo 'Missing test identity'; exit 1; }
provider=$(realpath "$(dirname "$exe")/$relative")
cp "$provider" "$staging/moved/lib/provider.so"
printf '%s\t%s\t%s\n' "$id" "$hash" "$staging/moved/lib/provider.so" > "$staging/inputs.tsv"
cmake "-DBINARY=$staging/moved/bin/probe" "-DINPUT=$staging/inputs.tsv" "-DOBJCOPY=$(command -v objcopy)" -P "$(dirname "$0")/seal_runtime.cmake"
mv "$staging/moved" "$staging/relocated space"
probe="$staging/relocated space/bin/probe"; lib="$staging/relocated space/lib/provider.so"
env -i PATH=/usr/bin:/bin "$probe" "$id"
env -i PATH=/usr/bin:/bin HTMR_TEST_RUNTIME_OVERRIDE="$lib" "$probe" "$id"
cp "$lib" "$staging/good.so"
printf 'tamper' >> "$lib"
if env -i PATH=/usr/bin:/bin "$probe" "$id"; then echo 'Tampered provider accepted'; exit 1; fi
cp "$staging/good.so" "$lib"
cp "$probe.runtime" "$staging/good.runtime"
printf 'tamper' >> "$probe.runtime"
if env -i PATH=/usr/bin:/bin "$probe" "$id"; then echo 'Tampered manifest accepted'; exit 1; fi
cp "$staging/good.runtime" "$probe.runtime"
# A location override cannot bypass the pinned identity.
if env -i PATH=/usr/bin:/bin HTMR_TEST_RUNTIME_OVERRIDE=/bin/true "$probe" "$id"; then exit 1; fi
echo 'Relocation and tamper rejection passed'
