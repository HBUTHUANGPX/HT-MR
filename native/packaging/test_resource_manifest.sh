#!/usr/bin/env bash
# Build/install only a small independent native probe, then relocate and tamper.
# This never configures or builds the caller's production build.
set -euo pipefail
repo=$(realpath "$1")
mkdir -p "$2"
work=$(mktemp -d "$(realpath "$2")/resource-acceptance.XXXXXX")
echo "Evidence: $work"
source="$work/source"
mkdir -p "$source/native/umr/assets" "$source/native/third_party" "$source/native/umr/src/source_sort_numpy126"
cp -a "$repo/configs" "$source/configs"
cp -a "$repo/native/umr/assets/viser-1.1.1" "$source/native/umr/assets/"
cp "$repo/LICENSE" "$source/LICENSE"
cat > "$source/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.22)
project(runtime_resource_acceptance LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
enable_testing()
include("${HTMR_REPOSITORY}/native/packaging/runtime.cmake")
add_library(umr-process "${HTMR_REPOSITORY}/native/umr/src/process.cpp" "${HTMR_REPOSITORY}/native/umr/src/value.cpp")
target_include_directories(umr-process PUBLIC "${HTMR_REPOSITORY}/native/umr/include" "${HTMR_REPOSITORY}/native")
target_link_libraries(umr-process PUBLIC pthread htmr-runtime)
add_executable(umr-resource-acceptance "${HTMR_REPOSITORY}/native/umr/tests/runtime_resources.cpp")
target_link_libraries(umr-resource-acceptance PRIVATE umr-process)
include("${HTMR_REPOSITORY}/native/packaging/finalize_runtime.cmake")
CMAKE
cmake_bin=${CMAKE_BIN:-cmake}
"$cmake_bin" -S "$source" -B "$work/build" "-DHTMR_REPOSITORY=$repo" > "$work/configure.log" 2>&1
"$cmake_bin" --build "$work/build" --target umr-resource-acceptance -j2 > "$work/build.log" 2>&1
bash "$repo/native/packaging/install_bundle.sh" "$work/build" "$work/bundle" > "$work/install.log" 2>&1
mv "$work/bundle" "$work/relocated bundle"
bundle="$work/relocated bundle"
exe="$bundle/bin/umr-resource-acceptance"
mkdir -p "$work/output"
env -i PATH=/usr/bin:/bin strace -f -e trace=execve -o "$work/encode.strace" "$exe" "$work/output" > "$work/green.log" 2>&1
[[ $(stat -c %s "$work/output/frame.rgb") == 768 ]]
# Every config and Viser file must be registered; mutate each independently.
count=0
while IFS=$'\t' read -r identity hash relative; do
 [[ $identity == resource/* || $identity == executable/ffmpeg ]] || continue
 payload=$(realpath "$bundle/bin/$relative")
 cp "$payload" "$work/good-payload"
 printf tamper >> "$payload"
 rm -f "$work/output/main-entered" "$work/output/frame.rgb"
 if env -i PATH=/usr/bin:/bin "$exe" "$work/output" > "$work/red-$count.log" 2>&1; then
  echo "Tampered payload accepted: $identity" >&2; exit 1
 fi
 if [[ $identity == resource/* ]]; then [[ ! -e "$work/output/main-entered" ]]; fi
 [[ ! -e "$work/output/frame.rgb" ]]
 grep -F 'SHA256 mismatch' "$work/red-$count.log"
 cp "$work/good-payload" "$payload"
 printf '%s\tREJECTED\n' "$identity" >> "$work/tamper-results.tsv"
 count=$((count+1))
done < "$exe.runtime"
((count >= 33))
# Overrides change location, not provider bytes.
mkdir -p "$work/alt/bin"
ln -s "$bundle/lib" "$work/alt/lib"
cp "$bundle/bin/ffmpeg" "$work/alt/bin/ffmpeg-copy"
env -i PATH=/usr/bin:/bin IMAGEIO_FFMPEG_EXE="$work/alt/bin/ffmpeg-copy" "$exe" "$work/output" > "$work/override-exact.log" 2>&1
if env -i PATH=/usr/bin:/bin IMAGEIO_FFMPEG_EXE=/usr/bin/true "$exe" "$work/output" > "$work/override-wrong.log" 2>&1; then exit 1; fi
grep -F 'SHA256 mismatch' "$work/override-wrong.log"
# Restore and demonstrate real encoding still succeeds.
env -i PATH=/usr/bin:/bin "$exe" "$work/output" > "$work/restored.log" 2>&1
echo "PASS: $count payload tamper rejections, relocated encode, exact/wrong overrides, restored encode"
