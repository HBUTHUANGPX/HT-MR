#!/usr/bin/env bash
# Assemble a sealed native distribution from a configured build. No Python.
# Usage: install_bundle.sh BUILD DEST [--include-tests] [--gpu-cubin CUBIN]
set -euo pipefail
[[ $# -ge 2 ]] || { echo 'Usage: install_bundle.sh BUILD DEST [--include-tests] [--gpu-cubin CUBIN]' >&2; exit 2; }
build=$(realpath "$1"); dest=$(realpath -m "$2"); tooling=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
shift 2
include_tests=false; gpu_cubin=
while (($#)); do
 case $1 in
  --include-tests) include_tests=true; shift;;
  --gpu-cubin) [[ $# -ge 2 ]] || { echo 'Missing --gpu-cubin value' >&2; exit 2; }; gpu_cubin=$(realpath "$2"); shift 2;;
  *) echo "Unknown option: $1" >&2; exit 2;;
 esac
done
if [[ -n $gpu_cubin ]]; then
 [[ -f $gpu_cubin ]] && readelf -h "$gpu_cubin" >/dev/null 2>&1 || { echo 'GPU cubin must have a valid ELF header' >&2; exit 2; }
fi
[[ ! -e $dest ]] || { echo "Refusing to overwrite $dest" >&2; exit 1; }
[[ -f $build/runtime-inputs.tsv && -f $build/runtime-executables.txt ]] || { echo 'Configure with unified runtime CMake first' >&2; exit 1; }
patch=${PATCHELF:-patchelf}; command -v "$patch" >/dev/null
mkdir -p "$dest"/{bin,lib,share/licenses,audit}
source_root=$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$build/CMakeCache.txt")
declare -A copied origins
roots=(); root_rels=(); executables=()
copy_file(){
 local src=$1 rel=$2
 [[ -f $src ]] || { echo "Missing runtime: $src" >&2; exit 1; }
 if [[ -n ${origins[$rel]:-} ]]; then cmp -s "$src" "${origins[$rel]}" || { echo "Conflicting runtime $rel" >&2; exit 1; }; return; fi
 mkdir -p "$(dirname "$dest/$rel")"; cp -L "$src" "$dest/$rel"; origins[$rel]=$src
 printf '%s\t%s\t%s\n' "$rel" "$(sha256sum "$src" | cut -d' ' -f1)" "$src" >> "$dest/audit/source-identity.tsv"
 if [[ $rel != share/umr/cuda/*.cubin ]] && readelf -h "$src" >/dev/null 2>&1; then roots+=("$src"); root_rels+=("$rel"); fi
}
while IFS= read -r exe; do
 name=$(basename "$exe")
 if [[ $name == *test* || $name == *probe* ]]; then $include_tests || continue; fi
 [[ -x $exe ]] || { echo "Configured executable is not built: $exe" >&2; exit 1; }
 copy_file "$exe" "bin/$name"; executables+=("$dest/bin/$name")
done < "${HTMR_BUNDLE_EXECUTABLE_LIST:-$build/runtime-production-executables.txt}"
((${#executables[@]})) || { echo 'No production executables found' >&2; exit 1; }
while IFS=$'\t' read -r id expected path; do
 [[ $expected == BUILD || $(sha256sum "$path" | cut -d' ' -f1) == "$expected" ]] || { echo "Configured provider changed: $id" >&2; exit 1; }
 case $id in
  libmkl*|*mkl-bridge|*filter-torch-bridge) rel="lib/htmr/mkl/$(basename "$path")";;
  warp.so|warp-clang.so) rel="share/umr/warp/bin/$id";;
  warp-kernel/*) rel="share/umr/soma_warp/${id#warp-kernel/}";;
  warp-source/*) rel="share/umr/warp/native/${id#warp-source/}";;
  openusd-resource/*) rel="lib/usd/${id#openusd-resource/}";;
  *) rel="lib/$(basename "$path")";;
 esac
 copy_file "$path" "$rel"
 printf '%s\tBUILD\t%s\n' "$id" "$dest/$rel" >> "$dest/audit/final-inputs.tsv"
done < "$build/runtime-inputs.tsv"
if [[ -n $gpu_cubin ]]; then
 copy_file "$gpu_cubin" share/umr/cuda/normal_jacobian.cubin
 printf 'resource/cuda/normal_jacobian.cubin\tBUILD\t%s\n' "$dest/share/umr/cuda/normal_jacobian.cubin" >> "$dest/audit/final-inputs.tsv"
fi
: > "$dest/audit/host-driver-requirements.tsv"
# Configuration defaults are discovered relative to the installed executable.
mkdir -p "$dest/share/htmr/configs"
for cfg_family in umr emr spark; do
 [[ -d "$source_root/configs/$cfg_family" ]] || continue
 while IFS= read -r -d '' resource; do
  rel="share/htmr/configs/${resource#"$source_root/configs/"}"
  copy_file "$resource" "$rel"
  printf 'resource/config/%s\tBUILD\t%s\n' "${resource#"$source_root/configs/"}" "$dest/$rel" >> "$dest/audit/final-inputs.tsv"
 done < <(find "$source_root/configs/$cfg_family" -type f -print0)
done
# Native resources are data, not Python vendor packages.
for resource in viser-1.1.1 soma_warp; do
 root="$source_root/native/umr/assets/$resource"; [[ $resource == soma_warp ]] && root="$source_root/native/umr/reference/$resource"
 if [[ -d $root ]]; then mkdir -p "$dest/share/umr/$resource"; cp -a "$root/." "$dest/share/umr/$resource/"; fi
done
while IFS= read -r -d '' resource; do
 rel="share/umr/viser-1.1.1/${resource#"$source_root/native/umr/assets/viser-1.1.1/"}"
 copy_file "$resource" "$rel"
 printf 'resource/viser/%s\tBUILD\t%s\n' "${resource#"$source_root/native/umr/assets/viser-1.1.1/"}" "$dest/$rel" >> "$dest/audit/final-inputs.tsv"
done < <(find "$source_root/native/umr/assets/viser-1.1.1" -type f -print0)
ffmpeg=${HTMR_FFMPEG:-$(command -v ffmpeg || true)}
[[ -n $ffmpeg ]] || { echo "Set HTMR_FFMPEG to a native FFmpeg executable" >&2; exit 1; }
copy_file "$ffmpeg" bin/ffmpeg
printf 'executable/ffmpeg\tBUILD\t%s\n' "$dest/bin/ffmpeg" >> "$dest/audit/final-inputs.tsv"
# ldd resolves the transitive closure in each original root's loader context.
# Do not re-root discovered dependencies: doing so changes inherited RPATH
# and can select a different provider than the consuming executable uses.
root_count=${#roots[@]}
for ((i=0;i<root_count;++i)); do
 root=${roots[$i]}; root_rel=${root_rels[$i]}; dependency_dir=lib
 # FFmpeg is a separate process. Preserve its own ELF closure, including
 # system OpenMP, without replacing the numerical process's Torch provider.
 if [[ $root_rel == bin/ffmpeg || $root_rel == lib/ffmpeg/* ]]; then dependency_dir=lib/ffmpeg; fi
 closure_key="$dependency_dir/$root"
 [[ -z ${copied[$closure_key]:-} ]] || continue; copied[$closure_key]=1
 LD_LIBRARY_PATH="$(dirname "$root")${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ldd "$root" > "$dest/audit/ldd-current.txt" 2>&1 || true
 if grep -q 'not found' "$dest/audit/ldd-current.txt"; then cat "$dest/audit/ldd-current.txt" >&2; exit 1; fi
 while IFS= read -r lib; do
  name=$(basename "$lib")
  case $name in libpython*|*.cpython-*) echo "Forbidden Python dependency $lib" >&2; exit 1;; libmkl*) continue;; esac
  # Leave kernel/driver interfaces host-owned; ordinary ELF libraries are bundled.
  case $name in libcuda.so*|libnvidia-*.so*|libGLX_nvidia.so*|libEGL_nvidia.so*)
   printf '%s\t%s\n' "$name" "$(sha256sum "$lib" | cut -d' ' -f1)" >> "$dest/audit/host-driver-requirements.tsv"
   continue;; esac
  copy_file "$lib" "$dependency_dir/$name"
 done < <(awk '/=> \/.* \(/ {print $3} /^[[:space:]]*\/.* \(/ {print $1}' "$dest/audit/ldd-current.txt")
done
rm -f "$dest/audit/ldd-current.txt"
# glibc ldd deduplicates by inode: when two DT_NEEDED SONAMEs (e.g. liblapack.so.3
# and libblas.so.3) point to the same underlying OpenBLAS shared object, ldd only
# emits the first one. Materialize any missing same-inode sibling SONAMEs.
declare -A real_copied
for rel in "${!origins[@]}"; do
 real_copied["$(realpath "${origins[$rel]}")"]=1
done
for rel in "${!origins[@]}"; do
 readelf -h "$dest/$rel" >/dev/null 2>&1 || continue
 dependency_dir=lib
 if [[ $rel == bin/ffmpeg || $rel == lib/ffmpeg/* ]]; then dependency_dir=lib/ffmpeg; fi
 while IFS= read -r soname; do
  [[ -z ${origins["$dependency_dir/$soname"]:-} ]] || continue
  case $soname in ld-linux*|libmkl*|libcuda.so*|libnvidia-*.so*|libGLX_nvidia.so*|libEGL_nvidia.so*) continue;; esac
  for existing_src in "${origins[@]}"; do
   cand="$(dirname "$existing_src")/$soname"
   if [[ -f $cand && -n ${real_copied["$(realpath "$cand")"]:-} ]]; then
    copy_file "$cand" "$dependency_dir/$soname"
    break
   fi
  done
 done < <(LC_ALL=C readelf -d "$dest/$rel" 2>/dev/null | sed -n 's/.*(NEEDED).*\[\(.*\)\].*/\1/p')
done
sort -u -o "$dest/audit/host-driver-requirements.tsv" "$dest/audit/host-driver-requirements.tsv"
# Capture licenses before provenance paths are removed from the installed tree.
bash "$tooling/collect_licenses.sh" "$dest" "$source_root"
while IFS= read -r -d '' file; do
 [[ $file != "$dest/share/umr/cuda/"*.cubin ]] || continue
 readelf -h "$file" >/dev/null 2>&1 || continue
 [[ $(basename "$file") != ld-linux* ]] || continue
 if readelf -d "$file" | grep -q '(NEEDED)'; then
  library_dir="$dest/lib"
  if [[ $file == "$dest/bin/ffmpeg" || $file == "$dest/lib/ffmpeg/"* ]]; then library_dir="$dest/lib/ffmpeg"; fi
  rel=$(realpath --relative-to="$(dirname "$file")" "$library_dir")
  "$patch" --force-rpath --set-rpath "\$ORIGIN:\$ORIGIN/$rel" "$file"
 fi
done < <(find "$dest/bin" "$dest/lib" "$dest/share" -type f -print0)
# Include transitive providers in the trusted manifest as well.
for rel in "${!origins[@]}"; do
 [[ $rel != lib/* ]] || printf 'closure/%s\tBUILD\t%s\n' "$rel" "$dest/$rel" >> "$dest/audit/final-inputs.tsv"
done
for exe in "${executables[@]}"; do
 cmake "-DBINARY=$exe" "-DINPUT=$dest/audit/final-inputs.tsv" "-DOBJCOPY=$(command -v objcopy)" -P "$tooling/seal_runtime.cmake"
done
# Evidence with developer source paths stays outside the distribution.
mv "$dest/audit/source-identity.tsv" "$dest.source-identity.tsv"
mv "$dest/audit/final-inputs.tsv" "$dest.final-inputs.tsv"
bash "$tooling/audit_bundle.sh" "$dest"
(cd "$dest" && find bin lib share -type f -print0 | sort -z | xargs -0 sha256sum > audit/SHA256SUMS)
printf '%s\n' 'Assembly and loader audit only. Full production trajectory acceptance is recorded separately.' > "$dest/ASSEMBLED"
echo "Native distribution: $dest"
