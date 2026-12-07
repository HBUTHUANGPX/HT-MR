#!/usr/bin/env bash
# Conservative native-library provenance: fail rather than omit a license.
set -euo pipefail
dest=$1 source_root=$2
tooling=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
mkdir -p "$dest/share/licenses"
while IFS=$'\t' read -r rel hash src; do
 readelf -h "$src" >/dev/null 2>&1 || continue
 id=$(printf '%s' "$rel" | tr '/' '_'); out="$dest/share/licenses/$id"; mkdir -p "$out"
 candidates=(); base=$(basename "$src"); parent=$(dirname "$src")
 # Source-built vendor artifacts have no wheel/dpkg provenance. Match the
 # actual bytes, never a library basename, to reviewed source notices.
 if [[ -f $tooling/licenses/providers.tsv ]]; then
  actual_sha=$(sha256sum "$src" | cut -d' ' -f1)
  while IFS=$'\t' read -r provider_sha notice_dir; do
   [[ $actual_sha == "$provider_sha" ]] || continue
   while IFS= read -r -d '' f; do candidates+=("$f"); done < <(find "$tooling/licenses/$notice_dir" -type f \( -iname 'license*' -o -iname 'notice*' -o -iname 'copying*' \) -print0)
  done < "$tooling/licenses/providers.tsv"
 fi
 # Bind notices to the actual provider family; never accept an unrelated
 # LICENSE found by walking an arbitrary developer directory.
 if [[ $src == */site-packages/* ]]; then
  site=${src%%/site-packages/*}/site-packages
  case $base in
   libtorch*|libc10*) family=torch;;
   *openblas*|libgfortran*|libquadmath*)
    case $src in *numpy*) family=numpy;; *scipy*) family=scipy;; *) family=NONE;; esac;;
   *coacd*) family=coacd;; warp*) family=warp_lang;;
   libmujoco*) family=mujoco;; libembree*) family=embreex;; libspatialindex*) family=rtree;;
   *) case $src in */torch/*) family=torch;; */coacd.libs/*) family=coacd;; *) family=NONE;; esac;;
  esac
  for folder in "$site"/$family-*.dist-info; do
   [[ -d $folder ]] || continue
   while IFS= read -r -d '' f; do candidates+=("$f"); done < <(find "$folder" -type f \( -iname 'license*' -o -iname 'notice*' -o -iname 'copying*' \) -print0)
  done
 elif [[ $base == libmkl* ]]; then
  for ((level=0;level<5;++level)); do
   for folder in "$parent"/mkl-*.dist-info; do
    [[ -d $folder ]] || continue
    while IFS= read -r -d '' f; do candidates+=("$f"); done < <(find "$folder" -type f \( -iname 'license*' -o -iname 'notice*' \) -print0)
   done
   ((${#candidates[@]})) && break
   parent=$(dirname "$parent")
  done
 else
  pkg=$(dpkg-query -S "$(realpath "$src")" 2>/dev/null | head -1 | cut -d: -f1 || true)
  if [[ -z $pkg ]]; then pkg=$(dpkg-query -S "$src" 2>/dev/null | head -1 | cut -d: -f1 || true); fi
  if [[ -n $pkg && -f /usr/share/doc/$pkg/copyright ]]; then candidates+=("/usr/share/doc/$pkg/copyright"); fi
 fi
 # Explicit provenance additions: TAB-separated source basename and license
 # directory. Every matching license/notice is retained recursively.
 if [[ -n ${HTMR_LICENSE_MAP:-} ]]; then
  while IFS=$'\t' read -r match folder; do
   [[ $match == "$base" ]] || continue
   while IFS= read -r -d '' f; do candidates+=("$f"); done < <(find "$folder" -type f \( -iname 'license*' -o -iname 'notice*' -o -iname 'copying*' -o -name copyright \) -print0)
  done < "$HTMR_LICENSE_MAP"
 fi
 if ((${#candidates[@]}==0)) && [[ $src == "$source_root"/* || $(basename "$src") == htmr* || $(basename "$src") == emr-* || $(basename "$src") == spark-* || $(basename "$src") == umr* || $(basename "$src") == libhtmr* ]]; then
  while IFS= read -r -d '' f; do candidates+=("$f"); done < <(find "$source_root" -maxdepth 1 -type f -iname 'license*' -print0)
 fi
 ((${#candidates[@]})) || { echo "Missing license provenance for $rel ($src); supply native distribution license files" >&2; exit 1; }
 for f in "${candidates[@]}"; do
  license_sha=$(sha256sum "$f" | cut -d' ' -f1)
  cp -L "$f" "$out/$license_sha-$(basename "$f")"
  printf '%s\t%s\t%s\n' "$rel" "$hash" "${out#"$dest/"}/$license_sha-$(basename "$f")" >> "$dest/share/licenses/index.tsv"
 done
done < "$dest/audit/source-identity.tsv"
# Header-only/static third-party notices are not visible in DT_NEEDED.
while IFS= read -r -d '' f; do
 rel=${f#"$source_root/"}; mkdir -p "$dest/share/licenses/source/$(dirname "$rel")"; cp "$f" "$dest/share/licenses/source/$rel"
done < <(find "$source_root/native/vendor" "$source_root/native/third_party" "$source_root/native/src/source_sort_numpy126" -type f \( -iname 'license*' -o -iname 'notice*' -o -iname 'copying*' \) -print0)

for component in libeigen3-dev libboost1.83-dev; do
 if [[ -f /usr/share/doc/$component/copyright ]]; then
  mkdir -p "$dest/share/licenses/$component"
  cp /usr/share/doc/$component/copyright "$dest/share/licenses/$component/copyright"
 fi
done
