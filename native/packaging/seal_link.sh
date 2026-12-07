#!/usr/bin/env bash
set -euo pipefail
binary=$1 inputs=$2 objcopy=$3 cmake=$4 script=$5
shift 5
"$@"
"$cmake" "-DBINARY=$binary" "-DINPUT=$inputs" "-DOBJCOPY=$objcopy" -P "$script"
