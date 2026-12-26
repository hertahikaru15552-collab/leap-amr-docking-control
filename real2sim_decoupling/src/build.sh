#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p work audit
python3 src/fit.py
export TMPDIR="$PWD/work"
include=../ros2_p0_controller/src
test -f "$include/core.hpp"
for binary in calibrate tests experiment; do
  case "$binary" in calibrate|experiment|tests) ;; *) exit 2 ;; esac
  g++ -std=c++17 -O3 -Wall -Wextra -Werror -I"$include" "src/$binary.cpp" -o "work/$binary"
  if [[ "$binary" == experiment ]]; then "work/$binary" raw; fi
  "work/$binary"
done
python3 src/aggregate.py
python3 src/verify.py
