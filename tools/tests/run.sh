#!/bin/bash
# Checks the flight calculations on this PC, in Git Bash. Needs "pip install ziglang".
# PY names the Python to use. HaloNew must be in the folder beside this project.
PY="${PY:-python}"
P="$(cd "$(dirname "$0")/../.." && (pwd -W 2>/dev/null || pwd))"
"$PY" -m ziglang version > /dev/null || { echo "Needs: pip install ziglang"; exit 1; }
mkdir -p "$P/.pio/tests" && cd "$P/.pio/tests" || exit 1
failed=0
# stf_flight_sim only prints figures to read; the other two pass or fail
for t in flight_test filter_test stf_flight_sim; do
  echo "== $t"
  "$PY" -m ziglang c++ -O2 -w -std=c++17 -I"$P/include" -I"$P/../HaloNew/shared" \
    "$P/tools/tests/$t.cpp" "$P/src/flight.cpp" -o $t.exe && ./$t.exe || failed=1
done
[ $failed = 0 ] && echo "ALL PASSED" || echo "SOMETHING FAILED"
exit $failed
