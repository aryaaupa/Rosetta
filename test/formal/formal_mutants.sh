#!/bin/sh
# Each mutant must make the proof FAIL; otherwise the properties are toothless.
set -u
run() {  # $1 name, $2 sed expression
  rm -rf mut && mkdir -p mut && sed "$2" ../../src/rosetta_engine.v > mut/rosetta_engine.v
  grep -q "^" mut/rosetta_engine.v
  if cmp -s mut/rosetta_engine.v ../../src/rosetta_engine.v; then echo "$1: PATTERN NOT FOUND"; return; fi
  sed 's#../../src/rosetta_engine.v#mut/rosetta_engine.v#' engine.sby > mut.sby
  if yowasp-sby -f --yosys yowasp-yosys --abc yowasp-yosys-abc --smtbmc yowasp-yosys-smtbmc mut.sby \
       2>&1 | grep -q "DONE (PASS"; then echo "$1: SURVIVED"; else echo "$1: caught"; fi
}
run "pop when TX empty"     's/wire out_ok    = !(cfg_autopull \&\& osrc >= pull_thr \&\& tx_empty);/wire out_ok    = 1'"'"'b1;/'
run "deadline releases early" "s/end else if (now1 != dl) begin/end else if (now != dl) begin/"
run "halt does not freeze"  's/end else if (run \&\& !st_halt) begin/end else if (run) begin/'
rm -rf mut mut.sby
