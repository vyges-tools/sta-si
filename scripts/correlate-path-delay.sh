#!/usr/bin/env bash
# The reference timer's slacks for tests/path_delay.rs, again: REF=/path/to/openroad scripts/correlate-path-delay.sh > tests/golden/path_delay/reference.tsv
set -euo pipefail
: "${REF:?set REF to the reference binary}"
g=$(cd "$(dirname "$0")/../tests/golden/path_delay" && pwd); w=$(mktemp -d); trap 'rm -rf "$w"' EXIT; cd "$w"
printf '# slack per end point from the reference timer (scripts/correlate-path-delay.sh); - : no path\n# case\tend\tmax\tmin\n'
awk -v b="$g/base.sdc" '/^== /{f=$2 ".sdc"; while ((getline l < b) > 0) print l > f; close(b); next} {print > f}' "$g/cases.txt"
for c in $(sed -n 's/^== //p' "$g/cases.txt"); do
  { printf 'read_lef %s\nread_liberty %s\nread_verilog %s\nlink_design ex\nread_sdc %s.sdc\n' "$g/ex.lef" "$g/ex.lib" "$g/ex.v" "$c"
    for e in r1/D r2/D r3/D y z; do for m in max min; do printf 'puts "== %s %s"\nreport_checks -path_delay %s -to %s -digits 4\n' "$e" "$m" "$m" "$e"; done; done; } > "$c.tcl"
  "$REF" -no_splash -exit -threads 1 "$c.tcl" > "$c.log" 2>&1 || { cat "$c.log" >&2; exit 1; }
  awk -v c="$c" 'function out() { if (e != "") { if (m == "max") printf "%s\t%s\t%s", c, e, s; else printf "\t%s\n", s } }
    /^== /{out(); e=$2; m=$3; s="-"} / slack \(/{if (s == "-") s=$1} END{out()}' "$c.log"
done
