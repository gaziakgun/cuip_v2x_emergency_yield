#!/usr/bin/env bash
# end_run.sh [--profile P] — end one run: `inject stop` (the synthetic ambulance stops), then R1
# `reset --confirm-scene-clear`. R1 is refused while the DBW is enabled or Autoware is AUTONOMOUS: the safety
# driver takes over (B) and disengages FIRST. After R1 the coordinator stays inhibited: restart the T2 launch.
# Exit 0 = both done; 1 = a step failed (see the station's reply).
set -u
here="$(cd "$(dirname "$0")" && pwd)"; S="$here/s"
[ "${1:-}" = "--profile" ] && { export V2X_PROFILE="$2"; shift 2; }
rc=0
"$S" inject stop || { echo "end_run: inject stop failed (continuing to R1)" >&2; rc=1; }
if "$S" reset --confirm-scene-clear; then
  echo "end_run: R1 done — restart the T2 launch (Ctrl-C, start it again) before the next run"
else
  echo "end_run: R1 refused/failed — order: B -> disengage -> new goal -> ack -> R1 -> restart launch" >&2
  rc=1
fi
"$S" status | python3 -c '
import json, sys
l = sys.stdin.read(); d = json.loads(l[l.index("{"):]).get("status", {})
c = d.get("coordinator") or {}
print("gate_sources", d.get("gate_sources"), "| coordinator", c.get("state"), "| supervisor", d.get("supervisor"))' 2>/dev/null
exit $rc
