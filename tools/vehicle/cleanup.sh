#!/usr/bin/env bash
# cleanup.sh [--profile P] — between runs: `disarm`, `ack` (acknowledge the coordinator's operator alarms) and a
# compact `status`. It does not clear a supervisor latch or operator alarm: those need R1 (end_run.sh) and a
# launch restart. Exit 0 = status shows no alarm and an empty gate; 1 otherwise.
set -u
here="$(cd "$(dirname "$0")" && pwd)"; S="$here/s"
[ "${1:-}" = "--profile" ] && { export V2X_PROFILE="$2"; shift 2; }
"$S" disarm || true
"$S" ack || true
"$S" status | python3 -c '
import json, sys
l = sys.stdin.read(); d = json.loads(l[l.index("{"):]).get("status", {})
c = d.get("coordinator") or {}; sup = d.get("supervisor") or {}
alarms = c.get("alarms") or (c.get("hil_safety") or {}).get("alarms") or []
print("banner      ", d.get("mode_banner"))
print("operation   ", d.get("operation_mode"), "| ego speed", (d.get("ego") or {}).get("speed_mps"))
print("coordinator ", c.get("state"), "| alarms", alarms, "| faults", c.get("faults"))
print("supervisor  ", sup)
print("gate_sources", d.get("gate_sources"))
clean = not alarms and not d.get("gate_sources") and not sup.get("alarm") and not sup.get("operator_alarms") and not sup.get("latch_reason")
print("CLEAN" if clean else "NOT CLEAN: supervisor latch/alarm or gate source -> end_run.sh (R1) + restart launch")
sys.exit(0 if clean else 1)'
