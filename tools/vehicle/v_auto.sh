#!/usr/bin/env bash
# v_auto.sh [--profile P] [--inject "behind D V"] — wait until Autoware is AUTONOMOUS and the ego speed is inside
# the profile's window, then `arm` and `inject` through the station (tools/vehicle/s). One run.
#
#   profile          window (m/s)   default inject      why
#   vehicle_hil_h3       5.5–6.5    behind 60 15        in-lane yield at 6 m/s (lock 7.0)
#   vehicle_hil_pullover 0.0–1.5    behind 240 4        right after engage: on the 83 m parking-lot shoulder the
#                                                        pull-over must be decided in the first ~8 m of the lane
#                                                        (PULLOVER_SESSION_COMMANDS.md)
#   vehicle_hil_h2b      2.5–3.4    behind 60 15
#
# V_MIN / V_MAX override the window; V_TIMEOUT (default 120 s) ends the wait. Exit 0 = armed and injected;
# 1 = a station command failed (if arm succeeded and inject failed, it disarms); 2 = timeout / usage.
set -u
here="$(cd "$(dirname "$0")" && pwd)"; S="$here/s"
profile="${V2X_PROFILE:-}"; inject=''
while [ $# -gt 0 ]; do
  case "$1" in
    --profile) profile="$2"; shift 2;;
    --inject) inject="$2"; shift 2;;
    *) echo "usage: v_auto.sh [--profile P] [--inject 'behind D V']" >&2; exit 2;;
  esac
done
if [ -z "$profile" ]; then
  fifos=(/tmp/vehicle_hil_*_cmd)
  [ ${#fifos[@]} -eq 1 ] && [ -p "${fifos[0]}" ] || { echo "v_auto: give --profile" >&2; exit 2; }
  profile=$(basename "${fifos[0]}" _cmd)
fi
case "$profile" in
  vehicle_hil_h3)       lo=5.5; hi=6.5; def='behind 60 15';;
  vehicle_hil_pullover) lo=0.0; hi=1.5; def='behind 240 4';;
  vehicle_hil_h2b)      lo=2.5; hi=3.4; def='behind 60 15';;
  *) echo "v_auto: unknown profile $profile" >&2; exit 2;;
esac
lo="${V_MIN:-$lo}"; hi="${V_MAX:-$hi}"; inject="${inject:-$def}"
export V2X_PROFILE="$profile"
echo "v_auto: $profile — waiting for AUTONOMOUS and $lo <= speed <= $hi m/s, then arm + inject $inject"
deadline=$(( $(date +%s) + ${V_TIMEOUT:-120} ))
while :; do
  [ "$(date +%s)" -le "$deadline" ] || { echo "v_auto: timeout — not armed" >&2; exit 2; }
  line=$(S_TIMEOUT=5 "$S" status 2>/dev/null) || { sleep 0.5; continue; }
  read -r mode v <<<"$(printf '%s' "$line" | python3 -c '
import json, sys
l = sys.stdin.read(); d = json.loads(l[l.index("{"):]).get("status", {})
v = (d.get("ego") or {}).get("speed_mps")
print(d.get("operation_mode"), "nan" if v is None else v)' 2>/dev/null)"
  if [ "${mode:-}" = AUTONOMOUS ] && python3 -c "import sys; v=float('$v'); sys.exit(0 if $lo <= v <= $hi else 1)" 2>/dev/null; then
    break
  fi
  printf '\r  mode %s speed %s   ' "${mode:-?}" "${v:-?}"
  sleep 0.3
done
echo; echo "v_auto: in window (mode $mode, speed $v m/s)"
"$S" arm || { echo "v_auto: arm refused (above) — nothing injected" >&2; exit 1; }
if ! "$S" inject $inject; then
  echo "v_auto: inject failed — disarming" >&2
  "$S" disarm
  exit 1
fi
echo "v_auto: armed and injected. Watch T4. After the run: B -> disengage -> end_run.sh"
