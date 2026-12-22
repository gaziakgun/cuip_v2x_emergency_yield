"""Yield-node heartbeat: mode and payload (pure; no ROS imports).

The yield node publishes one heartbeat per control tick (10 Hz) on
``watchdog.heartbeat_topic`` (std_msgs/String, JSON). The supervisor
(``yield_supervisor.py``) stops the ego through the moderate-stop interface, under
its own source ``watchdog.source``, when the heartbeat goes missing while the last
mode was protective (anything but idle / monitoring / inhibited).

Modes, most protective first (the node reports the highest that applies). The
supervisor treats every mode except idle / monitoring / inhibited as protective:

- ``hold``: the SRM-timeout hold of a yield is running (srm_hold.py: SRMs stopped
  while the ego yields), or no yield runs but an own velocity limit is active
  (follow, hold behind a stopped vehicle, Move Over clearance hold, junction stop);
- ``stopping`` / ``waiting`` / ``resuming``: the in-lane yield (own moderate stop)
  in the policy states STOPPING / WAITING_FOR_AMBULANCE / RESUMING;
- ``pulling_over`` / ``on_shoulder`` / ``returning``: the classifier's pull-over mode
  (ev_pullover.py): approaching and entering the shoulder, stopped on it (waiting,
  return route pending, restoring the mission), driving back into the lane. On a
  loss the supervisor stops and holds in place; it never returns the ego to the lane;
- ``yield_active``: any other yield in progress (a native pull-over, a pull-over
  fallback stop or ERROR);
- ``scene``: Move Over is approaching / passing / resuming around an on-scene vehicle;
- ``approaching``: an emergency vehicle needs a yield soon: a yield class not yet
  triggered (classifier), or a fresh SRM inside the release radius or closing
  (distance policy);
- ``monitoring``: an emergency vehicle is known but needs nothing from the ego;
- ``idle``: nothing known;
- ``inhibited``: actions are inhibited (operator reset in progress): the node
  protects nothing until restarted, so losing it changes nothing.

With ``execute_actions`` false the node reports the mode of its (dry-run) decisions,
so a supervisor loss alarm can be tested without actuation; the supervisor, also
launched with ``execute_actions`` false, then never requests a stop.
"""
import json

HOLD, STOPPING, WAITING, RESUMING, YIELD_ACTIVE, SCENE, APPROACHING, MONITORING, IDLE, INHIBITED = (
    'hold', 'stopping', 'waiting', 'resuming', 'yield_active', 'scene', 'approaching', 'monitoring', 'idle',
    'inhibited')
# Classifier pull-over mode (ev_pullover.py): the native pull-over phases.
PULLING_OVER, ON_SHOULDER, RETURNING = 'pulling_over', 'on_shoulder', 'returning'
MODES = (HOLD, PULLING_OVER, ON_SHOULDER, RETURNING, STOPPING, WAITING, RESUMING, YIELD_ACTIVE, SCENE,
         APPROACHING, MONITORING, IDLE, INHIBITED)
# Pull-over phases: on a loss the supervisor stops and holds; it never returns the
# ego to the lane (the operator recovery is documented in README "Watchdog").
PULLOVER_MODES = (PULLING_OVER, ON_SHOULDER, RETURNING)
NON_PROTECTIVE = (MONITORING, IDLE, INHIBITED)
PROTECTIVE = tuple(m for m in MODES if m not in NON_PROTECTIVE)
# In-lane yield policy state (yield_decision.py) -> heartbeat mode.
YIELD_PHASES = {'STOPPING': STOPPING, 'WAITING_FOR_AMBULANCE': WAITING, 'RESUMING': RESUMING}
# Native pull-over state (native_pull_over.py) -> heartbeat mode (classifier pull-over mode).
NATIVE_PHASES = {'EVALUATING': PULLING_OVER, 'REQUESTING_PULL_OVER': PULLING_OVER, 'PULLING_OVER': PULLING_OVER,
                 'WAITING_FOR_AMBULANCE': ON_SHOULDER, 'REQUESTING_RETURN': ON_SHOULDER,
                 'AWAITING_RESUME_CONFIRMATION': ON_SHOULDER, 'RESTORING_MISSION': ON_SHOULDER,
                 'RETURNING': RETURNING, 'ENGAGING': RETURNING}

WATCHDOG_SOURCE = 'cuip_v2x_emergency_yield_watchdog'
SUPERVISOR_HEARTBEAT_TOPIC = '/v2x/emergency_yield/supervisor/heartbeat'
HEARTBEAT_TOPIC = '/v2x/emergency_yield/heartbeat'
YIELD_SOURCE = 'cuip_v2x_emergency_yield'

# Parameters of the watchdog block (both nodes declare them; the yield node uses
# enabled / source / heartbeat_topic, the supervisor all of them, the launch file
# enabled / respawn_delay_s).
WATCHDOG_DEFAULTS = {'watchdog.enabled': True, 'watchdog.timeout_s': .5, 'watchdog.adopt_hold_s': 1.,
                     'watchdog.respawn_delay_s': 12., 'watchdog.source': WATCHDOG_SOURCE,
                     'watchdog.heartbeat_topic': HEARTBEAT_TOPIC,
                     # 2026-12-11 (HIL_VALIDATION.md): the yield node watches the supervisor's
                     # status topic; the supervisor bounds its own set_stop response and
                     # ownership acknowledgment; an optional state file lets a restarted
                     # supervisor know the node's last mode ('' = off).
                     'watchdog.supervisor_timeout_s': 3., 'watchdog.response_timeout_s': 1.,
                     'watchdog.ownership_timeout_s': 1., 'watchdog.state_file': '',
                     'watchdog.state_max_age_s': 20.,
                     # Architecture C (ARCH_C.md; off unless a profile enables them):
                     # Y1 the supervisor latches its alarm (and stop) on any coordinator stop-path
                     # fault; Y2 the supervisor publishes a fast heartbeat and the coordinator
                     # releases only while it is fresh (window ~ one period).
                     'watchdog.alarm_on_stop_faults': False,
                     'watchdog.supervisor_heartbeat_topic': SUPERVISOR_HEARTBEAT_TOPIC,
                     'watchdog.supervisor_heartbeat_period_s': 0.,
                     'watchdog.supervisor_heartbeat_window_s': 0.}

YIELD_CLASSES = ('BEHIND_APPROACHING', 'ONCOMING', 'WRONG_WAY', 'CROSSING', 'UNKNOWN_BEHIND')
SCENE_STATES = ('APPROACH', 'PASSING', 'STOP_ALONGSIDE', 'RESUME')


def node_mode(*, inhibited, yield_active, yield_state=None, srm_hold=False, move_over_state=None,
              own_limit=False, approaching=False, known=False, native_state=None):
    """The heartbeat mode from the node's state (keyword-only). ``yield_state``: the
    in-lane policy state when the in-lane yield runs (None for a native pull-over);
    ``native_state``: the native pull-over state in the classifier's pull-over mode
    (pulling_over / on_shoulder / returning; FALLBACK_STOP / ERROR: yield_active);
    ``srm_hold``: the SRM-timeout hold is active; ``move_over_state``: Move Over state
    or None; the rest are booleans."""
    if inhibited:
        return INHIBITED
    if yield_active:
        if native_state is not None:
            return NATIVE_PHASES.get(native_state, YIELD_ACTIVE)
        if srm_hold:
            return HOLD
        return YIELD_PHASES.get(yield_state, YIELD_ACTIVE)
    if move_over_state in SCENE_STATES:
        return SCENE
    if own_limit or move_over_state == 'HOLD_CLEARANCE':
        return HOLD
    if approaching:
        return APPROACHING
    return MONITORING if known else IDLE


def legacy_approaching(valid, distance, closing_speed, release_radius_m, trigger_pending):
    """Distance policy (classifier off): a yield is near when the confirmation of a
    trigger runs, or a fresh SRM is inside the release radius, or closing."""
    if trigger_pending:
        return True
    if not valid:
        return False
    return distance <= release_radius_m or (closing_speed is not None and closing_speed > .5)


def encode(seq, mode, *, own_stop, watchdog_stop_adopted, tracks=None, reason='', pid=None, stop_fault='',
           extra=None):
    """Heartbeat JSON. ``own_stop``: the node's own moderate stop is confirmed by the
    command gate; ``watchdog_stop_adopted``: the node found the supervisor's stop at
    (re)start and holds its own stop in its place; ``tracks``: summary of the deciding
    vehicle(s); ``stop_fault``: a stop acknowledgment fault (autoware_adapter.py) while the
    node wants its stop, else '' (the supervisor then adds its own stop)."""
    if mode not in MODES:
        raise ValueError('unknown heartbeat mode '+str(mode))
    d = dict(seq=int(seq), mode=mode, own_stop=bool(own_stop),
             watchdog_stop_adopted=bool(watchdog_stop_adopted),
             tracks=tracks or [], reason=str(reason)[:200], pid=pid,
             stop_fault=str(stop_fault or '')[:80])
    if extra:
        # Architecture C fields (ARCH_C.md): stop_faults (every current stop-path fault, Y1),
        # alarms (latched operator alarms: context loss Y6, H2 lock), armed / encounter_armed.
        d.update(stop_faults=[str(f)[:80] for f in extra.get('stop_faults', [])][:10],
                 alarms=[str(a)[:80] for a in extra.get('alarms', [])][:10],
                 armed=bool(extra.get('armed')), encounter_armed=bool(extra.get('encounter_armed')))
    return json.dumps(d)


def decode(text):
    """Parsed heartbeat dict, or None when malformed (a malformed heartbeat counts as
    missing)."""
    try:
        d = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(d, dict) or d.get('mode') not in MODES or not isinstance(d.get('seq'), int):
        return None
    d['own_stop'] = d.get('own_stop') is True
    d['watchdog_stop_adopted'] = d.get('watchdog_stop_adopted') is True
    d['stop_fault'] = d.get('stop_fault') if isinstance(d.get('stop_fault'), str) else ''
    for key in ('stop_faults', 'alarms'):
        d[key] = [x for x in d.get(key, []) if isinstance(x, str)] if isinstance(d.get(key), list) else []
    d['arming_reported'] = 'armed' in d
    d['armed'] = d.get('armed') is True
    d['encounter_armed'] = d.get('encounter_armed') is True
    return d
