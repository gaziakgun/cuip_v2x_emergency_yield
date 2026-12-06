"""Yield-node heartbeat: mode and payload (pure; no ROS imports).

The yield node publishes one heartbeat per control tick (10 Hz) on
``watchdog.heartbeat_topic`` (std_msgs/String, JSON). The supervisor
(``yield_supervisor.py``) stops the ego through the moderate-stop interface, under
its own source ``watchdog.source``, when the heartbeat goes missing while the last
mode was protective (anything but idle / monitoring / inhibited).

Modes, most protective first (the node reports the highest that applies):

- ``yield_active``: the in-lane yield (own moderate stop) or a native pull-over is in
  progress;
- ``scene``: Move Over is approaching / passing / resuming around an on-scene vehicle;
- ``hold``: an own velocity limit is active (follow, hold behind a stopped vehicle,
  Move Over clearance hold, junction stop);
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

YIELD_ACTIVE, SCENE, HOLD, APPROACHING, MONITORING, IDLE, INHIBITED = (
    'yield_active', 'scene', 'hold', 'approaching', 'monitoring', 'idle', 'inhibited')
MODES = (YIELD_ACTIVE, SCENE, HOLD, APPROACHING, MONITORING, IDLE, INHIBITED)
PROTECTIVE = (YIELD_ACTIVE, SCENE, HOLD, APPROACHING)

WATCHDOG_SOURCE = 'cuip_v2x_emergency_yield_watchdog'
HEARTBEAT_TOPIC = '/v2x/emergency_yield/heartbeat'
YIELD_SOURCE = 'cuip_v2x_emergency_yield'

# Parameters of the watchdog block (both nodes declare them; the yield node uses
# enabled / source / heartbeat_topic, the supervisor all of them, the launch file
# enabled / respawn_delay_s).
WATCHDOG_DEFAULTS = {'watchdog.enabled': True, 'watchdog.timeout_s': .5, 'watchdog.adopt_hold_s': 1.,
                     'watchdog.respawn_delay_s': 12., 'watchdog.source': WATCHDOG_SOURCE,
                     'watchdog.heartbeat_topic': HEARTBEAT_TOPIC}

YIELD_CLASSES = ('BEHIND_APPROACHING', 'ONCOMING', 'WRONG_WAY', 'CROSSING', 'UNKNOWN_BEHIND')
SCENE_STATES = ('APPROACH', 'PASSING', 'STOP_ALONGSIDE', 'RESUME')


def node_mode(*, inhibited, yield_active, move_over_state=None, own_limit=False, approaching=False,
              known=False):
    """The heartbeat mode from the node's state (keyword-only, all booleans except
    ``move_over_state``)."""
    if inhibited:
        return INHIBITED
    if yield_active:
        return YIELD_ACTIVE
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


def encode(seq, mode, *, own_stop, watchdog_stop_adopted, tracks=None, reason='', pid=None):
    """Heartbeat JSON. ``own_stop``: the node's own moderate stop is confirmed by the
    command gate; ``watchdog_stop_adopted``: the node found the supervisor's stop at
    (re)start and holds its own stop in its place; ``tracks``: summary of the deciding
    vehicle(s)."""
    if mode not in MODES:
        raise ValueError('unknown heartbeat mode '+str(mode))
    return json.dumps(dict(seq=int(seq), mode=mode, own_stop=bool(own_stop),
                           watchdog_stop_adopted=bool(watchdog_stop_adopted),
                           tracks=tracks or [], reason=str(reason)[:200], pid=pid))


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
    return d
