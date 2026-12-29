"""Coordinator status split (Architecture C, item 3 of 2026-12-19). PUBLISHING ONLY: nothing here feeds a decision.

With ``status.compact`` true (only config/vehicle_hil_stop_only.yaml sets it), the coordinator publishes:

* ``/v2x/emergency_yield/status``, every tick (10 Hz): the COMPACT status. It is a strict subset of the full status,
  with the same key names, so the existing consumers (station, observer, bench harness) read it unchanged. It carries
  the essentials only: state, deciding track and tau, stop ownership, arming, alarms, faults and the release
  blockers. It is bounded to ``COMPACT_MAX_BYTES`` (1 KB). The topic keeps exactly one publisher, which the
  single-instance checks (count_publishers == 1) rely on.
* ``status.detail_topic`` (``/v2x/emergency_yield/status_detail``), at most every ``status.detail_period_s``
  (1 s) or on a change of ``detail_change_key``: the FULL status (all tracks, source quality flags, ambiguous
  clusters, latency statistics, ...). ``status.detail_enabled`` false (the vehicle_hil_stop_only setting) disables it.

With ``status.compact`` false (the default, every other profile) the full status is published on /status at
10 Hz as before, and nothing is published on the detail topic.

Size budget (H2 session finding F1, 2026-12-22): the fixed HIL integration-mode note travels as a short code
(``INTEGRATION_CODES``; consumers expand it with ``expand_integration``, the station does so for the operator). When
a status still exceeds the bound, optional parts are dropped in ``DROP_ORDER`` (reason and decision before the
release blockers) and the compact status says so: ``truncated`` true and ``dropped`` = the dropped keys.

Pure module: no ROS import.
"""
import json
import math

COMPACT_SCHEMA = 'compact/1'
DETAIL_TOPIC = '/v2x/emergency_yield/status_detail'
COMPACT_MAX_BYTES = 1024
TEXT_MAX = 80

DEFAULTS = {'status.compact': False, 'status.detail_enabled': True, 'status.detail_period_s': 1.,
            'status.detail_topic': DETAIL_TOPIC}

# Short codes for fixed texts (compact status) -> the full text (station / observer display).
# The text equals hil_safety.HIL_INTEGRATION_NOTE (kept here so this module stays import-free; a test checks it).
INTEGRATION_CODES = {'hil_integration': 'HIL integration mode: AUTONOMOUS not required; no physical effect only '
                                        'while the DBW is not enabled'}
# Optional parts dropped, in this order, while a compact status exceeds COMPACT_MAX_BYTES.
DROP_ORDER = ('srm_hold', 'reason', 'decision', 'release_blockers', 'faults')

ACK_KEYS = ('response_state', 'response_latency_s', 'ownership_state', 'ownership_latency_s', 'own_source_in_gate',
            'other_sources', 'outcome_unknown', 'dispatch_blocked')


def _text(value, limit=TEXT_MAX):
    if value is None or value == '':
        return None
    value = str(value)
    return value if len(value) <= limit else value[:limit-1]+'…'


def _num(value, digits=2):
    return round(value, digits) if isinstance(value, (int, float)) and not isinstance(value, bool) \
        and math.isfinite(value) else None


def fault_names(faults):
    return [f.get('name') if isinstance(f, dict) else str(f) for f in (faults or [])]


def deciding_track(full):
    """(focus station, its tau_s, its class, its distance_m) from the classifier status; Nones when absent."""
    ev = full.get('ev_classifier') or {}
    focus = ev.get('focus_station')
    if focus is None:
        return dict(station=full.get('station_id'), tau_s=_num(full.get('tta_s'), 1), cls=None,
                    distance_m=_num(full.get('distance_m'), 1), trigger=bool(full.get('inside_yield_radius')))
    track = None
    for entry in ev.get('tracks') or []:
        for t in entry.get('tracks', [entry]):
            if t.get('station') == focus:
                track = t
    track = track or {}
    return dict(station=focus, tau_s=_num(track.get('tau_s'), 1), cls=track.get('cls'),
                distance_m=_num(track.get('distance_m'), 1), trigger=bool(ev.get('trigger')),
                tracks=ev.get('track_count') if (ev.get('track_count') or 0) > 1 else None,
                clusters=len(ev.get('ambiguous_clusters') or []) or None)


def integration_code(note):
    """The compact form of the integration-mode note: its code if it is a known fixed text, else the text."""
    for code, text in INTEGRATION_CODES.items():
        if note == text:
            return code
    return _text(note, 100)


def expand_integration(value):
    """The full integration-mode text of a compact value (a code, or a text from an older coordinator)."""
    return INTEGRATION_CODES.get(value, value)


def truncation_note(compact):
    """'status truncated: <dropped keys>' for a truncated compact status, else None (for display)."""
    if not isinstance(compact, dict) or not compact.get('truncated'):
        return None
    dropped = compact.get('dropped')
    return 'status truncated: ' + (', '.join(str(k) for k in dropped) if dropped else 'dropped keys not reported')


def release_blockers(full):
    """Why an automatic release is not possible now, derived from fields the full status already reports
    (reported, never used for a decision)."""
    hs = full.get('hil_safety') or {}
    why = []
    if full.get('autonomous') is False:
        why.append('not AUTONOMOUS')
    if full.get('route_ready') is False:
        why.append('route not ready')
    if full.get('resume_ready') is False:
        why.append('no forward plan')
    if hs.get('supervisor_heartbeat_fresh') is False:
        why.append('Y2 supervisor stale')
    if hs.get('supervisor_release_block'):
        # V3: the supervisor's latch, operator alarms or stale status block every release.
        why.append('supervisor: ' + str(hs.get('supervisor_release_block'))[:80])
    if hs.get('alarms'):
        why.append('alarms')
    if fault_names(full.get('faults')):
        why.append('faults')
    if (full.get('stop_acknowledgment') or {}).get('outcome_unknown'):
        why.append('outcome unknown')
    return why


def compact_status(full, detail_enabled=False, detail_topic=DETAIL_TOPIC):
    """The compact status (dict) of one full status. Same key names as the full status."""
    ack = full.get('stop_acknowledgment') or {}
    out_ack = {k: ack.get(k) for k in ACK_KEYS if k in ack}
    out_ack['dispatch_blocked'] = _text(out_ack.get('dispatch_blocked'), 64)
    out_ack['other_sources'] = list(out_ack.get('other_sources') or [])[:4] or None
    hs = full.get('hil_safety')
    out_hs = None
    if hs is not None:
        arming = hs.get('arming') or {}
        h2 = hs.get('h2') or {}
        out_hs = dict(arming=dict(armed=arming.get('armed'), remaining_s=_num(arming.get('remaining_s'), 0),
                                  last_refusal=_text(arming.get('last_refusal'), 160)),
                      encounter_armed=hs.get('encounter_armed'), alarms=list(hs.get('alarms') or []),
                      dispatch_blocked=_text(hs.get('dispatch_blocked'), 64),
                      h2=dict(speed_mps=_num(h2.get('speed_mps')),
                              blocking=_text(h2.get('blocking'), 64)) if hs.get('h2') else None,
                      context=dict(stale=sorted(k for k, v in ((hs.get('context') or {}).get('fresh') or {}).items()
                                                if not v)),
                      supervisor_heartbeat_fresh=hs.get('supervisor_heartbeat_fresh'),
                      supervisor_release_block=_text(hs.get('supervisor_release_block'), 96),
                      native_route_block=_text(hs.get('native_route_block'), 96),
                      integration=integration_code((hs.get('integration') or {}).get('note')),
                      dbw=dict(verdict=(hs.get('dbw') or {}).get('verdict'),
                               blocking=_text((hs.get('dbw') or {}).get('blocking'), 96)) if hs.get('dbw') else None)
    hold = full.get('srm_hold')
    watchdog = full.get('watchdog') or {}
    out = dict(schema=COMPACT_SCHEMA, stamp_s=_num((full.get('timing') or {}).get('ros_now_s'), 3),
               state=full.get('state'), reason=_text(full.get('reason')),
               recommended_action=full.get('recommended_action'), executed_action=full.get('executed_action'),
               faults=fault_names(full.get('faults'))[:8], decision=deciding_track(full),
               stop_acknowledgment=out_ack, ambulance_has_passed=full.get('ambulance_has_passed'),
               release_checks_ready=full.get('release_checks_ready'), release_blockers=release_blockers(full),
               hil_safety=out_hs, srm_hold=dict(active=True) if isinstance(hold, dict) and hold.get('active') else None,
               watchdog=dict(watchdog_stop_in_gate=watchdog.get('watchdog_stop_in_gate')),
               detail_topic=detail_topic if detail_enabled else None)
    return prune(out)


def prune(value):
    """Drops None values (recursively): a missing key reads as None for every consumer."""
    if isinstance(value, dict):
        return {k: prune(v) for k, v in value.items() if v is not None}
    if isinstance(value, list):
        return [prune(v) for v in value]
    return value


def encode_compact(full, detail_enabled=False, detail_topic=DETAIL_TOPIC):
    """JSON text of the compact status, guaranteed <= COMPACT_MAX_BYTES (UTF-8): optional parts are dropped, in
    order, if a pathological status would exceed the bound; the essentials (state, ownership, arming, alarms) stay."""
    out = compact_status(full, detail_enabled, detail_topic)
    text = json.dumps(out, allow_nan=False, separators=(',', ':'))
    dropped = []

    def note(key):
        out['truncated'] = True
        dropped.append(key)
        out['dropped'] = list(dropped)
    for key in DROP_ORDER:
        if len(text.encode()) <= COMPACT_MAX_BYTES:
            break
        if key not in out:
            continue
        note(key)
        if key == 'faults':
            out[key] = ['…']
        else:
            out.pop(key, None)
        text = json.dumps(out, allow_nan=False, separators=(',', ':'))
    if len(text.encode()) > COMPACT_MAX_BYTES:
        ack = out.get('stop_acknowledgment') or {}
        out['stop_acknowledgment'] = {k: ack[k] for k in ('ownership_state', 'own_source_in_gate') if k in ack}
        note('stop_acknowledgment (partial)')
        if 'hil_safety' in out:
            out['hil_safety'] = {k: out['hil_safety'][k] for k in ('arming', 'encounter_armed', 'alarms', 'dbw')
                                 if k in out['hil_safety']}
            note('hil_safety (partial)')
        text = json.dumps(out, allow_nan=False, separators=(',', ':'))
    return text


def detail_change_key(full):
    """A detailed status is also published at once when this changes (state, faults, alarms, ownership, tracks)."""
    ev = full.get('ev_classifier') or {}
    hs = full.get('hil_safety') or {}
    return json.dumps([full.get('state'), sorted(fault_names(full.get('faults'))), hs.get('alarms'),
                       (full.get('stop_acknowledgment') or {}).get('ownership_state'), ev.get('focus_station'),
                       ev.get('track_count'), len(ev.get('ambiguous_clusters') or [])], default=str)


class DetailSchedule:
    """At most every ``period_s``, or at once when ``key`` changes."""

    def __init__(self, period_s):
        period_s = float(period_s)
        if not math.isfinite(period_s) or period_s <= 0:
            raise ValueError('status.detail_period_s must be finite and > 0')
        self.period_s = period_s
        self.last = -math.inf
        self.key = None

    def due(self, now, key):
        if key != self.key or now-self.last >= self.period_s:
            self.key, self.last = key, now
            return True
        return False


def merged(compact, detail):
    """For consumers: the detailed status (when fresh) with the compact fields on top (the compact one is newer)."""
    out = dict(detail or {})
    out.update(compact or {})
    return out
