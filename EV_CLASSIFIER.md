# Emergency-vehicle classifier (in-lane yield)

Status: Phases 1 and 2 of `v2x_ev_classification_design.md`, simulation-validated only.
Off by default (`ev_classifier.enabled: false`): the vehicle profiles are unchanged and
keep the single-station distance policy. Supported with the in-lane yield only; startup
is refused together with `native_pull_over.enabled`.

Simulation profile: `config/sim_ev_classifier.yaml`.

## What it does

SRMs arrive over the network, without a range limit. Instead of "any SRM within 100 m",
each emergency vehicle is tracked and classified against the ego route, and only the
vehicles that matter get a response.

| Class | Meaning | Response |
|---|---|---|
| BEHIND_APPROACHING (a) | behind on the route, same direction, closing (`v_a - v_e > 0.5 m/s`) | in-lane yield when `tau = gap / v_a <= trigger_time_s` (`trigger_mode: time`), or inside `yield_trigger_distance_m` |
| BEHIND_NOT_CLOSING | behind, not closing | none; yields only inside `classify.behind_close_yield_m` (50 m) |
| AHEAD_MOVING (b) | ahead, same direction, moving | follow limit: never overtake, keep 152.4 m |
| AHEAD_STOPPED (b') | ahead, stationary (red light, traffic) | hold behind: the follow limit reaches 0 at 152.4 m behind it |
| ON_SCENE (c) | stationary ahead for 20 s | Move Over is Phase 3; until then hold behind |
| ONCOMING (d) | ahead, opposite direction, closing | with `oncoming.enabled`: yield when the meeting time `gap / (v_a + v_e) <= oncoming.trigger_time_s`, stop biased to the right edge; otherwise the distance rule |
| WRONG_WAY (d) | opposite direction in the ego's own lane | immediate yield (any `oncoming.enabled`, any `trigger_mode`) |
| CROSSING (e') | its predicted path crosses or merges into the route ahead, arrival windows within 10 s | with `crossing.enabled`: velocity limit that stops `crossing.stop_margin_m` before the conflict; if even 2.5 m/s^2 cannot stop there, proceed and flag; otherwise the distance rule |
| PASSED | opposite direction, behind the ego, moving away | none |
| IRRELEVANT (e) | off the route corridor and no junction conflict | none (status only) |
| UNKNOWN_AHEAD / UNKNOWN_BEHIND | no reliable velocity, in the corridor within 150 m | conservative: hold behind / distance-rule yield |

Several vehicles: each is classified on its own. The most protective response wins
(YIELD > HOLD_BEHIND > FOLLOW > MONITOR > NONE); velocity limits combine by minimum
through the node's single velocity-limit sender. A yield keeps its station as focus and is
released only when no vehicle asks for a yield and the focus vehicle is no longer a yield
class and is beyond `yield_release_distance_m` (plus the existing passed confirmation and
release checks).

### Route corridor

The ego route (preferred lanelets, their same-segment alternatives, predecessors back to
`relevance.lookback_m`, successors to `relevance.lookahead_m`) is one station axis
(`route_geometry.RouteCorridor`, built from `/map/vector_map` and the mission route). A
route that starts or ends at the map edge is extended straight. Positions project to
station, lateral offset and tangent; the gap is measured along the route.

Without a corridor (no map, no route, ego off the route) the classifier reports
`available: false` and the node falls back to the distance rule over the nearest station.
Nothing is ignored then.

### Hysteresis

Speed bands 1.0 / 2.0 m/s; heading 0.6 rad plus 0.15; corridor 8 m plus 2 m; beside band
5 m; closing 0.5 m/s with 0.5 m/s hysteresis; wrong-way lane band 1.6 m plus 0.6 m. A class
change must persist 0.5 s toward a more protective response and 2.0 s toward a less
protective one (1.5 s for the UNKNOWN classes).

## SRM time, latency and clock skew

Optional J2735 fields are read when present (`timeStamp`, `second`, `sequenceNumber`,
`requestor.position.heading/speed`; see `srm_subscriber.py`). Per station
(`ev_time.StationClock`):

- `srm_time_source: auto` (default): source time when present; arrival time otherwise,
  flagged `no_source_time`. `source`: messages without a source time are rejected.
  `receipt`: arrival time only.
- Duplicate or older source times and repeated or backward `sequenceNumber` values are
  dropped (replay or reorder).
- With a synced host clock (`host_clock_check: auto` reads chronyc, else timedatectl;
  offset at most `host_max_clock_offset_s`), messages older than `max_srm_age_s` are
  rejected.
- Offset `o = t_receipt - t_src` over `clock_window_s`: the station clock is validated when
  `-max_future_skew_s <= o_min <= max_clock_offset_s` and the jitter is at most
  `max_latency_jitter_s`. Validated: the sample time is the arrival time minus the measured
  latency. Not validated: only the jitter is removed (`o - o_min`), flagged. A skew is never
  subtracted to make data look fresher than its arrival.
- Tracks are extrapolated to now by at most `max_extrapolation_s`.
- `late_detection` (status, per track): the first classification already met the trigger.

## Oncoming ODD guard

The ODD has no divided roads. Every route lanelet is classified from lanelet2 geometry
(`RouteCorridor.divided_status`):
- **undivided:** the opposite lanelet's left bound is within `oncoming.max_undivided_gap_m`;
- **divided:** a larger gap, or a barrier line type;
- **no_opposite:** no opposite lanelet alongside.

When an ONCOMING or WRONG_WAY vehicle is tracked while the ego is on a divided or
no_opposite segment, the node logs `WARN outside ODD: divided road ...` (status
`ev_classifier.odd_warning`) and still applies the undivided yield.

## Parameters

See `config/sim_ev_classifier.yaml` for every parameter with its value; defaults in
`ev_node.ev_defaults()`. Main ones: `ev_classifier.enabled`, `monitored_station_ids`
(empty: all), `trigger_mode`, `trigger_time_s`, `oncoming.enabled`, `crossing.enabled`,
`follow.*`, `classify.*`, `relevance.*`, the time parameters above.

## Status

`/v2x/emergency_yield/status` field `ev_classifier`:
- `available`, `focus_station`, `trigger`, `clear`, `velocity_limit_mps` and its source,
  `odd_warning`, `host_clock`;
- per track: class, candidate, response, `tau_s`, `s_rel_m`, `d_lat_m`, `v_along_mps`,
  time mode and flags, `late_detection`, follow limit, crossing data, class history.

Class transitions are logged (`EV station N: OLD -> NEW (reason)`).
