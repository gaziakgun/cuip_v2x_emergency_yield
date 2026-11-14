"""Observation-only safety results. These records are never decision inputs."""
import copy
import math
import time


SOURCES = {
    'reachable_adjacency': ('shoulder_search.ShoulderSearch.evaluate', 'map'),
    'crossing_permission': ('shoulder_search.ShoulderSearch.evaluate', 'map'),
    'native_elevation': ('native_safety.target_pose', 'map'),
    'full_footprint': ('shoulder_search.envelope/ShoulderSearch.evaluate', 'preliminary'),
    'swept_body': ('native_safety.safe_path', 'runtime'),
    'obstacle_clearance': ('shoulder_search.ShoulderSearch.evaluate', 'preliminary'),
    'pre_arrival_timing': ('shoulder_search.ShoulderSearch.evaluate', 'preliminary'),
}


def checks(candidate=None, status='NOT_ASSESSED', reason='Validator has not been reached'):
    return {key: dict(status=status, reason=reason, evidence={}, source=source,
                      scope=scope, candidate_lanelet_id=candidate, performed=False,
                      evaluated_at_ros_s=None, age_s=None)
            for key, (source, scope) in SOURCES.items()}


def record(values, key, status, reason, evidence=None, *, source=None, scope=None):
    if values is None:
        return
    old = values[key]
    values[key] = dict(status=status, reason=reason, evidence=clean(evidence or {}),
                      source=source or old['source'], scope=scope or old['scope'],
                      candidate_lanelet_id=old['candidate_lanelet_id'],
                      performed=status in ('OK', 'REJECT'),
                      evaluated_at_ros_s=None, age_s=None)
    if old['performed'] and (old['source'], old['scope']) != (values[key]['source'], values[key]['scope']):
        values[key]['validations'] = copy.deepcopy(old.get('validations', [old])) + [copy.deepcopy(values[key])]
        if old['status'] == 'REJECT' and status == 'OK':
            stages = values[key]['validations']
            values[key] = copy.deepcopy(old)
            values[key]['validations'] = stages


def clean(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return value


def combine(preliminary, native):
    """Keep each validation scope; a skipped native check proves no new success."""
    result = copy.deepcopy(preliminary)
    for key, item in native.items():
        previous = result[key]
        stages = previous.get('validations', [copy.deepcopy(previous)])
        stages += copy.deepcopy(item.get('validations', [item]))
        if (item['performed'] or not previous['performed']) and not (
                previous['status'] == 'REJECT' and item['status'] == 'OK'):
            result[key] = copy.deepcopy(item)
        result[key]['validations'] = stages
    return result


def candidate_key(row):
    return (row.get('lanelet_id'), row.get('road_lanelet_id'),
            tuple(sorted((row.get('target') or {}).items())))


def legacy_payload(value):
    """Keep internal, unstamped observations out of legacy status subtrees.

    Canonical aggregate/candidate diagnostics are emitted separately after the
    freshness checks. Never mutate the search result used by the controller.
    """
    if isinstance(value, dict):
        return {key: legacy_payload(item) for key, item in value.items()
                if key not in ('safety_checks', 'candidate_key')}
    if isinstance(value, (list, tuple)):
        return [legacy_payload(item) for item in value]
    return value


def _finite(value):
    return value if isinstance(value, (int, float)) and math.isfinite(value) else None


def _message_age(node, message, receipt, now):
    if message is None:
        return None
    stamp = message.header.stamp
    return _finite(max(time.monotonic()-receipt, now-stamp.sec-stamp.nanosec/1e9))


def unavailable_status(now, reason, timeout=1.):
    values = checks(reason=reason)
    for value in values.values():
        value.update(valid_for_s=timeout, data_ages_s={})
    return dict(shoulder_safety_schema_version=1, shoulder_safety_checks=values,
                shoulder_safety_candidates=[], shoulder_safety_summary=dict(
                    status='NOT_ASSESSED', counts={s: 7 if s == 'NOT_ASSESSED' else 0
                        for s in ('OK','WAIT','REJECT','BLOCKED','NOT_ASSESSED')},
                    candidate_lanelet_id=None, road_lanelet_id=None,
                    aggregation='one_candidate_only', execution_authorized=False,
                    evaluated_at_ros_s=now))


def status_fields(node, now):
    """Serialize this cycle only; invalidate evidence if any input context expires."""
    steady = time.monotonic()
    result = node.shoulder_result
    search = node.shoulder_search
    context = getattr(node, 'shoulder_safety_context', {})
    timeout = node.p['input_timeout_s']
    map_age = _finite(steady-node.map_receipt)
    ego_age = _message_age(node, node.ego, node.ego_receipt, now)
    objects_age = _message_age(node, node.objects, node.objects_receipt, now)
    ages = dict(map=map_age, localization=ego_age, occupancy=objects_age,
                srm=_finite(steady-node.srm_receipt))
    if node.native:
        ages['path'] = _message_age(node, node.native.path, node.native.path_receipt, now)
    ages['trajectory'] = _message_age(node, node.trajectory, node.trajectory_receipt, now)
    age = _finite(steady-context.get('receipt', -math.inf))
    current = (context.get('result') is result and context.get('map_id') == node.shoulder_map_id
               and context.get('route_id') == node.route_id and age is not None
               and age <= timeout and context.get('ros_now') == now
               and not node.context_changed and not node.policy.context_changed
               and not getattr(node.native, 'localization_changed', False))
    base_status, base_reason = 'NOT_ASSESSED', 'Shoulder screening is disabled'
    if node.screening_enabled:
        base_status, base_reason = 'BLOCKED', result.get('reason') or 'Screening prerequisites unavailable'
        if base_reason in ('active_map_or_observer_heartbeat_unavailable',
                           'fresh_ambulance_localization_and_route_required'):
            base_status = 'WAIT'
    base = checks(status=base_status, reason=base_reason)
    candidates = []
    native = node.native
    native_current = bool(native and getattr(native, 'safety_context', None) ==
        (id(result), node.shoulder_map_id, node.route_id) and
        0 <= steady-getattr(native, 'safety_receipt', -math.inf) <= timeout)
    native_rows = native.candidate_assessments if native_current else []
    runtime = getattr(native, 'runtime_safety', None) if native_current else None

    rows = list(result.get('candidates', []))
    locked = native.policy.candidate if native and native.policy.route_attempted else None
    if locked and not any(candidate_key(r) == candidate_key(locked) for r in rows):
        # Do not reuse the locked candidate's historical screening results.
        rows.append(dict(locked, safety_checks=checks(locked['lanelet_id'], 'BLOCKED',
            'Current screening of the locked candidate has not been performed')))
    for row in rows:
        values = copy.deepcopy(row.get('safety_checks', checks(row['lanelet_id']))) if (
            candidate_key(row) in context.get('candidate_keys', [])) else checks(
                row['lanelet_id'], 'BLOCKED', 'Candidate changed or was not screened in this evaluation')
        for assessment in native_rows + ([runtime] if runtime else []):
            if assessment.get('candidate_key') == candidate_key(row):
                values = combine(values, assessment.get('safety_checks', checks(row['lanelet_id'])))
        occupancy = getattr(node, 'occupancy_safety', {})
        if occupancy.get('ros_now') == now and occupancy.get('status') == 'REJECT':
            record(values, 'obstacle_clearance', 'REJECT', occupancy['reason'], occupancy['evidence'],
                   source='emergency_yield_node.EmergencyYieldNode.obstacle_regions', scope='runtime')
        full = values['full_footprint']
        target_check = next((stage for stage in full.get('validations', []) if
            stage['status'] == 'OK' and stage['source'] == 'native_safety.covered' and stage['scope'] == 'map'), None)
        if full['status'] == 'OK' and target_check:
            # Prefer the actual shoulder target over an ego-in-current-road pass.
            values['full_footprint'] = copy.deepcopy(target_check)
            values['full_footprint']['validations'] = full['validations']
        sweep = values['swept_body']
        if sweep['status'] == 'OK' and native:
            observed = copy.deepcopy(sweep)
            if not native.policy.route_attempted:
                record(values, 'swept_body', 'NOT_ASSESSED',
                       'Current-route sweep passed; a candidate maneuver sweep has not been planned/validated',
                       source='native_bridge.NativeBridge.planner_feasibility', scope='planner')
            elif not native.request_scope_verified():
                record(values, 'swept_body', 'BLOCKED',
                       'Request-scoped authorization prevents attributing an observed sweep to this maneuver',
                       source='native_bridge.NativeBridge.request_scope_verified', scope='planner')
            elif not (native.observation.route_verified and native.observation.path_verified
                      and native.observation.trajectory_verified):
                record(values, 'swept_body', 'WAIT', 'Owned candidate path and trajectory verification are pending',
                       source='native_bridge.NativeBridge.planner_feasibility', scope='planner')
            if values['swept_body']['status'] != 'OK' and 'validations' not in values['swept_body']:
                values['swept_body']['validations'] = [observed]
        candidates.append(dict(candidate_lanelet_id=row['lanelet_id'],
                               road_lanelet_id=row['road_lanelet_id'], checks=values,
                               candidate_key=candidate_key(row)))

    selected = locked or (native.observation.candidate if native_current else None) or result.get('selected')
    chosen = next((r for r in candidates if selected and r['candidate_key'] == candidate_key(selected)), None)
    if chosen is None and not selected and len(candidates) == 1:
        chosen = candidates[0]
    aggregate = copy.deepcopy(chosen['checks'] if chosen else result.get('safety_checks', base))
    if len(candidates) > 1 and chosen is None:
        aggregate = checks(status='BLOCKED', reason='Multiple candidates; no single selected candidate')

    def stamp(values):
        for key, item in values.items():
            item['evaluated_at_ros_s'] = context.get('ros_now') if item['performed'] else None
            item['age_s'] = age if item['performed'] else None
            item['valid_for_s'] = timeout
            item['data_ages_s'] = ages
            item['evidence']['execution_authorization'] = 'not_provided_by_diagnostics'
            if key == 'crossing_permission':
                item.setdefault('validations', []).append(dict(
                    status='NOT_ASSESSED', reason='Native planner crossing result is not published or request-bound',
                    source='Autoware.GoalPlannerModule.isCrossingPossible', scope='planner',
                    candidate_lanelet_id=item['candidate_lanelet_id'], evidence={}, performed=False))
            if key == 'pre_arrival_timing' and item['scope'] == 'preliminary':
                item.setdefault('validations', []).append(dict(status='NOT_ASSESSED',
                    reason='Owned-plan native pre-arrival stop eligibility has not been evaluated',
                    source='native_safety.prearrival_stop_ready', scope='runtime', evidence={},
                    candidate_lanelet_id=item['candidate_lanelet_id'], performed=False))
            stale = not current
            if item['performed'] or any(stage.get('performed') for stage in item.get('validations', [])):
                stale |= search is None or map_age is None or map_age > node.p['pull_over.map_timeout_s']
                stale |= ego_age is None or not node.fresh(node.ego, node.ego_receipt, now)
                if key == 'obstacle_clearance':
                    stale |= objects_age is None or not node.fresh(node.objects, node.objects_receipt, now)
                if key == 'pre_arrival_timing':
                    stale |= (ages['srm'] is None or ages['srm'] > node.p['srm_timeout_s'] or
                              not node.tracker.samples or now-node.tracker.samples[-1][0] > node.p['srm_timeout_s'])
                if key == 'swept_body':
                    stale |= (not native or not node.fresh(native.path, native.path_receipt, now)
                              or not node.fresh(node.trajectory, node.trajectory_receipt, now))
            if stale and item['status'] in ('OK', 'REJECT'):
                item.update(status='WAIT', reason='Validation context is stale or changed; awaiting a fresh evaluation',
                            performed=False)
            for stage in item.get('validations', []):
                stage['evaluated_at_ros_s'] = context.get('ros_now') if stage.get('performed') else None
                if stale and stage.get('status') in ('OK', 'REJECT'):
                    stage.update(status='WAIT', reason='Validation context is stale or changed', performed=False)
        return values

    aggregate = stamp(aggregate)
    for candidate in candidates:
        candidate['checks'] = stamp(candidate['checks'])
        candidate.pop('candidate_key')
    counts = {state: sum(v['status'] == state for v in aggregate.values())
              for state in ('OK', 'WAIT', 'REJECT', 'BLOCKED', 'NOT_ASSESSED')}
    overall = next((state for state in ('REJECT', 'BLOCKED', 'WAIT', 'NOT_ASSESSED') if counts[state]), 'OK')
    return dict(shoulder_safety_schema_version=1,
                shoulder_safety_checks=aggregate, shoulder_safety_candidates=candidates,
                shoulder_safety_summary=dict(status=overall, counts=counts,
                    candidate_lanelet_id=chosen['candidate_lanelet_id'] if chosen else None,
                    road_lanelet_id=chosen['road_lanelet_id'] if chosen else None,
                    aggregation='one_candidate_only', execution_authorized=False,
                    evaluated_at_ros_s=now))
