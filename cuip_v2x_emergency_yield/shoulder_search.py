"""Read-only shoulder screening. A screened target never authorizes vehicle motion.

Native map boundary identity establishes adjacency; the mission's preferred
sequence and routing graph establish forward search distance. No generated lane
connections, map offsets, or steering/control are used here.
"""
from dataclasses import dataclass
import math
from pathlib import Path

import yaml

from .road_geometry import RoadGeometry, in_polygon, project
from .safety_diagnostics import checks, record


PLANNING_BLOCKER = ('native_goal_and_start_planners_present_but_temporary_shoulder_route_'
                    'trajectory_acceptance_and_original_mission_rejoin_not_verified')


@dataclass(frozen=True)
class SearchConfig:
    search_distance_m: float = 4000.
    minimum_ambulance_distance_m: float = 100.
    safety_margin_s: float = 5.
    boundary_margin_m: float = .3
    sample_interval_m: float = 2.
    heading_tolerance_rad: float = .6

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in self.__dict__.values()):
            raise ValueError('shoulder screening parameters must be finite and positive')
        if self.search_distance_m > 4000 or self.heading_tolerance_rad >= math.pi/2:
            raise ValueError('search horizon must be <=4000 m and heading tolerance < pi/2')


def load_limits(vehicle_file, planner_file):
    """Read protected files without modifying them. Unknown limits disable screening."""
    def params(path):
        return yaml.safe_load(Path(path).read_text())['/**']['ros__parameters']
    vehicle = params(vehicle_file)
    planner = params(planner_file)['goal_planner']
    # Include both model dimensions and axle-based envelope; never select a smaller one.
    width = max(vehicle.get('width', 0.), vehicle['wheel_tread'] +
                vehicle['left_overhang'] + vehicle['right_overhang'])
    front = vehicle['wheel_base'] + vehicle['front_overhang']
    rear = vehicle['rear_overhang']
    length = max(vehicle.get('length', 0.), front + rear)
    pull = planner['pull_over']
    result = dict(width=width, length=length, front=front, rear=rear,
                  velocity=pull['pull_over_velocity'], deceleration=pull['maximum_deceleration'],
                  prepare_length=pull['pull_over_prepare_length'],
                  maneuver_length=pull['approximate_pull_over_distance'],
                  parking_policy=planner['goal_search']['parking_policy'])
    if any(not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0
           for k, v in result.items() if k != 'parking_policy'):
        raise ValueError('invalid vehicle/planner limits')
    return result


def point_at(line, station):
    for a, b in zip(line, line[1:]):
        length = math.dist(a, b)
        if length > 0 and station <= length:
            t = max(0., station/length)
            return (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]),
                    math.atan2(b[1]-a[1], b[0]-a[0]))
        station -= length
    return (*line[-1], math.atan2(line[-1][1]-line[-2][1], line[-1][0]-line[-2][0]))


def edges(polygon):
    return zip(polygon, polygon[1:]+polygon[:1])


def intersects(a, b, c, d):
    def cross(p, q, r):
        return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    def on(p, q, r):
        return (min(p[0], q[0])-1e-9 <= r[0] <= max(p[0], q[0])+1e-9 and
                min(p[1], q[1])-1e-9 <= r[1] <= max(p[1], q[1])+1e-9)
    x, y, z, w = cross(a,b,c), cross(a,b,d), cross(c,d,a), cross(c,d,b)
    return ((x*y < 0 and z*w < 0) or
            any(abs(v) < 1e-9 and on(p,q,r) for v,p,q,r in
                ((x,a,b,c), (y,a,b,d), (z,c,d,a), (w,c,d,b))))


def overlaps(a, b):
    return (any(in_polygon(a, *p) for p in b) or any(in_polygon(b, *p) for p in a) or
            any(intersects(p,q,r,s) for p,q in edges(a) for r,s in edges(b)))


def envelope(x, y, yaw, limits, margin):
    front = max(limits['front'], limits['length']-limits['rear']) + margin
    rear = limits['rear'] + margin
    half = limits['width']/2 + margin
    return [[x+u*math.cos(yaw)-v*math.sin(yaw), y+u*math.sin(yaw)+v*math.cos(yaw)]
            for u,v in ((front,half),(front,-half),(-rear,-half),(-rear,half))]


def geometry_status(evaluated=False, reasons=()):
    return dict(geometry_evaluated=evaluated, geometry_suitable=False,
                geometry_target=None, geometry_rejection_reasons=list(reasons))


class ShoulderSearch:
    def __init__(self, snapshot, config=SearchConfig()):
        self.geometry = RoadGeometry(snapshot)
        self.snapshot, self.config = snapshot, config
        self.shoulders = {int(k): v for k,v in snapshot.get('shoulders', {}).items()}
        for lane in self.shoulders.values():
            for key in ('center', 'polygon', 'left', 'right'):
                if len(lane[key]) < (3 if key == 'polygon' else 2) or any(
                        len(p) != 2 or not all(math.isfinite(v) for v in p) for p in lane[key]):
                    raise ValueError('invalid shoulder geometry')
        for polygon in snapshot.get('crosswalks', []):
            if len(polygon) < 3 or any(not all(math.isfinite(v) for v in p) for p in polygon):
                raise ValueError('invalid crosswalk geometry')

    def evaluate(self, route_ids, ego, goal, motion, limits, obstacles, *,
                 geometry_observation=None, detection_radius_m=150.):
        """obstacles=None means unknown; otherwise [(x,y,bounding_radius),...].

        motion must come from fresh ego/SRM and ego-connected road geometry. Timing is a
        conservative screening estimate, never a verified maneuver duration.
        geometry_observation comes only from the normal fresh-observation pipeline;
        its diagnostic targets never participate in maneuver selection.
        """
        diagnostic = bool(geometry_observation is not None and geometry_observation.valid
                          and geometry_observation.route_ready
                          and math.isfinite(geometry_observation.distance)
                          and self.config.minimum_ambulance_distance_m <
                          geometry_observation.distance <= detection_radius_m)
        result = dict(candidates=[], ranked_candidates=[], selected=None, reason='', planning_available=False,
                      safety_checks=checks(status='BLOCKED', reason='Screening prerequisites have not passed'),
                      screening_scope='geometry_and_timing_only',
                      planning_reason=PLANNING_BLOCKER, selected_yield_behavior='in_lane_stop',
                      route_distance_m=None, estimated_feasible=False,
                      **geometry_status(diagnostic))
        def reject(reason):
            result['reason'] = reason
            result['safety_checks'] = checks(status='BLOCKED', reason=reason)
            if diagnostic:
                result['geometry_rejection_reasons'] = [reason]
            return result
        if not all(math.isfinite(v) for v in (*ego, *goal)) or ego[3] < 0:
            return reject('nonfinite_ego_or_goal')
        if len(set(route_ids)) != len(route_ids):
            return reject('repeated_route_lanelets_ambiguous')
        match = self.geometry.match(*ego[:3], set(route_ids))
        if not match or match['id'] not in route_ids:
            return reject('ego_not_on_preferred_route')
        if not limits:
            return reject('vehicle_or_planner_limits_unavailable')
        index = route_ids.index(match['id'])
        # A shoulder on a connected prefix cannot establish an unchanged return
        # mission if a later remaining preferred section is missing/disconnected.
        remaining = route_ids[index:]
        if any(ident not in self.geometry.lanes for ident in remaining):
            return reject('route_lanelet_missing')
        if any(b not in self.geometry.lanes[a]['following']
               for a,b in zip(remaining, remaining[1:])):
            return reject('preferred_route_not_forward_connected')
        offset = -match['station']
        for ident in remaining:
            road = self.geometry.lanes[ident]
            road_length = project(road['center'], *ego[:2])['length']
            if offset > self.config.search_distance_m:
                break
            goal_station = road_length
            if ident == route_ids[-1]:
                goal_station = min(goal_station, project(road['center'], *goal)['station'])
            for shoulder_id in road.get('right_shoulders', []):
                shoulder = self.shoulders.get(shoulder_id)
                row = dict(lanelet_id=shoulder_id, road_lanelet_id=ident, accepted=False,
                           safety_checks=checks(shoulder_id),
                           rejection_reasons=[], target=None, route_distance_m=None,
                           estimated_required_time_s=None, available_time_s=motion.get('conflict_time_s'),
                           access='native_shared_right_boundary_planner_crossing_check_required',
                           planner_feasibility='not_assessed',
                           **geometry_status(diagnostic))
                result['candidates'].append(row)
                reasons = row['rejection_reasons']
                safety = row['safety_checks']
                for key in ('full_footprint', 'pre_arrival_timing'):
                    record(safety, key, 'BLOCKED', 'Earlier screening prerequisite prevents evaluation')
                if shoulder is None:
                    record(safety, 'reachable_adjacency', 'WAIT', 'Referenced shoulder geometry is missing',
                           dict(road_lanelet_id=ident, shoulder_lanelet_id=shoulder_id))
                    reasons.append('shoulder_geometry_missing')
                    if diagnostic:
                        row['geometry_rejection_reasons'].extend(reasons)
                    continue
                record(safety, 'reachable_adjacency', 'OK',
                       'Native shared-right-boundary shoulder is on the forward-connected preferred route',
                       dict(road_lanelet_id=ident, shoulder_lanelet_id=shoulder_id,
                            search_horizon_m=self.config.search_distance_m, road_start_distance_m=offset,
                            route_remaining=remaining), source='map_observer/ShoulderSearch.evaluate')
                row.update(native_lane_type=shoulder.get('native_lane_type', 'shoulder'),
                           simulation_refuge=shoulder.get('simulation_refuge', False))
                if road.get('intersection') or shoulder.get('intersection'):
                    reasons.append('intersection_or_turn_lane')
                if any(overlaps(shoulder['polygon'], crosswalk)
                       for crosswalk in self.snapshot.get('crosswalks', [])):
                    reasons.append('crosswalk_overlap')
                if obstacles is None:
                    record(safety, 'obstacle_clearance', 'WAIT', 'Fresh occupancy regions are unavailable')
                    reasons.append('obstacle_predictions_unavailable')
                else:
                    record(safety, 'obstacle_clearance', 'OK', 'Supplied occupancy regions clear the shoulder polygon',
                           dict(obstacle_region_count=len(obstacles), clearance_scope='whole_shoulder_polygon'))
                    for x,y,radius in obstacles:
                        if in_polygon(shoulder['polygon'], x,y) or min(
                                project([a,b],x,y)['distance'] for a,b in edges(shoulder['polygon'])) <= radius:
                            record(safety, 'obstacle_clearance', 'REJECT',
                                   'Observed or predicted occupancy overlaps the shoulder',
                                   dict(obstacle_x_m=x, obstacle_y_m=y, bounding_radius_m=radius,
                                        obstacle_region_count=len(obstacles)))
                            reasons.append('shoulder_occupied_or_predicted_occupied'); break
                if limits['parking_policy'] != 'right_side':
                    reasons.append('configured_goal_planner_not_right_side')
                geometry_reasons = row['geometry_rejection_reasons']
                if diagnostic:
                    geometry_reasons.extend(reasons)
                permission = road.get('right_shoulder_permissions', {}).get(str(shoulder_id))
                row['crossing_permission'] = permission if type(permission) is bool else None
                record(safety, 'crossing_permission', 'OK' if permission is True else
                       'REJECT' if permission is False else 'WAIT',
                       'Map boundary permits crossing; native planner crossing is not assessed' if permission is True else
                       'Map boundary prohibits crossing' if permission is False else 'Map crossing permission is unknown',
                       dict(map_permission=permission if type(permission) is bool else None,
                            native_planner_crossing='NOT_ASSESSED'))
                # Geometry may fit while crossing remains prohibited or unknown.
                # Permission affects candidate selection, not the geometry diagnostic.
                if permission is not True:
                    reasons.append('shoulder_crossing_prohibited' if permission is False else
                                   'shoulder_crossing_permission_unknown')
                if not motion.get('reliable') or not motion.get('approaching_from_behind'):
                    reasons.append(motion.get('reason') or ('relative_motion_unknown'
                        if not motion.get('reliable') else 'ambulance_not_approaching_from_behind'))
                ambulance_distance = motion.get('distance_m')
                if ambulance_distance is None or not math.isfinite(ambulance_distance) or ambulance_distance < 0:
                    if 'relative_motion_invalid_data' not in reasons:
                        reasons.append('relative_motion_invalid_data')
                elif ambulance_distance <= self.config.minimum_ambulance_distance_m:
                    reasons.append('ambulance_within_minimum_distance')
                length = project(shoulder['center'], *ego[:2])['length']
                row['usable_centerline_length_m'] = length
                if length < limits['length']+2*self.config.boundary_margin_m:
                    reasons.append('insufficient_shoulder_length')
                    if diagnostic:
                        geometry_reasons.append('insufficient_shoulder_length')
                if reasons and not (diagnostic and not geometry_reasons):
                    continue
                # Sample actual centerline; containment includes the full asymmetric
                # base_link vehicle envelope plus margin, including concave boundaries.
                station = limits['rear']+self.config.boundary_margin_m
                end_station = length-limits['front']-self.config.boundary_margin_m
                # Sample inside the allowable interval, including short refuges
                # where a boundary-touching first pose and a 2 m step miss every fit.
                station += min(self.config.sample_interval_m/2, max(0., (end_station-station)/2))
                found_fit = False
                footprint_tested = 0
                while station <= end_station:
                    x,y,yaw = point_at(shoulder['center'], station)
                    station += self.config.sample_interval_m
                    rp = project(road['center'],x,y)
                    distance = offset+rp['station']
                    if not 0 <= distance <= self.config.search_distance_m or rp['station'] > goal_station:
                        continue
                    if abs(math.remainder(yaw-rp['yaw'], 2*math.pi)) > self.config.heading_tolerance_rad:
                        continue
                    footprint = envelope(x,y,yaw,limits,self.config.boundary_margin_m)
                    footprint_tested += 1
                    if not all(in_polygon(shoulder['polygon'],*p) for p in footprint) or any(
                            intersects(a,b,c,d) for a,b in edges(footprint) for c,d in edges(shoulder['polygon'])):
                        continue
                    found_fit = True
                    record(safety, 'full_footprint', 'OK' if self.config.boundary_margin_m >= .30 else 'BLOCKED',
                           'Full asymmetric footprint fits at an evaluated shoulder pose' if self.config.boundary_margin_m >= .30 else
                           'Actual screen used less than the required 0.30 m margin',
                           dict(margin_m=self.config.boundary_margin_m, required_margin_m=.30,
                                vehicle_limits=limits, target=dict(x=x,y=y,yaw=yaw),
                                samples_checked=footprint_tested))
                    speed = min(max(ego[3], .1), limits['velocity'])
                    stop_distance = ego[3]**2/(2*limits['deceleration'])
                    required = (distance/speed + ego[3]/limits['deceleration'] +
                                limits['maneuver_length']/limits['velocity'] + self.config.safety_margin_s)
                    timing = dict(route_distance_m=distance, required_time_s=required,
                                  available_time_s=motion.get('conflict_time_s'),
                                  safety_margin_s=self.config.safety_margin_s, ego_speed_mps=ego[3],
                                  screening_speed_mps=speed, stop_distance_m=stop_distance,
                                  prepare_length_m=limits['prepare_length'],
                                  deceleration_mps2=limits['deceleration'],
                                  maneuver_length_m=limits['maneuver_length'],
                                  pull_over_velocity_mps=limits['velocity'])
                    if distance < max(stop_distance, limits['prepare_length']):
                        record(safety, 'pre_arrival_timing', 'REJECT',
                               'Evaluated target lacks stopping/preparation distance', timing)
                        continue
                    if diagnostic and not geometry_reasons and not row['geometry_suitable']:
                        row.update(geometry_suitable=True, geometry_target=dict(x=x,y=y,yaw=yaw))
                    # Only the original motion/geometry reasons and timing checks
                    # can admit a maneuver candidate; diagnostics are never read.
                    record(safety, 'pre_arrival_timing', 'BLOCKED' if reasons else
                           'WAIT' if motion.get('conflict_time_s') is None else
                           'REJECT' if required >= motion['conflict_time_s'] else 'OK',
                           'Earlier rejection prevents the timing comparison: '+', '.join(reasons) if reasons else
                           'Ambulance conflict time is unavailable' if motion.get('conflict_time_s') is None else
                           'Required screening time is not below available conflict time' if required >= motion['conflict_time_s'] else
                           'Required screening time is below available conflict time; not a native maneuver-duration proof', timing)
                    if reasons or motion.get('conflict_time_s') is None or required >= motion['conflict_time_s']:
                        continue
                    row.update(accepted=True, target=dict(x=x,y=y,yaw=yaw),
                               route_distance_m=distance, estimated_required_time_s=required)
                    break
                if diagnostic and not geometry_reasons and not row['geometry_suitable']:
                    geometry_reasons.append('insufficient_prepare_distance' if found_fit else
                                            'no_forward_target_fits_vehicle_envelope')
                if footprint_tested and not found_fit:
                    record(safety, 'full_footprint', 'REJECT', 'No evaluated full-vehicle footprint fits the shoulder',
                           dict(samples_checked=footprint_tested, margin_m=self.config.boundary_margin_m,
                                required_margin_m=.30, vehicle_limits=limits))
                if not row['accepted'] and not reasons:
                    reasons.append('insufficient_time_or_prepare_distance' if found_fit else
                                   'no_forward_target_fits_vehicle_envelope')
            offset += road_length
        if not result['candidates']:
            result['safety_checks'] = checks(status='BLOCKED', reason='No candidate shoulder exists for evaluation')
            record(result['safety_checks'], 'reachable_adjacency', 'REJECT',
                   'No native adjacent shoulder was found in the forward route search window',
                   dict(candidate_count=0, search_horizon_m=self.config.search_distance_m))
        if diagnostic:
            suitable = [r for r in result['candidates'] if r['geometry_suitable']]
            result.update(geometry_suitable=bool(suitable),
                          geometry_target=suitable[0]['geometry_target'] if suitable else None,
                          geometry_rejection_reasons=[] if suitable else
                          list(dict.fromkeys(reason for r in result['candidates']
                                             for reason in r['geometry_rejection_reasons'])) or
                          ['no_adjacent_shoulder_in_search_window'])
        candidates = sorted((r for r in result['candidates'] if r['accepted']),
                            key=lambda r:(r['route_distance_m'], r['road_lanelet_id'], r['lanelet_id']))
        result['ranked_candidates'] = candidates
        if candidates:
            selected = candidates[0]
            result.update(selected=selected, route_distance_m=selected['route_distance_m'],
                          estimated_feasible=True)
        if not result['reason']:
            result['reason'] = PLANNING_BLOCKER if candidates else 'no_screened_shoulder_candidate'
        return result


def _road_corridor_contains(geometry, ident, x, y, yaw, tolerance):
    """Cross-section of a road and its native same-direction adjacent lanes.

    Include gaps between adjacent polygons without assigning the SRM to a lane.
    Multiple polygon crossings are ambiguous (e.g. a folding/concave road).
    """
    bounds = []
    road = geometry.lanes[ident]
    for other in {ident, *road['adjacent']}:
        lane = geometry.lanes.get(other)
        if lane is None:
            return None
        if other != ident and abs(math.remainder(
                project(lane['center'], x, y)['yaw']-yaw, 2*math.pi)) >= tolerance:
            continue
        crossings = []
        for a, b in edges(lane['polygon']):
            u, v = [(p[0]-x)*math.cos(yaw)+(p[1]-y)*math.sin(yaw) for p in (a, b)]
            if (u <= 0 < v) or (v <= 0 < u):
                t = -u/(v-u)
                crossings.append(-(a[0]+t*(b[0]-a[0])-x)*math.sin(yaw)
                                 +(a[1]+t*(b[1]-a[1])-y)*math.cos(yaw))
        if len(crossings) != 2:
            return None
        bounds.extend(crossings)
    return min(bounds) <= 0 <= max(bounds)


def relative_motion(search, track, ego, ego_yaw, ego_velocity, distance, *, route_ids=None):
    """Fresh SRM motion projected onto ego-connected road geometry, never lane-matched.

    Freshness is enforced by EmergencyTracker.estimate(now) and the observation
    gate in the caller. A missing/noisy estimate cannot supply motion evidence.
    """
    result = dict(reliable=False, distance_m=distance if math.isfinite(distance) else None,
                  closing_speed_mps=None, reason='relative_motion_tracking_unavailable',
                  longitudinal_m=None, conflict_time_s=None, approaching_from_behind=False,
                  heading_error_rad=None)
    def reject(reason):
        result['reason'] = reason
        return result
    if track is None or not track.reliable:
        return result
    if (not all(math.isfinite(v) for v in (ego.x, ego.y, ego_yaw, ego_velocity,
            distance, track.x, track.y, track.vx, track.vy, track.speed))
            or distance < 0 or ego_velocity < 0):
        return reject('relative_motion_invalid_data')
    speed = math.hypot(track.vx, track.vy)
    if not math.isfinite(speed) or not math.isclose(speed, track.speed, rel_tol=1e-6, abs_tol=1e-6):
        return reject('relative_motion_invalid_data')
    if speed < .1:
        return reject('relative_motion_speed_below_minimum')
    g = search.geometry
    a = g.match(ego.x, ego.y, ego_yaw, None if route_ids is None else set(route_ids))
    if not a:
        return reject('relative_motion_ego_map_unknown')
    if g.lanes[a['id']].get('intersection'):
        return reject('relative_motion_geometry_ambiguous')
    # Only the preferred sequence establishes route stations. A road connected
    # by a remote junction must not turn a nearby parallel SRM into an approach.
    # Without route context, use only the ego road's observed centerline.
    roads = [a['id']] if route_ids is None else list(route_ids)
    if (len(roads) != len(set(roads)) or any(ident not in g.lanes for ident in roads)
            or any(nxt not in g.lanes[prev]['following'] for prev, nxt in zip(roads, roads[1:]))):
        return reject('relative_motion_route_geometry_unknown')
    offsets, offset = {}, 0.
    for ident in roads:
        offsets[ident] = offset
        offset += project(g.lanes[ident]['center'], ego.x, ego.y)['length']
    ego_station = offsets[a['id']]+a['station']
    candidates, competing = [], []
    ambiguous = False
    for ident, lane in g.lanes.items():
        projection = project(lane['center'], track.x, track.y)
        if projection['distance'] >= 8:
            continue
        station = 0.
        for start, end in zip(lane['center'], lane['center'][1:]):
            dx, dy = end[0]-start[0], end[1]-start[1]
            segment_length = math.hypot(dx, dy)
            if segment_length < 1e-6:
                continue
            along = ((track.x-start[0])*dx+(track.y-start[1])*dy)/segment_length
            p = project([start, end], track.x, track.y)
            p.update(id=ident, station=station+p['station'])
            station += segment_length
            # Reuse the existing road-relative 8 m relevance cap; never extend a
            # tangent beyond the observed map or infer a road from proximity alone.
            if not 0 <= along <= segment_length or p['distance'] >= 8:
                continue
            if ident not in offsets:
                competing.append(p)
                continue
            longitudinal = offsets[ident]+p['station']-ego_station
            if abs(longitudinal) > search.config.search_distance_m:
                continue
            contains = _road_corridor_contains(g, ident, track.x, track.y, p['yaw'],
                                              search.config.heading_tolerance_rad)
            if contains is None or lane.get('intersection'):
                ambiguous = True
            elif contains:
                candidates.append(dict(p, longitudinal=longitudinal))
    if not candidates:
        return reject('relative_motion_geometry_ambiguous' if ambiguous else
                      'ambulance_outside_ego_road_corridor')
    reference = min(candidates, key=lambda p: p['distance'])
    # Preserve the map's 0.15 m match-ambiguity and 5 m relative-distance bounds.
    # An equally plausible disconnected/opposing road must not inherit ego motion.
    nearby = [p for p in candidates if p['distance'] <= reference['distance']+.15]
    if (ambiguous or any(p['distance'] <= reference['distance']+.15 and
                (p['id'] not in g.lanes[reference['id']]['adjacent'] or
                 abs(math.remainder(p['yaw']-reference['yaw'], 2*math.pi)) >=
                 search.config.heading_tolerance_rad) for p in competing)
            or any(abs(p['longitudinal']-reference['longitudinal']) > 5 or
                   abs(math.remainder(p['yaw']-reference['yaw'], 2*math.pi)) >=
                   search.config.heading_tolerance_rad for p in nearby)):
        return reject('relative_motion_geometry_ambiguous')
    longitudinal = reference['longitudinal']
    heading = math.atan2(track.vy, track.vx)
    error = abs(math.remainder(heading-reference['yaw'], 2*math.pi))
    closing = (track.vx*math.cos(reference['yaw'])+track.vy*math.sin(reference['yaw'])
               - ego_velocity*math.cos(ego_yaw-a['yaw']))
    behind = longitudinal < 0 and error < search.config.heading_tolerance_rad and closing > 0
    result.update(reliable=True, closing_speed_mps=closing, longitudinal_m=longitudinal,
                  heading_error_rad=error, approaching_from_behind=behind,
                  reason=('ambulance_heading_incompatible' if error >= search.config.heading_tolerance_rad
                          else 'ambulance_not_behind' if longitudinal >= 0
                          else 'ambulance_not_closing' if closing <= 0 else ''))
    if behind:
        # Earlier than catching a moving ego or reaching a farther target: conservative budget.
        result['conflict_time_s'] = min(distance,abs(longitudinal))/max(track.speed,closing)
    return result
