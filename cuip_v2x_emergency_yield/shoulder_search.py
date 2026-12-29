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
from .shoulder_rules import (DEFAULT_ALLOWED_BOUNDARY_SUBTYPES, DEFAULT_ALLOWED_BOUNDARY_TYPES,
                             DEFAULT_REJECTED_BOUNDARY_TYPES, DEFAULT_REJECTED_TURN_DIRECTIONS,
                             apply_map_rules, crossing_road, intersection_conflict,
                             nearby_map_context)

TARGET_DISTANCE_POLICIES = ('prepare_length', 'goal_planner_request')
LIST_FIELDS = ('allowed_boundary_types', 'allowed_boundary_subtypes', 'rejected_boundary_types',
               'rejected_turn_directions')


PLANNING_BLOCKER = ('native_goal_and_start_planners_present_but_temporary_shoulder_route_'
                    'trajectory_acceptance_and_original_mission_rejoin_not_verified')


@dataclass(frozen=True)
class SearchConfig:
    search_distance_m: float = 4000.
    minimum_ambulance_distance_m: float = 50.
    safety_margin_s: float = 5.
    boundary_margin_m: float = .3
    sample_interval_m: float = 2.
    heading_tolerance_rad: float = .6
    # Where along the admissible shoulder stations the requested target lies:
    # [0, 1]; 0 = nearest admissible (entry), 0.5 = middle. A target at the
    # shoulder entry is moved forward and laterally by Goal Planner.
    target_position_fraction: float = .5
    # Inside a shoulder, the side facing the road may keep less than
    # boundary_margin_m: Goal Planner's lateral grid leaves ~0.25 m there on a
    # 3.5 m shoulder (2026-11-16). Front, rear and the outer side keep boundary_margin_m;
    # a value above boundary_margin_m has no effect.
    road_side_margin_m: float = .1
    # Shared road <-> shoulder boundary (shoulder_rules.py): painted lines of an
    # allowed type and subtype may be crossed; the rejected types are labelled
    # physical_barrier/virtual; any other type is rejected as not allowed.
    allowed_boundary_types: tuple = DEFAULT_ALLOWED_BOUNDARY_TYPES
    allowed_boundary_subtypes: tuple = DEFAULT_ALLOWED_BOUNDARY_SUBTYPES
    rejected_boundary_types: tuple = DEFAULT_REJECTED_BOUNDARY_TYPES
    # Road/shoulder lanelets with these turn_direction values are rejected;
    # 'straight' and no tag are accepted, other values fail closed.
    rejected_turn_directions: tuple = DEFAULT_REJECTED_TURN_DIRECTIONS
    # Footprint clearance to intersection areas, left/right turn lanelets and stop lines.
    intersection_clearance_m: float = 10.
    # Nearby shoulders only (2026-12-03): a candidate whose usable segment starts
    # farther than this along the route from the ego is rejected as too_far.
    # The default (the search horizon) disables the limit.
    max_shoulder_distance_m: float = 4000.
    # Minimum distance to the requested target:
    #  prepare_length: Goal Planner's pull_over_prepare_length (legacy, 100 m on
    #    edney: the target is 100-126 m ahead and the approach takes ~33 s at 3 m/s);
    #  goal_planner_request: what Goal Planner itself needs to plan the shift:
    #    slowing from the current speed to the approach speed, then 1.2 x the stop
    #    distance at the approach speed plus approximate_pull_over_distance
    #    (GoalPlannerModule::calcModuleRequestLength), all at Goal Planner's
    #    maximum_deceleration; the nearest admissible target is requested.
    #    pull_over_prepare_length only starts Goal Planner's candidate
    #    precomputation (immediately for a nearer goal).
    target_distance_policy: str = 'prepare_length'
    # Approach speed until Goal Planner takes over: > 0 caps the ego at this speed
    # (the node publishes it as a velocity limit); 0 keeps the current speed and
    # relies on the distance policy above for a comfortable deceleration.
    approach_speed_mps: float = 3.
    # Departure-length rule (2026-12-29; return-failure finding 2026-12-10): the refuge goal must leave at least
    # this much shoulder AFTER it (shoulder centreline, from the goal pose to the shoulder end) for the forward
    # departure to merge back before the shoulder ends (31 m driven on 2006644; 2006940 / 2007380 failed with
    # 20.6 / 12.4 m left). A refuge with no such target is not admissible (in-lane stop instead). Selection also
    # keeps departure_refinement_m for Goal Planner's forward goal refinement; a refined goal is accepted only
    # with departure_length_m left (native_bridge.modified_goal_owned). The same length (+ refinement) must also
    # remain along the route between the target and the MISSION GOAL: the return ends on the lane before the goal
    # (planning simulator 2026-12-29, run P7: Start Planner found no pull-out with the goal 33 m ahead of the
    # refuge). 0 = off (earlier behaviour).
    departure_length_m: float = 0.
    departure_refinement_m: float = 5.

    def __post_init__(self):
        for key in LIST_FIELDS:
            value = getattr(self, key)
            if isinstance(value, str) or not all(isinstance(v, str) and v for v in value):
                raise ValueError(key+' must be a list of non-empty strings')
            object.__setattr__(self, key, tuple(value))
        if set(self.allowed_boundary_types) & set(self.rejected_boundary_types):
            raise ValueError('a boundary type cannot be both allowed and rejected')
        if not self.allowed_boundary_types or not self.allowed_boundary_subtypes:
            raise ValueError('allowed boundary type and subtype lists must not be empty')
        if set(self.rejected_turn_directions) & {'straight', ''}:
            raise ValueError('straight (or untagged) lanelets cannot be rejected by turn_direction')
        for key in ('departure_length_m', 'departure_refinement_m'):
            value = getattr(self, key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(key+' must be finite and >= 0')
        if self.target_distance_policy not in TARGET_DISTANCE_POLICIES:
            raise ValueError('target_distance_policy must be one of '+', '.join(TARGET_DISTANCE_POLICIES))
        if not (isinstance(self.approach_speed_mps, (int, float)) and math.isfinite(self.approach_speed_mps)
                and self.approach_speed_mps >= 0):
            raise ValueError('approach_speed_mps must be finite and >= 0 (0 = current speed)')
        if any(not math.isfinite(v) or v <= 0 for k, v in self.__dict__.items()
               if k not in ('target_position_fraction', 'target_distance_policy', 'approach_speed_mps',
                            'departure_length_m', 'departure_refinement_m')
               and k not in LIST_FIELDS):
            raise ValueError('shoulder screening parameters must be finite and positive')
        if not (math.isfinite(self.target_position_fraction) and 0 <= self.target_position_fraction <= 1):
            raise ValueError('target_position_fraction must lie in [0, 1]')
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
    # Goal Planner may move the requested goal up to this far forward (read
    # only; used to place the request so that any such move stays admissible).
    forward = planner['goal_search'].get('forward_goal_search_length')
    if isinstance(forward, (int, float)) and math.isfinite(forward) and forward > 0:
        result['goal_search_forward'] = float(forward)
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


def boxed_edges(polygon):
    """Closed-polygon edges with their bounding boxes, for edges_cross."""
    return [(a, b, (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1])))
            for a, b in edges(polygon)]


def edges_cross(polygon, other_edges, tolerance=1e-6):
    """any(intersects(...)) over polygon's edges x other_edges (from boxed_edges).

    intersects() can only be true for segments whose bounding boxes overlap
    (its touching case is limited to 1e-9), so pairs whose boxes are further
    apart than tolerance are skipped without changing the result."""
    for a, b in edges(polygon):
        x0, y0, x1, y1 = min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1])
        for c, d, (u0, v0, u1, v1) in other_edges:
            if u0 > x1+tolerance or x0 > u1+tolerance or v0 > y1+tolerance or y0 > v1+tolerance:
                continue
            if intersects(a, b, c, d):
                return True
    return False


def overlaps(a, b):
    return (any(in_polygon(a, *p) for p in b) or any(in_polygon(b, *p) for p in a) or
            any(intersects(p,q,r,s) for p,q in edges(a) for r,s in edges(b)))


def envelope(x, y, yaw, limits, margin, road_side_margin=None):
    """Vehicle rectangle plus margin. road_side_margin, when given, replaces the
    margin on the side facing the road (left for right-side parking, right for
    left-side parking); front, rear and the outer side keep margin."""
    front = max(limits['front'], limits['length']-limits['rear']) + margin
    rear = limits['rear'] + margin
    left = right = limits['width']/2 + margin
    if road_side_margin is not None:
        # Never larger than the general margin: it can only relax the road side.
        road = limits['width']/2 + min(road_side_margin, margin)
        if limits.get('parking_policy', 'right_side') == 'left_side':
            right = road
        else:
            left = road
    return [[x+u*math.cos(yaw)-v*math.sin(yaw), y+u*math.sin(yaw)+v*math.cos(yaw)]
            for u,v in ((front,left),(front,-right),(-rear,-right),(-rear,left))]


def geometry_status(evaluated=False, reasons=()):
    return dict(geometry_evaluated=evaluated, geometry_suitable=False,
                geometry_target=None, geometry_rejection_reasons=list(reasons))


class ShoulderSearch:
    def __init__(self, snapshot, config=SearchConfig()):
        apply_map_rules(snapshot, config)
        self.geometry = RoadGeometry(snapshot)
        self.snapshot, self.config = snapshot, config
        self._map_context = {}
        self.shoulders = {int(k): v for k,v in snapshot.get('shoulders', {}).items()}
        for lane in self.shoulders.values():
            for key in ('center', 'polygon', 'left', 'right'):
                if len(lane[key]) < (3 if key == 'polygon' else 2) or any(
                        len(p) != 2 or not all(math.isfinite(v) for v in p) for p in lane[key]):
                    raise ValueError('invalid shoulder geometry')
        for polygon in snapshot.get('crosswalks', []):
            if len(polygon) < 3 or any(not all(math.isfinite(v) for v in p) for p in polygon):
                raise ValueError('invalid crosswalk geometry')

    def map_context(self, shoulder_id):
        """Intersection features and road lanelets that can reach footprints in
        this shoulder (cached: the map snapshot and config are fixed)."""
        if shoulder_id not in self._map_context:
            polygon = self.shoulders[shoulder_id]['polygon']
            self._map_context[shoulder_id] = (*nearby_map_context(
                polygon, self.snapshot.get('intersection_features', []),
                self.geometry.lanes, self.config.intersection_clearance_m), boxed_edges(polygon))
        return self._map_context[shoulder_id]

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
        available = available_time(motion, ego[3], limits['velocity'])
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
        # Route distance from the ego to the mission goal (departure rule: the return must fit before it).
        goal_route_distance, acc = None, offset
        for ident in remaining:
            road = self.geometry.lanes[ident]
            if ident == route_ids[-1]:
                goal_route_distance = acc + project(road['center'], *goal)['station']
                break
            acc += project(road['center'], *ego[:2])['length']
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
                           estimated_required_time_s=None, available_time_s=available,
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
                for lane in (road, shoulder):
                    if lane.get('intersection'):
                        # Raw-field snapshots carry the specific rule; older ones only the flag.
                        reason = lane.get('intersection_reason') or 'intersection_or_turn_lane'
                        if reason not in reasons:
                            reasons.append(reason)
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
                    specific = road.get('right_shoulder_boundary_reasons', {}).get(str(shoulder_id))
                    reasons.append(specific or ('shoulder_crossing_prohibited' if permission is False else
                                                'shoulder_crossing_permission_unknown'))
                # Distance-only admission: a confirmed SRM inside the trigger radius
                # is enough. Ambulance speed, heading and closing are not required;
                # relative motion is diagnostic only (and timing below likewise).
                ambulance_distance = motion.get('distance_m')
                if ambulance_distance is None or not math.isfinite(ambulance_distance) or ambulance_distance < 0:
                    reasons.append('ambulance_distance_invalid')
                elif ambulance_distance <= self.config.minimum_ambulance_distance_m:
                    reasons.append('ambulance_within_minimum_distance')
                length = project(shoulder['center'], *ego[:2])['length']
                row['usable_centerline_length_m'] = length
                if length < limits['length']+2*self.config.boundary_margin_m:
                    reasons.append('insufficient_shoulder_length')
                    if diagnostic:
                        geometry_reasons.append('insufficient_shoulder_length')
                # Nearby shoulders only: route distance to the start of the usable
                # segment (the first station a full footprint could occupy).
                usable_start = point_at(shoulder['center'], limits['rear']+self.config.boundary_margin_m)
                start_distance = max(0., offset+project(road['center'], *usable_start[:2])['station'])
                row['usable_start_route_distance_m'] = round(start_distance, 2)
                if start_distance > self.config.max_shoulder_distance_m:
                    reasons.append('too_far')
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
                near_samples = crossed_samples = 0
                nearest_conflict = crossed_by = None
                features, nearby_roads, shoulder_edges = self.map_context(shoulder_id)
                fits = []
                departure_needed = (self.config.departure_length_m + self.config.departure_refinement_m
                                    if self.config.departure_length_m > 0 else 0.)
                departure_short = 0
                while station <= end_station:
                    x,y,yaw = point_at(shoulder['center'], station)
                    remaining_after = length - station
                    station += self.config.sample_interval_m
                    if departure_needed and remaining_after < departure_needed:
                        departure_short += 1
                        continue
                    rp = project(road['center'],x,y)
                    distance = offset+rp['station']
                    if (departure_needed and goal_route_distance is not None
                            and goal_route_distance-distance < departure_needed):
                        departure_short += 1      # the return would not fit before the mission goal
                        continue
                    if not 0 <= distance <= self.config.search_distance_m or rp['station'] > goal_station:
                        continue
                    if abs(math.remainder(yaw-rp['yaw'], 2*math.pi)) > self.config.heading_tolerance_rad:
                        continue
                    footprint = envelope(x,y,yaw,limits,self.config.boundary_margin_m,
                                         self.config.road_side_margin_m)
                    footprint_tested += 1
                    if not all(in_polygon(shoulder['polygon'],*p) for p in footprint) or edges_cross(
                            footprint, shoulder_edges):
                        continue
                    # Intersection proximity and side roads/driveways crossing the
                    # shoulder are judged per footprint, not per shoulder.
                    conflict = intersection_conflict(footprint, features, self.config.intersection_clearance_m)
                    if conflict:
                        near_samples += 1
                        nearest_conflict = min(nearest_conflict or conflict, conflict, key=lambda c: c[1])
                        continue
                    crossing = crossing_road(footprint, nearby_roads, ident)
                    if crossing is not None:
                        crossed_samples += 1
                        crossed_by = crossed_by or crossing
                        continue
                    found_fit = True
                    # The ego drives to the target at the pull-over speed; a slower
                    # ego first accelerates to it (bounded by the deceleration limit).
                    speed = (self.config.approach_speed_mps if self.config.approach_speed_mps > 0
                             else max(ego[3], limits['velocity']))
                    decel = limits['deceleration']
                    stop_distance = ego[3]**2/(2*decel)
                    required = (distance/speed + max(0., speed-ego[3])/decel +
                                ego[3]/decel +
                                limits['maneuver_length']/limits['velocity'] + self.config.safety_margin_s)
                    if self.config.target_distance_policy == 'goal_planner_request':
                        approach = min(ego[3], speed)
                        minimum_target = (max(0., ego[3]**2-approach**2)/(2*decel)
                                          + 1.2*approach**2/(2*decel) + limits['maneuver_length'])
                    else:
                        minimum_target = limits['prepare_length']
                    timing = dict(route_distance_m=distance, required_time_s=required,
                                  available_time_s=available,
                                  stationary_ego_conflict_time_s=motion.get('conflict_time_s'),
                                  safety_margin_s=self.config.safety_margin_s, ego_speed_mps=ego[3],
                                  screening_speed_mps=speed, stop_distance_m=stop_distance,
                                  prepare_length_m=limits['prepare_length'],
                                  deceleration_mps2=limits['deceleration'],
                                  maneuver_length_m=limits['maneuver_length'],
                                  pull_over_velocity_mps=limits['velocity'],
                                  target_distance_policy=self.config.target_distance_policy,
                                  minimum_target_distance_m=round(minimum_target, 2),
                                  approach_speed_mps=self.config.approach_speed_mps)
                    if distance < max(stop_distance, minimum_target):
                        record(safety, 'pre_arrival_timing', 'REJECT',
                               'Evaluated target lacks stopping/preparation distance', timing)
                        continue
                    if diagnostic and not geometry_reasons and not row['geometry_suitable']:
                        row.update(geometry_suitable=True, geometry_target=dict(x=x,y=y,yaw=yaw))
                    fits.append((x, y, yaw, distance, required, timing, footprint_tested))
                if fits:
                    # Goal Planner moves the requested goal forward as the ego
                    # approaches, up to forward_goal_search_length (35.4 m seen live,
                    # into the tapered shoulder end, 2026-11-16). Request the farthest
                    # admissible pose from which that whole forward window still ends
                    # at an admissible pose. If the shoulder is too short for this,
                    # or the window is unknown, select by target_position_fraction.
                    window = limits.get('goal_search_forward')
                    contained = ([i for i, fit in enumerate(fits) if fit[3] <= fits[-1][3]-window]
                                 if window else [])
                    nearest = self.config.target_distance_policy == 'goal_planner_request'
                    if contained:
                        # Nearest (goal_planner_request) or farthest admissible pose
                        # whose forward window stays admissible.
                        index, rule = ((contained[0], 'nearest_goal_planner_forward_window') if nearest
                                       else (contained[-1], 'goal_planner_forward_window'))
                    else:
                        index = min(len(fits)-1, max(0, round(self.config.target_position_fraction*(len(fits)-1))))
                        rule = 'target_position_fraction'
                    x, y, yaw, distance, required, timing, tested = fits[index]
                    timing.update(admissible_target_count=len(fits), selected_target_index=index,
                                  target_selection_rule=rule, goal_search_forward_m=window,
                                  last_admissible_route_distance_m=fits[-1][3],
                                  target_position_fraction=self.config.target_position_fraction)
                    record(safety, 'full_footprint', 'OK' if self.config.boundary_margin_m >= .30 else 'BLOCKED',
                           'Full asymmetric footprint fits at an evaluated shoulder pose' if self.config.boundary_margin_m >= .30 else
                           'Actual screen used less than the required 0.30 m margin',
                           dict(margin_m=self.config.boundary_margin_m, required_margin_m=.30,
                                road_side_margin_m=self.config.road_side_margin_m,
                                vehicle_limits=limits, target=dict(x=x,y=y,yaw=yaw),
                                samples_checked=tested))
                    # Only geometry/permission/distance reasons and the stopping/
                    # preparation distance above admit a candidate. The ambulance
                    # catch-up comparison is diagnostic only: it never gates.
                    timing['ambulance_timing'] = ('not_evaluable' if available is None else
                                                  'insufficient' if required >= available else 'sufficient')
                    record(safety, 'pre_arrival_timing', 'BLOCKED' if reasons else 'OK',
                           'Earlier rejection prevents the timing comparison: '+', '.join(reasons) if reasons else
                           'Stopping/preparation distance holds; ambulance catch-up timing is diagnostic only ('
                           + timing['ambulance_timing']+')', timing)
                    if not reasons:
                        row.update(accepted=True, target=dict(x=x,y=y,yaw=yaw),
                                   route_distance_m=distance, estimated_required_time_s=required)
                elif found_fit:
                    record(safety, 'full_footprint', 'OK' if self.config.boundary_margin_m >= .30 else 'BLOCKED',
                           'Full asymmetric footprint fits at an evaluated shoulder pose' if self.config.boundary_margin_m >= .30 else
                           'Actual screen used less than the required 0.30 m margin',
                           dict(margin_m=self.config.boundary_margin_m, required_margin_m=.30,
                                road_side_margin_m=self.config.road_side_margin_m,
                                vehicle_limits=limits, samples_checked=footprint_tested))
                if departure_needed:
                    row.update(departure_length_m=self.config.departure_length_m,
                               departure_refinement_m=self.config.departure_refinement_m,
                               departure_rejected_samples=departure_short)
                if diagnostic and not geometry_reasons and not row['geometry_suitable']:
                    geometry_reasons.append('insufficient_prepare_distance' if found_fit else
                                            'no_forward_target_fits_vehicle_envelope')
                if footprint_tested and not found_fit:
                    record(safety, 'full_footprint', 'REJECT', 'No evaluated full-vehicle footprint fits the shoulder',
                           dict(samples_checked=footprint_tested, margin_m=self.config.boundary_margin_m,
                                required_margin_m=.30, vehicle_limits=limits))
                row.update(intersection_clearance_m=self.config.intersection_clearance_m,
                           samples_near_intersection=near_samples, samples_crossed_by_road=crossed_samples,
                           nearest_intersection_feature=None if nearest_conflict is None else
                           dict(kind=nearest_conflict[0], distance_m=round(nearest_conflict[1], 2)),
                           crossing_road_lanelet_id=crossed_by)
                if not row['accepted'] and not reasons:
                    if not found_fit and near_samples:
                        reasons.append('near_intersection')
                    if not found_fit and crossed_samples:
                        reasons.append('shoulder_crossed_by_road_lanelet')
                    if not reasons and departure_short and not found_fit:
                        reasons.append('insufficient_departure_length')
                    if not reasons:
                        reasons.append('insufficient_time_or_prepare_distance' if found_fit else
                                       'no_forward_target_fits_vehicle_envelope')
                    if diagnostic and not row['geometry_suitable']:
                        for reason in ('near_intersection', 'shoulder_crossed_by_road_lanelet'):
                            if reason in reasons and reason not in geometry_reasons:
                                geometry_reasons.append(reason)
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


def _upstream_reach(distance):
    """Route arc allowed behind the ego for an ambulance at this straight-line distance."""
    return 1.2*distance+5.


def _upstream_offsets(g, roads, ego_station, distance):
    """Route stations for mapped lanelets leading into the route start.

    The route begins at the ego's start pose, so an ambulance behind it is on
    lanelets the route does not list. Walk predecessors of the first route
    lanelet, and of its same-direction adjacent lanelets, back to the reach that
    the straight-line distance allows. A lanelet reached by paths of different
    length is returned as conflicting. Returns ({lanelet: start_offset}, conflicting).
    """
    if not math.isfinite(distance) or distance < 0:
        return {}, set()
    reach = _upstream_reach(distance)
    predecessors = {}
    for ident, lane in g.lanes.items():
        for nxt in lane['following']:
            predecessors.setdefault(nxt, []).append(ident)
    first = roads[0]
    first_center = g.lanes[first]['center']
    first_yaw = math.atan2(first_center[1][1]-first_center[0][1], first_center[1][0]-first_center[0][0])
    seeds = [(first, 0.)]
    for ident in g.lanes[first].get('adjacent', []):
        center = g.lanes.get(ident, {}).get('center')
        if not center or len(center) < 2:
            continue
        yaw = math.atan2(center[1][1]-center[0][1], center[1][0]-center[0][0])
        if abs(math.remainder(yaw-first_yaw, 2*math.pi)) < math.pi/4:
            seeds.append((ident, project(first_center, *center[0])['station']))
    route = set(roads)
    offsets, conflicting = {}, set()
    stack = list(seeds)
    while stack:
        lane_id, lane_start = stack.pop()
        if ego_station-lane_start > reach:
            continue
        for previous in predecessors.get(lane_id, []):
            if previous in route or previous not in g.lanes:
                continue
            length = project(g.lanes[previous]['center'], 0., 0.)['length']
            start = lane_start-length
            if previous in offsets:
                if abs(offsets[previous]-start) > 1.:
                    conflicting.add(previous)
                continue
            offsets[previous] = start
            stack.append((previous, start))
    return offsets, conflicting


def available_time(motion, ego_speed, ego_model_speed):
    """Seconds until the ambulance reaches the ego, with the ego driving on.

    The ego is modelled at ego_model_speed (the pull-over speed: a slow ego is
    the conservative case both for being caught from behind and for reaching the
    refuge). Behind: the gap closes at ambulance speed minus ego speed. Head-on:
    at ambulance speed plus ego speed. Speeds are along the route. Without the
    signed speeds, the stationary-ego conflict time is used unchanged.
    """
    conflict = motion.get('conflict_time_s')
    if conflict is None:
        return None
    values = (motion.get('closing_speed_mps'), motion.get('distance_m'), motion.get('longitudinal_m'),
              ego_speed, ego_model_speed)
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in values) or ego_model_speed <= 0:
        return conflict
    closing, distance, longitudinal = values[:3]
    gap = min(distance, abs(longitudinal))
    along = closing+ego_speed           # ambulance velocity along the route
    if motion.get('approaching_from_behind') is True:
        rate = along-ego_model_speed
    elif motion.get('approaching_from_ahead') is True:
        rate = ego_model_speed-along
    else:
        return None
    # An ambulance slower than the modelled ego never catches it; cap rather
    # than publish infinity.
    return gap/max(rate, .1)


def relative_motion(search, track, ego, ego_yaw, ego_velocity, distance, *, route_ids=None):
    """Fresh SRM motion projected onto ego-connected road geometry, never lane-matched.

    converging is True only for an ambulance inside the ego road corridor that is
    behind, same direction and closing (approaching_from_behind), or ahead,
    opposite direction and closing (approaching_from_ahead).

    Freshness is enforced by EmergencyTracker.estimate(now) and the observation
    gate in the caller. A missing/noisy estimate cannot supply motion evidence.
    """
    result = dict(reliable=False, distance_m=distance if math.isfinite(distance) else None,
                  closing_speed_mps=None, reason='relative_motion_tracking_unavailable',
                  longitudinal_m=None, conflict_time_s=None, approaching_from_behind=False,
                  approaching_from_ahead=False, converging=False, heading_error_rad=None,
                  heading_relation='unknown', receding_ahead=False, receding_behind=False)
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
    upstream, conflicting = {}, set()
    if route_ids is not None:
        upstream, conflicting = _upstream_offsets(g, roads, ego_station, distance)
        offsets.update({ident: value for ident, value in upstream.items() if ident not in conflicting})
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
            if ident in conflicting:
                ambiguous = True       # reached from the route by paths of different length
                continue
            if ident not in offsets:
                competing.append(p)
                continue
            longitudinal = offsets[ident]+p['station']-ego_station
            if ident in upstream and abs(longitudinal) > _upstream_reach(distance):
                # Route arc far longer than the straight line: a road looping back
                # behind the route start is not the road the ego is on.
                ambiguous = True
                continue
            if abs(longitudinal) > search.config.search_distance_m:
                continue
            contains = _road_corridor_contains(g, ident, track.x, track.y, p['yaw'],
                                              search.config.heading_tolerance_rad)
            # Lateral membership of the ego road cross-section is not required:
            # an ambulance alongside the route (e.g. in an oncoming lane) is still
            # referenced to it. Only an indeterminate cross-section is ambiguous.
            if contains is None or lane.get('intersection'):
                ambiguous = True
            else:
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
    # longitudinal_m: ambulance route station minus ego station (negative = behind).
    # closing_speed_mps: ambulance speed along the route tangent minus the ego's,
    # so a behind/same-direction approach closes with a positive value and an
    # ahead/opposite-direction approach closes with a negative value.
    tolerance = search.config.heading_tolerance_rad   # < pi/2: the two cases are exclusive
    same_direction = error < tolerance
    opposite_direction = math.pi-error < tolerance
    behind = longitudinal < 0 and same_direction and closing > 0
    ahead = longitudinal > 0 and opposite_direction and closing < 0
    # After a pass the ambulance is on the far side and the gap grows: ahead and
    # faster in the ego direction, or behind and travelling the opposite way.
    receding_ahead = longitudinal > 0 and same_direction and closing > 0
    receding_behind = longitudinal < 0 and opposite_direction and closing < 0
    result.update(reliable=True, closing_speed_mps=closing, longitudinal_m=longitudinal,
                  heading_error_rad=error, approaching_from_behind=behind,
                  approaching_from_ahead=ahead, converging=behind or ahead,
                  heading_relation=('same_direction' if same_direction else
                                    'opposite_direction' if opposite_direction else 'incompatible'),
                  receding_ahead=receding_ahead, receding_behind=receding_behind,
                  reason=('' if ahead
                          else 'ambulance_heading_incompatible' if not same_direction
                          else 'ambulance_not_behind' if longitudinal >= 0
                          else 'ambulance_not_closing' if closing <= 0 else ''))
    if behind or ahead:
        # Earlier than catching a moving ego or reaching a farther target: conservative budget.
        # Head-on: |closing| includes the ego's own speed, so a target the ego can
        # reach within this time lies before the meeting point.
        gap, rate = min(distance, abs(longitudinal)), max(track.speed, abs(closing))
        if math.isfinite(gap) and math.isfinite(rate) and gap >= 0 and rate > 0:
            result['conflict_time_s'] = gap/rate
    return result


# Stable `relative_motion` object of the status message. Every key is always
# present; a value that was not evaluated is None/False, never omitted.
MOTION_FIELDS = dict(reliable=False, reason='relative_motion_not_evaluated', distance_m=None,
                     longitudinal_m=None, closing_speed_mps=None, heading_error_rad=None,
                     heading_relation='unknown', converging=False,
                     approaching_from_behind=False, approaching_from_ahead=False,
                     receding_ahead=False, receding_behind=False, conflict_time_s=None)


def motion_status(motion):
    """Published form of relative_motion(): fixed keys, JSON-safe values."""
    result = dict(MOTION_FIELDS)
    if isinstance(motion, dict):
        result.update({key: motion[key] for key in MOTION_FIELDS if key in motion})
    return result


def passage_evidence(motion, clearance_radius_m, approach_side):
    """Has the ambulance of this encounter passed the ego and cleared the radius?

    approach_side is the converging side observed for this encounter: 'behind'
    (same direction) or 'ahead' (head-on), or 'unknown' when the request was made
    on distance alone without an established approach direction; then either
    receding direction counts, still beyond the clearance radius. A same-direction ambulance has passed
    when it is ahead, still travelling in the ego direction and pulling away; a
    head-on ambulance has passed when it is behind, still travelling the opposite
    way and moving away. Both need more than the clearance radius of route-relative
    and straight-line separation. converging is never required and must be false.
    Returns dict(passed, direction, reason). Evidence only: it releases nothing.
    """
    def result(passed, direction, reason):
        return dict(passed=passed, direction=direction, reason=reason)
    if not isinstance(motion, dict) or motion.get('reliable') is not True:
        return result(False, None, 'relative_motion_unreliable_or_stale')
    if approach_side not in ('behind', 'ahead', 'unknown'):
        return result(False, None, 'approach_side_not_established_for_encounter')
    values = [motion.get(key) for key in ('longitudinal_m', 'distance_m', 'closing_speed_mps')]
    if (any(type(v) not in (int, float) or not math.isfinite(v) for v in values)
            or type(clearance_radius_m) not in (int, float)
            or not math.isfinite(clearance_radius_m) or clearance_radius_m <= 0):
        return result(False, None, 'passage_inputs_missing_or_nonfinite')
    longitudinal, distance, _ = values
    ahead = motion.get('receding_ahead') is True
    behind = motion.get('receding_behind') is True
    if (motion.get('converging') is not False or motion.get('approaching_from_behind') is True
            or motion.get('approaching_from_ahead') is True):
        return result(False, None, 'ambulance_still_approaching')
    if ahead == behind:
        return result(False, None, 'ambulance_not_moving_away' if not ahead
                      else 'inconsistent_direction_evidence')
    direction = 'same_direction' if ahead else 'head_on'
    if approach_side != 'unknown' and (approach_side == 'behind') != ahead:
        return result(False, direction, 'passage_side_inconsistent_with_approach')
    if (longitudinal > 0) != ahead:
        return result(False, direction, 'inconsistent_direction_evidence')
    if abs(longitudinal) <= clearance_radius_m or distance <= clearance_radius_m:
        return result(False, direction, 'insufficient_separation')
    return result(True, direction, '')
