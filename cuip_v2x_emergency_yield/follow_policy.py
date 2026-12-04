"""Follow / hold-behind velocity limit for an emergency vehicle ahead (pure; case b, b').

Never overtake a responding vehicle ahead and keep ``min_follow_distance_m``
(152.4 m = 500 ft) along the route:

    v_lim = sqrt(max(0, v_a^2 + 2 * a_comf * (s_rel - d_min)))

At comfortable deceleration ``a_comf`` the ego can always slow to the
ambulance's speed ``v_a`` before the gap reaches ``d_min``; for a stopped
ambulance (v_a = 0) the limit reaches 0 at ``d_min`` behind it, which holds the
ego there. When reaching ``v_a`` by ``d_min`` needs more than ``a_comf``, the
limit asks for the planner's limit constraints (``hard``), at most
``max_decel_mps2``.

Closer than ``d_min`` behind a *moving* ambulance (typically right after it
overtook a yielding ego) the kinematic law above drops to 0 although the gap is
opening at ``v_a - v_ego``. There the limit is at least

    v_open = v_a * s_rel / d_min

which is still below ``v_a`` (the gap keeps growing towards ``d_min``, no close
following) and equals ``v_a`` at ``d_min``, so the limit is continuous and never
below ``v_a`` once the gap is at least ``d_min``. A stopped ambulance (v_a = 0)
still holds the ego at ``d_min``.

The limit applies while ``s_rel <= release_distance_m`` and is removed beyond
``release_distance_m + hysteresis_m``.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class FollowConfig:
    min_follow_distance_m: float = 152.4
    hysteresis_m: float = 20.
    comfort_decel_mps2: float = 1.
    max_decel_mps2: float = 2.5
    release_distance_m: float = 300.
    min_speed_mps: float = .5

    def __post_init__(self):
        for name, value in self.__dict__.items():
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(f'follow parameter {name} must be finite and non-negative')
        if self.comfort_decel_mps2 <= 0 or self.max_decel_mps2 < self.comfort_decel_mps2:
            raise ValueError('follow decelerations must satisfy 0 < comfort <= max')
        if self.release_distance_m < self.min_follow_distance_m:
            raise ValueError('follow.release_distance_m must not be below min_follow_distance_m')


@dataclass(frozen=True)
class FollowLimit:
    limit: float            # m/s
    required_decel: float   # m/s^2 to reach v_a by d_min at the current speed
    hard: bool              # required_decel > comfort: use the limit constraints
    exceeds_max: bool       # required_decel > max_decel_mps2 (flag only)


def follow_limit(s_rel, v_ambulance, ego_speed, config=FollowConfig()):
    """Limit for an ambulance ``s_rel`` metres ahead moving at ``v_ambulance``
    along the route (negative values count as 0)."""
    v_a = max(0., v_ambulance) if math.isfinite(v_ambulance) else 0.
    gap = s_rel-config.min_follow_distance_m
    v = math.sqrt(max(0., v_a*v_a+2*config.comfort_decel_mps2*gap))
    if gap < 0. and config.min_follow_distance_m > 0.:
        v = max(v, v_a*max(0., s_rel)/config.min_follow_distance_m)
    if v < config.min_speed_mps:
        v = 0.
    ego = max(0., ego_speed)
    if ego <= v_a:
        required = 0.
    elif gap <= .1:
        required = math.inf
    else:
        required = (ego*ego-v_a*v_a)/(2*gap)
    return FollowLimit(v, required, required > config.comfort_decel_mps2+1e-6,
                       required > config.max_decel_mps2)


class FollowBand:
    """Per-track on/off band of the follow limit (release distance + hysteresis)."""

    def __init__(self, config=FollowConfig()):
        self.c = config
        self.active = False

    def step(self, s_rel):
        if s_rel <= self.c.release_distance_m:
            self.active = True
        elif s_rel > self.c.release_distance_m+self.c.hysteresis_m:
            self.active = False
        return self.active
