from types import SimpleNamespace
from dataclasses import replace

import pytest

from cuip_v2x_emergency_yield.ev_pullover import (
    PulloverConfig,
    decision_time_to_critical
)
from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin


@pytest.mark.parametrize("enabled,station,expected", [
    (False, 4026531841, 700/15),
    (True, 4026531841, 47.5),
    (True, 19, 700/15),
])
def test_timing_model_selection(enabled, station, expected):
    config = replace(
        PulloverConfig(),
        experimental_predicted_timing=enabled
    )

    entry = SimpleNamespace(
        station=station,
        cls='BEHIND_APPROACHING',
        facts=SimpleNamespace(
            s_rel=-750.,
            distance=750.,
            v_along=15.,
            ego_speed=5.
        )
    )

    assert decision_time_to_critical(
        entry, config
    ) == pytest.approx(expected)


@pytest.mark.parametrize(
    "domain,local,attested,flag,expected", [
        (180, '1', True,  '1', True),
        (180, '1', False, '1', False),
        (180, '0', True,  '1', False),
        (180, '1', True,  '0', False),
        (128, '1', True,  '1', False),
        (0,   '1', True,  '1', False),
    ]
)
def test_simulator_activation(
        monkeypatch, domain, local, attested, flag, expected):

    monkeypatch.setenv('EV_SIM_DYNAMIC_TIMING', flag)
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', local)

    host = SimpleNamespace(
        context=SimpleNamespace(
            get_domain_id=lambda: domain
        ),
        simulation_clock=False,
        simulation_attested=lambda: attested,
        pullover_config=PulloverConfig()
    )

    config = PulloverNodeMixin.timing_config_for_cycle(host)

    assert config.experimental_predicted_timing == expected
