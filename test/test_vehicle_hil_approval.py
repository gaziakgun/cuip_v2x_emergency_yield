"""The vehicle approval VALUES (vehicle_hil_approval.py). The separate, reviewed approval commit changes
exactly two files: vehicle_hil_approval.py and this test (A2_DEPLOYMENT_PLAN.md §1a). This is the approval
commit for stages H3 and PULLOVER on XM1 (values from tools/vehicle_hil_approval_values.py, run on XM1
2026-12-21; only APPROVED_STAGE changed, 2026-12-29)."""
from cuip_v2x_emergency_yield import deployment as dep
from cuip_v2x_emergency_yield import vehicle_hil_approval as approval

EXPECTED = {
    'VEHICLE_HIL_APPROVED': True,
    'APPROVED_DOMAIN_ID': 5,
    'APPROVED_STAGE': ('H3', 'PULLOVER'),
    'APPROVED_UNTIL': '2027-01-31',
    'APPROVED_HOSTNAME': 'XM1',
    'APPROVED_MACHINE_ID_SHA256': '2c5d61785c381cdd59d2a91631319659a1611f8fc2c4ffad5eacc1a364d1db17',
    'APPROVED_CYCLONEDDS_SHA256': '3a43ae337e37fd121e7bc44dd208ee3500cb4da2022aea3137b7d0c78ce0d665',
}


def test_vehicle_hil_profile_is_approved_for_h3_and_pullover_on_xm1():
    for name, value in EXPECTED.items():
        assert getattr(approval, name) == value, name
        assert type(getattr(approval, name)) is type(value), name
    approved, values, problem = dep.vehicle_hil_approval()
    assert approved is True and problem == ''


def test_the_approval_lists_exactly_the_h3_and_pullover_stages():
    assert dep.approved_stages(approval.APPROVED_STAGE) == ('H3', 'PULLOVER')
