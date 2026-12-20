"""The vehicle approval VALUE (vehicle_hil_approval.py). The separate, reviewed approval commit changes
exactly two files: vehicle_hil_approval.py and this test (A2_DEPLOYMENT_PLAN.md §1a). On this branch the
profile is not approved."""
from cuip_v2x_emergency_yield import deployment as dep
from cuip_v2x_emergency_yield import vehicle_hil_approval as approval


def test_vehicle_hil_profile_is_not_approved():
    assert approval.VEHICLE_HIL_APPROVED is False
    assert approval.APPROVED_DOMAIN_ID is None
    assert dep.vehicle_hil_approval() == (False, None, '')
