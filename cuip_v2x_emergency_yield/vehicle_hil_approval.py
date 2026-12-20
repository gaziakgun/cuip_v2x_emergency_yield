# Vehicle approval of the vehicle_hil_stop_only profile (A2_DEPLOYMENT_PLAN.md §1a). DATA ONLY.
# Changed ONLY by the separate, reviewed approval commit, which touches exactly this file and
# test/test_vehicle_hil_approval.py. deployment.py reads these values and fails closed when the module
# is missing or a value has the wrong type. When approved, the profile runs only in the DDS domain
# APPROVED_DOMAIN_ID; while not approved, only in an isolated localhost bench domain.
VEHICLE_HIL_APPROVED = False
APPROVED_DOMAIN_ID = None
