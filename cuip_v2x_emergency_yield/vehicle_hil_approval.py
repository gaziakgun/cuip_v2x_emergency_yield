# Vehicle approval of the vehicle_hil_stop_only profile (A2_DEPLOYMENT_PLAN.md §1a). DATA ONLY: exactly
# these seven literal assignments, in this order (structural test in test_arch_c.py).
# Changed ONLY by the separate, reviewed approval commit, which touches exactly this file and
# test/test_vehicle_hil_approval.py. deployment.py reads these values and fails closed when the module
# is missing, a field is missing, or a value has the wrong type. Approved, every field must be set and
# every approved-mode rule must pass (deployment.vehicle_hil_approved_refusal); while not approved, the
# profile runs only in an isolated localhost bench domain.
# Values for the approval commit: tools/vehicle_hil_approval_values.py, run on the approved host.
VEHICLE_HIL_APPROVED = True
APPROVED_DOMAIN_ID = 5
APPROVED_STAGE = ('H3', 'PULLOVER')
APPROVED_UNTIL = '2027-01-31'
APPROVED_HOSTNAME = 'XM1'
APPROVED_MACHINE_ID_SHA256 = '2c5d61785c381cdd59d2a91631319659a1611f8fc2c4ffad5eacc1a364d1db17'
APPROVED_CYCLONEDDS_SHA256 = '3a43ae337e37fd121e7bc44dd208ee3500cb4da2022aea3137b7d0c78ce0d665'
