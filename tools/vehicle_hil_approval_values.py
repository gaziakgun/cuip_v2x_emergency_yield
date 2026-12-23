#!/usr/bin/env python3
"""Print the values for the vehicle HIL approval file of one profile, computed on THIS host (read-only).

--profile vehicle_hil_stop_only (default; stage 'H2') or vehicle_hil_h2b (stage 'H2b'): each profile accepts
only its own stage, so the suggested APPROVED_STAGE and the --check rules follow the profile.
Run it on the approved host, in the same shell environment the session uses (the one that runs
Autoware). It reads the hostname, /etc/machine-id and the environment, and computes the two hashes
with deployment.py's own functions, so the hashes are exactly the ones the start check compares.
It starts no ROS node, joins no DDS domain and writes nothing.

  python3 -I tools/vehicle_hil_approval_values.py            # values + a suggested approval file
  python3 -I tools/vehicle_hil_approval_values.py --check    # also: would an approved start pass here?
  python3 -I tools/vehicle_hil_approval_values.py --check --profile vehicle_hil_h2b     # the H2b session

From a checkout or a `git archive` of the reviewed commit, or, after installation, as
`ros2 run cuip_v2x_emergency_yield vehicle_hil_approval_values.py`.
"""
import argparse
import os
import sys


def _load_package():
    """Prefer the package next to this file (a checkout or archive), else the installed package."""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if os.path.isfile(os.path.join(root, 'cuip_v2x_emergency_yield', 'deployment.py')):
        sys.path.insert(0, root)
    from cuip_v2x_emergency_yield import deployment
    return deployment


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--profile', default='vehicle_hil_stop_only',
                        choices=('vehicle_hil_stop_only', 'vehicle_hil_h2b'),
                        help='the approved-mode profile: vehicle_hil_stop_only (stage H2, default) or '
                             'vehicle_hil_h2b (stage H2b); each accepts only its own stage')
    parser.add_argument('--check', action='store_true',
                        help="also run the selected profile's approved-mode rules against the installed "
                             'approval file')
    parser.add_argument('--until', default='YYYY-MM-DD', help='APPROVED_UNTIL to print in the suggestion')
    o = parser.parse_args(argv)
    dep = _load_package()
    env = os.environ
    stage = dep.VEHICLE_HIL_STAGES[o.profile]
    print(f'deployment.py used:          {dep.__file__}')
    print(f'profile:                     {o.profile} (accepts only APPROVED_STAGE {stage!r})')
    host = dep._read_hostname()
    try:
        machine = dep.machine_id_sha256(dep._read_machine_id())
    except OSError as exc:
        machine = f'<{dep.MACHINE_ID_PATH} unreadable: {exc}>'
    uri = env.get('CYCLONEDDS_URI', '')
    print(f'hostname:                    {host}')
    print(f'machine-id sha256:           {machine}')
    print(f'ROS_DOMAIN_ID:               {env.get("ROS_DOMAIN_ID", "<unset>")}')
    print(f'ROS_LOCALHOST_ONLY:          {env.get("ROS_LOCALHOST_ONLY", "<unset>")}')
    print(f'RMW_IMPLEMENTATION:          {env.get("RMW_IMPLEMENTATION", "<unset>")}')
    print(f'FASTRTPS_DEFAULT_PROFILES_FILE: {env.get("FASTRTPS_DEFAULT_PROFILES_FILE", "<unset>")}')
    if not uri.strip():
        cyclone = '<CYCLONEDDS_URI unset or empty>'
    elif not uri.strip().startswith('<'):
        cyclone = f'<CYCLONEDDS_URI is not inline XML: {uri.strip()[:60]!r}>'
    else:
        cyclone = dep.cyclonedds_sha256(uri)
        print(f'CYCLONEDDS_URI normalized:   {dep.normalize_cyclonedds_xml(uri)}')
        if cyclone == dep.cyclonedds_sha256(dep.XM1_CYCLONEDDS_REFERENCE):
            print('                             (equals the XM1 reference reported 2026-12-19)')
    print(f'CYCLONEDDS_URI sha256:       {cyclone}')
    print(f'UTC date now:                {dep._utc_today()}')
    domain = env.get('ROS_DOMAIN_ID', '')
    print(f'\nSuggested vehicle_hil_approval.py for the {o.profile} approval commit (check every value before '
          'signing):')
    print('VEHICLE_HIL_APPROVED = True')
    print(f'APPROVED_DOMAIN_ID = {int(domain) if domain.isdigit() else None}')
    print(f'APPROVED_STAGE = {stage!r}')
    print(f'APPROVED_UNTIL = {o.until!r}')
    print(f'APPROVED_HOSTNAME = {host!r}')
    for name, value in (('APPROVED_MACHINE_ID_SHA256', machine), ('APPROVED_CYCLONEDDS_SHA256', cyclone)):
        print(f'{name} = {value!r}' if dep._sha256_hex(value) else f'{name} = None  # not available: {value}')
    if o.check:
        approved, _, problem = dep.vehicle_hil_approval()
        if not approved:
            print(f'\n--check: the installed approval file is NOT approved ({problem or "VEHICLE_HIL_APPROVED False"});'
                  ' an approved start would be refused.')
            return 1
        text = dep.vehicle_hil_approved_refusal(env, profile=o.profile)
        for warning in dep.vehicle_hil_approval_warnings(env):
            print(f'\n--check WARNING: {warning}')
        print(f'\n--check ({o.profile}): ' + (text if text else 'all approved-mode rules pass in this environment'))
        return 1 if text else 0
    return 0


if __name__ == '__main__':
    sys.exit(main())
