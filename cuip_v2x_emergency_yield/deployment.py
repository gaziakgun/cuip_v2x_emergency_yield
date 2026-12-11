"""Which runtime capabilities native pull-over EXECUTION depends on, and their state.

This is not a configuration surface. An entry becomes True only by a reviewed
source change after the named evidence exists. While any entry is False, a node
that is asked to execute native pull-over on a vehicle clock refuses to start.
The controlled in-lane stop does not depend on any of these.
"""

# (name, satisfied, evidence or the reason it is not satisfied)
NATIVE_EXECUTION_REQUIREMENTS = (
    ('request_scope_verification', True,
     'NativeBridge.request_scope_verified() binds each request to the encounter; offline regression tests'),
    ('direction_independent_passage', True,
     'passage_evidence() recognises same-direction and head-on passage; offline regression tests'),
    ('sparse_path_validation', True,
     'resample_for_validation() validates native paths up to the source gap limit; offline regression tests'),
    ('goal_planner_refuge_entry', False,
     'Autoware Goal Planner has not yet produced a path that ends inside the selected refuge and passes '
     'the 0.30 m full-footprint check on this stack (last result: refined goal left the refuge)'),
    ('start_planner_forward_return', False,
     'Autoware Start Planner has not yet produced a forward-only return path from the refuge; a reverse '
     'path is rejected by the path validator and is not accepted'),
    ('route_restoration_before_arrived', False,
     'restoring the original route requires the route state to stay SET; the pre-arrival stop that '
     'prevents ARRIVED has not been demonstrated with the real stop gate'),
)


def native_execution_blockers():
    """Unsatisfied requirements as (name, reason) pairs."""
    return [(name, reason) for name, satisfied, reason in NATIVE_EXECUTION_REQUIREMENTS if not satisfied]


def native_execution_requested(parameters):
    """True when the configuration asks for real native routing effects."""
    return bool(parameters['native_pull_over.enabled'] and parameters['execute_actions']
                and not parameters['native_pull_over.dry_run']
                and parameters['native_pull_over.route_actions_enabled'])


def startup_refusal(parameters, simulation_clock):
    """Diagnostic text if this configuration must not start, else ''.

    A simulation clock is allowed to execute so that the missing capabilities
    can be validated in simulation; a vehicle clock is not.
    """
    blockers = native_execution_blockers()
    if not native_execution_requested(parameters) or not blockers or simulation_clock:
        return ''
    return ('native pull-over execution is not available on a vehicle: ' +
            '; '.join(f'[{name}] {reason}' for name, reason in blockers) +
            '. Use the in-lane stop profile (native_pull_over.enabled=false), or keep '
            'native_pull_over.dry_run=true / route_actions_enabled=false for observation.')


# Vehicle deployment profiles (2026-12-10 hardening). Each named profile fixes features that
# must be off whatever its YAML says; the node refuses to start otherwise. The authority over
# vehicle interfaces is separate (action_authority.py) and does not depend on these flags.
SIMULATOR_ONLY_FLAGS = ('simulator.rear_yield.enabled',)
# Classifier pull-over mode authorizes route actions per cycle by simulator attestation
# instead of the startup refusal above, so no vehicle profile may enable it.
NO_VEHICLE_PROFILE_FLAGS = ('pullover.enabled',) + SIMULATOR_ONLY_FLAGS
# The first active physical stage is longitudinal only: stop, hold, verified resume.
LONGITUDINAL_ONLY_OFF = ('native_pull_over.enabled', 'pull_over.enabled', 'move_over.enabled',
                         'move_over.lane_change_enabled', 'multilane.enabled',
                         'oncoming.right_bias_enabled')


def deployment_profile_refusal(parameters):
    """Diagnostic text if the named deployment profile's invariants are violated, else ''."""
    profile = parameters.get('deployment_profile', '')
    if profile == '':
        return ''
    on = lambda key: parameters.get(key, False) is not False
    bad = [k for k in NO_VEHICLE_PROFILE_FLAGS if on(k)]
    if profile == 'in_lane_stop':
        bad += [k for k in LONGITUDINAL_ONLY_OFF if on(k)]
    if profile == 'shadow':
        if parameters['execute_actions'] is not False:
            bad.append('execute_actions')
        if on('native_pull_over.enabled') and (not parameters['native_pull_over.dry_run']
                                               or on('native_pull_over.route_actions_enabled')):
            bad += ['native_pull_over.dry_run (must be true)', 'native_pull_over.route_actions_enabled']
    if not bad:
        return ''
    return (f'deployment profile {profile!r} refuses to start: these must be false here: '
            + ', '.join(sorted(set(bad))) + '. Vehicle profiles are reviewed files; do not override them.')
