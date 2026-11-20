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
