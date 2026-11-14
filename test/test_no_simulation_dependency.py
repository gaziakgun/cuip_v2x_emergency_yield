"""The vehicle package must build, import and default-configure without a simulator."""
from pathlib import Path
import re
import subprocess
import sys

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
SHIPPED = [path for pattern in ('cuip_v2x_emergency_yield/*.py', 'scripts/*', 'src/*', 'launch/*.py',
                                'config/*.yaml', 'CMakeLists.txt', 'package.xml')
           for path in PACKAGE.glob(pattern) if path.is_file()]


def test_shipped_files_do_not_reference_carla():
    assert len(SHIPPED) > 20
    offenders = [str(path.relative_to(PACKAGE)) for path in SHIPPED
                 if re.search(r'carla', path.read_text(), re.IGNORECASE)]
    assert offenders == []


def test_every_module_imports_with_carla_blocked():
    modules = sorted(path.stem for path in (PACKAGE/'cuip_v2x_emergency_yield').glob('*.py')
                     if path.stem != '__init__')
    program = '''
import builtins, importlib, sys
original = builtins.__import__
def guarded(name, *args, **kwargs):
    if name == 'carla' or name.startswith('carla.'):
        raise AssertionError('vehicle package imports CARLA')
    return original(name, *args, **kwargs)
builtins.__import__ = guarded
for module in sys.argv[1:]:
    importlib.import_module('cuip_v2x_emergency_yield.' + module)
assert 'carla' not in sys.modules
'''
    result = subprocess.run([sys.executable, '-c', program, *modules], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


def test_defaults_are_vehicle_safe():
    params = yaml.safe_load((PACKAGE/'config/emergency_yield.yaml').read_text())['/**']['ros__parameters']
    assert params['use_sim_time'] is False
    assert params['execute_actions'] is False
    assert 'projection_mode' not in params
    native = params['native_pull_over']
    assert (native['enabled'], native['dry_run'], native['route_actions_enabled']) == (False, True, False)
    # No developer-machine paths: limits are resolved at launch from installed packages.
    assert not re.search(r'/home/', (PACKAGE/'config/emergency_yield.yaml').read_text())
    launch = (PACKAGE/'launch/emergency_yield.launch.py').read_text()
    assert "DeclareLaunchArgument('use_sim_time', default_value='false')" in launch
    assert "DeclareLaunchArgument('execute_actions', default_value='false')" in launch
