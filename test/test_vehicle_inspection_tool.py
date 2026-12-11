"""The standalone read-only inspection tool (tools/vehicle_inspection) stays as reviewed.

Offline checks only: the tool is never run here. It is not part of the installed package.
"""
import ast
import hashlib
import json
import re
from pathlib import Path

TOOL = Path(__file__).resolve().parents[1]/'tools'/'vehicle_inspection'
SCRIPT = TOOL/'ey_vehicle_inspect.py'


def test_checksums_match_reviewed_files():
    for line in (TOOL/'SHA256SUMS').read_text().splitlines():
        digest, name = line.split()
        assert hashlib.sha256((TOOL/name).read_bytes()).hexdigest() == digest, name


def test_embedded_reference_equals_json_file():
    tree = ast.parse(SCRIPT.read_text())
    embedded = next(ast.literal_eval(node.value) for node in tree.body if isinstance(node, ast.Assign)
                    and getattr(node.targets[0], 'id', '') == 'REFERENCE_INTERFACES')
    assert embedded == json.loads((TOOL/'reference_interfaces.json').read_text())


def test_script_has_no_command_path():
    text = SCRIPT.read_text()
    for forbidden in ('call_async', '.call(', '.set_parameters', '.declare_parameter(',
                      '.declare_parameters(', 'shell=True', 'os.system', 'Popen', 'ActionClient',
                      'send_goal'):
        assert forbidden not in text, forbidden
    assert 'automatically_declare_parameters_from_overrides=False' in text
    # The only publish() is the inert stand-in's no-op; the only subprocess is run_cmd.
    assert re.findall(r'def publish\(self, _msg\):\s*\n\s*pass', text)
    assert text.count('subprocess.run(') == 1
    assert "argv[0] not in ('sudo', 'su', 'ros2', 'sh', 'bash')" in text
    assert "enable_rosout=False, start_parameter_services=False" in text
    assert "raise RuntimeError('read-only inspection: service clients are forbidden')" in text
    assert "raise RuntimeError('read-only inspection: services are forbidden')" in text
    assert "'--no-optional-locks'" in text and 'exist_ok=False' in text
