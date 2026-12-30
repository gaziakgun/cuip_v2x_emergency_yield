#!/usr/bin/env python3
"""H3 run analysis: tools/h2b_run_analysis.py with the H3 thresholds (--profile vehicle_hil_h3 by default).

  python3 h3_run_analysis.py <bag_dir> [--json out.json] [--plot out_dir]

PASS per run (H3_SESSION_COMMANDS.md, in-lane yield at 6 m/s): decel onset <= 2.0 s after gate 0; stopped within
30 m of the stop request (~15 m braking at 6 m/s + latency); no motion > 0.2 m while held (the hold ends at the
takeover, at the removal of our gate source -- R1 or the automatic release -- or at the run end). Measurement only:
a run that reproduces a hazard is a FAIL, never a safety acceptance. Same measures and exit status as
h2b_run_analysis.py (see its --help).
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from h2b_run_analysis import main  # noqa: E402

if __name__ == '__main__':
    sys.exit(main(default_profile='vehicle_hil_h3'))
