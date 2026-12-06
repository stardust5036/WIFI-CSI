"""Run simulate_broadcaster.py with its device clock offset by TS_OFFSET_S.

Two broadcaster processes have to look like one firmware that changed its mind about
its rate: the second one's timestamps must continue the first one's, or the monitor
sees the clock go backwards and the rate window it tunes on becomes meaningless.
"""

import os
import runpy
import sys
import time

offset = float(os.environ.get("TS_OFFSET_S", "0"))
_real_monotonic = time.monotonic
time.monotonic = lambda: _real_monotonic() + offset  # noqa: E731

sys.argv = ["simulate_broadcaster.py"] + sys.argv[1:]
runpy.run_path(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "simulate_broadcaster.py"),
    run_name="__main__",
)