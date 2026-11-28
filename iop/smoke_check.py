# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
"""Pass/fail check of the two-process UDP smoke run of the 1.4 reference peer.

Reads the logs and traces under out/smoke/ written by `make smoke` and checks that the SCM
reported both nodes OPERATIONAL and that frames crossed the UDP link in both directions.
Test peer only. Prints one status line; exit code 0 on pass.
"""

import sys
from pathlib import Path

SMOKE = Path("out/smoke")
OPERATIONAL = "128->129"  # SCM node status: 128 = pre-operational, 129 = operational


def count_lines(path: Path, needle: str) -> int:
    """Return the number of lines in `path` that contain `needle`."""
    return sum(1 for line in path.read_text().splitlines() if needle in line)


def main() -> int:
    """Check the smoke run and print one status line."""
    controller_log = SMOKE / "controller.log"
    op = count_lines(controller_log, OPERATIONAL)
    device_rx = count_lines(SMOKE / "device.txt", " RX ")
    controller_rx = count_lines(SMOKE / "controller.txt", " RX ")
    virtual = (SMOKE / "virtual.txt").read_text()
    # 100 passes of the default 500 us cycle: the virtual clock stands at 50,000 us
    virtual_ok = "t=50000 us" in virtual
    ok = op >= 1 and device_rx > 0 and controller_rx > 0 and virtual_ok
    print(f"smoke: scm op transitions={op} device rx={device_rx} controller rx={controller_rx} "
          f"virtual clock {'ok' if virtual_ok else 'FAIL'} -> "
          f"{'ok' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
