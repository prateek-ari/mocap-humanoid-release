#!/usr/bin/env python3
"""Reconnect the K1's software to the robot cable: the Real K1 page's "Reconnect robot" button.

The K1's programs listen only on the networks that have an address when they start. If the
robot cable had no link at that moment (it links 30-50 s after power-on, and a restart can
bounce it), they never listen on the cable and every check says the robot does not answer,
although ping works (2026-12-03). The fix is to restart the robot's software once the cable
is up. This program does that over SSH and checks the result:

1. reach the robot with this PC's key (``~/.ssh/k1_robot_ed25519``);
2. ``sudo -n systemctl restart booster-daemon`` (the robot goes limp for about a minute);
3. wait until the robot's software listens on 192.168.10.102 again; if it starts without
   the cable (the link bounced), restart once more (at most 3 tries).

Robot setup this needs (once, by an engineer; see docs/k1-bringup-runbook.md): the key in
``booster``'s ``authorized_keys``, ``/etc/sudoers.d/mocap-reconnect`` allowing only that
restart without a password, and ``/usr/local/sbin/mocap-wait-cable`` before booster-daemon.

Prints ``@@K1GUI`` check lines for the page; ``REFUSED: ...`` and exit 2 when it fails.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
from typing import Callable

MARK = "@@K1GUI "
ROBOT_USER = "booster"
CABLE_IP = "192.168.10.102"
KEY = Path.home() / ".ssh" / "k1_robot_ed25519"
TRIES = 3
#: Restart start to "listening": pre_boot + the cable wait (<= 60 s) + the programs' start.
WAIT_S = 150.0
#: The software runs this long without listening on the cable: that start missed it.
MISSED_AFTER_S = 40.0
POLL_S = 3.0
#: One remote probe: the software's state, its age in seconds, and its sockets on the cable.
PROBE = ("echo $(systemctl is-active booster-daemon) "
         "$(( $(cut -d. -f1 /proc/uptime) - $(systemctl show booster-daemon "
         "-p ActiveEnterTimestampMonotonic --value) / 1000000 )) "
         "$(ss -Huan | grep -c ' " + CABLE_IP.replace(".", r"\.") + ":')")
RESTART = "setsid nohup sudo -n systemctl restart booster-daemon >/dev/null 2>&1 < /dev/null &"

Runner = Callable[[str, float], "subprocess.CompletedProcess[str]"]


def report(key: str, ok: bool | None, text: str) -> None:
    print(MARK + json.dumps({"event": "checks", "items": [{"key": key, "ok": ok, "text": text}]}),
          flush=True)


def ssh_runner(robot: str, key: Path) -> Runner:
    def run(command: str, timeout: float) -> "subprocess.CompletedProcess[str]":
        return subprocess.run(
            ["ssh", "-i", str(key), "-o", "IdentitiesOnly=yes", "-o", "BatchMode=yes",
             "-o", "ConnectTimeout=5", "-o", "StrictHostKeyChecking=accept-new",
             f"{ROBOT_USER}@{robot}", command],
            capture_output=True, text=True, timeout=timeout, check=False)
    return run


def probe(run: Runner) -> tuple[str, float, int] | None:
    """(state, seconds since it started, sockets on the cable), or None when unreachable."""
    try:
        out = run(PROBE, 15.0)
    except subprocess.TimeoutExpired:
        return None
    fields = out.stdout.split()
    if out.returncode != 0 or len(fields) != 3:
        return None
    try:
        return fields[0], float(fields[1]), int(fields[2])
    except ValueError:
        return None


def reconnect(run: Runner, *, clock: Callable[[], float] = time.monotonic,
              sleep: Callable[[float], None] = time.sleep) -> tuple[bool, str]:
    """Restart until the robot's software listens on the cable; (ok, message for the page)."""
    first = probe(run)
    if first is None:
        return False, ("this laptop cannot log in to the robot over the cable. Check that the cable "
                       "is in at both ends and the robot is switched on, wait 1 minute, then press "
                       "Reconnect robot again. If it repeats, the robot needs its one-time setup "
                       "(engineer: docs/k1-bringup-runbook.md, 'Reconnect robot').")
    for attempt in range(1, TRIES + 1):
        report("reconnect", None, f"restarting the robot's software (try {attempt} of {TRIES}); "
                                  "the robot is limp for about a minute")
        try:
            sent = run(RESTART, 20.0)
        except subprocess.TimeoutExpired:
            sent = None
        if sent is not None and sent.returncode != 0:
            return False, ("the robot refused the restart (sudo rule missing?): the robot needs its "
                           "one-time setup (engineer: docs/k1-bringup-runbook.md, 'Reconnect robot').")
        started = clock()
        sleep(10.0)  # let the old software stop before reading the state
        while clock() - started < WAIT_S:
            state = probe(run)
            if state is not None:
                active, age, sockets = state
                if active == "active" and sockets > 0:
                    sleep(10.0)  # the remaining programs start a few seconds later
                    return True, f"the robot's software listens on the cable again ({sockets} connections)"
                if active == "active" and age >= MISSED_AFTER_S:
                    print(f"try {attempt}: the software started without the cable "
                          f"(running {age:.0f} s, 0 connections)", flush=True)
                    break
            sleep(POLL_S)
        else:
            print(f"try {attempt}: no answer from the robot for {WAIT_S:.0f} s", flush=True)
    return False, ("the robot's software did not connect to the cable after "
                   f"{TRIES} restarts. Check the cable at both ends (a loose plug), then press "
                   "Reconnect robot again.")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--robot", default=CABLE_IP)
    parser.add_argument("--key", type=Path, default=KEY)
    parser.add_argument("--practice", action="store_true", help="the practice robot: nothing to do")
    args = parser.parse_args(argv)
    report("reconnect", None, "reconnecting the robot...")
    if args.practice:
        ok, message = True, "practice robot: nothing to reconnect"
    elif not args.key.is_file():
        ok, message = False, (f"this laptop has no robot key ({args.key}): the robot needs its "
                              "one-time setup (engineer: docs/k1-bringup-runbook.md, 'Reconnect robot').")
    else:
        ok, message = reconnect(ssh_runner(args.robot, args.key))
    report("reconnect", ok, message[0].upper() + message[1:])
    if not ok:
        print(f"REFUSED: {message}", flush=True)
        return 2
    print(f"Reconnected: {message}. Press Check robot.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
