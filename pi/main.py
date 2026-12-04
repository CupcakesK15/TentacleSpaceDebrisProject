"""
Bring-up CLI for one tentacle (one Pico).

Run from the pi/ folder with the venv active:

    python main.py                          # real hardware, auto-detect the Pico
    python main.py /dev/serial/by-id/usb-... # real hardware, explicit port
    PICO_PORT=/dev/serial/by-id/... python main.py
    MOCK=1 python main.py                   # software-only, no Pico needed
"""

import glob
import math
import os
import sys
import time

from tentacle_control.pico_interface import PicoInterface, USE_MOCK

HELP = """Commands:
  state                 read curvature / tension / flag / status
  curl <rad> [dir_deg]  curl to total bend <rad>; dir 0/120/240 = toward motor 0/1/2
  retract               return to baseline shape
  trace curl <rad> [dir_deg] | trace retract
                        start the move, then print curvature for 6 s + a summary line
  watch [seconds]       just stream state (no move) and print a summary line (noise check)
  wait                  wait until the current move finishes
  stop                  stop all motors
  baseline              zero the sensors (tentacle must be still and uncurled)
  motor <i> <speed>     run motor i at speed -100..100 (auto-stops after 2 s)
  help                  show this list
  quit                  exit"""


def find_port():
    """Explicit argument > PICO_PORT env var > first /dev/serial/by-id entry."""
    if len(sys.argv) > 1:
        return sys.argv[1]
    if os.environ.get("PICO_PORT"):
        return os.environ["PICO_PORT"]
    found = sorted(glob.glob("/dev/serial/by-id/*"))
    if found:
        return found[0]
    return None


def stream(pico, seconds, verbose):
    """Poll state for `seconds`, then print one summary line (count, mean, spread, min, max)."""
    vals, last = [], None
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        kind, data = pico.request_state()
        if kind == "STATE" and isinstance(data, tuple):
            vals.append(data[0])
            last = data[3].name
            if verbose:
                print(
                    f"{time.monotonic() - t0:5.2f}s  {data[0]:6.3f} rad ({math.degrees(data[0]):5.1f} deg)  {last}"
                )
        time.sleep(0.05)
    if vals:
        mean = sum(vals) / len(vals)
        sd = (sum((v - mean) ** 2 for v in vals) / len(vals)) ** 0.5
        print(
            f"SUMMARY n={len(vals)} mean={mean:.3f} sd={sd:.3f} min={min(vals):.3f} max={max(vals):.3f} rad "
            f"(mean {math.degrees(mean):.1f} deg), final status {last}"
        )
    else:
        print("No valid STATE replies.")


def run_command(pico, cmd):
    parts = cmd.split()
    name = parts[0].lower()

    if name == "state":
        print(pico.request_state())
    elif name == "curl" and len(parts) in (2, 3):
        print(pico.curl(float(parts[1]), float(parts[2]) if len(parts) == 3 else None))
    elif name == "retract":
        print(pico.retract())
    elif name == "trace" and len(parts) >= 2:
        if parts[1] == "retract":
            print(pico.retract())
        elif parts[1] == "curl" and len(parts) in (3, 4):
            print(
                pico.curl(float(parts[2]), float(parts[3]) if len(parts) == 4 else None)
            )
        else:
            print("Usage: trace curl <rad> [dir_deg]  |  trace retract")
            return
        stream(pico, 6.0, verbose=True)
    elif name == "watch":
        stream(pico, float(parts[1]) if len(parts) > 1 else 6.0, verbose=False)
    elif name == "wait":
        print(pico.wait_until_done())
    elif name == "stop":
        print(pico.stop())
    elif name == "baseline":
        print(pico.set_baseline())
    elif name == "motor" and len(parts) == 3:
        print(pico.motor(int(parts[1]), int(parts[2])))
    elif name == "help":
        print(HELP)
    else:
        print("Unknown command. Type 'help'.")


def cli():
    if USE_MOCK:
        port = "mock"
    else:
        port = find_port()
        if port is None:
            print(
                "No Pico found in /dev/serial/by-id/. Check the cable and that "
                "the firmware is flashed, or pass the port as an argument."
            )
            return 1

    print(
        f"Tentacle Controller Ready. ({'mock' if USE_MOCK else 'hardware'} mode, {port})"
    )
    print(HELP)

    pico = PicoInterface(port)
    pico.start_heartbeat()  # Pico stops the motors if these stop arriving
    try:
        while True:
            try:
                cmd = input("> ").strip()
            except EOFError:
                break
            if not cmd:
                continue
            if cmd.lower() == "quit":
                break
            try:
                run_command(pico, cmd)
            except Exception as e:  # keep the CLI alive on bad input
                print("Error:", e)
    finally:
        try:
            pico.stop()
        finally:
            pico.close()
    return 0


if __name__ == "__main__":
    sys.exit(cli())
