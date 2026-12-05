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

from tentacle_control.enums import TentacleStatus
from tentacle_control.pico_interface import PicoInterface, USE_MOCK

HELP = """Commands:
  state                 read curvature / tension / flag / status
  curl <rad> [dir_deg]  curl to total bend <rad>; dir 0/120/240 = toward motor 0/1/2
                        (default 240, see DEFAULT_CURL_DIR_DEG in pico_interface.py)
  retract               return to baseline shape
  trace curl <rad> [dir_deg] | trace retract | trace pull <turns> [dir_deg] | trace goto <t0> <t1> <t2> | trace home
                        start the move, then print curvature for 6 s + a summary line
  watch [seconds]       just stream state (no move) and print a summary line (noise check)
  wait                  wait until the current move finishes
  pull <turns> [dir]    go to <turns> spool turns of string pull on the bending side
                        (no sensors; absolute from the last zero; start small: limit is
                        0.25 turn until you raise it with: tune maxpull <turns>)
  goto <t0> <t1> <t2>   put each string at its own position, in spool turns (+ pull, - let out),
                        absolute from the last zero; each limited by maxpull. e.g. goto 0.15 0 0.1
  home                  move every string back to zero
  zero                  strings snug + tentacle straight -> call this to define "zero"
  pos                   show the dead-reckoned string position of each motor (turns)
  version               which firmware is flashed (old firmware answers ERROR INVALID_CMD)
  sweep <max_turns> <step> [dir_deg] [label]
                        pull in small steps, log curvature + string position at each step,
                        save sweep_<label>.csv, then go home. Do baseline + zero first.
                        Run once in free air and once with an object in the way, then compare.
  tune <name> <value>   change a setting without reflashing:
                          release 0..1   how much the far-side strings let out (default 0 = pull only, 1 = full)
                          maxspeed 5..100 (default 15), gain 20..1000
                          maxpull 0.05..3  biggest pull accepted, in spool turns (default 0.25;
                                           a pull over the limit answers ERROR INVALID_CMD)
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


def stream(pico, seconds, verbose, show_pos=False):
    """Poll state for `seconds`, then print one summary line (count, mean, spread, min, max)."""
    vals, last = [], None
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        kind, data = pico.request_state()
        if kind == "STATE" and isinstance(data, tuple):
            vals.append(data[0])
            last = data[3].name
            if verbose:
                extra = ""
                if show_pos:
                    pk, pv = pico.request_pos()
                    if pk == "POS":
                        extra = "  strings(turns) " + " ".join(f"{x:+.2f}" for x in pv)
                print(f"{time.monotonic() - t0:5.2f}s  {data[0]:6.3f} rad ({math.degrees(data[0]):5.1f} deg)  {last}{extra}")
        time.sleep(0.05)
    if vals:
        mean = sum(vals) / len(vals)
        sd = (sum((v - mean) ** 2 for v in vals) / len(vals)) ** 0.5
        print(f"SUMMARY n={len(vals)} mean={mean:.3f} sd={sd:.3f} min={min(vals):.3f} max={max(vals):.3f} rad "
              f"(mean {math.degrees(mean):.1f} deg), final status {last}")
    else:
        print("No valid STATE replies.")


def sweep(pico, max_turns, step, direction, label):
    """Step the pull up, log what the base IMUs see, then return to zero."""
    n = int(round(max_turns / step)) if step > 0 else 0
    if step <= 0 or n < 1 or n > 40:
        print("Need 1 to 40 steps: sweep <max_turns> <step>, e.g. sweep 0.2 0.04 240 free")
        return
    print("Strings must be snug, tentacle straight, and baseline + zero done. Ctrl+C stops the motors.")
    rows = []
    try:
        for k in range(1, n + 1):
            turns = round(k * step, 4)
            kind, data = pico.pull(turns, direction)
            if kind != "ACK":
                print(f"pull {turns} was refused ({kind} {data}). If it is the limit: tune maxpull {turns}")
                break
            status = pico.wait_until_done(timeout=15.0)
            time.sleep(0.6)  # let the tentacle settle before reading
            vals = []
            for _ in range(7):
                kind, st = pico.request_state()
                if kind == "STATE" and isinstance(st, tuple):
                    vals.append(st[0])
                time.sleep(0.05)
            pk, pos = pico.request_pos()
            curv = sorted(vals)[len(vals) // 2] if vals else float("nan")
            pulled = max(pos) if pk == "POS" and pos else float("nan")
            rows.append((turns, pulled, curv, status.name))
            print(f"asked {turns:5.3f} turn  string at {pulled:+.3f}  curvature {curv:6.3f} rad ({math.degrees(curv):5.1f} deg)  {status.name}")
            if status != TentacleStatus.DONE:
                print("The move did not finish, so stopping the sweep.")
                break
    except KeyboardInterrupt:
        print(pico.stop())
        print("Aborted.")
    finally:
        print("Going home...", pico.home())
        print("home:", pico.wait_until_done(timeout=20.0).name)
    if rows:
        path = f"sweep_{label}.csv"
        with open(path, "w") as fh:
            fh.write("asked_turns,string_turns,curvature_rad,curvature_deg,status\n")
            for turns, pulled, curv, status in rows:
                fh.write(f"{turns},{pulled:.4f},{curv:.4f},{math.degrees(curv):.2f},{status}\n")
        print(f"Saved {path}")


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
            print(pico.curl(float(parts[2]), float(parts[3]) if len(parts) == 4 else None))
        elif parts[1] == "pull" and len(parts) in (3, 4):
            print(pico.pull(float(parts[2]), float(parts[3]) if len(parts) == 4 else None))
        elif parts[1] == "goto" and len(parts) == 5:
            print(pico.goto(float(parts[2]), float(parts[3]), float(parts[4])))
        elif parts[1] == "home":
            print(pico.home())
        else:
            print("Usage: trace curl <rad> [dir_deg] | trace retract | trace pull <turns> [dir_deg] | trace goto <t0> <t1> <t2> | trace home")
            return
        stream(pico, 8.0 if parts[1] in ("pull", "goto", "home") else 6.0, verbose=True, show_pos=parts[1] in ("pull", "goto", "home", "retract"))
    elif name == "watch":
        stream(pico, float(parts[1]) if len(parts) > 1 else 6.0, verbose=False)
    elif name == "wait":
        print(pico.wait_until_done())
    elif name == "pull" and len(parts) in (2, 3):
        print(pico.pull(float(parts[1]), float(parts[2]) if len(parts) == 3 else None))
    elif name == "goto" and len(parts) == 4:
        print(pico.goto(float(parts[1]), float(parts[2]), float(parts[3])))
    elif name == "home":
        print(pico.home())
    elif name == "zero":
        print(pico.zero())
    elif name == "pos":
        print(pico.request_pos())
    elif name == "version":
        print(pico.request_version())
    elif name == "sweep" and len(parts) in (3, 4, 5):
        direction, label = None, "run"
        for extra in parts[3:]:
            try:
                direction = float(extra)
            except ValueError:
                label = extra
        sweep(pico, float(parts[1]), float(parts[2]), direction, label)
    elif name == "tune" and len(parts) == 3:
        print(pico.tune(parts[1], float(parts[2])))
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
            print("No Pico found in /dev/serial/by-id/. Check the cable and that "
                  "the firmware is flashed, or pass the port as an argument.")
            return 1

    print(f"Tentacle Controller Ready. ({'mock' if USE_MOCK else 'hardware'} mode, {port})")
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
