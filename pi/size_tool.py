"""
Tentacle size tool: wrap the tentacle round an object and estimate its diameter.

Two ways to wrap, switch any time with T:
  MOTOR mode  you drive the strings from the keyboard. Size comes from how much
              string was pulled in.
  HAND mode   the motors are freed (SLEEP tied to GND) and you bend the tentacle
              round the object yourself. Size comes from the base IMUs' tilt.

Each mode keeps its own calibration: wrap 2 or more tubes of known size and press C,
then wrap an unknown object and press M.

Works with the v7 firmware as it is, nothing to reflash. Put this file next to
main.py (beside the tentacle_control folder) and run:

    py size_tool.py            (finds the Pico by itself)
    py size_tool.py COM5       (if it can't, give the port)

Software-only test without a Pico:  set MOCK=1  then  py size_tool.py
"""
import csv
import json
import math
import os
import sys
import time
from datetime import datetime

from tentacle_control.enums import TentacleStatus
from tentacle_control.pico_interface import PicoInterface, USE_MOCK

# ---- settings you might change ---------------------------------------
BEND_DIR_DEG = 0          # motor mode bends toward motor 0 ("inward"); 120 / 240 = motor 1 / 2
MAX_PULL_TURNS = 0.25     # biggest pull in motor mode, in spool turns. Raise carefully (mounts!)
STEP_SIZES = [0.002, 0.005, 0.01, 0.02, 0.05]   # spool turns per W/S press
START_STEP = 2            # index into STEP_SIZES (0.01 turn)
MIN_TILT_DEG = 3.0        # hand mode: below this the IMU reading is mostly noise
# ----------------------------------------------------------------------

HERE = os.path.dirname(os.path.abspath(__file__))
CAL_PATH = os.path.join(HERE, "size_calibration.json")
LOG_PATH = os.path.join(HERE, "size_log.csv")
UNITS = {"motor": "turns", "hand": "deg"}

KEYS_COMMON = """  M  measure the object that is wrapped now
  C  calibrate: wrap a tube of KNOWN size, press C, type its diameter
  L  list calibration points     D  delete the last calibration point
  T  switch MOTOR <-> HAND mode  ?  show keys     Q  quit"""
KEYS_MOTOR = """MOTOR mode keys:
  W / Up    pull in a step (wrap tighter)    S / Down  let out a step
  ] / [     bigger / smaller step            Space     STOP the motors
  H         home (strings back to start)
""" + KEYS_COMMON
KEYS_HAND = """HAND mode keys:
  V  view the live tilt while you bend it
""" + KEYS_COMMON


# ---- keyboard: single keys on Windows, key + Enter elsewhere ----------
try:
    import msvcrt

    def get_key():
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):
            return {"H": "w", "P": "s"}.get(msvcrt.getwch(), "")
        if ch == "\x03":
            raise KeyboardInterrupt
        return ch.lower()

    def key_waiting():
        if msvcrt.kbhit():
            msvcrt.getwch()
            return True
        return False

except ImportError:
    def get_key():
        line = input("key> ")
        return line[:1].lower() if line else ""

    def key_waiting():
        return False


def wait_enter(msg):
    input(msg + "\n   ...press Enter when done. ")


# ---- port ---------------------------------------------------------------
def find_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    if os.environ.get("PICO_PORT"):
        return os.environ["PICO_PORT"]
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if p.vid == 0x2E8A:   # Raspberry Pi (Pico)
                return p.device
    except Exception:
        pass
    return None


# ---- calibration: diameter = a / value + b ----------------------------
def load_cal():
    if os.path.exists(CAL_PATH):
        with open(CAL_PATH) as fh:
            data = json.load(fh)
        return {"motor": data.get("motor", []), "hand": data.get("hand", [])}
    return {"motor": [], "hand": []}


def save_cal(cal):
    with open(CAL_PATH, "w") as fh:
        json.dump({"model": "diameter_mm = a / value + b (motor: value = string turns, "
                            "hand: value = tilt in radians)", **cal}, fh, indent=2)


def fit(points):
    pts = [(1.0 / p["value"], p["diameter_mm"]) for p in points if p["value"] > 0]
    if len(pts) < 2:
        return None
    n = len(pts)
    mx = sum(x for x, _ in pts) / n
    my = sum(y for _, y in pts) / n
    sxx = sum((x - mx) ** 2 for x, _ in pts)
    if sxx < 1e-12:
        return None
    a = sum((x - mx) * (y - my) for x, y in pts) / sxx
    b = my - a * mx
    rms = math.sqrt(sum((a * x + b - y) ** 2 for x, y in pts) / n)
    return a, b, rms


def show_value(mode, v):
    return f"{v:.3f} turn" if mode == "motor" else f"{math.degrees(v):.1f} deg"


def show_cal(cal, mode):
    pts = cal[mode]
    print(f"{mode.upper()} mode calibration:")
    if not pts:
        print("  none yet. Wrap a tube of known size and press C.")
        return
    for i, p in enumerate(pts, 1):
        print(f"  {i}. {p['diameter_mm']:.1f} mm  at {show_value(mode, p['value'])}   {p.get('label', '')}")
    f = fit(pts)
    if f is None:
        print("  Need 2 or more tubes (of different sizes) before M can estimate.")
    else:
        print(f"  Fit error: {f[2]:.1f} mm" + ("  (2 points always fit exactly; add a 3rd tube to check accuracy)"
                                             if len(pts) == 2 else ""))


def log_row(row):
    new = not os.path.exists(LOG_PATH)
    with open(LOG_PATH, "a", newline="") as fh:
        w = csv.writer(fh)
        if new:
            w.writerow(["time", "mode", "kind", "label", "string_turns", "tilt_deg",
                        "known_diameter_mm", "estimated_diameter_mm"])
        w.writerow(row)


# ---- reading the tentacle -----------------------------------------------
def read_tilt(pico, seconds=1.5):
    """Median tilt (rad), spread (rad), any IMU error flag."""
    vals, err = [], False
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        kind, st = pico.request_state()
        if kind == "STATE" and isinstance(st, tuple):
            vals.append(st[0])
            err = err or st[2].name == "ERR" and st[3].name not in ("TIMEOUT",)
        time.sleep(0.04)
    if not vals:
        return None, None, True
    vals.sort()
    return vals[len(vals) // 2], vals[-1] - vals[0], err


def pulling_motors():
    w = [math.cos(math.radians(BEND_DIR_DEG - 120.0 * i)) for i in range(3)]
    peak = max(abs(x) for x in w)
    return [i for i, x in enumerate(w) if x / peak > 0.5]


def read_turns(pico):
    kind, pos = pico.request_pos()
    if kind != "POS" or not pos:
        return None
    return max(pos[i] for i in pulling_motors() if i < len(pos))


def baseline(pico):
    kind, data = pico.set_baseline()
    if kind == "ACK":
        print("IMU baseline set.")
        return True
    print("Baseline FAILED: the tentacle moved, or an IMU isn't answering. Hold it still and press B.")
    return False


# ---- the tool -------------------------------------------------------------
class Tool:
    def __init__(self, pico):
        self.pico = pico
        self.cal = load_cal()
        self.mode = None
        self.target = 0.0
        self.step = START_STEP

    # -- mode setup / switching
    def enter_motor(self, from_hand):
        if from_hand:
            print("\nSwitching to MOTOR mode.")
            wait_enter("1. Take SLEEP off GND on all three drivers (back to normal wiring).\n"
                       "   Before you do: tentacle straight, strings pulled snug by hand.")
        else:
            wait_enter("\nSetup: tentacle lying straight and still, strings snug (not tight).")
        print(self.pico.zero())
        self.target = 0.0
        baseline(self.pico)
        self.mode = "motor"
        print("\n" + KEYS_MOTOR)

    def enter_hand(self, from_motor):
        if from_motor:
            print("\nSwitching to HAND mode. Taking the strings back to start first...")
            self.pico.home()
            print("home:", self.pico.wait_until_done(timeout=15.0).name)
            self.target = 0.0
        self.pico.stop()
        wait_enter("\n1. Tie SLEEP to GND on all three drivers (motors go limp; check by turning a spool).\n"
                   "2. Lay the tentacle straight and still.")
        baseline(self.pico)
        self.mode = "hand"
        print("\n" + KEYS_HAND)

    # -- motor jog
    def jog(self, sign):
        new = round(max(0.0, self.target + sign * STEP_SIZES[self.step]), 4)
        if new > MAX_PULL_TURNS + 1e-9:
            print(f"At the pull limit ({MAX_PULL_TURNS} turn). Not going further.")
            return
        kind, data = self.pico.pull(new, BEND_DIR_DEG)
        if kind != "ACK":
            print(f"Pull refused ({kind} {data}).")
            return
        status = self.pico.wait_until_done(timeout=10.0)
        self.target = new
        t = read_turns(self.pico)
        print(f"pulled {t if t is not None else float('nan'):.3f} turn  ({status.name})")
        if status not in (TentacleStatus.DONE, TentacleStatus.IDLE):
            print("Move didn't finish. Check strings and motor mounts.")

    # -- measuring
    def reading(self):
        """Returns (value for the model, turns, tilt_rad) or None."""
        print("Reading, hold still...")
        time.sleep(0.5 if self.mode == "motor" else 0.0)
        tilt, spread, err = read_tilt(self.pico)
        if self.mode == "motor":
            turns = read_turns(self.pico)
            if turns is None or turns <= 0.001:
                print("No string pulled in yet. Wrap the object with W first.")
                return None
            return turns, turns, tilt
        if tilt is None or err:
            print("IMU problem during the reading. Check the IMU wires, press B with it straight, try again.")
            return None
        if math.degrees(spread) > 3.0:
            print("It moved during the reading. Hold it steadier and try again.")
            return None
        if math.degrees(tilt) < MIN_TILT_DEG:
            print(f"Tilt only {math.degrees(tilt):.1f} deg, too small to use. Put the object closer to "
                  "the base (within ~5 in), or press B with the tentacle straight.")
            return None
        return tilt, None, tilt

    def measure(self, known=None, label=""):
        r = self.reading()
        if r is None:
            return
        value, turns, tilt = r
        now = datetime.now().isoformat(timespec="seconds")
        tilt_deg = f"{math.degrees(tilt):.1f}" if tilt is not None else ""
        turns_s = f"{turns:.4f}" if turns is not None else ""
        pts = self.cal[self.mode]
        if known is not None:
            pts.append({"diameter_mm": known, "value": round(value, 4), "label": label, "time": now})
            save_cal(self.cal)
            log_row([now, self.mode, "calibrate", label, turns_s, tilt_deg, known, ""])
            print(f"Saved {known:.1f} mm at {show_value(self.mode, value)}.")
            show_cal(self.cal, self.mode)
            return
        f = fit(pts)
        est = ""
        if f is None:
            print(f"Read {show_value(self.mode, value)}, but {self.mode.upper()} mode needs 2+ known tubes "
                  "first (press C on each).")
        else:
            a, b, rms = f
            d = a / value + b
            est = f"{d:.1f}"
            print("\n" + "=" * 46)
            print(f"  ESTIMATED DIAMETER: {d:.1f} mm  ({d / 25.4:.2f} in)")
            print("=" * 46)
            vals = [p["value"] for p in pts]
            if value < min(vals) * 0.9 or value > max(vals) * 1.1 or d <= 0:
                print("  Outside the sizes you calibrated with, so treat this loosely.")
        log_row([now, self.mode, "measure", label, turns_s, tilt_deg, "", est])

    def calibrate(self):
        text = input("Real diameter (mm, or add 'in' for inches, e.g. 1.5in): ").strip().lower()
        try:
            known = float(text[:-2]) * 25.4 if text.endswith("in") else float(text)
        except ValueError:
            print("Not a number, nothing saved.")
            return
        if known <= 0:
            print("Diameter must be above 0.")
            return
        self.measure(known=known, label=input("Name for this tube (Enter to skip): ").strip())

    def view(self):
        print("Live tilt" + (" (any key stops)" if "msvcrt" in sys.modules else " for 5 s") + ":")
        end = time.monotonic() + (60 if "msvcrt" in sys.modules else 5)
        while time.monotonic() < end and not key_waiting():
            kind, st = self.pico.request_state()
            if kind == "STATE" and isinstance(st, tuple):
                print(f"\r   {math.degrees(st[0]):6.1f} deg   ", end="", flush=True)
            time.sleep(0.1)
        print()

    # -- main loop
    def run(self):
        print("Choose how to wrap:  1 = MOTOR (keyboard drives the strings)   2 = HAND (motors freed)")
        while True:
            k = get_key()
            if k == "1":
                self.enter_motor(from_hand=False)
                break
            if k == "2":
                self.enter_hand(from_motor=False)
                break
            if k == "q":
                return
        while True:
            k = get_key()
            if not k:
                continue
            motor = self.mode == "motor"
            if k == " " and motor:
                print(self.pico.stop())
            elif k == "w" and motor:
                self.jog(+1)
            elif k == "s" and motor:
                self.jog(-1)
            elif k == "]" and motor:
                self.step = min(self.step + 1, len(STEP_SIZES) - 1)
                print(f"step {STEP_SIZES[self.step]} turn")
            elif k == "[" and motor:
                self.step = max(self.step - 1, 0)
                print(f"step {STEP_SIZES[self.step]} turn")
            elif k == "h" and motor:
                self.pico.home()
                print("home:", self.pico.wait_until_done(timeout=15.0).name)
                self.target = 0.0
            elif k == "v" and not motor:
                self.view()
            elif k == "m":
                self.measure(label=input("Name for this object (Enter to skip): ").strip())
            elif k == "c":
                self.calibrate()
            elif k == "l":
                show_cal(self.cal, self.mode)
            elif k == "d":
                pts = self.cal[self.mode]
                if pts:
                    gone = pts.pop()
                    save_cal(self.cal)
                    print(f"Removed {gone['diameter_mm']:.1f} mm.")
                else:
                    print("Nothing to remove.")
            elif k == "b":
                baseline(self.pico)
            elif k == "t":
                if motor:
                    self.enter_hand(from_motor=True)
                else:
                    self.enter_motor(from_hand=True)
            elif k == "?":
                print(KEYS_MOTOR if motor else KEYS_HAND)
            elif k == "q":
                if motor:
                    print("Taking the strings back to start...")
                    self.pico.home()
                    self.pico.wait_until_done(timeout=15.0)
                return
            else:
                print("That key does nothing in " + self.mode.upper() + " mode. Press ? for the keys.")


def main():
    port = "mock" if USE_MOCK else find_port()
    if port is None:
        print("Couldn't find the Pico. Check the USB cable, then run:  py size_tool.py COM5\n"
              "(find the COM number in Device Manager > Ports).")
        return 1
    try:
        pico = PicoInterface(port)
    except RuntimeError as e:
        print(e, "\nIs another program (main.py, a serial monitor) already using the port? Close it.")
        return 1
    pico.start_heartbeat()   # the Pico stops the motors if this stops
    try:
        kind, ver = pico.request_version()
        print(f"Connected on {port}. Firmware: {ver if kind == 'VERSION' else 'no answer'}")
        Tool(pico).run()
    except KeyboardInterrupt:
        print()
    finally:
        try:
            pico.stop()
        finally:
            pico.close()
    print("Done. Results are in size_log.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
