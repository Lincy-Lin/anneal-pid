"""
Annealing furnace PID control (Keithley 2000 + Pt1000 RTD, HP 6033A + tungsten stage)

Setup (once)
  1. Install Python 3 and NI-488.2 (includes NI-VISA), then: pip install pyvisa matplotlib
  2. Turn on the Keithley and the 6033A, plug the GPIB-USB adapter into the PC
  3. python anneal_pid.py --list      -> should show GPIB0::16 (Keithley) and GPIB0::5 (6033A)

Before heating
  - Keithley front panel, Ohm 4-wire: RTD should read about 1085 ohm at room temperature
  - 6033A front panel, DISPLAY OVP: OVP must be above the V_LIMIT printed at start-up

Test run (low temperature, stay next to it)
  python anneal_pid.py --T 150 --ramp 120 --hold 60 --sample test

Melting-point calibration (In, Sn, Zn in one run)
  python anneal_pid.py --calibrate
  One continuous ramp from room temperature to CAL_END at CAL_RATE.
  Click the terminal, then type 1 + Enter when the In melts, 2 + Enter for Sn, 3 + Enter for Zn.
  The run stops after all three are marked (or at CAL_END). Results go to calibration.json.
  After a calibration, every run also shows and logs the actual (sample) temperature,
  using a piecewise-linear correction through room temperature and each marked melting point:
    In 156.599 °C, Sn 231.928 °C, Zn 419.527 °C

Anneal
  python anneal_pid.py --T 440 --ramp 300 --hold 300 --sample F240417B-L2 --note "N2/H2 -25 inHg, In tip"
  --T     anneal temperature, °C (RTD reading, must be below T_ABORT, 530)
  --actual  read --T (and --cool) as the actual sample temperature instead (needs a calibration)
  --ramp  ramp time from room temperature, s
  --hold  hold time, s
  Without --T / --ramp / --hold, the default AuGe program is used: 450 °C, ramp 120 s, hold 120 s
    python anneal_pid.py --sample F240417B-L2
  --sample, --note  optional; sample name is used in the file name (no spaces)
  Numbers only, no units. The supply turns off after the hold.
  Output: <sample>_anneal_<date>.csv and .png

Ctrl+C stops at any time and turns the supply off.
No hardware over-temperature cutoff: stay next to the furnace while it runs.
"""

import argparse
import csv
import json
import math
import sys
import queue
import threading
import time
from datetime import datetime

import pyvisa

# ============================ Settings ============================
PSU_ADDR = "GPIB0::5::INSTR"    # HP 6033A ("auto" to search)
DMM_ADDR = "GPIB0::16::INSTR"   # Keithley 2000 ("auto" to search)
RTDS = [("auto", None)]         # (Keithley address, scanner channel); "auto" = DMM_ADDR

RTD_R0 = 1000.0                 # Pt1000
RTD_A = 3.9083e-3
RTD_B = -5.775e-7
CONTROL_ON = "mean"

# Default program (used when --T is not given): AuGe contact anneal, N2/H2, ~450 °C for 2 min
DEFAULT_NAME = "AuGe"
DEFAULT_T = 450.0               # °C
DEFAULT_RAMP = 120.0            # s
DEFAULT_HOLD = 120.0            # s

KP = 0.02
KI = 0.0005
KD = 0.0
DT = 0.25                       # s

P_MAX = 150.0                   # W, heater power cap
W_HOT_RATIO = 3.0
I_ABS_MAX = 25.0                # A
V_ABS_MAX = 20.0                # V
PROBE_I = 1.0                   # A
PROBE_V = 2.0                   # V
PROBE_SETTLE = 5.0              # s, max wait for the probe reading to settle
R_COLD_MIN = 0.005              # ohm
R_COLD_MAX = 20.0               # ohm

T_ABORT = 530.0                 # °C
T_SENSOR_MIN = -50.0            # °C
RTD_OPEN_OHM = 1e6              # ohm
RTD_MAX_DIFF = 50.0             # °C
MAX_BAD_READS = 5
STALL_U = 0.95
STALL_TIME = 30.0               # s
STALL_MIN_RISE = 5.0            # °C

# Calibration metals: key typed in the terminal -> (name, melting point °C)
CAL_METALS = {"1": ("In", 156.599), "2": ("Sn", 231.928), "3": ("Zn", 419.527)}
CAL_END = 500.0                 # °C, ramp end (stops earlier once all metals are marked)
CAL_RATE = 60.0                 # °C/min; slower = less lag between RTD and metal, more accurate
CAL_FILE = "calibration.json"

LIVE_PLOT = True
# ==================================================================


# Pt1000 resistance (ohm) -> temperature (°C).
# Solves the Callendar-Van Dusen equation R = R0 (1 + A T + B T^2) for T (valid for T >= 0 °C).
def rtd_ohm_to_c(r):
    x = 1.0 - r / RTD_R0
    return (-RTD_A + math.sqrt(RTD_A ** 2 - 4.0 * RTD_B * x)) / (2.0 * RTD_B)


# Keithley 2000 multimeter, used in 4-wire resistance mode to read the RTD.
class Keithley2000:

    # Open the meter, reset it and set 4-wire resistance, fixed range, 1 PLC integration.
    def __init__(self, rm, addr):
        self.inst = rm.open_resource(addr)
        self.inst.timeout = 5000
        self.inst.write_termination = "\n"
        self.inst.read_termination = "\n"
        print("DMM", addr, ":", self.inst.query("*IDN?").strip())
        self.inst.write("*RST")
        self.inst.write(":INIT:CONT OFF")
        self.inst.write(":SENS:FUNC 'FRES'")
        r_hot = RTD_R0 * 2.8
        self.inst.write(f":SENS:FRES:RANG {r_hot:.0f}")
        self.inst.write(":SENS:FRES:NPLC 1")
        self.inst.write(":SENS:FRES:AVER:STAT OFF")

    # Take one resistance reading (ohm). channel is only used with a scanner card.
    def read_ohm(self, channel=None):
        if channel is not None:
            self.inst.write(f":ROUT:CLOS (@{channel})")
        return float(self.inst.query(":READ?").split(",")[0])

    def close(self):
        self.inst.close()


# HP 6033A power supply driving the tungsten stage. Uses HP legacy commands (VSET/ISET/OUT), not SCPI.
class HP6033A:

    # Open the supply and make sure the output is off.
    def __init__(self, rm, addr):
        self.inst = rm.open_resource(addr)
        self.inst.timeout = 5000
        self.inst.write_termination = "\n"
        self.inst.read_termination = "\n"
        self.inst.write("CLR")
        self.inst.write("OUT 0")
        self.inst.write("FOLD 0")
        self.i_max = 0.0
        self.i_lim = 0.0
        self.v_limit = 0.0
        self.r_cold = None

    # Measure the stage resistance with a small current, then set the current and voltage
    # limits so the heater power stays below P_MAX over the whole temperature range.
    def auto_limits(self, t_stage):
        self.inst.write(f"VSET {PROBE_V:.3f}")
        self.inst.write(f"ISET {PROBE_I:.3f}")
        self.inst.write("OUT 1")
        # The 6033A output ramps up slowly: read every 0.5 s until two readings of V/I agree within 3 %
        r_prev, t0 = None, time.time()
        while True:
            time.sleep(0.5)
            v, i = self.read_vi()
            r_now = v / i if i > 0.05 else None
            if r_now and r_prev and abs(r_now - r_prev) < 0.03 * r_prev:
                break
            if time.time() - t0 > PROBE_SETTLE:
                break
            r_prev = r_now
        self.inst.write("ISET 0")
        if i < 0.05:
            raise RuntimeError(f"Heater draws {i:.3f} A at {v:.2f} V, check heater wiring (open circuit)")
        # Refer the stage resistance back to room temperature (tungsten TCR 0.0045/°C), in case the stage is still warm
        r = v / i / max(1.0, 1.0 + 0.0045 * (t_stage - 23.0))
        if not (R_COLD_MIN <= r <= R_COLD_MAX):
            raise RuntimeError(f"Heater cold resistance {r:.4f} ohm out of range, check heater wiring")
        self.r_cold = r
        self.i_max = min(math.sqrt(P_MAX / r), I_ABS_MAX)
        self.v_limit = min(math.sqrt(P_MAX * r * W_HOT_RATIO), V_ABS_MAX)
        # V_LIMIT: P = V^2 / R; hot tungsten has R ~ 3r, so this voltage still delivers P_MAX at 500 °C
        self.i_lim = self.i_max
        self.inst.write(f"VSET {self.v_limit:.3f}")
        print(f"Probe: {v:.3f} V, {i:.3f} A")
        print(f"Heater R_cold = {r:.4f} ohm -> I_MAX = {self.i_max:.2f} A, V_LIMIT = {self.v_limit:.2f} V "
              f"(P_MAX = {P_MAX:.0f} W)")
        if self.i_max >= I_ABS_MAX:
            print(f"Note: current capped at I_ABS_MAX = {I_ABS_MAX:.0f} A; "
                  f"cold-stage power is limited to {I_ABS_MAX ** 2 * r:.0f} W")

    # Lower the current limit as the stage heats up: I <= sqrt(P_MAX / R) keeps P = I^2 R <= P_MAX.
    # I_MAX and V_LIMIT alone would allow up to ~1.7 P_MAX when R is about 1.7x its room value.
    def update_resistance(self, r):
        if r == r and r > 0:            # skip nan (no current flowing yet)
            self.i_lim = min(I_ABS_MAX, math.sqrt(P_MAX / r))   # from the live R, not the start-up probe

    # Set the heater current from the PID output u (0 to 1): I = i_lim * sqrt(u), so power = u * P_MAX.
    def set_output(self, u):
        self.inst.write(f"ISET {self.i_lim * math.sqrt(u):.3f}")

    # Read a number from a supply reply; works for both '10.000' and 'VOUT 10.000'.
    @staticmethod
    def _parse(reply):
        return float(reply.strip().split()[-1])

    # Read the actual output voltage (V) and current (A).
    def read_vi(self):
        return self._parse(self.inst.query("VOUT?")), self._parse(self.inst.query("IOUT?"))

    # Set voltage and current to zero and turn the output off. Called on every exit.
    def off(self):
        try:
            self.inst.write("VSET 0")
            self.inst.write("ISET 0")
            self.inst.write("OUT 0")
        except Exception as e:
            print("Could not turn off supply output:", e)

    def close(self):
        self.inst.close()


# PID controller. Output is clamped to 0..1 (power fraction).
class PID:
    def __init__(self, kp, ki, kd, out_min=0.0, out_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.integral = 0.0
        self.prev_meas = None

    # One control step: compare setpoint sp with measured temperature meas and return the new output.
    # Derivative acts on the measurement (no kick when the setpoint changes); integral stops while the output is saturated (anti-windup).
    def update(self, sp, meas, dt):
        err = sp - meas
        # D brakes fast rises; uses measured T, not the error, which jumps when the setpoint moves
        d = 0.0 if self.prev_meas is None else -(meas - self.prev_meas) / dt
        self.prev_meas = meas
        p_term, d_term = self.kp * err, self.kd * d
        unsat = p_term + self.ki * self.integral + d_term
       # Anti-windup: stop integrating while saturated (full power and too cold, or zero and too hot)
        if not ((unsat >= self.out_max and err > 0) or (unsat <= self.out_min and err < 0)):
            self.integral += err * dt
        out = p_term + self.ki * self.integral + d_term
        return max(self.out_min, min(self.out_max, out))


# Produce the setpoint every DT seconds: linear ramp from t0 to each target, then hold.
def setpoint_generator(t0, profile):
    sp = t0
    for target, ramp_s, hold_s in profile:
        start = sp
        n_ramp = max(1, int(round(ramp_s / DT)))
        for k in range(1, n_ramp + 1):
            sp = start + (target - start) * k / n_ramp
            yield sp, f"ramp->{target:.0f} ({(n_ramp - k) * DT:.0f} s left)"
        n_hold = int(round(hold_s / DT))
        for k in range(n_hold):
            yield sp, f"hold {target:.0f} ({(n_hold - k) * DT:.0f} s left)"


# Search the GPIB bus for the Keithley 2000 and the HP 6033A when an address is set to 'auto'.
def find_instruments(rm):
    dmm, psu, silent = None, None, []
    for r in rm.list_resources():
        if not r.startswith("GPIB"):
            continue
        try:
            inst = rm.open_resource(r)
            inst.timeout = 1500
            inst.write_termination = "\n"
            inst.read_termination = "\n"
        except Exception:
            continue
        idn = ""
        try:
            idn = inst.query("*IDN?").strip()
        except Exception:
            pass
        if "2000" in idn and dmm is None:
            dmm = r
        elif not idn:
            try:
                if "6033" in inst.query("ID?"):
                    psu = r
                    inst.write("CLR")
                    inst.close()
                    continue
            except Exception:
                pass
            silent.append(r)
        inst.close()
    if psu is None and len(silent) == 1:
        psu = silent[0]
    if dmm is None or psu is None:
        sys.exit(f"Could not find instruments automatically (Keithley: {dmm}, HP 6033A: {psu}). "
                 "Run --list and set PSU_ADDR / DMM_ADDR by hand.")
    print(f"Found Keithley 2000 at {dmm}, HP 6033A at {psu}")
    return dmm, psu


# --list: print every VISA address and the instrument's reply to *IDN?. Does not heat.
def list_instruments():
    rm = pyvisa.ResourceManager()
    for r in rm.list_resources():
        try:
            inst = rm.open_resource(r)
            idn = inst.query("*IDN?").strip()
            if "2000" in idn:
                try:
                    idn += " | options: " + inst.query("*OPT?").strip()
                except Exception:
                    pass
        except Exception:
            idn = "(no *IDN? response; expected for the HP 6033A)"
        print(r, idn)


# Read all RTDs. Returns resistances and temperatures; stops the run if an RTD is open or shorted.
def read_rtds(dmms):
    rs, ts = [], []
    for i, (addr, ch) in enumerate(RTDS):
        r = dmms[addr].read_ohm(ch)
        if r > RTD_OPEN_OHM:
            raise RuntimeError(f"RTD{i + 1} reads open ({r:.3g} ohm), check wiring")
        t = rtd_ohm_to_c(r)
        if t < T_SENSOR_MIN:
            raise RuntimeError(f"RTD{i + 1} reads {t:.1f} °C, check wiring")
        rs.append(r)
        ts.append(t)
    return rs, ts


# Calibration mode: read typed keys (1/2/3 + Enter) in the background and queue them.
def start_key_listener():
    keys = queue.Queue()

    def listen():
        while True:
            line = sys.stdin.readline()
            if line == "":
                return
            keys.put(line.strip())

    threading.Thread(target=listen, daemon=True).start()
    return keys


# Append a calibration result to calibration.json and mark it as the latest.
def save_calibration(entry):
    try:
        with open(CAL_FILE) as fh:
            data = json.load(fh)
    except (FileNotFoundError, json.JSONDecodeError):
        data = {"history": []}
    data["latest"] = entry
    data["history"].append(entry)
    with open(CAL_FILE, "w") as fh:
        json.dump(data, fh, indent=2)


# Load the latest calibration, or None if there is none.
def load_calibration():
    try:
        with open(CAL_FILE) as fh:
            return json.load(fh)["latest"]
    except (FileNotFoundError, KeyError, json.JSONDecodeError):
        return None


# Calibration table: (RTD reading, actual) pairs sorted by temperature, starting at room temperature
def cal_table(cal):
    pts = [(cal["T_room"], cal["T_room"])] + [(p["T_rtd"], p["T_ref"]) for p in cal["points"]]
    return sorted(pts)


# Piecewise-linear interpolation through the table; beyond the ends, extend the nearest segment
def _interp(x, xs, ys):
    i = 1
    while i < len(xs) - 1 and x > xs[i]:
        i += 1
    x0, x1, y0, y1 = xs[i - 1], xs[i], ys[i - 1], ys[i]
    return y0 + (x - x0) * (y1 - y0) / (x1 - x0)


# RTD reading -> actual sample temperature
def rtd_to_actual(t, cal):
    pts = cal_table(cal)
    return _interp(t, [p[0] for p in pts], [p[1] for p in pts])


# Actual sample temperature -> RTD setpoint (inverse of rtd_to_actual)
def actual_to_rtd(t, cal):
    pts = cal_table(cal)
    return _interp(t, [p[1] for p in pts], [p[0] for p in pts])


# One-line summary of a calibration for printing and the log header
def cal_summary(cal):
    return f"{cal['date']}: " + ", ".join(f"{p['metal']} melt at RTD {p['T_rtd']:.1f} C ({p['T_ref']} C)"
                                         for p in cal["points"])


# Parse the command line, connect the instruments, then run the control loop:
# read RTD -> safety checks -> PID -> set supply current -> log, every DT seconds. The supply is turned off on exit.
def main():
    # Command-line arguments
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--T", type=float, help="anneal temperature, °C")
    ap.add_argument("--ramp", type=float, help="ramp time, s")
    ap.add_argument("--hold", type=float, help="hold time, s")
    ap.add_argument("--cool", type=float, help="controlled cool-down to this temperature, °C, then output off")
    ap.add_argument("--cool-time", type=float, default=300.0, help="cool-down time, s")
    ap.add_argument("--sample", default="")
    ap.add_argument("--note", default="")
    ap.add_argument("--noplot", action="store_true")
    ap.add_argument("--calibrate", action="store_true", help="Zn melting-point calibration run")
    ap.add_argument("--actual", action="store_true", help="--T and --cool are actual sample temperatures")
    args = ap.parse_args()

    # --list: show instruments and exit
    if args.list:
        list_instruments()
        return

    # Build the temperature program: list of (target, ramp s, hold s)
    if args.calibrate:
        ramp_s = (CAL_END - 23.0) / CAL_RATE * 60.0
        profile = [(CAL_END, ramp_s, 0.0)]
        args.sample = args.sample or "cal"
    else:
        if args.T is None:
            print(f"No --T given, using default {DEFAULT_NAME} program")
            args.note = args.note or f"default {DEFAULT_NAME}"
        t = args.T if args.T is not None else DEFAULT_T
        ramp = args.ramp if args.ramp is not None else DEFAULT_RAMP
        hold = args.hold if args.hold is not None else DEFAULT_HOLD
        profile = [(t, ramp, hold)]
    if args.cool is not None:
        profile.append((args.cool, args.cool_time, 0.0))

    # Load the calibration; with --actual, convert targets to RTD setpoints
    cal = None if args.calibrate else load_calibration()
    if args.actual:
        if cal is None:
            sys.exit(f"--actual needs a calibration ({CAL_FILE} not found). Run --calibrate first.")
        profile = [(actual_to_rtd(t, cal), r, h) for t, r, h in profile]
    if cal is not None:
        print("Calibration " + cal_summary(cal))

    # Check the targets and print the program
    if max(p[0] for p in profile) >= T_ABORT or (
            cal is not None and max(rtd_to_actual(p[0], cal) for p in profile) >= T_ABORT):
        sys.exit("Target temperature must be below T_ABORT")
    prof_str = "; ".join(f"{t:.1f}C ramp{r:.0f}s hold{h:.0f}s" for t, r, h in profile) + " (RTD)"
    if cal is not None:
        prof_str += " = " + "; ".join(f"{rtd_to_actual(t, cal):.1f}C" for t, _, _ in profile) + " (actual)"
    print("Temperature program:", prof_str)

    # Log file name
    log_file = f"anneal_{datetime.now():%Y%m%d_%H%M%S}.csv"
    if args.sample:
        log_file = f"{args.sample}_{log_file}"

    # Calibration: start listening for Enter
    keys = start_key_listener() if args.calibrate else None
    marks = {}                  # metal key -> calibration point
    if args.calibrate:
        print(f"Calibration: ramp at {CAL_RATE:.0f} °C/min to {CAL_END:.0f} °C.")
        print("When a metal melts, click this terminal and type its number + Enter: "
              + ", ".join(f"{k} = {n} ({tm} °C)" for k, (n, tm) in CAL_METALS.items()))

    # Connect the instruments, then check the heater and set supply limits
    rm = pyvisa.ResourceManager()
    global RTDS
    dmm_addr, psu_addr = DMM_ADDR, PSU_ADDR
    if "auto" in (dmm_addr, psu_addr):
        found_dmm, found_psu = find_instruments(rm)
        dmm_addr = found_dmm if dmm_addr == "auto" else dmm_addr
        psu_addr = found_psu if psu_addr == "auto" else psu_addr
    RTDS = [(dmm_addr if a == "auto" else a, ch) for a, ch in RTDS]
    dmms = {addr: Keithley2000(rm, addr) for addr in dict.fromkeys(a for a, _ in RTDS)}
    # Column / label names: just "T" with one RTD, "T1", "T2", ... with several
    tags = [""] if len(RTDS) == 1 else [str(i + 1) for i in range(len(RTDS))]
    psu = HP6033A(rm, psu_addr)
    try:
        _, ts0 = read_rtds(dmms)
        psu.auto_limits(max(ts0))
    except Exception as e:
        psu.off()
        sys.exit(f"Heater check failed: {e}")

    # Live plot window
    plot = None
    if LIVE_PLOT and not args.noplot:
        import matplotlib.pyplot as plt
        plt.ion()
        fig, ax = plt.subplots()
        ax2 = ax.twinx()
        l_ts = [ax.plot([], [], label=f"RTD{tag}")[0] for tag in tags]
        l_sp, = ax.plot([], [], "k--", label="setpoint (RTD)")
        l_act, = ax.plot([], [], "r", label="actual (calibrated)" if cal is not None else "_nolegend_")
        l_p, = ax2.plot([], [], "g", alpha=0.4)
        ax.set_xlabel("time (s)"); ax.set_ylabel("T (°C)"); ax2.set_ylabel("P (W)")
        ax.set_title(args.sample or "anneal"); ax.legend(loc="upper left")
        plot = (plt, fig, ax, ax2, l_ts, l_sp, l_p, l_act)

    # Controller and loop state
    pid = PID(KP, KI, KD)
    hist = {"t": [], "ts": [[] for _ in tags], "sp": [], "p": [], "act": []}
    bad = 0
    stall_t0 = None
    stall_T0 = None

    # Open the CSV log and write the header
    f = open(log_file, "w", newline="")
    f.write(f"# date {datetime.now():%Y-%m-%d %H:%M}\n# sample {args.sample}\n# note {args.note}\n")
    f.write(f"# profile {prof_str}\n")
    f.write(f"# PID KP={KP} KI={KI} KD={KD} DT={DT} control_on={CONTROL_ON}\n")
    f.write(f"# heater R_cold={psu.r_cold:.4f} ohm I_MAX={psu.i_max:.3f} A V_LIMIT={psu.v_limit:.3f} V "
            f"P_MAX={P_MAX} W\n")
    f.write(f"# RTD R0={RTD_R0} channels={RTDS} psu={psu_addr}\n")
    if cal is not None:
        f.write(f"# calibration {cal_summary(cal)}; T_room={cal['T_room']} C; "
                f"setpoint given as {'actual' if args.actual else 'RTD'}\n")
    else:
        f.write("# no calibration applied\n")
    w = csv.writer(f)
    w.writerow(["time_s", "setpoint_C"] + [f"T{tag}_C" for tag in tags]
               + (["T_ctrl_C"] if len(tags) > 1 else []) + ["T_actual_C"] + [f"R{tag}_ohm" for tag in tags]
               + ["u", "Vout", "Iout", "P_W", "R_filament_ohm", "stage"])

    # Run the temperature program
    try:
        _, ts = read_rtds(dmms)
        T = sum(ts) / len(ts) if CONTROL_ON == "mean" else max(ts)
        start_T = T
        print("Start temperature " + ", ".join(f"{t:.1f}" for t in ts) + f" °C, log: {log_file}")
        t_start = time.time()
        # Control loop, one pass per DT
        for k, (sp, stage) in enumerate(setpoint_generator(T, profile)):
            loop_start = time.time()

            # Read the RTD (skip the step on a GPIB glitch)
            try:
                rs, ts = read_rtds(dmms)
                bad = 0
            except pyvisa.errors.VisaIOError as e:
                bad += 1
                print("Read failed:", e)
                if bad >= MAX_BAD_READS:
                    raise RuntimeError("Too many consecutive read failures")
                continue

            T = sum(ts) / len(ts) if CONTROL_ON == "mean" else max(ts)

            # Calibration: a number typed -> record the RTD reading for that metal; stop when all are marked
            while keys is not None and not keys.empty():
                key = keys.get()
                if key not in CAL_METALS:
                    print(f"Ignored '{key}': type " + "/".join(CAL_METALS) + " + Enter")
                    continue
                name, t_ref = CAL_METALS[key]
                if key in marks:
                    print(f"{name} was already marked; replacing it")
                marks[key] = {"metal": name, "T_ref": t_ref, "T_rtd": round(T, 3),
                              "R_rtd": [round(r, 5) for r in rs], "t_s": round(time.time() - t_start, 1)}
                f.write(f"# {name} melt marked at t={time.time() - t_start:.1f}s, RTD {T:.2f} C\n")
                print(f"{name} melt marked: RTD {T:.2f} °C (melting point {t_ref} °C)")
            if args.calibrate and len(marks) == len(CAL_METALS):
                print("All metals marked.")
                break

            # Safety checks
            t_act = rtd_to_actual(T, cal) if cal is not None else float("nan")
            if max(ts) > T_ABORT or t_act > T_ABORT:
                raise RuntimeError(f"Temperature {max(max(ts), t_act if cal else 0):.1f} °C exceeds T_ABORT")
            if len(ts) > 1 and max(ts) - min(ts) > RTD_MAX_DIFF:
                raise RuntimeError(f"RTDs differ by {max(ts) - min(ts):.1f} °C, check RTD contact")

            # PID -> heater current; read back the supply output
            u = pid.update(sp, T, DT)
            psu.set_output(u)
            vout, iout = psu.read_vi()
            p_w = vout * iout
            r_fil = vout / iout if iout > 0.05 else float("nan")
            psu.update_resistance(r_fil)    # power cap for the next step

            t_el = time.time() - t_start

            # Stall check: full power but no temperature rise
            if u >= STALL_U:
                if stall_t0 is None:
                    stall_t0, stall_T0 = t_el, T
                elif t_el - stall_t0 >= STALL_TIME:
                    if T - stall_T0 < STALL_MIN_RISE:
                        raise RuntimeError(
                            f"Full power for {STALL_TIME:.0f} s but temperature rose only "
                            f"{T - stall_T0:.1f} °C, check RTDs and heater")
                    stall_t0, stall_T0 = t_el, T
            else:
                stall_t0 = None

            # Log this step; print status every 5 s
            w.writerow([f"{t_el:.2f}", f"{sp:.2f}"] + [f"{t:.2f}" for t in ts]
                       + ([f"{T:.2f}"] if len(ts) > 1 else []) + [f"{t_act:.2f}"] + [f"{r:.4f}" for r in rs]
                       + [f"{u:.4f}", f"{vout:.3f}", f"{iout:.3f}", f"{p_w:.2f}", f"{r_fil:.4f}", stage])
            if k % 20 == 0:
                f.flush()
                act_str = f" | actual {t_act:6.1f}" if cal is not None else ""
                t_str = " ".join(f"T{tag} {t:6.1f}" for tag, t in zip(tags, ts))
                print(f"{t_el:7.1f} s | SP {sp:6.1f} | {t_str}{act_str} | "
                      f"{vout:5.2f} V {iout:5.2f} A {p_w:6.1f} W | {stage}")

            # Update the plot every 2 s
            hist["t"].append(t_el); hist["sp"].append(sp); hist["p"].append(p_w); hist["act"].append(t_act)
            for lst, t in zip(hist["ts"], ts):
                lst.append(t)
            if plot and k % 8 == 0:
                plt, fig, ax, ax2, l_ts, l_sp, l_p, l_act = plot
                for line, lst in zip(l_ts, hist["ts"]):
                    line.set_data(hist["t"], lst)
                l_act.set_data(hist["t"], hist["act"])
                l_sp.set_data(hist["t"], hist["sp"]); l_p.set_data(hist["t"], hist["p"])
                ax.relim(); ax.autoscale_view(); ax2.relim(); ax2.autoscale_view()
                plt.pause(0.001)

            # Wait for the rest of DT
            time.sleep(max(0.0, DT - (time.time() - loop_start)))

        # Program finished
        if args.calibrate and len(marks) < len(CAL_METALS):
            print(f"Reached {CAL_END:.0f} °C; not all metals were marked.")
        elif not args.calibrate:
            print("Temperature program finished.")
    # Stopped by Ctrl+C, a safety check or an error
    except KeyboardInterrupt:
        print("\nStopped by user.")
    except Exception as e:
        print("Error:", e)
    # Always: supply off, close log and instruments, save the plot
    finally:
        psu.off()
        if args.calibrate:
            if marks:
                entry = {"date": f"{datetime.now():%Y-%m-%d %H:%M}", "T_room": round(start_T, 3),
                         "control_on": CONTROL_ON, "ramp_rate_C_per_min": CAL_RATE, "log": log_file,
                         "points": sorted(marks.values(), key=lambda p: p["T_ref"])}
                save_calibration(entry)
                print(f"Saved {len(marks)} point(s) to {CAL_FILE}: " + cal_summary(entry))
            else:
                print("No melting point marked; nothing saved.")
        print("Supply output off.")
        f.close()
        for d in dmms.values():
            d.close()
        psu.close()
        if plot:
            plot[1].savefig(log_file.replace(".csv", ".png"), dpi=150)


if __name__ == "__main__":
    main()
