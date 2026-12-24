# Annealer PID Control

Authors: Shijin Lin, Yuelin Kuang

`anneal_pid.py` controls the lab annealing furnace: it ramps the tungsten stage to a set temperature, holds it, then turns the heater off, and logs every run.

## 1. Hardware

| Item | Role | GPIB address |
|---|---|---|
| Keithley 2000 multimeter | Reads the Pt1000 RTD (4-wire resistance, front inputs) | 16 |
| HP 6033A power supply (0–20 V, 0–30 A, 200 W) | Drives the tungsten stage, which is both sample stage and heater | 5 |

## 2. Software setup (Windows)

1. NI-488.2 (driver for the NI adapter), from ni.com. Reboot afterwards.
3. Keysight IO Libraries Suite or NI-VISA (either works as the VISA layer).
4. `py -m pip install pyvisa matplotlib`
5. Check: `py anneal_pid.py --list` should show `GPIB0::16::INSTR` (KEITHLEY MODEL 2000) and `GPIB0::5::INSTR` (blank: the 6033A does not answer `*IDN?`).

## 3. Usage

All numbers are plain values without units: °C for temperatures, seconds for times.

| Command | Purpose |
|---|---|
| `py anneal_pid.py --list` | List the instruments without heating; both instruments must be on |
| `py anneal_pid.py --T 150 --ramp 120 --hold 60 --sample test` | Low-temperature test run |
| `py anneal_pid.py --T 440 --ramp 300 --hold 300 --sample NAME --note "..."` | Anneal; `--T` is the RTD reading |
| `py anneal_pid.py --sample NAME` | Default AuGe program: 450 °C, ramp 120 s, hold 120 s |
| `py anneal_pid.py --actual --T 450 --hold 120 --sample NAME` | `--T` is the actual sample temperature (needs a calibration) |
| `py anneal_pid.py --calibrate` | Melting-point calibration with In, Sn and Zn |
| add `--cool 100 --cool-time 300` | Controlled cool-down before switching off |
| add `--noplot` | No live plot window |

- Any of `--T`, `--ramp`, `--hold` left out takes the AuGe default value.
- The sample name is used in the file name: no spaces, no `/ \ : * ? " < > |`.
- **Ctrl+C** stops at any time and turns the supply off.
- Check the first printed line `Temperature program: ...` before leaving the run.

- Checks before heating:
  - **Press DISPLAY OVP** on the 6033A front panel and read the OVP value. It must be above the `V_LIMIT` printed at start-up; otherwise the supply trips and cuts the output during the run.
  - RTD reads about 1085 Ω at room temperature (Keithley front panel, Ω4).

- If the sample test stops with `Heater check failed: ... (open circuit)`:
  - Turn the supply output off, then use a multimeter to check for resistance on the red and gray wires at the back and at the ceramic-bead side.
  - Reading resistance: the wiring is connected; run the test again.
  - No reading: a connection is broken at that point; fix it before heating.

## 4. Melting-point calibration

The RTD sits next to the stage, so its reading is not exactly the sample temperature. Three metals with known melting points are used as references:

| Key | Metal | Melting point |
|---|---|---|
| 1 | In | 156.599 °C |
| 2 | Sn | 231.928 °C |
| 3 | Zn | 419.527 °C |

1. Put a small piece (1–2 mm, with sharp edges) of each metal on the Si substrate, where the samples go. Place them the same way as the samples, and make sure all three can be seen through the window.
2. Run `py anneal_pid.py --calibrate`: one continuous ramp from room temperature to 500 °C at 60 °C/min.
3. When a metal melts (edges round off, it turns into a shiny bead), click the terminal and **type the number + Enter**. Other keys are ignored; marking the same metal again replaces the earlier mark.
4. The run stops when all three are marked, or at 500 °C. The marked points are saved to `calibration.json`, also if the run stops early (all calibrations are kept; `latest` is used).

The correction is piecewise linear through room temperature and each marked point: between two points, the actual temperature is interpolated on the straight line joining them; beyond the last point, the last segment is extended.

- Room temperature is the RTD reading at the start of the calibration run (RTD = actual there).
- After a calibration, every run shows and logs the actual temperature.
- Control is still on the RTD reading, unless `--actual` is used.
- The faster the ramp, the more the metals lag behind the RTD, so the marks come out high. Lower `CAL_RATE` for a more accurate calibration.
- Recalibrate after moving the RTD, changing the stage or substrate, or changing the gas or pressure.

## 5. Output files

All are written to the folder the program is run from.

**`<sample>_anneal_<date>_<time>.csv`**
- Header lines (`#`): date, sample, note, temperature program, PID settings, heater resistance and supply limits, RTD settings, calibration used.
- One row per control step (0.25 s, set by DT):

| Column | Meaning |
|---|---|
| `time_s` | Time since start |
| `setpoint_C` | Setpoint (RTD scale) |
| `T_C` | RTD temperatures |
| `T_actual_C` | Actual temperature from the calibration (nan without one) |
| `R_ohm` | RTD resistance |
| `u` | PID output, fraction of `P_MAX` |
| `Vout`, `Iout`, `P_W` | Measured supply output |
| `R_filament_ohm` | Tungsten resistance V/I (rises with temperature) |
| `stage` | e.g. `ramp->450 (30 s left)`, `hold 450 (60 s left)` |

**`<same name>.png`**: plot of temperature, setpoint, actual temperature and power.

**`calibration.json`**: calibration history.

Logging stops when the supply turns off, so natural cooling after the run is not recorded.

## 6. How it works

Every DT = 0.25 s: read the RTD → safety checks → PID → set the supply current → log.

- **Setpoint:** `setpoint_generator` makes a linear ramp from the measured start temperature to the target, then a hold.
- **PID:** controls the supply current (the voltage is fixed at `V_LIMIT`). The derivative acts on the measurement, and anti-windup stops integrating while the output is saturated.
- **Supply limits** (`HP6033A.auto_limits`, once at start-up):
  1. Measure the stage resistance with 1 A / 2 V, reading every 0.5 s until V/I is stable (at most `PROBE_SETTLE`), and refer it back to room temperature.
  2. Set `I_MAX = sqrt(P_MAX / R_cold)` and `V_LIMIT = sqrt(P_MAX * 3 * R_cold)`.
- **Power cap** (`update_resistance`, every step): `I <= sqrt(P_MAX / R)` (at most `I_ABS_MAX`) from the measured tungsten resistance, so the power never exceeds `P_MAX` and the PID output equals the fraction of `P_MAX`.
- **RTD conversion** (`rtd_ohm_to_c`): Callendar–Van Dusen equation (IEC 60751), solved for T:

  ```
  R = R0 * (1 + A*T + B*T^2)
  T = (-A + sqrt(A^2 - 4*B*(1 - R/R0))) / (2*B)
  R0 = 1000 ohm (Pt1000), A = 3.9083e-3 /°C, B = -5.775e-7 /°C^2
  ```

**Safety stops:**

- Temperature > `T_ABORT` (530 °C), on the RTD or the actual temperature.
- RTD open (> 1 MΩ) or reading below −50 °C.
- `MAX_BAD_READS` GPIB failures in a row.
- Output ≥ 95 % for 30 s with < 5 °C rise (RTD detached or heater open).
- Heater open or out of range at start-up (0.005–20 Ω).
- Any error or Ctrl+C.

## 7. Settings

| Setting                                         | Default               | Notes                                                        |
| ----------------------------------------------- | --------------------- | ------------------------------------------------------------ |
| **Instruments**                                 |                       |                                                              |
| `PSU_ADDR`                                      | `GPIB0::5::INSTR`     | HP 6033A address; `"auto"` searches the bus                  |
| `DMM_ADDR`                                      | `GPIB0::16::INSTR`    | Keithley 2000 address; `"auto"` searches the bus             |
| `RTDS`                                          | `[("auto", None)]`    | List of (Keithley address, scanner channel); `"auto"` = `DMM_ADDR`. Add an entry for a second RTD |
| **RTD**                                         |                       |                                                              |
| `RTD_R0`                                        | 1000 Ω                | Resistance at 0 °C (Pt1000)                                  |
| `RTD_A`, `RTD_B`                                | 3.9083e-3, −5.775e-7  | Callendar–Van Dusen coefficients (IEC 60751)                 |
| `CONTROL_ON`                                    | `"mean"`              | With several RTDs: control on the mean, or `"max"` for the hottest |
| **Default program**                             |                       |                                                              |
| `DEFAULT_NAME`                                  | `"AuGe"`              | Name printed and written to the note                         |
| `DEFAULT_T`, `DEFAULT_RAMP`, `DEFAULT_HOLD`     | 450 °C, 120 s, 120 s  | Used for any of `--T`, `--ramp`, `--hold` not given          |
| **Control**                                     |                       |                                                              |
| `KP`, `KI`, `KD`                                | 0.02, 0.0005, 0       | PID gains; initial values, not yet tuned                     |
| `DT`                                            | 0.25 s                | Control and logging period                                   |
| **Heater and supply**                           |                       |                                                              |
| `P_MAX`                                         | 150 W                 | Heater power cap (6033A rating is 200 W)                     |
| `W_HOT_RATIO`                                   | 3.0                   | Tungsten R(hot)/R(room), used for `V_LIMIT`                  |
| `I_ABS_MAX`, `V_ABS_MAX`                        | 25 A, 20 V            | Hard current / voltage caps; check the feedthrough current rating |
| `PROBE_I`, `PROBE_V`                            | 1 A, 2 V              | Current and compliance for the start-up resistance check     |
| `PROBE_SETTLE`                                  | 5 s                   | Max wait for the start-up reading to settle                  |
| `R_COLD_MIN`, `R_COLD_MAX`                      | 0.005 Ω, 20 Ω         | Allowed stage resistance; outside = short or bad contact     |
| **Safety**                                      |                       |                                                              |
| `T_ABORT`                                       | 530 °C                | Supply off above this (RTD or actual temperature); must stay above `CAL_END` |
| `T_SENSOR_MIN`                                  | −50 °C                | RTD reading below this = shorted or miswired                 |
| `RTD_OPEN_OHM`                                  | 1e6 Ω                 | RTD resistance above this = open                             |
| `RTD_MAX_DIFF`                                  | 50 °C                 | With two RTDs: max allowed difference                        |
| `MAX_BAD_READS`                                 | 5                     | Consecutive GPIB read failures before stopping               |
| `STALL_U`, `STALL_TIME`, `STALL_MIN_RISE`       | 0.95, 30 s, 5 °C      | Output ≥ 95 % for 30 s with < 5 °C rise → stop. Raise `STALL_TIME` if it trips at the start of heating |
| **Calibration**                                 |                       |                                                              |
| `CAL_METALS`                                    | 1 In, 2 Sn, 3 Zn      | Key typed in the terminal → (metal, melting point)            |
| `CAL_END`                                       | 500 °C                | End of the calibration ramp (stops earlier once all are marked) |
| `CAL_RATE`                                      | 60 °C/min             | Calibration ramp rate; lower for less lag and better accuracy |
| `CAL_FILE`                                      | `calibration.json`    | Calibration history file                                     |
| **Display**                                     |                       |                                                              |
| `LIVE_PLOT`                                     | `True`                | Live plot window (`--noplot` turns it off for one run)       |

## 8. Main functions

| Function / class | What it does |
|---|---|
| `rtd_ohm_to_c(r)` | Pt1000 resistance → temperature (Callendar–Van Dusen, T ≥ 0 °C) |
| `Keithley2000` | Opens the meter and sets 4-wire resistance, fixed range, 1 PLC, filter off |
| `Keithley2000.read_ohm(channel)` | One fresh resistance reading (`:READ?`); `channel` only with a scanner card |
| `HP6033A` | Opens the supply; clears errors, output off, foldback off |
| `HP6033A.auto_limits(t_stage)` | Probes the stage with 1 A / 2 V, checks for open circuit or out-of-range resistance, refers it to room temperature, sets `I_MAX` and `V_LIMIT` |
| `HP6033A.update_resistance(r)` | Lowers the current limit to `sqrt(P_MAX / R)` from the measured tungsten resistance (power cap) |
| `HP6033A.set_output(u)` | Sets the current to `i_lim * sqrt(u)`, so power = `u * P_MAX` |
| `HP6033A.read_vi()` | Reads the measured output voltage and current |
| `HP6033A.off()` | Zero voltage and current, output off; called on every exit |
| `PID.update(sp, meas, dt)` | One PID step; derivative on measurement, anti-windup, output clamped to 0–1 |
| `setpoint_generator(t0, profile)` | Yields the setpoint every DT: linear ramp to each target, then hold |
| `find_instruments(rm)` | Searches the GPIB bus for the Keithley and the 6033A when an address is `"auto"` |
| `list_instruments()` | `--list`: prints every VISA address and its `*IDN?` reply |
| `read_rtds(dmms)` | Reads all RTDs; stops on an open or shorted RTD |
| `start_key_listener()` | Calibration: background thread that queues the numbers typed in the terminal |
| `save_calibration(entry)` / `load_calibration()` | Writes / reads `calibration.json` |
| `cal_table(cal)` | Calibration points as (RTD reading, actual) pairs, starting at room temperature |
| `rtd_to_actual(t, cal)` / `actual_to_rtd(t, cal)` | RTD reading ↔ actual sample temperature (piecewise-linear correction) |
