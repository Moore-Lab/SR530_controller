# SR530 Lock-In Amplifier Controller

Standalone command-line tool, Python driver, and PyQt5 GUI for the **Stanford Research Systems SR530** lock-in amplifier over RS232.

Designed for use in the Yale Moore Lab optically levitated microsphere experiment (usphere-Q), and importable as a git submodule into any Python project.

---

## Hardware setup

- Connect the SR530 rear RS-232 port to a USB-to-RS232 adapter (DB-25 male → DB-9 female adapter required).
- Baud rate, parity, stop bits, and echo mode are set by the rear **SW2** DIP switches (manual p.12).
  All SW2 switches **UP** = 19200 baud, no parity, 2 stop bits, no echo (the configuration this code expects; framing is always 8 data bits).
- Protocol: commands are CR-terminated; with echo off the SR530 answers with a **bare CR** terminator (no LF).
- The instrument powers up inserting a 24 ms delay between transmitted characters (`W 6`); `connect()` sets `W 0` for fast readback.

---

## Command-line interface

```bash
python sr530_cli.py snapshot                 # read everything at once
python sr530_cli.py status                   # decoded status byte
python sr530_cli.py read r                   # X, Y, R, theta, ch1/ch2, freq, adc1-6
python sr530_cli.py get all                  # read every parameter
python sr530_cli.py set sensitivity 17       # 2 mV full scale (indices: `tables`)
python sr530_cli.py set pre-tc 6             # 300 ms
python sr530_cli.py set notch2x off          # filters: bandpass/notch1x/notch2x
python sr530_cli.py set phase 90
python sr530_cli.py auto phase               # AP auto-phase (also: auto x|y|r offsets)
python sr530_cli.py autorange                # walk sensitivity until R fits full scale
python sr530_cli.py find-signal --expect-freq 100   # full closed-loop acquisition
python sr530_cli.py monitor --interval 1 --csv log.csv
python sr530_cli.py monitor --autoscale              # re-ranges itself on overload / shrink
python sr530_cli.py raw "G"                  # raw command passthrough
python sr530_cli.py tables                   # index tables (no hardware needed)
```

Default port/baud are **COM11 / 19200**; override with `--port`/`--baud` or the `SR530_PORT`/`SR530_BAUD` environment variables.

`find-signal` runs the whole acquisition closed-loop: reference check + lock watch, clears stale offsets/expands, filter setup (line notches auto-removed when measuring near 60/120 Hz), dynamic reserve + time constants, sensitivity auto-range, auto-phase, then an averaged measurement with status verification.

The SR530 itself never changes its own sensitivity: past full scale the output clips at ~1.28× FS and the OVLD LED lights (status bit 4). `monitor --autoscale` closes that loop in software — it steps the range up on overload or R > 90% FS and down when R < 10% FS (the 10/90 thresholds cannot oscillate against the instrument's ×2/×2.5 range steps).

Settable parameters (`set <name> <value>`): `sensitivity`, `pre-tc`, `post-tc`, `reserve`, `phase`, `bandpass`, `notch1x`, `notch2x`, `refmode` (f/2f), `trigger`, `enbw`, `display`, `expand1`, `expand2`, `offset-x/y/r`, `remote`, `wait`. Read-only: `freq`, `preamp`.

---

## GUI

```bash
pip install -r requirements.txt
python sr530_gui.py
```

| Tab | Description |
|-----|-------------|
| **Connection** | COM port and baud rate, connect/disconnect, test with a frequency query |
| **Parameters** | Set and read sensitivity, phase, dynamic reserve, pre/post time constants |
| **Monitor** | Live X/Y/R/θ in volts and % of full scale; overload and reference indicators; optional live plot (pyqtgraph) |

---

## Driver API

```python
from sr530_controller import SR530Controller

lia = SR530Controller("COM11", baudrate=19200)
lia.connect()

x = lia.get_x()                  # X in volts (QX)
x, y = lia.get_xy()              # one burst
r = lia.get_r()                  # sqrt(x^2+y^2)

lia.set_sensitivity(17)          # index 1-24 → 10 nV ... 500 mV (see SENSITIVITY_TABLE)
lia.set_pre_time_constant(6)     # index 1-11 → 1 ms ... 100 s
lia.set_post_time_constant(1)    # 0=none, 1=0.1 s, 2=1 s
lia.set_dynamic_reserve(0)       # 0=LOW, 1=NORM, 2=HIGH
lia.set_phase(0.0)
lia.set_bandpass_filter(True)
lia.set_line_notch(False)        # 60 Hz notch
lia.set_line2x_notch(False)      # 120 Hz notch
lia.set_trigger_mode(0)          # 0=rising, 1=symmetric, 2=falling
lia.auto_phase()                 # AP
lia.auto_range()                 # closed-loop sensitivity adjust

snap = lia.snapshot()            # one burst of everything; see docstring for keys
status = lia.get_status()        # NOTE: latched since last read, cleared on read
print(SR530Controller.decode_status(status))

lia.disconnect()
```

Important SR530 facts baked into this driver (manual: SR530m.pdf, "SR530 Command List"):

- Outputs are read with `QX`/`QY` (X/Y BNC values, **in volts**) and `Q1`/`Q2` (channel displays). There is no `Q3`/`Q4`; R and θ are computed from X/Y, or read via display mode `S 2` (`get_r_theta_display()`).
- Sensitivity `G` is indexed **1–24** (10 nV → 500 mV). Indices 1–3 need the SRS preamp (`has_preamp()`).
- Pre TC `T 1,n` is indexed **1–11**; post TC `T 2,n` is **0–2** (none / 0.1 s / 1 s).
- Status byte (`Y`): bit 1 = param out of range, bit 2 = **no reference**, bit 3 = **unlock**, bit 4 = **overload**, bit 7 = command error. The byte latches events and is **cleared on every read**.
- Reference input: AC-coupled, 1 MΩ. Symmetric trigger wants a symmetric waveform ≥100 mVpp (1 Vrms recommended); rising/falling edge modes have ±1 V thresholds (TTL-style pulses, >1 µs wide).

---

## Use as a submodule

```bash
# From within the parent repo:
git submodule add https://github.com/Moore-Lab/SR530_controller resources/SR530_controller
git submodule update --init
```

Then in Python:
```python
import sys
sys.path.insert(0, "resources/SR530_controller")
from sr530_controller import SR530Controller
```
