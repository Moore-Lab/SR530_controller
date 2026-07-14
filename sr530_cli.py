"""
sr530_cli.py — command-line control of the SRS SR530 lock-in amplifier.

Every instrument control is reachable from the shell.  Examples:

    python sr530_cli.py status
    python sr530_cli.py snapshot
    python sr530_cli.py read r
    python sr530_cli.py get sensitivity
    python sr530_cli.py set sensitivity 17          # 2 mV full scale
    python sr530_cli.py set pre-tc 7                # 1 s
    python sr530_cli.py set notch2x off
    python sr530_cli.py set phase 0
    python sr530_cli.py auto phase
    python sr530_cli.py autorange
    python sr530_cli.py find-signal --expect-freq 100
    python sr530_cli.py monitor --interval 1 --count 10 --csv log.csv
    python sr530_cli.py raw "G"                     # raw command passthrough
    python sr530_cli.py tables

Default port/baud: COM11 / 19200 (override with --port/--baud or the
SR530_PORT / SR530_BAUD environment variables).
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

from sr530_controller import (
    SR530Controller,
    SENSITIVITY_TABLE,
    PRE_TIME_CONSTANT_TABLE,
    POST_TIME_CONSTANT_TABLE,
    DYNAMIC_RESERVE_TABLE,
    DISPLAY_MODE_TABLE,
    TRIGGER_MODE_TABLE,
    REFERENCE_MODE_TABLE,
    ENBW_TABLE,
    sensitivity_index_to_volts,
    pre_tc_index_to_seconds,
)

DEFAULT_PORT = os.environ.get("SR530_PORT", "COM11")
DEFAULT_BAUD = int(os.environ.get("SR530_BAUD", "19200"))


def si(volts: float) -> str:
    """Format a voltage with an SI prefix."""
    a = abs(volts)
    if a >= 1.0 or a == 0.0:
        return f"{volts:.4G} V"
    if a >= 1e-3:
        return f"{volts * 1e3:.4G} mV"
    if a >= 1e-6:
        return f"{volts * 1e6:.4G} uV"
    return f"{volts * 1e9:.4G} nV"


def positive_int(s: str) -> int:
    v = int(s)
    if v < 1:
        raise argparse.ArgumentTypeError(f"must be a positive integer, got {v}")
    return v


def parse_bool(s: str) -> bool:
    v = s.strip().lower()
    if v in ("1", "on", "true", "yes", "in"):
        return True
    if v in ("0", "off", "false", "no", "out"):
        return False
    raise argparse.ArgumentTypeError(f"expected on/off, got {s!r}")


# ---------------------------------------------------------------------------
# get/set parameter registry:  name -> (getter, setter, value-parser, help)
# ---------------------------------------------------------------------------

def _build_params(lia: SR530Controller) -> dict:
    return {
        "sensitivity": (
            lambda: f"{lia.get_sensitivity()}  ({lia.get_sensitivity_label()})",
            lambda v: lia.set_sensitivity(int(v)),
            "index 1-24 (see `tables`)",
        ),
        "pre-tc": (
            lambda: f"{lia.get_pre_time_constant()}  "
                    f"({PRE_TIME_CONSTANT_TABLE.get(lia.get_pre_time_constant(), '?')})",
            lambda v: lia.set_pre_time_constant(int(v)),
            "index 1-11 (see `tables`)",
        ),
        "post-tc": (
            lambda: f"{lia.get_post_time_constant()}  "
                    f"({POST_TIME_CONSTANT_TABLE.get(lia.get_post_time_constant(), '?')})",
            lambda v: lia.set_post_time_constant(int(v)),
            "0=none, 1=0.1s, 2=1s",
        ),
        "reserve": (
            lambda: f"{lia.get_dynamic_reserve()}  "
                    f"({DYNAMIC_RESERVE_TABLE.get(lia.get_dynamic_reserve(), '?')})",
            lambda v: lia.set_dynamic_reserve(int(v)),
            "0=LOW, 1=NORM, 2=HIGH",
        ),
        "phase": (
            lambda: f"{lia.get_phase():.2f} deg",
            lambda v: lia.set_phase(float(v)),
            "degrees (set up to ±999)",
        ),
        "bandpass": (
            lambda: "on" if lia.get_bandpass_filter() else "off",
            lambda v: lia.set_bandpass_filter(parse_bool(v)),
            "on/off — tracking bandpass filter",
        ),
        "notch1x": (
            lambda: "on" if lia.get_line_notch() else "off",
            lambda v: lia.set_line_notch(parse_bool(v)),
            "on/off — line-frequency notch",
        ),
        "notch2x": (
            lambda: "on" if lia.get_line2x_notch() else "off",
            lambda v: lia.set_line2x_notch(parse_bool(v)),
            "on/off — 2x line-frequency notch",
        ),
        "refmode": (
            lambda: REFERENCE_MODE_TABLE.get(lia.get_reference_mode(), "?"),
            lambda v: lia.set_reference_mode({"f": 0, "2f": 1}.get(v.lower(), int(v) if v in "01" else -1)),
            "f or 2f",
        ),
        "trigger": (
            lambda: f"{lia.get_trigger_mode()}  "
                    f"({TRIGGER_MODE_TABLE.get(lia.get_trigger_mode(), '?')})",
            lambda v: lia.set_trigger_mode(int(v)),
            "0=rising, 1=symmetric (sine), 2=falling",
        ),
        "enbw": (
            lambda: f"{lia.get_enbw()}  ({ENBW_TABLE.get(lia.get_enbw(), '?')})",
            lambda v: lia.set_enbw(int(v)),
            "0=1 Hz, 1=10 Hz (noise displays)",
        ),
        "display": (
            lambda: f"{lia.get_display_mode()}  "
                    f"({DISPLAY_MODE_TABLE.get(lia.get_display_mode(), '?')})",
            lambda v: lia.set_display_mode(int(v)),
            "0=X/Y, 1=offsets, 2=R/theta, 3=Roff/theta, 4=noise, 5=D/A",
        ),
        "expand1": (
            lambda: "on" if lia.get_expand(1) else "off",
            lambda v: lia.set_expand(1, parse_bool(v)),
            "on/off — channel 1 ×10 expand",
        ),
        "expand2": (
            lambda: "on" if lia.get_expand(2) else "off",
            lambda v: lia.set_expand(2, parse_bool(v)),
            "on/off — channel 2 ×10 expand",
        ),
        "offset-x": (
            lambda: "on" if lia.get_offset_enabled("X") else "off",
            lambda v: lia.set_offset("X", parse_bool(v)),
            "on/off (use `auto x` to set the value)",
        ),
        "offset-y": (
            lambda: "on" if lia.get_offset_enabled("Y") else "off",
            lambda v: lia.set_offset("Y", parse_bool(v)),
            "on/off",
        ),
        "offset-r": (
            lambda: "on" if lia.get_offset_enabled("R") else "off",
            lambda v: lia.set_offset("R", parse_bool(v)),
            "on/off",
        ),
        "remote": (
            lambda: str(lia.get_remote()),
            lambda v: lia.set_remote(int(v)),
            "0=local, 1=remote, 2=lockout",
        ),
        "wait": (
            lambda: str(lia.get_wait_interval()),
            lambda v: lia.set_wait_interval(int(v)),
            "RS232 TX delay, n×4 ms (0-255)",
        ),
        "freq": (
            lambda: f"{lia.get_frequency()} Hz",
            None,
            "reference frequency (read-only)",
        ),
        "preamp": (
            lambda: "installed" if lia.has_preamp() else "not installed",
            None,
            "SRS preamp presence (read-only)",
        ),
    }


# ---------------------------------------------------------------------------
# Subcommand handlers
# ---------------------------------------------------------------------------

def cmd_status(lia: SR530Controller, args) -> int:
    status = lia.get_status()
    flags = lia.decode_status(status)
    print(f"status byte: {status} (0b{status:08b})")
    if flags:
        for f in flags:
            print(f"  - {f}")
    else:
        print("  no flags set (no overload, reference detected and locked)")
    print("note: the status byte latches events since the last read and is now cleared")
    return 0


def cmd_snapshot(lia: SR530Controller, args) -> int:
    s = lia.snapshot()
    print(f"X = {si(s['x'])}   ({s['x_frac'] * 100:+.2f}% FS)")
    print(f"Y = {si(s['y'])}   ({s['y_frac'] * 100:+.2f}% FS)")
    print(f"R = {si(s['r'])}   ({s['r_frac'] * 100:.2f}% FS)")
    print(f"theta = {s['theta']:+.2f} deg")
    print(f"ref frequency = {s['frequency']} Hz   (mode: {s['ref_mode']}, trigger: {s['trigger']})")
    print(f"ref phase shift = {s['phase']:+.2f} deg")
    print(f"sensitivity = {s['sensitivity']} (index {s['sensitivity_idx']})")
    print(f"dynamic reserve = {s['reserve']}")
    print(f"pre TC = {s['pre_tc']}   post TC = {s['post_tc']}")
    print(f"filters: bandpass={'in' if s['bandpass'] else 'out'}  "
          f"notch1x={'in' if s['notch_1x'] else 'out'}  "
          f"notch2x={'in' if s['notch_2x'] else 'out'}")
    if s["status_flags"]:
        print(f"status flags since last read: {', '.join(s['status_flags'])}")
    else:
        print("status: clean (no overload, locked, reference present)")
    return 0


def cmd_read(lia: SR530Controller, args) -> int:
    what = args.quantity
    if what == "x":
        print(si(lia.get_x()))
    elif what == "y":
        print(si(lia.get_y()))
    elif what == "xy":
        x, y = lia.get_xy()
        print(f"X = {si(x)}   Y = {si(y)}")
    elif what == "r":
        print(si(lia.get_r()))
    elif what == "theta":
        print(f"{lia.get_theta():+.2f} deg")
    elif what == "rtheta":
        x, y = lia.get_xy()
        print(f"R = {si(math.hypot(x, y))}   theta = {math.degrees(math.atan2(y, x)):+.2f} deg")
    elif what == "ch1":
        print(lia.get_channel1())
    elif what == "ch2":
        print(lia.get_channel2())
    elif what == "freq":
        print(f"{lia.get_frequency()} Hz")
    elif what.startswith("adc"):
        n = int(what[3:])
        print(f"{lia.get_analog_port(n):.4f} V")
    return 0


def cmd_get(lia: SR530Controller, args) -> int:
    params = _build_params(lia)
    if args.param == "all":
        for name, (getter, _, _) in params.items():
            try:
                print(f"{name:12s} = {getter()}")
            except Exception as exc:
                print(f"{name:12s} = <error: {exc}>")
        return 0
    if args.param not in params:
        print(f"unknown parameter {args.param!r}; choose from: all, {', '.join(params)}")
        return 2
    print(params[args.param][0]())
    return 0


def cmd_set(lia: SR530Controller, args) -> int:
    params = _build_params(lia)
    if args.param not in params:
        print(f"unknown parameter {args.param!r}; choose from: {', '.join(params)}")
        return 2
    getter, setter, help_text = params[args.param]
    if setter is None:
        print(f"{args.param} is read-only ({help_text})")
        return 2
    setter(args.value)
    time.sleep(0.1)
    # verify by reading back
    status = lia.get_status()
    readback = getter()
    print(f"{args.param} = {readback}")
    flags = lia.decode_status(status)
    bad = [f for f in flags if "parameter" in f or "command error" in f]
    if bad:
        print(f"WARNING: instrument flagged: {', '.join(bad)}")
        return 1
    return 0


def cmd_auto(lia: SR530Controller, args) -> int:
    if args.function == "phase":
        lia.auto_phase()
        print("auto-phase executed; settling...")
        lia.wait_settle(5)
        x, y = lia.get_xy()
        print(f"phase = {lia.get_phase():+.2f} deg   X = {si(x)}   Y = {si(y)}")
    else:
        lia.auto_offset(args.function)
        print(f"auto-offset executed on {args.function.upper()}")
    return 0


def cmd_autorange(lia: SR530Controller, args) -> int:
    idx = lia.auto_range(target_low=args.low, target_high=args.high, verbose=True)
    print(f"final sensitivity: index {idx} ({SENSITIVITY_TABLE[idx]})")
    return 0


def cmd_monitor(lia: SR530Controller, args) -> int:
    # autoscale bookkeeping: thresholds 10%/90% with the SR530's ×2/×2.5
    # steps give hysteresis (90% steps to 36-45%, 10% steps to 20-25%),
    # so the range cannot oscillate
    min_idx = 1 if lia.has_preamp() else 4
    settle = max(0.5, 5 * pre_tc_index_to_seconds(lia.get_pre_time_constant()))
    csv_file = None
    if args.csv:
        try:
            # line-buffered so rows hit disk as they are taken
            csv_file = open(args.csv, "w", encoding="utf-8", buffering=1)
        except OSError as exc:
            print(f"cannot open CSV file {args.csv}: {exc}")
            return 1
        csv_file.write("time_s,x_V,y_V,r_V,theta_deg,freq_Hz,status\n")
    t0 = time.time()
    n = 0
    try:
        while args.count == 0 or n < args.count:
            vals = lia._query_multi(["QX", "QY", "F", "G", "Y"])
            t = time.time() - t0
            x, y = float(vals[0]), float(vals[1])
            freq, idx, status = float(vals[2]), int(vals[3]), int(vals[4])
            r = math.hypot(x, y)
            theta = math.degrees(math.atan2(y, x))
            frac = r / sensitivity_index_to_volts(idx)
            overloaded = bool(status & 0x10)
            flags = ",".join(lia.decode_status(status)) or "ok"
            print(f"t={t:7.2f}s  X={si(x):>12s}  Y={si(y):>12s}  R={si(r):>12s}  "
                  f"th={theta:+7.2f}d  f={freq:g}Hz  "
                  f"[{SENSITIVITY_TABLE[idx]} FS, {frac * 100:.0f}%]  [{flags}]")
            if csv_file:
                csv_file.write(f"{t:.3f},{x:.6E},{y:.6E},{r:.6E},{theta:.3f},{freq:g},{status}\n")
            if args.autoscale:
                new_idx = idx
                if (overloaded or frac > 0.90) and idx < 24:
                    new_idx = idx + 1                     # less sensitive
                elif frac < 0.10 and idx > min_idx:
                    new_idx = idx - 1                     # more sensitive
                if new_idx != idx:
                    lia.set_sensitivity(new_idx)
                    print(f"  autoscale: {'OVERLOAD, ' if overloaded else ''}"
                          f"R at {frac * 100:.0f}% FS -> sensitivity "
                          f"{SENSITIVITY_TABLE[new_idx]} (settling {settle:.1f}s)")
                    time.sleep(settle)
            n += 1
            time.sleep(args.interval)
    except KeyboardInterrupt:
        pass
    finally:
        if csv_file:
            csv_file.close()
            print(f"wrote {args.csv}")
    return 0


def cmd_raw(lia: SR530Controller, args) -> int:
    cmd = " ".join(args.command)
    try:
        print(lia.raw_query(cmd))
    except TimeoutError:
        print("(no response — OK for set-type commands)")
    return 0


def cmd_tables(lia, args) -> int:
    print("Sensitivity (G n):")
    for i, label in SENSITIVITY_TABLE.items():
        extra = "  [needs preamp]" if i <= 3 else ""
        print(f"  {i:2d}  {label}{extra}")
    print("\nPre time constant (T 1,n):")
    for i, label in PRE_TIME_CONSTANT_TABLE.items():
        print(f"  {i:2d}  {label}")
    print("\nPost time constant (T 2,n):")
    for i, label in POST_TIME_CONSTANT_TABLE.items():
        print(f"  {i:2d}  {label}")
    print("\nDynamic reserve (D n):")
    for i, label in DYNAMIC_RESERVE_TABLE.items():
        print(f"  {i:2d}  {label}")
    print("\nDisplay modes (S n):")
    for i, label in DISPLAY_MODE_TABLE.items():
        print(f"  {i:2d}  {label}")
    print("\nTrigger modes (R n):")
    for i, label in TRIGGER_MODE_TABLE.items():
        print(f"  {i:2d}  {label}")
    return 0


def cmd_keypress(lia: SR530Controller, args) -> int:
    lia.press_key(args.n)
    print(f"pressed key {args.n}")
    return 0


def cmd_adc(lia: SR530Controller, args) -> int:
    print(f"{lia.get_analog_port(args.n):.4f} V")
    return 0


def cmd_dac(lia: SR530Controller, args) -> int:
    lia.set_analog_output(args.n, args.volts)
    print(f"X{args.n} set to {args.volts:.4f} V")
    return 0


def cmd_reset(lia: SR530Controller, args) -> int:
    lia.reset()
    print("Z sent — instrument reset to factory defaults (ERR LED on ~3 s)")
    return 0


def cmd_find_signal(lia: SR530Controller, args) -> int:
    """
    Closed-loop signal acquisition:
      1. check the reference (frequency present, lock stable)
      2. configure filters and time constant
      3. auto-range the sensitivity
      4. auto-phase to rotate the signal into X
      5. take repeated readings and report mean ± std
    """
    print("=== SR530 find-signal ===")

    # -- 1. reference check ------------------------------------------------
    lia.get_status()                                     # clear stale flags
    freq = lia.get_frequency()
    print(f"reference frequency: {freq} Hz", end="")
    if args.expect_freq:
        ok = abs(freq - args.expect_freq) <= max(2.0, 0.05 * args.expect_freq)
        print(f"  (expected ~{args.expect_freq} Hz: {'OK' if ok else 'MISMATCH'})")
        if not ok:
            print("reference frequency does not match expectation — check REF input")
            return 1
    else:
        print()

    print("watching reference lock for", args.lock_watch, "s ...")
    unlock_events = 0
    t0 = time.time()
    while time.time() - t0 < args.lock_watch:
        time.sleep(0.5)
        st = lia.get_status()
        if st & 0x04:
            print("  NO REFERENCE detected — aborting; check the reference input")
            return 1
        if st & 0x08:
            unlock_events += 1
    if unlock_events:
        print(f"  WARNING: {unlock_events} unlock event(s) during watch window; "
              f"lock may be marginal (check ref amplitude / trigger mode)")
    else:
        print("  reference locked and stable")

    # -- 2. configuration --------------------------------------------------
    if args.trigger is not None:
        lia.set_trigger_mode(args.trigger)
        print(f"trigger mode: {TRIGGER_MODE_TABLE[args.trigger]}")
    if args.ref_2f:
        lia.set_reference_mode(1)
    else:
        lia.set_reference_mode(0)
    lia.set_expand(1, False)
    lia.set_expand(2, False)
    lia.set_offset("X", False)
    lia.set_offset("Y", False)
    lia.set_offset("R", False)
    lia.set_bandpass_filter(not args.no_bandpass)
    if args.notches == "auto":
        # notch filters sit at line f and 2×line f; take them out if the
        # measurement frequency is within a factor ~2 of either notch
        f_meas = args.expect_freq or freq
        n1 = not (30.0 <= f_meas <= 120.0)
        n2 = not (60.0 <= f_meas <= 240.0)
        lia.set_line_notch(n1)
        lia.set_line2x_notch(n2)
        print(f"filters: bandpass={'in' if not args.no_bandpass else 'out'}, "
              f"notch1x={'in' if n1 else 'out'}, notch2x={'in' if n2 else 'out'} "
              f"(auto for {f_meas:g} Hz)")
    else:
        want = args.notches == "in"
        lia.set_line_notch(want)
        lia.set_line2x_notch(want)
        print(f"filters: bandpass={'in' if not args.no_bandpass else 'out'}, "
              f"notches {'in' if want else 'out'}")
    lia.set_dynamic_reserve(args.reserve)
    lia.set_pre_time_constant(args.tc)
    lia.set_post_time_constant(args.post_tc)
    print(f"reserve={DYNAMIC_RESERVE_TABLE[args.reserve]}, "
          f"pre TC={PRE_TIME_CONSTANT_TABLE[args.tc]}, "
          f"post TC={POST_TIME_CONSTANT_TABLE[args.post_tc]}")

    # -- 3. auto-range -----------------------------------------------------
    print("auto-ranging sensitivity ...")
    idx = lia.auto_range(target_low=args.low, target_high=args.high, verbose=True)
    print(f"sensitivity: {SENSITIVITY_TABLE[idx]} (index {idx})")

    # -- 4. auto-phase -----------------------------------------------------
    if not args.no_autophase:
        lia.auto_phase()
        lia.wait_settle(5)
        print(f"auto-phase done: ref phase shift = {lia.get_phase():+.2f} deg")

    # -- 5. measure ----------------------------------------------------------
    print(f"measuring {args.samples} samples ...")
    xs, ys = [], []
    lia.get_status()                                     # clear flags
    for _ in range(args.samples):
        x, y = lia.get_xy()
        xs.append(x)
        ys.append(y)
        time.sleep(args.sample_interval)
    st = lia.get_status()
    n = len(xs)
    mx = sum(xs) / n
    my = sum(ys) / n
    sx = (sum((v - mx) ** 2 for v in xs) / max(1, n - 1)) ** 0.5
    sy = (sum((v - my) ** 2 for v in ys) / max(1, n - 1)) ** 0.5
    r = math.hypot(mx, my)
    theta = math.degrees(math.atan2(my, mx))
    fs = sensitivity_index_to_volts(idx)

    print()
    print("=== RESULT ===")
    print(f"X = {si(mx)} +/- {si(sx)}")
    print(f"Y = {si(my)} +/- {si(sy)}")
    print(f"R = {si(r)}   ({r / fs * 100:.1f}% of {SENSITIVITY_TABLE[idx]} full scale)")
    print(f"theta = {theta:+.2f} deg")
    print(f"reference = {lia.get_frequency()} Hz")
    flags = lia.decode_status(st)
    if flags:
        print(f"status flags during measurement: {', '.join(flags)}")
    else:
        print("status: clean during measurement (locked, no overload)")

    snr = r / max(sx, sy, 1e-15)
    if r > 3 * max(sx, sy):
        print(f"SIGNAL FOUND: R = {si(r)} at {theta:+.1f} deg  (R/sigma ~ {snr:.0f})")
        return 0
    print("signal not clearly above noise — check connections and reference")
    return 1


# ---------------------------------------------------------------------------
# Argument parsing
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="sr530_cli",
        description="Command-line control of the SRS SR530 lock-in amplifier",
    )
    ap.add_argument("--port", default=DEFAULT_PORT, help=f"serial port (default {DEFAULT_PORT})")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"baud rate (default {DEFAULT_BAUD})")
    ap.add_argument("--timeout", type=float, default=2.0, help="serial timeout in s")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status", help="read and decode the status byte").set_defaults(fn=cmd_status)
    sub.add_parser("snapshot", aliases=["snap"], help="read everything").set_defaults(fn=cmd_snapshot)

    p = sub.add_parser("read", help="read one quantity")
    p.add_argument("quantity", choices=["x", "y", "xy", "r", "theta", "rtheta", "ch1", "ch2",
                                        "freq", "adc1", "adc2", "adc3", "adc4", "adc5", "adc6"])
    p.set_defaults(fn=cmd_read)

    p = sub.add_parser("get", help="get a named parameter (or 'all')")
    p.add_argument("param")
    p.set_defaults(fn=cmd_get)

    p = sub.add_parser("set", help="set a named parameter")
    p.add_argument("param")
    p.add_argument("value")
    p.set_defaults(fn=cmd_set)

    p = sub.add_parser("auto", help="auto-offset X/Y/R or auto-phase")
    p.add_argument("function", choices=["x", "y", "r", "phase"])
    p.set_defaults(fn=cmd_auto)

    p = sub.add_parser("autorange", help="auto-adjust sensitivity to fit the signal")
    p.add_argument("--low", type=float, default=0.15, help="target lower fraction of FS")
    p.add_argument("--high", type=float, default=0.80, help="target upper fraction of FS")
    p.set_defaults(fn=cmd_autorange)

    p = sub.add_parser("find-signal", help="closed-loop: configure, range, phase, measure")
    p.add_argument("--expect-freq", type=float, default=None, help="expected reference frequency in Hz")
    p.add_argument("--tc", type=int, choices=range(1, 12), metavar="{1-11}", default=6,
                   help="pre time-constant index 1-11 (default 6 = 300 ms)")
    p.add_argument("--post-tc", type=int, choices=[0, 1, 2], default=0,
                   help="post TC index 0-2 (default 0 = none)")
    p.add_argument("--reserve", type=int, choices=[0, 1, 2], default=0,
                   help="dynamic reserve 0/1/2 (default 0 = LOW)")
    p.add_argument("--notches", choices=["auto", "in", "out"], default="auto",
                   help="line notch filters (default: auto by frequency)")
    p.add_argument("--no-bandpass", action="store_true", help="take the bandpass filter out")
    p.add_argument("--ref-2f", action="store_true", help="detect at 2× reference frequency")
    p.add_argument("--trigger", type=int, choices=[0, 1, 2], default=None,
                   help="reference trigger: 0=rising, 1=symmetric, 2=falling (default: keep current)")
    p.add_argument("--no-autophase", action="store_true", help="keep the current phase setting")
    p.add_argument("--low", type=float, default=0.15)
    p.add_argument("--high", type=float, default=0.80)
    p.add_argument("--samples", type=positive_int, default=10, help="number of readings to average")
    p.add_argument("--sample-interval", type=float, default=0.5, help="seconds between readings")
    p.add_argument("--lock-watch", type=float, default=5.0, help="seconds to watch lock status")
    p.set_defaults(fn=cmd_find_signal)

    p = sub.add_parser("monitor", help="poll X/Y/R/theta continuously")
    p.add_argument("--interval", type=float, default=1.0)
    p.add_argument("--count", type=int, default=0, help="number of readings (0 = until Ctrl-C)")
    p.add_argument("--csv", default=None, help="write readings to CSV file")
    p.add_argument("--autoscale", action="store_true",
                   help="re-range sensitivity automatically if the signal overloads or shrinks")
    p.set_defaults(fn=cmd_monitor)

    p = sub.add_parser("raw", help="send a raw command string (e.g. raw \"G\" )")
    p.add_argument("command", nargs="+")
    p.set_defaults(fn=cmd_raw)

    sub.add_parser("tables", help="print index tables").set_defaults(fn=cmd_tables)

    p = sub.add_parser("keypress", help="simulate front-panel key 1-32")
    p.add_argument("n", type=int)
    p.set_defaults(fn=cmd_keypress)

    p = sub.add_parser("adc", help="read rear-panel analog port 1-6")
    p.add_argument("n", type=int)
    p.set_defaults(fn=cmd_adc)

    p = sub.add_parser("dac", help="set rear-panel analog output 5 or 6")
    p.add_argument("n", type=int)
    p.add_argument("volts", type=float)
    p.set_defaults(fn=cmd_dac)

    sub.add_parser("reset", help="Z command — factory reset").set_defaults(fn=cmd_reset)

    return ap


def main(argv=None) -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except AttributeError:
        pass
    args = build_parser().parse_args(argv)

    if args.cmd == "tables":                # no hardware needed
        return cmd_tables(None, args)

    lia = SR530Controller(args.port, baudrate=args.baud, timeout=args.timeout)
    try:
        lia.connect()
    except Exception as exc:
        print(f"could not open {args.port}: {exc}")
        return 1
    try:
        return args.fn(lia, args)
    except (ValueError, argparse.ArgumentTypeError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    finally:
        lia.disconnect()


if __name__ == "__main__":
    sys.exit(main())
