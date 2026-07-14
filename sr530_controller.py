"""
sr530_controller.py

RS232 driver for the Stanford Research Systems SR530 Lock-In Amplifier.

Requires a USB-to-RS232 adapter (DB-25 male → DB-9 female adapter likely
needed).  Serial framing is always 8 data bits; baud rate, parity, stop
bits, and echo mode are set by the rear SW2 DIP switches (see manual p.12):
all SW2 switches UP = 19200 baud, no parity, 2 stop bits, no echo.

Protocol notes (SR530 manual, "SR530 Command List" p.21-25):
  - Commands are CR-terminated.  With echo OFF (normal computer mode) the
    SR530 terminates each response with a bare CR — no LF.
  - Sensitivity G is indexed 1-24 (10 nV ... 500 mV).  Indices 1-3 need
    the SRS preamp (query with H).
  - Pre time constant T1 is indexed 1-11 (1 ms ... 100 s).
    Post time constant T2 is indexed 0-2 (none, 0.1 s, 1 s).
  - Outputs are read with QX / QY (X and Y BNC values, in VOLTS) and
    Q1 / Q2 (channel display values, which show X/Y, R/θ, offsets, or
    noise depending on the S display mode).  There is no Q3/Q4.
  - Status byte (Y, cleared on read): bit1 param out of range,
    bit2 no reference, bit3 unlock, bit4 overload,
    bit5 auto-offset out of range, bit7 command error.
  - The instrument waits W×4 ms between characters it transmits
    (W defaults to 6 on power-up); set W 0 for fast readback.

Usage:
    lia = SR530Controller("COM11", baudrate=19200)
    lia.connect()
    print(lia.get_frequency())
    print(lia.get_x())            # volts
    lia.set_sensitivity(17)       # 2 mV full scale
    lia.set_phase(0.0)
    lia.disconnect()
"""

from __future__ import annotations

import math
import threading
import time
from typing import Optional

import serial


# ---------------------------------------------------------------------------
# Sensitivity table  (index → label).   Set with G n, query with G.
# Manual p.21: n = 1-24.  1-3 (10/20/50 nV) require the SRS preamp.
# ---------------------------------------------------------------------------

SENSITIVITY_TABLE = {
    1:  "10 nV",
    2:  "20 nV",
    3:  "50 nV",
    4:  "100 nV",
    5:  "200 nV",
    6:  "500 nV",
    7:  "1 µV",
    8:  "2 µV",
    9:  "5 µV",
    10: "10 µV",
    11: "20 µV",
    12: "50 µV",
    13: "100 µV",
    14: "200 µV",
    15: "500 µV",
    16: "1 mV",
    17: "2 mV",
    18: "5 mV",
    19: "10 mV",
    20: "20 mV",
    21: "50 mV",
    22: "100 mV",
    23: "200 mV",
    24: "500 mV",
}

_SENS_VOLTS = {
    1: 10e-9,   2: 20e-9,   3: 50e-9,
    4: 100e-9,  5: 200e-9,  6: 500e-9,
    7: 1e-6,    8: 2e-6,    9: 5e-6,
    10: 10e-6,  11: 20e-6,  12: 50e-6,
    13: 100e-6, 14: 200e-6, 15: 500e-6,
    16: 1e-3,   17: 2e-3,   18: 5e-3,
    19: 10e-3,  20: 20e-3,  21: 50e-3,
    22: 100e-3, 23: 200e-3, 24: 500e-3,
}

# ---------------------------------------------------------------------------
# Time constant tables.  Pre: T1,n with n = 1-11.  Post: T2,n with n = 0-2.
# ---------------------------------------------------------------------------

PRE_TIME_CONSTANT_TABLE = {
    1:  "1 ms",
    2:  "3 ms",
    3:  "10 ms",
    4:  "30 ms",
    5:  "100 ms",
    6:  "300 ms",
    7:  "1 s",
    8:  "3 s",
    9:  "10 s",
    10: "30 s",
    11: "100 s",
}

_PRE_TC_SECONDS = {
    1: 1e-3, 2: 3e-3, 3: 10e-3, 4: 30e-3, 5: 100e-3, 6: 300e-3,
    7: 1.0, 8: 3.0, 9: 10.0, 10: 30.0, 11: 100.0,
}

POST_TIME_CONSTANT_TABLE = {
    0: "none",
    1: "0.1 s",
    2: "1 s",
}

# Kept as an alias so older imports keep working; refers to the PRE table.
TIME_CONSTANT_TABLE = PRE_TIME_CONSTANT_TABLE

# ---------------------------------------------------------------------------
# Other enumerations
# ---------------------------------------------------------------------------

DYNAMIC_RESERVE_TABLE = {0: "LOW", 1: "NORM", 2: "HIGH"}

DISPLAY_MODE_TABLE = {
    0: "X / Y",
    1: "X offset / Y offset",
    2: "R / θ",
    3: "R offset / θ",
    4: "X noise / Y noise",
    5: "X5 D/A / X6 D/A",
}

TRIGGER_MODE_TABLE = {0: "rising edge", 1: "symmetric (zero crossing)", 2: "falling edge"}

REFERENCE_MODE_TABLE = {0: "f", 1: "2f"}

ENBW_TABLE = {0: "1 Hz", 1: "10 Hz"}

# Status byte bits (Y command; byte is cleared each time it is read)
STATUS_BITS = {
    1: "command parameter out of range",
    2: "no reference",
    3: "reference unlock",
    4: "signal overload",
    5: "auto offset out of range",
    6: "SRQ (GPIB only)",
    7: "command error",
}


def sensitivity_index_to_volts(idx: int) -> float:
    """Convert a sensitivity index (1-24) to its full-scale voltage."""
    return _SENS_VOLTS.get(idx, 1.0)


def volts_to_sensitivity_index(volts: float) -> int:
    """Smallest sensitivity index whose full scale is >= `volts` (clamped 4-24)."""
    for idx in range(4, 25):        # skip 1-3: preamp-only ranges
        if _SENS_VOLTS[idx] >= volts:
            return idx
    return 24


def pre_tc_index_to_seconds(idx: int) -> float:
    """Convert a pre time-constant index (1-11) to seconds."""
    return _PRE_TC_SECONDS.get(idx, 1.0)


class SR530Controller:
    """
    RS232 interface to the SR530 Lock-In Amplifier.

    All commands are CR-terminated.  Responses are CR-terminated (echo off).
    A reentrant lock makes interleaved access from a polling thread safe.
    """

    def __init__(
        self,
        port: str,
        baudrate: int = 19200,
        timeout: float = 2.0,
        parity: str = serial.PARITY_NONE,
        stopbits: float = serial.STOPBITS_TWO,
    ):
        self._port = port
        self._baudrate = baudrate
        self._timeout = timeout
        self._parity = parity
        self._stopbits = stopbits
        self._ser: Optional[serial.Serial] = None
        self._lock = threading.RLock()

    # ------------------------------------------------------------------
    # Connection
    # ------------------------------------------------------------------

    def connect(self, fast_readback: bool = True) -> bool:
        """
        Open the serial port.  Returns True on success.

        If `fast_readback`, sets the instrument's inter-character wait
        interval to 0 (W 0) so responses arrive at full line rate instead
        of the power-up default of 24 ms per character.
        """
        self._ser = serial.Serial(
            port=self._port,
            baudrate=self._baudrate,
            bytesize=serial.EIGHTBITS,
            parity=self._parity,
            stopbits=self._stopbits,
            timeout=self._timeout,
        )
        self._ser.reset_input_buffer()
        if fast_readback:
            try:
                self._write("W 0")
            except Exception:
                pass
        return self._ser.is_open

    def disconnect(self) -> None:
        with self._lock:
            if self._ser and self._ser.is_open:
                self._ser.close()
            self._ser = None

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    # ------------------------------------------------------------------
    # Low-level I/O
    # ------------------------------------------------------------------

    def _write(self, cmd: str) -> None:
        """Send a command (auto-appends CR)."""
        with self._lock:
            if not self.is_connected:
                raise RuntimeError("SR530 not connected")
            self._ser.write((cmd + "\r").encode("ascii"))

    def _drain(self, quiet: float = 0.25, max_time: float = 3.0) -> None:
        """
        After a timeout, read and discard bytes until the line goes quiet.

        A response that arrives late (instrument stall, USB adapter latency)
        would otherwise be mistaken for the answer to the NEXT command —
        reset_input_buffer alone cannot flush bytes still in flight.
        """
        with self._lock:
            if not self.is_connected:
                return
            deadline = time.time() + max_time
            old = self._ser.timeout
            try:
                self._ser.timeout = quiet
                while time.time() < deadline:
                    if not self._ser.read(256):
                        break
            finally:
                self._ser.timeout = old
            self._ser.reset_input_buffer()

    def _read_response(self, context: str = "") -> str:
        """
        Read one CR-terminated response.

        The SR530 terminates with a bare CR when echo mode is off (the
        normal computer configuration) and CR-LF when echo mode is on.
        Echoed command lines and 'OK>' / '?>' prompts (echo mode) are
        skipped.
        """
        with self._lock:
            if not self.is_connected:
                raise RuntimeError("SR530 not connected")
            for _ in range(5):
                raw = self._ser.read_until(b"\r")
                if not raw.endswith(b"\r"):
                    self._drain()          # resync: discard any late-arriving bytes
                    raise TimeoutError(
                        f"SR530 response timeout{f' for {context!r}' if context else ''}"
                        f" (got {raw!r}). Check port/baud/DIP switches."
                    )
                text = raw.decode("ascii", errors="replace").strip("\r\n ")
                # echo-mode artifacts: skip prompts and echoed command lines
                if text in ("", "OK>", "?>") or text.startswith(("OK>", "?>")):
                    stripped = text.lstrip("OK>?").strip()
                    if not stripped:
                        continue
                    text = stripped
                return text
            self._drain()
            raise TimeoutError(f"SR530: no data line found{f' for {context!r}' if context else ''}")

    def _query(self, cmd: str) -> str:
        """Send command, return response string."""
        with self._lock:
            if not self.is_connected:
                raise RuntimeError("SR530 not connected")
            self._ser.reset_input_buffer()
            self._write(cmd)
            return self._read_response(context=cmd)

    def _query_multi(self, cmds: list[str]) -> list[str]:
        """
        Send several query commands as one semicolon-separated line and
        read one response per command (manual p.19: "G;T1;P<cr>" →
        "5<cr>4<cr>45.10<cr>").  Faster than separate round trips.
        """
        with self._lock:
            if not self.is_connected:
                raise RuntimeError("SR530 not connected")
            self._ser.reset_input_buffer()
            self._write(";".join(cmds))
            try:
                return [self._read_response(context=c) for c in cmds]
            except TimeoutError:
                # A command error mid-line makes the SR530 drop the rest of
                # the line (manual p.24) — fall back to one query per line,
                # which cannot cascade.  _read_response already drained.
                return [self._query(c) for c in cmds]

    def _query_float(self, cmd: str) -> float:
        return float(self._query(cmd))

    def _query_int(self, cmd: str) -> int:
        return int(self._query(cmd))

    # -- public raw access (used by the CLI `raw` command) --

    def raw_write(self, cmd: str) -> None:
        """Send an arbitrary command string (no response expected)."""
        self._write(cmd)

    def raw_query(self, cmd: str) -> str:
        """Send an arbitrary command string and return one response line."""
        return self._query(cmd)

    # ------------------------------------------------------------------
    # Output readings — QX/QY read the X and Y BNC values in VOLTS.
    # Q1/Q2 read whatever the channel displays show (see display mode S).
    # ------------------------------------------------------------------

    def get_x(self) -> float:
        """Read the X (in-phase) output in volts (QX)."""
        return self._query_float("QX")

    def get_y(self) -> float:
        """Read the Y (quadrature) output in volts (QY)."""
        return self._query_float("QY")

    def get_xy(self) -> tuple[float, float]:
        """Read X and Y (volts) in one burst."""
        vx, vy = self._query_multi(["QX", "QY"])
        return float(vx), float(vy)

    def get_channel1(self) -> float:
        """Read the Channel 1 display value (Q1) — X, R, offset, or noise per display mode."""
        return self._query_float("Q1")

    def get_channel2(self) -> float:
        """Read the Channel 2 display value (Q2) — Y, θ, offset, or noise per display mode."""
        return self._query_float("Q2")

    def get_r(self) -> float:
        """Magnitude R in volts, computed from a burst QX/QY read."""
        x, y = self.get_xy()
        return math.hypot(x, y)

    def get_theta(self) -> float:
        """Signal phase θ in degrees, computed from a burst QX/QY read."""
        x, y = self.get_xy()
        return math.degrees(math.atan2(y, x))

    def get_r_theta_display(self) -> tuple[float, float]:
        """
        Read R and θ directly from the instrument by switching the channel
        displays to R/θ mode (S2) and reading Q1/Q2.  Restores the previous
        display mode afterwards.
        """
        prev = self.get_display_mode()
        try:
            self.set_display_mode(2)
            r, theta = self._query_multi(["Q1", "Q2"])
            return float(r), float(theta)
        finally:
            self.set_display_mode(prev)

    # Backwards-compatible aliases (old names; note these now return VOLTS,
    # not fraction of full scale — the SR530 has no fractional readback).
    get_x_output = get_x
    get_y_output = get_y
    get_r_output = get_r
    get_theta_output = get_theta
    get_x_volts = get_x

    def get_x_fraction(self) -> float:
        """X as a fraction of the current full-scale sensitivity."""
        return self.get_x() / self.get_sensitivity_volts()

    # ------------------------------------------------------------------
    # Reference / frequency / phase
    # ------------------------------------------------------------------

    def get_frequency(self) -> float:
        """Read the reference frequency in Hz (read-only)."""
        return self._query_float("F")

    def set_phase(self, degrees: float) -> None:
        """Set the reference phase shift (up to ±999°; reads back -180..+180)."""
        self._write(f"P {degrees:.2f}")

    def get_phase(self) -> float:
        """Query the reference phase shift in degrees."""
        return self._query_float("P")

    def set_reference_mode(self, mode: int) -> None:
        """0 = f, 1 = 2f (detect at twice the reference frequency)."""
        if mode not in REFERENCE_MODE_TABLE:
            raise ValueError("Reference mode must be 0 (f) or 1 (2f)")
        self._write(f"M {mode}")

    def get_reference_mode(self) -> int:
        return self._query_int("M")

    def set_trigger_mode(self, mode: int) -> None:
        """Reference trigger: 0 = rising edge, 1 = symmetric (sine), 2 = falling edge."""
        if mode not in TRIGGER_MODE_TABLE:
            raise ValueError("Trigger mode must be 0, 1, or 2")
        self._write(f"R {mode}")

    def get_trigger_mode(self) -> int:
        return self._query_int("R")

    # ------------------------------------------------------------------
    # Sensitivity
    # ------------------------------------------------------------------

    def set_sensitivity(self, index: int) -> None:
        """Set sensitivity by index (1-24).  See SENSITIVITY_TABLE.  1-3 need preamp."""
        if index not in SENSITIVITY_TABLE:
            raise ValueError(f"Invalid sensitivity index {index} (must be 1-24)")
        self._write(f"G {index}")

    def get_sensitivity(self) -> int:
        """Query current sensitivity index (1-24)."""
        return self._query_int("G")

    def get_sensitivity_label(self) -> str:
        idx = self.get_sensitivity()
        return SENSITIVITY_TABLE.get(idx, f"unknown ({idx})")

    def get_sensitivity_volts(self) -> float:
        """Return the current full-scale sensitivity in volts."""
        return sensitivity_index_to_volts(self.get_sensitivity())

    def has_preamp(self) -> bool:
        """True if an SRS preamp is connected (H command)."""
        return self._query_int("H") == 1

    # ------------------------------------------------------------------
    # Time constants
    # ------------------------------------------------------------------

    def set_pre_time_constant(self, index: int) -> None:
        """Set pre-filter time constant by index (1-11).  See PRE_TIME_CONSTANT_TABLE."""
        if index not in PRE_TIME_CONSTANT_TABLE:
            raise ValueError(f"Invalid pre time constant index {index} (must be 1-11)")
        self._write(f"T 1,{index}")

    def get_pre_time_constant(self) -> int:
        return self._query_int("T 1")

    def set_post_time_constant(self, index: int) -> None:
        """Set post-filter time constant: 0 = none, 1 = 0.1 s, 2 = 1 s."""
        if index not in POST_TIME_CONSTANT_TABLE:
            raise ValueError(f"Invalid post time constant index {index} (must be 0-2)")
        self._write(f"T 2,{index}")

    def get_post_time_constant(self) -> int:
        return self._query_int("T 2")

    # ------------------------------------------------------------------
    # Dynamic reserve
    # ------------------------------------------------------------------

    def set_dynamic_reserve(self, mode: int) -> None:
        """0 = LOW, 1 = NORM, 2 = HIGH.  Not all reserves allowed at every sensitivity."""
        if mode not in DYNAMIC_RESERVE_TABLE:
            raise ValueError("Dynamic reserve mode must be 0, 1, or 2")
        self._write(f"D {mode}")

    def get_dynamic_reserve(self) -> int:
        return self._query_int("D")

    # ------------------------------------------------------------------
    # Filters
    # ------------------------------------------------------------------

    def set_bandpass_filter(self, enabled: bool) -> None:
        """Tracking bandpass filter in (True) or out (False)."""
        self._write(f"B {1 if enabled else 0}")

    def get_bandpass_filter(self) -> bool:
        return self._query_int("B") == 1

    def set_line_notch(self, enabled: bool) -> None:
        """1× line-frequency notch filter in/out (L 1,n)."""
        self._write(f"L 1,{1 if enabled else 0}")

    def get_line_notch(self) -> bool:
        return self._query_int("L 1") == 1

    def set_line2x_notch(self, enabled: bool) -> None:
        """2× line-frequency notch filter in/out (L 2,n)."""
        self._write(f"L 2,{1 if enabled else 0}")

    def get_line2x_notch(self) -> bool:
        return self._query_int("L 2") == 1

    def set_enbw(self, mode: int) -> None:
        """Equivalent noise bandwidth for noise displays: 0 = 1 Hz, 1 = 10 Hz."""
        if mode not in ENBW_TABLE:
            raise ValueError("ENBW must be 0 (1 Hz) or 1 (10 Hz)")
        self._write(f"N {mode}")

    def get_enbw(self) -> int:
        return self._query_int("N")

    # ------------------------------------------------------------------
    # Display / expand / offsets
    # ------------------------------------------------------------------

    def set_display_mode(self, mode: int) -> None:
        """Channel display select (S command, 0-5).  See DISPLAY_MODE_TABLE."""
        if mode not in DISPLAY_MODE_TABLE:
            raise ValueError("Display mode must be 0-5")
        self._write(f"S {mode}")

    def get_display_mode(self) -> int:
        return self._query_int("S")

    def set_expand(self, channel: int, enabled: bool) -> None:
        """×10 output expand for channel 1 or 2 (E m,n)."""
        if channel not in (1, 2):
            raise ValueError("Channel must be 1 or 2")
        self._write(f"E {channel},{1 if enabled else 0}")

    def get_expand(self, channel: int) -> bool:
        if channel not in (1, 2):
            raise ValueError("Channel must be 1 or 2")
        return self._query_int(f"E {channel}") == 1

    def set_offset(self, output: str, enabled: bool, value_volts: float | None = None) -> None:
        """
        Offset for 'X', 'Y', or 'R' (OX/OY/OR commands).
        `value_volts` is the offset referred to the input, up to ±full scale.
        """
        output = output.upper()
        if output not in ("X", "Y", "R"):
            raise ValueError("Output must be 'X', 'Y', or 'R'")
        cmd = f"O{output} {1 if enabled else 0}"
        if enabled and value_volts is not None:
            cmd += f",{value_volts:.6E}"
        self._write(cmd)

    def get_offset_enabled(self, output: str) -> bool:
        output = output.upper()
        if output not in ("X", "Y", "R"):
            raise ValueError("Output must be 'X', 'Y', or 'R'")
        return self._query_int(f"O{output}") == 1

    # ------------------------------------------------------------------
    # Auto functions
    # ------------------------------------------------------------------

    def auto_offset(self, output: str) -> None:
        """Auto-offset (rel) the 'X', 'Y', or 'R' output (AX/AY/AR)."""
        output = output.upper()
        if output not in ("X", "Y", "R"):
            raise ValueError("Output must be 'X', 'Y', or 'R'")
        self._write(f"A{output}")

    def auto_phase(self) -> None:
        """Auto-phase (AP): sets the reference phase so Y reads zero and X = R."""
        self._write("AP")

    # ------------------------------------------------------------------
    # Analog ports (rear panel X1-X6)
    # ------------------------------------------------------------------

    def get_analog_port(self, n: int) -> float:
        """Read rear-panel analog port n (1-6) in volts."""
        if not 1 <= n <= 6:
            raise ValueError("Analog port must be 1-6")
        return self._query_float(f"X {n}")

    def set_analog_output(self, n: int, volts: float) -> None:
        """Set rear-panel analog output port 5 or 6 (±10.238 V)."""
        if n not in (5, 6):
            raise ValueError("Only ports 5 and 6 are outputs")
        self._write(f"X {n},{volts:.4f}")

    # ------------------------------------------------------------------
    # Interface / misc
    # ------------------------------------------------------------------

    def set_remote(self, mode: int) -> None:
        """0 = local, 1 = remote (LOCAL key exits), 2 = remote with lockout."""
        if mode not in (0, 1, 2):
            raise ValueError("Remote mode must be 0, 1, or 2")
        self._write(f"I {mode}")

    def get_remote(self) -> int:
        return self._query_int("I")

    def set_reference_display(self, show_phase: bool) -> None:
        """Reference LCD shows phase (True) or frequency (False) — C command."""
        self._write(f"C {1 if show_phase else 0}")

    def press_key(self, n: int) -> None:
        """Simulate front-panel key press n (1-32) — K command."""
        if not 1 <= n <= 32:
            raise ValueError("Key number must be 1-32")
        self._write(f"K {n}")

    def set_wait_interval(self, n: int) -> None:
        """RS232 inter-character transmit delay = n×4 ms (0-255; power-up default 6)."""
        if not 0 <= n <= 255:
            raise ValueError("Wait interval must be 0-255")
        self._write(f"W {n}")

    def get_wait_interval(self) -> int:
        return self._query_int("W")

    def reset(self) -> None:
        """Z command: reset all settings to factory defaults."""
        self._write("Z")

    # ------------------------------------------------------------------
    # Status
    # ------------------------------------------------------------------

    def get_status(self) -> int:
        """
        Read the status byte (Y).  NOTE: the byte latches events since the
        last read and is CLEARED by this read.
        """
        return self._query_int("Y")

    @staticmethod
    def decode_status(status: int) -> list[str]:
        """Return human-readable strings for each set status bit."""
        return [name for bit, name in STATUS_BITS.items() if status & (1 << bit)]

    def is_overloaded(self) -> bool:
        """Signal overload flag (bit 4).  Reading clears the whole status byte."""
        return bool(self.get_status() & 0x10)

    def is_unlocked(self) -> bool:
        """Reference unlock flag (bit 3).  Reading clears the whole status byte."""
        return bool(self.get_status() & 0x08)

    # ------------------------------------------------------------------
    # Convenience
    # ------------------------------------------------------------------

    def wait_settle(self, time_constants: float = 5.0) -> float:
        """Sleep for `time_constants` × the current pre time constant.  Returns the wait."""
        tc = pre_tc_index_to_seconds(self.get_pre_time_constant())
        wait = time_constants * tc
        time.sleep(wait)
        return wait

    def snapshot(self) -> dict:
        """
        Read all key parameters in one burst.

        Keys:
            x, y             — X and Y in volts (QX/QY)
            r, theta         — magnitude (V) and phase (deg) computed from X/Y
            x_frac, y_frac, r_frac — same as fraction of full-scale
            frequency        — reference frequency in Hz
            phase            — reference phase setting in degrees
            sensitivity_idx  — sensitivity index (1-24)
            sensitivity      — sensitivity label string
            sensitivity_v    — full-scale sensitivity in volts
            pre_tc_idx / pre_tc   — pre-filter TC index (1-11) / label
            post_tc_idx / post_tc — post-filter TC index (0-2) / label
            reserve_idx / reserve — dynamic reserve index / label
            bandpass, notch_1x, notch_2x — filter states (bool)
            ref_mode         — 'f' or '2f'
            trigger          — reference trigger label
            display_idx      — display mode index
            status           — raw status byte (cleared by this read)
            status_flags     — decoded status strings
            overloaded, unlocked, no_reference — bools from the status byte
        """
        vals = self._query_multi(
            ["QX", "QY", "F", "P", "G", "T 1", "T 2", "D", "B", "L 1", "L 2",
             "M", "R", "S", "Y"]
        )
        x, y = float(vals[0]), float(vals[1])
        freq, phase = float(vals[2]), float(vals[3])
        sens_idx = int(vals[4])
        pre_tc_idx, post_tc_idx = int(vals[5]), int(vals[6])
        reserve_idx = int(vals[7])
        bandpass, n1, n2 = int(vals[8]) == 1, int(vals[9]) == 1, int(vals[10]) == 1
        ref_mode, trigger, display_idx = int(vals[11]), int(vals[12]), int(vals[13])
        status = int(vals[14])
        sens_v = sensitivity_index_to_volts(sens_idx)
        r = math.hypot(x, y)
        return {
            "x": x,
            "y": y,
            "r": r,
            "theta": math.degrees(math.atan2(y, x)),
            "x_frac": x / sens_v,
            "y_frac": y / sens_v,
            "r_frac": r / sens_v,
            "frequency": freq,
            "phase": phase,
            "sensitivity_idx": sens_idx,
            "sensitivity": SENSITIVITY_TABLE.get(sens_idx, f"unknown ({sens_idx})"),
            "sensitivity_v": sens_v,
            "pre_tc_idx": pre_tc_idx,
            "pre_tc": PRE_TIME_CONSTANT_TABLE.get(pre_tc_idx, "?"),
            "post_tc_idx": post_tc_idx,
            "post_tc": POST_TIME_CONSTANT_TABLE.get(post_tc_idx, "?"),
            "reserve_idx": reserve_idx,
            "reserve": DYNAMIC_RESERVE_TABLE.get(reserve_idx, "?"),
            "bandpass": bandpass,
            "notch_1x": n1,
            "notch_2x": n2,
            "ref_mode": REFERENCE_MODE_TABLE.get(ref_mode, "?"),
            "trigger": TRIGGER_MODE_TABLE.get(trigger, "?"),
            "display_idx": display_idx,
            "status": status,
            "status_flags": self.decode_status(status),
            "overloaded": bool(status & 0x10),
            "unlocked": bool(status & 0x08),
            "no_reference": bool(status & 0x04),
        }

    # ------------------------------------------------------------------
    # Closed-loop helpers
    # ------------------------------------------------------------------

    def auto_range(
        self,
        target_low: float = 0.15,
        target_high: float = 0.80,
        settle_tcs: float = 5.0,
        max_steps: int = 30,
        verbose: bool = False,
    ) -> int:
        """
        Adjust sensitivity so R falls between `target_low` and `target_high`
        of full scale without overloading.  Returns the final index.
        """
        if not (0.0 < target_low < target_high < 1.0):
            raise ValueError(
                f"auto_range: need 0 < target_low < target_high < 1 "
                f"(got low={target_low}, high={target_high})")
        if target_high / target_low < 2.5:
            raise ValueError(
                "auto_range: target_high/target_low must be >= 2.5 — adjacent SR530 "
                "sensitivity steps are ×2/×2.5, so a narrower band can never converge")
        min_idx = 4 if not self.has_preamp() else 1
        self.get_status()                      # clear stale status bits
        for _ in range(max_steps):
            idx = self.get_sensitivity()
            time.sleep(max(0.5, settle_tcs * pre_tc_index_to_seconds(self.get_pre_time_constant())))
            self.get_status()                  # discard events latched at the previous range
            x, y = self.get_xy()               # dwell at the settled current range
            status = self.get_status()         # reflects only the current range
            overloaded = bool(status & 0x10)
            frac = math.hypot(x, y) / sensitivity_index_to_volts(idx)
            if verbose:
                label = SENSITIVITY_TABLE[idx]
                print(f"  autorange: G={idx} ({label})  R={math.hypot(x, y):.4G} V "
                      f"({frac * 100:.1f}% FS){'  OVERLOAD' if overloaded else ''}")
            if overloaded or frac > target_high:
                if idx >= 24:
                    return idx                  # least sensitive already
                self.set_sensitivity(idx + 1)
            elif frac < target_low:
                if idx <= min_idx:
                    return idx                  # most sensitive already
                self.set_sensitivity(idx - 1)
            else:
                return idx
        idx = self.get_sensitivity()
        if verbose:
            print(f"  autorange: WARNING — did not converge in {max_steps} steps; "
                  f"returning current index {idx}")
        return idx
