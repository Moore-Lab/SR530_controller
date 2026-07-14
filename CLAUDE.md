# CLAUDE.md — SR530 Lock-In Amplifier Controller

Project state notes for coding agents. Last verified against the real instrument: **2026-07-14**.

## What this repo is

Python control of a Stanford Research Systems **SR530** lock-in amplifier over RS232, for the Yale Moore Lab microsphere experiment (usphere-Q).

- `sr530_controller.py` — driver. Full command set from the official manual, verified live.
- `sr530_cli.py` — CLI exposing every control. Start here for anything interactive.
- `sr530_gui.py` — PyQt5 GUI (Connection / Parameters / Monitor tabs).

## Environment (this machine)

- Run Python as **`py -3.11`** (Anaconda). Bare `python` is a broken Store stub. pyserial + pypdf are installed there.
- The PowerShell console is cp1252 — don't print µ/σ/± from scripts (the CLI reconfigures stdout to UTF-8 and uses ASCII fallbacks).
- Instrument is on **COM11 @ 19200 baud, 8N2, echo off** (rear SW2 DIP switches all UP). These are the CLI defaults; override with `--port/--baud` or `SR530_PORT`/`SR530_BAUD`.

## Protocol facts (hard-won; all verified on hardware)

- Commands are CR-terminated. Responses end in **bare CR, no LF** (echo off). Never use `readline()`.
- Outputs: `QX`/`QY` return X/Y in **volts** (e.g. `1.160E-3`). `Q1`/`Q2` read the channel displays (meaning depends on display mode `S`). **There is no `Q3`/`Q4`** — R/θ are computed from X/Y or read via `S 2` + `Q1`/`Q2`.
- Sensitivity `G n`: **n = 1–24** (10 nV → 500 mV). 1–3 need the SRS preamp (`H` query; this unit has none, so min usable is 4). There is no range above 500 mV.
- Time constants: pre `T 1,n` with **n = 1–11** (1 ms → 100 s); post `T 2,n` with **n = 0–2** (none / 0.1 s / 1 s).
- Status byte `Y`: bit 1 = param out of range, bit 2 = no reference, bit 3 = unlock, bit 4 = overload, bit 7 = command error. **Latches events; cleared on every read** — plan latch windows carefully (see `auto_range` for the discard-read pattern).
- Semicolon-batched queries work (`QX;QY;F` → three CR-terminated responses), but a mid-line command error makes the instrument **drop the rest of the line** — `_query_multi` falls back to per-command queries on timeout.
- Power-up sets `W 6` = 24 ms delay between transmitted characters; `connect()` sends `W 0` (non-persistent) for ~10× faster readback.
- Output clips at **1.28× full scale** when overloaded; the instrument never auto-ranges itself.

## Current bench state / quirks

- User's setup: ~100 Hz reference (reads 99.5–99.8 Hz), signal ≈ **2.3 mV** at θ≈0 after auto-phase (ref phase shift +87.38°).
- The **unlock bit latches on every poll in all trigger modes**, yet demodulation is stable — chronic condition of the reference drive (manual wants 1 Vrms symmetric or >±1 V TTL edges), not a fault. Don't chase it as a bug; advise raising reference amplitude.
- **Rising-edge trigger (R 0) yields ~30% more amplitude than symmetric** on this reference. Current setting: rising edge.
- The 60/120 Hz line notches attenuate a 100 Hz signal (~35% from the 120 Hz notch). `find-signal` auto-removes them near line frequencies. Current: both out, bandpass in.
- Instrument was once found with stale expands/offsets ON from the front panel — `find-signal` clears these; be suspicious of them after manual button-pressing.
- Instrument left configured: G=18 (5 mV FS), pre TC 300 ms, post TC none, reserve LOW, f mode, display X/Y.

## Canonical workflows

```bash
py -3.11 sr530_cli.py find-signal --expect-freq 100 --trigger 0   # one-shot closed-loop acquisition
py -3.11 sr530_cli.py monitor --autoscale --csv run.csv           # continuous tracking, self re-ranging
py -3.11 sr530_cli.py get all                                     # full parameter readback
py -3.11 sr530_cli.py raw "G"                                     # raw command passthrough
```

## History / provenance

- Original driver used a wrong command set (Q3/Q4, 0-based tables, wrong status bits, LF terminators) — fully rewritten 2026-07-14 against the official manual (`SR530m.pdf` from thinksrs.com) and live probing.
- The code then passed an adversarial multi-agent review; confirmed fixes included: post-timeout serial drain/resync (`_drain`), locked `disconnect()`, GUI poll-thread lifecycle (emit-before-close, chunked sleep, never abandoning a live QThread), `auto_range` status-latch off-by-one-range, CLI argument validation, line-buffered CSV.
- Verification is hardware-in-the-loop: there are no unit tests; correctness claims should be re-checked with the CLI against COM11 (e.g. `get all`, `snapshot`, a `find-signal` run). Only one process can hold the COM port at a time — close the GUI before CLI work and vice versa.
