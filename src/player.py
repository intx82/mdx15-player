#!/usr/bin/env python3
"""
mdx15_ncurses_sender.py

Small ncurses sender for Roland MDX/Modela style serial jobs.
Works with:
  - /dev/ttyMDX15 created by socat
  - real /dev/ttyUSBx serial adapter
  - any pyserial-compatible tty

Playback defaults to one operation at a time with motion-estimated delay from movement length and V feed.

Keys:
  SPACE / p   play / pause
  ENTER / n   step one command/record
  LEFT/RIGHT  jog X by --xy-jog-step-mm
  UP/DOWN     jog Y by --xy-jog-step-mm
  PAGE DOWN   jog Z down by --jog-step-mm
  PAGE UP     jog Z up by --jog-step-mm
  z           set current jog Z as file Z offset
  0           clear pending Z jog/offset if no file data was sent yet
  s           stop sending and optionally send abort command
  a           send safe abort now: ESC.K, spindle off, computed Z lift, stay open
  q           quit/stop sending

Version: 260703_12
"""

import argparse
import curses
import math
import os
import re
import sys
import time
from dataclasses import dataclass

try:
    import serial
except ImportError:  # handled in main
    serial = None


__version__ = "260703_12"

# Roland/RML clear-buffer command commonly used before sending a job.
ROLAND_ABORT = b"\x1b.K"
ROLAND_SAFE_INIT = b"\x1b.KIN;!MC0;"
RECORD_DELIMITERS = (ord(";"), ord("\n"), ord("\r"))
WHITESPACE_BYTES = b" \t\r\n"

# Operator-facing CLI is intentionally small. Most tuning values are constants
# so the MDX-15 workflow stays repeatable between jobs.
DEFAULT_PORT = "/dev/ttyMDX15"
DEFAULT_BAUD = 9600
DEFAULT_BYTESIZE = 8
DEFAULT_PARITY = "N"
DEFAULT_STOPBITS = 1
DEFAULT_RTSCTS = True

DEFAULT_CHUNK_SIZE = 64
DEFAULT_STEP_MODE = "record"
DEFAULT_PLAY_MODE = "record"
DEFAULT_OP_DELAY = 0.05
DEFAULT_OP_DELAY_MODE = "motion"
DEFAULT_INITIAL_FEED_MM_S = 1.0
DEFAULT_MOTION_OVERHEAD = 0.10
DEFAULT_MOTION_DELAY_FACTOR = 1.2
DEFAULT_MOTION_MIN_DELAY = 0.02
DEFAULT_MOTION_MAX_DELAY = 3.0
DEFAULT_MAX_STEP_BYTES = 4096
DEFAULT_WRITE_TIMEOUT = 0.25
DEFAULT_CHUNK_DELAY = 0.0
DEFAULT_POLL_DELAY = 0.02
DEFAULT_FLUSH_EACH_CHUNK = False

DEFAULT_INIT = False
DEFAULT_PREPEND_SAFE = False
DEFAULT_INIT_DELAY = 0.2
DEFAULT_ABORT_ON_STOP = False
DEFAULT_ABORT_Z_MIN_LIFT_MM = 0.0
DEFAULT_ABORT_Z_EXTRA_LIFT_MM = 0.0
DEFAULT_ABORT_Z_FEED_MM_S = 1.0
DEFAULT_DONE_DELAY = 1.0

DEFAULT_Z_SCALE = 40.0
DEFAULT_JOG_STEP_MM = 0.1
DEFAULT_JOG_FEED_MM_S = 1.0
DEFAULT_XY_JOG_STEP_MM = 1.0
DEFAULT_XY_JOG_FEED_MM_S = 5.0

# Classic MDX-15/20 3D command emitted by our converter:
#   Zx,y,z;
# We only rewrite this command, not !ZE.
RML_Z_CMD_RE = re.compile(
    rb"(^|[\r\n])([ \t]*Z[ \t]*)([-+]?(?:\d+(?:\.\d*)?|\.\d+))[ \t]*,[ \t]*"
    rb"([-+]?(?:\d+(?:\.\d*)?|\.\d+))[ \t]*,[ \t]*"
    rb"([-+]?(?:\d+(?:\.\d*)?|\.\d+))([ \t]*;)",
    re.MULTILINE,
)

RML_Z_RECORD_RE = re.compile(
    rb"^\s*Z\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+))\s*,\s*"
    rb"([-+]?(?:\d+(?:\.\d*)?|\.\d+))\s*,\s*"
    rb"([-+]?(?:\d+(?:\.\d*)?|\.\d+))\s*;?\s*$"
)

RML_V_RECORD_RE = re.compile(
    rb"^\s*V\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+))\s*;?\s*$"
)


@dataclass
class MotionState:
    x_mm: float = 0.0
    y_mm: float = 0.0
    z_mm: float = 0.0
    feed_mm_s: float = 1.0
    absolute: bool = True


@dataclass
class SenderState:
    playing: bool = False
    paused: bool = False
    stopped: bool = False
    abort_sent: bool = False
    step_requested: bool = False
    bytes_sent: int = 0
    write_errors: int = 0
    short_writes: int = 0
    steps_sent: int = 0
    started_at: float = 0.0
    last_status: str = "Ready"
    current_op: str = "-"
    current_op_offset: int = 0

    # Jogged XYZ is the physical manual displacement applied with jog keys.
    # Negative Z means lower/down on the MDX-15 test we confirmed.
    x_jog_mm: float = 0.0
    y_jog_mm: float = 0.0
    z_jog_mm: float = 0.0

    # File offset is applied to outgoing Zx,y,z; records.
    z_offset_mm: float = 0.0
    z_offset_set: bool = False
    z_rewrite_count: int = 0


def human_size(n: int) -> str:
    if n < 1024:
        return f"{n} B"
    if n < 1024 * 1024:
        return f"{n / 1024:.1f} KiB"
    return f"{n / (1024 * 1024):.1f} MiB"


def progress_bar(width: int, done: int, total: int) -> str:
    width = max(4, width)
    if total <= 0:
        return "[" + "?" * width + "]"

    ratio = min(1.0, max(0.0, done / total))
    filled = int(width * ratio)
    return "[" + "#" * filled + "-" * (width - filled) + "]"


def printable_op(data: bytes, max_len: int = 96) -> str:
    """
    Convert current command/record bytes to a readable one-line preview.
    Non-printable bytes are shown explicitly, especially ESC.
    """
    if not data:
        return "-"

    out = []
    for b in data[:max_len]:
        if b == 0x1B:
            out.append("<ESC>")
        elif b == 0x0D:
            out.append("<CR>")
        elif b == 0x0A:
            out.append("<LF>")
        elif 32 <= b <= 126:
            out.append(chr(b))
        else:
            out.append("\\x%02X" % b)

    text = "".join(out)
    if len(data) > max_len:
        text += "..."
    return text


def is_empty_op(data: bytes) -> bool:
    """
    True for records that contain only whitespace / CRLF / tabs.
    """
    if not data:
        return True
    return data.strip(WHITESPACE_BYTES) == b""


def current_record(payload: bytes, offset: int, max_scan: int = 4096) -> bytes:
    """
    Return the RML/G-code-ish command/record around current file offset.

    Empty whitespace-only records are skipped so the UI does not show fake
    operations such as CR/LF.
    """
    total = len(payload)
    if total <= 0:
        return b""

    offset = min(max(0, offset), total - 1)

    while offset < total and payload[offset] in RECORD_DELIMITERS + (ord(" "), ord("\t")):
        offset += 1

    if offset >= total:
        return b""

    start = offset
    min_start = max(0, offset - max_scan)
    while start > min_start and payload[start - 1] not in RECORD_DELIMITERS:
        start -= 1

    end = offset
    max_end = min(total, offset + max_scan)
    while end < max_end:
        b = payload[end]
        end += 1
        if b in RECORD_DELIMITERS:
            break

    rec = payload[start:end]
    if is_empty_op(rec):
        return b""
    return rec


def set_current_op(state: SenderState, payload: bytes, offset: int, chunk: bytes = None):
    """
    Update UI-visible currently executing operation.
    """
    state.current_op_offset = offset
    if chunk is None:
        chunk = current_record(payload, offset)
    state.current_op = printable_op(chunk)


def sender_status(state: SenderState) -> str:
    if state.stopped:
        status = "STOPPED"
    elif state.playing:
        status = "PLAYING"
    elif state.paused:
        status = "PAUSED"
    else:
        status = "IDLE"

    if state.abort_sent:
        status += " / ABORT SENT"

    return status


def draw(stdscr, state: SenderState, filename: str, port: str, total: int, chunk_size: int, rtscts: bool, step_mode: str, play_mode: str, op_delay: float, jog_step_mm: float, xy_jog_step_mm: float, z_scale: float, abort_lift_mm: float, motion: MotionState):
    stdscr.erase()
    h, w = stdscr.getmaxyx()

    pct = 0.0 if total <= 0 else (state.bytes_sent * 100.0 / total)
    elapsed = max(0.001, time.time() - state.started_at)
    speed = state.bytes_sent / elapsed

    bar_w = max(10, w - 12)
    bar = progress_bar(bar_w, state.bytes_sent, total)

    z_units = int(round(state.z_offset_mm * z_scale))
    lines = [
        f"MDX-15 ncurses sender v{__version__}",
        "",
        f"File:      {filename}",
        f"Port:      {port}",
        f"Chunk:     {chunk_size} byte(s)",
        f"Step mode: {step_mode}",
        f"Play mode: {play_mode}, op delay={op_delay:.3f}s",
        f"Delay:    fixed={op_delay:.3f}s; motion mode available",
        f"RTS/CTS:   {'on' if rtscts else 'off'}",
        "",
        f"State:     {sender_status(state)}",
        f"Sent:      {human_size(state.bytes_sent)} / {human_size(total)}  ({pct:6.2f}%)",
        f"Speed:     {human_size(int(speed))}/s",
        f"Steps:     {state.steps_sent}",
        f"Current:   @{state.current_op_offset}: {state.current_op}",
        f"XY jog:    X={state.x_jog_mm:+.3f} mm  Y={state.y_jog_mm:+.3f} mm  step={xy_jog_step_mm:.3f} mm",
        f"Z jog:     {state.z_jog_mm:+.3f} mm   step={jog_step_mm:.3f} mm",
        f"Z offset:  {state.z_offset_mm:+.3f} mm ({z_units:+d} RML units)  {'SET' if state.z_offset_set else 'not set'}",
        f"Z rewrite: {state.z_rewrite_count} command(s), scale={z_scale:g} units/mm",
        f"Est pos:   X={motion.x_mm:+.3f}  Y={motion.y_mm:+.3f}  Z={motion.z_mm:+.3f} mm",
        f"Abort Z:   computed lift={abort_lift_mm:.3f} mm",
        f"Errors:    write={state.write_errors}, short={state.short_writes}",
        "",
        bar,
        "",
        "Controls:",
        "  [PLAY]  SPACE / p     start or resume; while playing, pause",
        "  [STEP]  ENTER / n     send one command/record while idle/paused",
        "  [X/Y]   ARROWS        jog X/Y",
        "  [Z-]    PAGE DOWN     jog Z down",
        "  [Z+]    PAGE UP       jog Z up",
        "  [ZERO]  z             use current Z jog as file Z offset",
        "  [CLEAR] 0             clear Z jog/offset before sending file data",
        "  [STOP]  s             stop sending",
        f"  [ABORT] a             ESC.K + !MC0 + lift Z {abort_lift_mm:.3f} mm",
        "  [QUIT]  q             quit/stop",
        "",
        f"Status: {state.last_status}",
    ]

    for y, line in enumerate(lines):
        if y >= h - 1:
            break
        stdscr.addnstr(y, 0, line, max(0, w - 1))

    stdscr.refresh()


def rml_num_to_bytes(v: float) -> bytes:
    """
    Format an RML numeric value. The converter normally emits integers.
    """
    if abs(v - round(v)) < 1e-9:
        return str(int(round(v))).encode("ascii")
    return ("%.6f" % v).rstrip("0").rstrip(".").encode("ascii")


def apply_z_offset(payload: bytes, z_offset_mm: float, z_scale: float):
    """
    Apply a Z offset to classic MDX-15/20 Zx,y,z; commands.

    Only rewrites commands that look like:
        Zx,y,z;

    It intentionally does not touch:
        !ZE ...
        comments
        non-Z commands

    Returns (new_payload, rewrite_count).
    """
    delta_units = z_offset_mm * z_scale
    count = 0

    def repl(match):
        nonlocal count
        prefix_nl = match.group(1)
        z_prefix = match.group(2)
        x = match.group(3)
        y = match.group(4)
        z = match.group(5)
        suffix = match.group(6)

        try:
            z_val = float(z.decode("ascii"))
        except Exception:
            return match.group(0)

        new_z = z_val + delta_units
        count += 1
        return prefix_nl + z_prefix + x + b"," + y + b"," + rml_num_to_bytes(new_z) + suffix

    new_payload = RML_Z_CMD_RE.sub(repl, payload)
    return new_payload, count


def make_xyz_jog_cmd(dx_mm: float, dy_mm: float, dz_mm: float, unit_scale: float, feed_mm_s: float) -> bytes:
    """
    Build a relative XYZ jog command for MDX-15/20 3D mode.

    Confirmed Z direction on MDX-15:
        Z0,0,-40; lowers about 1 mm
        Z0,0, 40; raises about 1 mm

    The command leaves the machine in absolute mode afterwards so normal job
    playback can continue in the converter's expected mode.
    """
    x_units = int(round(dx_mm * unit_scale))
    y_units = int(round(dy_mm * unit_scale))
    z_units = int(round(dz_mm * unit_scale))
    if x_units == 0 and y_units == 0 and z_units == 0:
        return b""
    feed_txt = rml_num_to_bytes(feed_mm_s)
    return (
        b"^PR;V" + feed_txt + b";Z"
        + str(x_units).encode("ascii") + b","
        + str(y_units).encode("ascii") + b","
        + str(z_units).encode("ascii") + b";^PA;"
    )


def make_z_jog_cmd(delta_mm: float, z_scale: float, feed_mm_s: float) -> bytes:
    return make_xyz_jog_cmd(0.0, 0.0, delta_mm, z_scale, feed_mm_s)


def compute_abort_z_lift_mm(motion: MotionState, args) -> float:
    """
    Estimate how much relative +Z lift is needed to return to Z=0.

    During normal playback, motion.z_mm is parsed from the already-rewritten
    outgoing Zx,y,z; commands, so it includes the selected Z offset.

    Example:
      selected touch-off offset = -0.5 mm
      last original file Z      = -1.0 mm
      effective sent Z          = -1.5 mm
      abort lift                = +1.5 mm

    If the estimate says we are already at/above Z=0, no automatic Z lift is
    added unless --abort-z-min-lift-mm asks for one.
    """
    lift = max(0.0, -motion.z_mm)
    lift = max(lift, args.abort_z_min_lift_mm)
    lift += args.abort_z_extra_lift_mm
    return max(0.0, lift)


def make_abort_cmd(z_lift_mm: float, z_scale: float, feed_mm_s: float) -> bytes:
    """
    Build a safer abort command for MDX-15.

    Sequence:
      1. ESC.K clears/aborts buffered work.
      2. ^IN makes sure 3D/caret RML is active.
      3. !MC0 stops the spindle/motor.
      4. Relative +Z lift raises the tool back toward estimated Z=0.
      5. ^PA returns to absolute mode.

    This still does not use !ZE.
    """
    lift_units = int(round(max(0.0, z_lift_mm) * z_scale))
    feed_txt = rml_num_to_bytes(feed_mm_s)
    cmd = ROLAND_ABORT + b"^IN;!MC0;"
    if lift_units > 0:
        cmd += b"^PR;V" + feed_txt + b";Z0,0," + str(lift_units).encode("ascii") + b";"
    cmd += b"^PA;"
    return cmd


def clamp_float(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def estimate_op_delay(chunk: bytes, motion: MotionState, args) -> float:
    """
    Estimate post-send delay for one RML operation.

    Supported records:
      Vn;       updates current feed in mm/s, returns overhead delay
      ^PA;      absolute mode
      ^PR;      relative mode
      ^IN;      reset estimated position/mode
      Zx,y,z;   3-axis move in RML units, converted using --z-scale

    The delay is:
      distance_mm / feed_mm_s * --motion-delay-factor + --motion-overhead

    Then clamped to:
      --motion-min-delay <= delay <= --motion-max-delay
    """
    op = chunk.strip()

    if not op:
        return 0.0

    upper = op.upper()

    # Mode / init commands.
    if upper.startswith(b"^IN"):
        motion.x_mm = 0.0
        motion.y_mm = 0.0
        motion.z_mm = 0.0
        motion.absolute = True
        return args.motion_overhead

    if upper.startswith(b"^PA") or upper.startswith(b"PA"):
        motion.absolute = True
        return args.motion_overhead

    if upper.startswith(b"^PR") or upper.startswith(b"PR"):
        motion.absolute = False
        return args.motion_overhead

    v_match = RML_V_RECORD_RE.match(op)
    if v_match:
        try:
            v = float(v_match.group(1).decode("ascii"))
            if v > 0:
                motion.feed_mm_s = v
        except Exception:
            pass
        return args.motion_overhead

    z_match = RML_Z_RECORD_RE.match(op)
    if not z_match:
        return args.op_delay

    try:
        rx = float(z_match.group(1).decode("ascii")) / args.z_scale
        ry = float(z_match.group(2).decode("ascii")) / args.z_scale
        rz = float(z_match.group(3).decode("ascii")) / args.z_scale
    except Exception:
        return args.op_delay

    if motion.absolute:
        tx, ty, tz = rx, ry, rz
    else:
        tx = motion.x_mm + rx
        ty = motion.y_mm + ry
        tz = motion.z_mm + rz

    dx = tx - motion.x_mm
    dy = ty - motion.y_mm
    dz = tz - motion.z_mm
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)

    motion.x_mm, motion.y_mm, motion.z_mm = tx, ty, tz

    feed = max(0.001, motion.feed_mm_s)
    delay = (dist / feed) * args.motion_delay_factor + args.motion_overhead
    return clamp_float(delay, args.motion_min_delay, args.motion_max_delay)


def delay_after_op(chunk: bytes, motion: MotionState, args) -> float:
    if args.op_delay_mode == "motion":
        return estimate_op_delay(chunk, motion, args)
    return args.op_delay


def send_xyz_jog(
    ser,
    state: SenderState,
    motion: MotionState,
    dx_mm: float,
    dy_mm: float,
    dz_mm: float,
    unit_scale: float,
    feed_mm_s: float,
    flush_each_chunk: bool,
):
    cmd = make_xyz_jog_cmd(dx_mm, dy_mm, dz_mm, unit_scale, feed_mm_s)
    if not cmd:
        state.last_status = "Jog ignored: step too small"
        return

    try:
        ser.write(cmd)
        if flush_each_chunk:
            ser.flush()
        state.x_jog_mm += dx_mm
        state.y_jog_mm += dy_mm
        state.z_jog_mm += dz_mm
        motion.x_mm += dx_mm
        motion.y_mm += dy_mm
        motion.z_mm += dz_mm
        state.current_op_offset = -2
        state.current_op = printable_op(cmd)

        if abs(dz_mm) > 1e-12 and abs(dx_mm) < 1e-12 and abs(dy_mm) < 1e-12:
            direction = "down" if dz_mm < 0 else "up"
            state.last_status = f"Jog Z {direction}: {dz_mm:+.3f} mm, total={state.z_jog_mm:+.3f} mm"
        elif abs(dx_mm) > 1e-12 and abs(dy_mm) < 1e-12 and abs(dz_mm) < 1e-12:
            direction = "right" if dx_mm > 0 else "left"
            state.last_status = f"Jog X {direction}: {dx_mm:+.3f} mm, total X={state.x_jog_mm:+.3f} mm"
        elif abs(dy_mm) > 1e-12 and abs(dx_mm) < 1e-12 and abs(dz_mm) < 1e-12:
            direction = "up/+Y" if dy_mm > 0 else "down/-Y"
            state.last_status = f"Jog Y {direction}: {dy_mm:+.3f} mm, total Y={state.y_jog_mm:+.3f} mm"
        else:
            state.last_status = f"Jog XYZ: X={dx_mm:+.3f}, Y={dy_mm:+.3f}, Z={dz_mm:+.3f} mm"
    except Exception as ex:
        state.write_errors += 1
        state.last_status = f"Jog failed: {ex!r}"


def send_z_jog(ser, state: SenderState, motion: MotionState, delta_mm: float, z_scale: float, feed_mm_s: float, flush_each_chunk: bool):
    send_xyz_jog(ser, state, motion, 0.0, 0.0, delta_mm, z_scale, feed_mm_s, flush_each_chunk)


def send_safe_abort(ser, state: SenderState, motion: MotionState, args, status_prefix: str = "Abort"):
    z_lift_mm = compute_abort_z_lift_mm(motion, args)
    cmd = make_abort_cmd(z_lift_mm, args.z_scale, args.abort_z_feed_mm_s)
    try:
        ser.write(cmd)
        ser.flush()
        state.abort_sent = True
        state.current_op_offset = -5
        state.current_op = printable_op(cmd)
        if z_lift_mm > 0:
            motion.z_mm += z_lift_mm
        state.last_status = (
            f"{status_prefix}: sent ESC.K, !MC0, computed Z lift "
            f"{z_lift_mm:.3f} mm; est Z={motion.z_mm:+.3f} mm"
        )
    except Exception as ex:
        state.write_errors += 1
        state.last_status = f"{status_prefix}: safe abort send failed: {ex!r}"


def handle_key(ch: int, ser, state: SenderState, motion: MotionState, args, payload_base: bytes):
    """
    Handle keys that do not need to return a changed payload.

    Returns:
        None                    no payload change
        bytes                   new payload after Z offset rewrite
    """
    if ch < 0:
        return None

    if ch in (ord(" "), ord("p"), ord("P")):
        if state.stopped:
            state.last_status = "Already stopped"
            return None

        if state.playing:
            state.playing = False
            state.paused = True
            state.last_status = "Paused"
        else:
            state.playing = True
            state.paused = False
            state.last_status = "Playing"
        return None

    if ch in (10, 13, curses.KEY_ENTER, ord("n"), ord("N")):
        if state.stopped:
            state.last_status = "Already stopped"
            return None

        if state.playing:
            state.playing = False
            state.paused = True
            state.last_status = "Paused before step"

        state.step_requested = True
        return None

    if ch in (curses.KEY_LEFT,):
        if state.playing:
            state.last_status = "Pause before jogging X/Y"
            return None
        send_xyz_jog(
            ser, state, motion, -abs(args.xy_jog_step_mm), 0.0, 0.0,
            args.z_scale, args.xy_jog_feed_mm_s, True,
        )
        return None

    if ch in (curses.KEY_RIGHT,):
        if state.playing:
            state.last_status = "Pause before jogging X/Y"
            return None
        send_xyz_jog(
            ser, state, motion, abs(args.xy_jog_step_mm), 0.0, 0.0,
            args.z_scale, args.xy_jog_feed_mm_s, True,
        )
        return None

    if ch in (curses.KEY_UP,):
        if state.playing:
            state.last_status = "Pause before jogging X/Y"
            return None
        send_xyz_jog(
            ser, state, motion, 0.0, abs(args.xy_jog_step_mm), 0.0,
            args.z_scale, args.xy_jog_feed_mm_s, True,
        )
        return None

    if ch in (curses.KEY_DOWN,):
        if state.playing:
            state.last_status = "Pause before jogging X/Y"
            return None
        send_xyz_jog(
            ser, state, motion, 0.0, -abs(args.xy_jog_step_mm), 0.0,
            args.z_scale, args.xy_jog_feed_mm_s, True,
        )
        return None

    if ch in (curses.KEY_NPAGE,):
        if state.playing:
            state.last_status = "Pause before jogging Z"
            return None
        send_z_jog(
            ser,
            state,
            motion,
            -abs(args.jog_step_mm),
            args.z_scale,
            args.jog_feed_mm_s,
            True,
        )
        return None

    if ch in (curses.KEY_PPAGE,):
        if state.playing:
            state.last_status = "Pause before jogging Z"
            return None
        send_z_jog(
            ser,
            state,
            motion,
            abs(args.jog_step_mm),
            args.z_scale,
            args.jog_feed_mm_s,
            True,
        )
        return None

    if ch in (ord("z"), ord("Z")):
        if state.bytes_sent != 0:
            state.last_status = "Cannot set Z offset after file sending has started"
            return None

        state.z_offset_mm = state.z_jog_mm
        state.z_offset_set = True
        new_payload, count = apply_z_offset(payload_base, state.z_offset_mm, args.z_scale)
        state.z_rewrite_count = count
        state.current_op_offset = -3
        state.current_op = f"Z offset set to {state.z_offset_mm:+.3f} mm"
        state.last_status = f"Z offset set: {state.z_offset_mm:+.3f} mm, rewrote {count} Z command(s)"
        return new_payload

    if ch in (ord("0"),):
        if state.bytes_sent != 0:
            state.last_status = "Cannot clear Z offset after file sending has started"
            return None

        state.z_jog_mm = 0.0
        state.z_offset_mm = args.z_offset_mm
        state.z_offset_set = abs(args.z_offset_mm) > 1e-12
        new_payload, count = apply_z_offset(payload_base, state.z_offset_mm, args.z_scale)
        state.z_rewrite_count = count
        state.current_op_offset = -4
        state.current_op = "Z offset cleared"
        state.last_status = f"Z jog cleared; offset={state.z_offset_mm:+.3f} mm, rewrote {count} Z command(s)"
        return new_payload

    if ch in (ord("s"), ord("S"), ord("q"), ord("Q")):
        state.stopped = True
        state.playing = False
        state.paused = False
        state.last_status = "Stopped by user"
        if args.abort_on_stop and not state.abort_sent:
            send_safe_abort(ser, state, motion, args, "Stop requested")
        return None

    if ch in (ord("a"), ord("A")):
        # Abort is an in-session emergency action, not a request to leave the
        # player. It stops automatic playback, clears the MDX buffer, stops the
        # spindle, lifts Z according to the current estimate, and leaves the UI
        # alive for inspection/jogging/quit.
        state.playing = False
        state.paused = True
        state.step_requested = False
        send_safe_abort(ser, state, motion, args, "Abort")
        return None

    return None


def next_step_end(payload: bytes, start: int, total: int, chunk_size: int, step_mode: str, max_step: int) -> int:
    """
    Return end offset for one manual STEP.

    step_mode='chunk': send exactly one normal chunk.
    step_mode='record': send until next RML/G-code-ish command delimiter.

    RML commonly uses ';'. G-code usually uses newlines.
    """
    if start >= total:
        return total

    if step_mode == "chunk":
        return min(total, start + chunk_size)

    limit = min(total, start + max(1, max_step))
    for i in range(start, limit):
        b = payload[i]
        if b in RECORD_DELIMITERS:
            return i + 1

    # Avoid sending an unbounded amount if a malformed/huge record appears.
    return min(total, start + chunk_size)


def next_nonempty_step(payload: bytes, start: int, total: int, chunk_size: int, step_mode: str, max_step: int):
    """
    Find the next non-empty step record/chunk.

    Returns (new_start, end, chunk), where any CR/LF-only or whitespace-only
    records are skipped without sending them.
    """
    pos = start
    while pos < total:
        end = next_step_end(payload, pos, total, chunk_size, step_mode, max_step)
        chunk = payload[pos:end]
        if not is_empty_op(chunk):
            return pos, end, chunk
        pos = end
    return total, total, b""


def write_chunk(ser, state: SenderState, chunk: bytes, status_word: str, flush_each_chunk: bool, poll_delay: float) -> int:
    try:
        written = ser.write(chunk)
        if written is None:
            written = len(chunk)

        if written <= 0:
            state.short_writes += 1
            state.last_status = "Serial write returned 0 bytes"
            time.sleep(poll_delay)
            return 0

        state.bytes_sent += written

        if written < len(chunk):
            state.short_writes += 1
            state.last_status = f"Short write: {written}/{len(chunk)}"
        else:
            state.last_status = status_word

        if flush_each_chunk:
            ser.flush()

        return written

    except serial.SerialTimeoutException:
        state.write_errors += 1
        state.last_status = "Serial write timeout; retrying"
        time.sleep(poll_delay)
        return 0

    except Exception as ex:
        state.write_errors += 1
        state.last_status = f"Serial write failed: {ex!r}"
        state.stopped = True
        state.playing = False
        return 0


def send_loop(stdscr, args):
    if serial is None:
        raise RuntimeError("pyserial is not installed. Install with: python3 -m pip install pyserial")

    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)
    curses.use_default_colors()

    with open(args.file, "rb") as f:
        file_payload = f.read()

    if args.prepend_safe:
        payload_base = ROLAND_SAFE_INIT + file_payload
    else:
        payload_base = file_payload

    payload, initial_rewrites = apply_z_offset(payload_base, args.z_offset_mm, args.z_scale)

    total = len(payload)
    filename = os.path.basename(args.file)

    ser = serial.Serial(
        port=args.port,
        baudrate=args.baud,
        bytesize=args.bytesize,
        parity=args.parity,
        stopbits=args.stopbits,
        timeout=0,
        write_timeout=args.write_timeout,
        rtscts=args.rtscts,
        dsrdtr=False,
        xonxoff=False,
    )

    state = SenderState(
        started_at=time.time(),
        last_status="Opened serial port; press PLAY or STEP",
        z_offset_mm=args.z_offset_mm,
        z_offset_set=abs(args.z_offset_mm) > 1e-12,
        z_rewrite_count=initial_rewrites,
    )

    motion = MotionState(feed_mm_s=max(0.001, args.initial_feed_mm_s))

    try:
        if args.init:
            state.current_op_offset = -1
            state.current_op = printable_op(ROLAND_SAFE_INIT)
            ser.write(ROLAND_SAFE_INIT)
            ser.flush()
            state.last_status = "Sent safe init; press PLAY or STEP"
            time.sleep(args.init_delay)

        draw(stdscr, state, filename, args.port, total, args.chunk_size, args.rtscts, args.step_mode, args.play_mode, args.op_delay, args.jog_step_mm, args.xy_jog_step_mm, args.z_scale, compute_abort_z_lift_mm(motion, args), motion)

        while state.bytes_sent < total and not state.stopped:
            ch = stdscr.getch()
            new_payload = handle_key(ch, ser, state, motion, args, payload_base)
            if new_payload is not None:
                payload = new_payload
                total = len(payload)

            if state.stopped:
                break

            if state.playing:
                if args.play_mode == "record":
                    start, end, chunk = next_nonempty_step(
                        payload,
                        state.bytes_sent,
                        total,
                        args.chunk_size,
                        "record",
                        args.max_step_bytes,
                    )

                    if not chunk:
                        state.bytes_sent = total
                        state.playing = False
                        state.paused = False
                        state.last_status = "Done"
                    else:
                        if start != state.bytes_sent:
                            state.bytes_sent = start

                        set_current_op(state, payload, state.bytes_sent, chunk)
                        written = write_chunk(
                            ser,
                            state,
                            chunk,
                            "Playing OP",
                            args.flush_each_chunk,
                            args.poll_delay,
                        )

                        if written > 0:
                            delay = delay_after_op(chunk, motion, args)
                            if delay > 0:
                                time.sleep(delay)
                else:
                    end = min(total, state.bytes_sent + args.chunk_size)
                    chunk = payload[state.bytes_sent:end]
                    set_current_op(state, payload, state.bytes_sent)
                    write_chunk(
                        ser,
                        state,
                        chunk,
                        "Playing chunk",
                        args.flush_each_chunk,
                        args.poll_delay,
                    )

                    if args.chunk_delay > 0:
                        time.sleep(args.chunk_delay)

            elif state.step_requested:
                start, end, chunk = next_nonempty_step(
                    payload,
                    state.bytes_sent,
                    total,
                    args.chunk_size,
                    args.step_mode,
                    args.max_step_bytes,
                )

                if not chunk:
                    state.bytes_sent = total
                    state.step_requested = False
                    state.playing = False
                    state.paused = False
                    state.last_status = "Done"
                else:
                    if start != state.bytes_sent:
                        state.bytes_sent = start
                    set_current_op(state, payload, state.bytes_sent, chunk)
                    written = write_chunk(
                        ser,
                        state,
                        chunk,
                        "Step sent",
                        args.flush_each_chunk,
                        args.poll_delay,
                    )
                    if written > 0:
                        state.steps_sent += 1
                        # Keep motion estimator state consistent even during STEP.
                        delay_after_op(chunk, motion, args)
                    state.step_requested = False
                    state.playing = False
                    state.paused = True

            else:
                time.sleep(args.poll_delay)

            draw(stdscr, state, filename, args.port, total, args.chunk_size, args.rtscts, args.step_mode, args.play_mode, args.op_delay, args.jog_step_mm, args.xy_jog_step_mm, args.z_scale, compute_abort_z_lift_mm(motion, args), motion)

        if state.bytes_sent >= total and not state.stopped:
            state.playing = False
            state.paused = False
            try:
                ser.flush()
            except Exception:
                pass
            state.last_status = "Done"
            draw(stdscr, state, filename, args.port, total, args.chunk_size, args.rtscts, args.step_mode, args.play_mode, args.op_delay, args.jog_step_mm, args.xy_jog_step_mm, args.z_scale, compute_abort_z_lift_mm(motion, args), motion)
            time.sleep(args.done_delay)
        else:
            draw(stdscr, state, filename, args.port, total, args.chunk_size, args.rtscts, args.step_mode, args.play_mode, args.op_delay, args.jog_step_mm, args.xy_jog_step_mm, args.z_scale, compute_abort_z_lift_mm(motion, args), motion)
            time.sleep(args.done_delay)

    finally:
        try:
            ser.close()
        except Exception:
            pass


def apply_constant_args(args):
    """
    Attach MDX-15 workflow constants to the argparse namespace.

    Only job file, serial port, and --z-offset-mm are operator CLI inputs now.
    Everything else is intentionally fixed here so changing behavior requires a
    code edit, not a forgotten command-line option.
    """
    args.baud = DEFAULT_BAUD
    args.bytesize = DEFAULT_BYTESIZE
    args.parity = DEFAULT_PARITY
    args.stopbits = DEFAULT_STOPBITS
    args.rtscts = DEFAULT_RTSCTS

    args.chunk_size = DEFAULT_CHUNK_SIZE
    args.step_mode = DEFAULT_STEP_MODE
    args.play_mode = DEFAULT_PLAY_MODE
    args.op_delay = DEFAULT_OP_DELAY
    args.op_delay_mode = DEFAULT_OP_DELAY_MODE
    args.initial_feed_mm_s = DEFAULT_INITIAL_FEED_MM_S
    args.motion_overhead = DEFAULT_MOTION_OVERHEAD
    args.motion_delay_factor = DEFAULT_MOTION_DELAY_FACTOR
    args.motion_min_delay = DEFAULT_MOTION_MIN_DELAY
    args.motion_max_delay = DEFAULT_MOTION_MAX_DELAY
    args.max_step_bytes = DEFAULT_MAX_STEP_BYTES
    args.write_timeout = DEFAULT_WRITE_TIMEOUT
    args.chunk_delay = DEFAULT_CHUNK_DELAY
    args.poll_delay = DEFAULT_POLL_DELAY
    args.flush_each_chunk = DEFAULT_FLUSH_EACH_CHUNK

    args.init = DEFAULT_INIT
    args.prepend_safe = DEFAULT_PREPEND_SAFE
    args.init_delay = DEFAULT_INIT_DELAY
    args.abort_on_stop = DEFAULT_ABORT_ON_STOP
    args.abort_z_min_lift_mm = DEFAULT_ABORT_Z_MIN_LIFT_MM
    args.abort_z_extra_lift_mm = DEFAULT_ABORT_Z_EXTRA_LIFT_MM
    args.abort_z_feed_mm_s = DEFAULT_ABORT_Z_FEED_MM_S
    args.done_delay = DEFAULT_DONE_DELAY

    args.z_scale = DEFAULT_Z_SCALE
    args.jog_step_mm = DEFAULT_JOG_STEP_MM
    args.jog_feed_mm_s = DEFAULT_JOG_FEED_MM_S
    args.xy_jog_step_mm = DEFAULT_XY_JOG_STEP_MM
    args.xy_jog_feed_mm_s = DEFAULT_XY_JOG_FEED_MM_S
    return args


def parse_args(argv):
    p = argparse.ArgumentParser(
        description="Small ncurses serial sender for Roland MDX-15 / RML files."
    )
    p.add_argument("file", help="File to send, for example job.rml")
    p.add_argument(
        "-p",
        "--port",
        default=DEFAULT_PORT,
        help=f"Serial device, default: {DEFAULT_PORT}",
    )
    p.add_argument(
        "--z-offset-mm",
        type=float,
        default=0.0,
        help="Initial file Z offset in mm. Negative lowers all Z commands. Default: 0",
    )
    p.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    return apply_constant_args(p.parse_args(argv))

def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)

    if not os.path.exists(args.file):
        print(f"File not found: {args.file}", file=sys.stderr)
        return 2

    if args.chunk_size <= 0:
        print("--chunk-size must be > 0", file=sys.stderr)
        return 2

    if args.max_step_bytes <= 0:
        print("--max-step-bytes must be > 0", file=sys.stderr)
        return 2

    if args.op_delay < 0:
        print("--op-delay must be >= 0", file=sys.stderr)
        return 2

    if args.initial_feed_mm_s <= 0:
        print("--initial-feed-mm-s must be > 0", file=sys.stderr)
        return 2

    if args.motion_overhead < 0:
        print("--motion-overhead must be >= 0", file=sys.stderr)
        return 2

    if args.motion_delay_factor <= 0:
        print("--motion-delay-factor must be > 0", file=sys.stderr)
        return 2

    if args.motion_min_delay < 0:
        print("--motion-min-delay must be >= 0", file=sys.stderr)
        return 2

    if args.motion_max_delay < args.motion_min_delay:
        print("--motion-max-delay must be >= --motion-min-delay", file=sys.stderr)
        return 2

    if args.z_scale <= 0:
        print("--z-scale must be > 0", file=sys.stderr)
        return 2

    if args.jog_step_mm <= 0:
        print("--jog-step-mm must be > 0", file=sys.stderr)
        return 2

    if args.jog_feed_mm_s <= 0:
        print("--jog-feed-mm-s must be > 0", file=sys.stderr)
        return 2

    if args.xy_jog_step_mm <= 0:
        print("--xy-jog-step-mm must be > 0", file=sys.stderr)
        return 2

    if args.xy_jog_feed_mm_s <= 0:
        print("--xy-jog-feed-mm-s must be > 0", file=sys.stderr)
        return 2

    if args.abort_z_min_lift_mm < 0:
        print("--abort-z-min-lift-mm must be >= 0", file=sys.stderr)
        return 2

    if args.abort_z_extra_lift_mm < 0:
        print("--abort-z-extra-lift-mm must be >= 0", file=sys.stderr)
        return 2

    if args.abort_z_feed_mm_s <= 0:
        print("--abort-z-feed-mm-s must be > 0", file=sys.stderr)
        return 2

    try:
        curses.wrapper(send_loop, args)
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as ex:
        print(f"ERROR: {ex}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
