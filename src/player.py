#!/usr/bin/env python3
"""Interactive MDX-15 RML sender: validate first, then PLAY or STEP.

SPACE/p pauses transmission (already-sent motion and spindle may continue).
s/q cancel buffered work, request spindle off, and exit. a cancels the job
and keeps manual jogging available. A cancelled job cannot be resumed.
Arrow keys jog XY by 1 mm; Page Up/Down jog Z by 0.1 mm.
z sets the file Z offset from accumulated Z jog; 0 clears only the file offset.
Position and timing are command estimates, not machine feedback.
"""

import argparse
import curses
import math
import os
import re
import sys
import time
from dataclasses import dataclass
from mdx import ABORT, abort, default_port, open_serial, record_end, records, write_record

try:
    import serial
except ImportError:  # handled in main
    serial = None


__version__ = "261129_01"

# Roland/RML clear-buffer command commonly used before sending a job.
ROLAND_ABORT = b"\x1b.K"
RECORD_DELIMITERS = (ord(";"), ord("\n"), ord("\r"))
WHITESPACE_BYTES = b" \t\r\n"

# Operator-facing CLI is intentionally small. Most tuning values are constants
# so the MDX-15 workflow stays repeatable between jobs.
DEFAULT_PORT = default_port()
DEFAULT_RTSCTS = True

DEFAULT_CHUNK_SIZE = 64
DEFAULT_STEP_MODE = "record"
DEFAULT_PLAY_MODE = "record"
DEFAULT_OP_DELAY = 0.25
DEFAULT_INITIAL_FEED_MM_S = 1.0
DEFAULT_MOTION_OVERHEAD = 0.10
DEFAULT_MOTION_DELAY_FACTOR = 1.2
DEFAULT_MOTION_MIN_DELAY = 0.02
DEFAULT_MAX_STEP_BYTES = 4096
DEFAULT_POLL_DELAY = 0.02

DEFAULT_INIT_DELAY = 0.2
DEFAULT_DONE_DELAY = 1.0

DEFAULT_Z_SCALE = 40.0
DEFAULT_JOG_STEP_MM = 0.1
DEFAULT_JOG_FEED_MM_S = 1.0
DEFAULT_XY_JOG_STEP_MM = 1.0
DEFAULT_XY_JOG_FEED_MM_S = 1.0

# Classic MDX-15/20 3D command emitted by our converter:
#   Zx,y,z;
# We only rewrite this command, not !ZE.
RML_Z_CMD_RE = re.compile(
    rb"(^|(?<=[;\r\n]))([ \t]*Z[ \t]*)([-+]?(?:\d+(?:\.\d*)?|\.\d+))[ \t]*,[ \t]*"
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
    target_known: bool = False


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
    ready_at: float = 0.0
    job_cancelled: bool = False
    short_op_delay: float = None
    short_move_mm: float = 1.0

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
        (f"Delay:     moves <= {state.short_move_mm:g} mm add {state.short_op_delay:.3f}s; others add {op_delay:.3f}s"
         if state.short_op_delay is not None else
         "Delay:     motion estimate; controls remain active during waits"),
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
        f"Cmd target: X={motion.x_mm:+.3f}  Y={motion.y_mm:+.3f}  Z={motion.z_mm:+.3f} mm (unmeasured)",
        f"Wait:      {max(0.0, state.ready_at - time.monotonic()):.1f}s estimated remaining",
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
        "  [CLEAR] 0             restore CLI Z offset before sending file data",
        "  [STOP]  s             cancel buffer, spindle off, exit",
        "  [ABORT] a             cancel job, spindle off; manual jog still available",
        "  [QUIT]  q             cancel buffer, spindle off, exit",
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
    if not math.isfinite(v):
        raise ValueError("RML values must be finite")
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
    if not math.isfinite(z_offset_mm) or not math.isfinite(z_scale) or z_scale <= 0:
        raise ValueError("Z offset must be finite and scale must be positive")
    if z_offset_mm and any(op.upper() in (b"PR;", b"^PR;") for op in records(payload)):
        raise ValueError("Z offsets require absolute RML jobs")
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


def prepare_payload(payload: bytes, args):
    """Validate the complete job before opening the port; emit complete records."""
    commands = []
    bounds = [[], [], []]
    moves = 0
    for index, op in enumerate(records(payload), 1):
        upper = op.upper()
        if upper in (ROLAND_ABORT, b"^IN;", b"IN;", b"^PA;", b"PA;", b"!MC0;"):
            pass
        elif upper == b"!MC1;":
            if not args.allow_spindle:
                raise ValueError("Job enables spindle; use --allow-spindle only for cutting")
        elif upper in (b"^PR;", b"PR;"):
            raise ValueError("Job must use absolute coordinates; convert G-code with g2r.py")
        elif (match := RML_V_RECORD_RE.fullmatch(op)) and op.endswith(b";"):
            feed = float(match.group(1))
            if not math.isfinite(feed) or not 0.1 <= feed <= 15:
                raise ValueError(f"Record {index}: feed must be between 0.1 and 15 mm/s")
        elif (match := RML_Z_RECORD_RE.fullmatch(op)) and op.endswith(b";"):
            xyz = [float(value) / args.z_scale for value in match.groups()]
            if not all(math.isfinite(value) for value in xyz):
                raise ValueError(f"Record {index}: non-finite coordinate")
            for axis, value in enumerate(xyz):
                bounds[axis].append(value)
            moves += 1
        else:
            raise ValueError(f"Record {index}: unsupported/malformed RML {printable_op(op)}")
        commands.append(op)
    if not commands:
        raise ValueError("Job is empty")
    ranges = [(min(values), max(values)) if values else None for values in bounds]
    summary = f"{len(commands)} records, {moves} moves; XYZ target ranges in mm: {ranges}"
    return b"\n".join(commands) + b"\n", summary


def make_xyz_jog_cmd(dx_mm: float, dy_mm: float, dz_mm: float, unit_scale: float, feed_mm_s: float) -> bytes:
    """
    Build a relative XYZ jog command for MDX-15/20 3D mode.

    Confirmed Z direction on MDX-15:
        Z0,0,-40; lowers about 1 mm
        Z0,0, 40; raises about 1 mm

    The command leaves the machine in absolute mode afterwards so normal job
    playback can continue in the converter's expected mode.
    """
    if not all(math.isfinite(v) for v in (dx_mm, dy_mm, dz_mm, unit_scale, feed_mm_s)):
        raise ValueError("Jog values must be finite")
    if unit_scale <= 0 or not 0.1 <= feed_mm_s <= 15:
        raise ValueError("Jog scale must be positive and feed must be in 0.1..15 mm/s")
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
      distance_mm / feed_mm_s * motion_delay_factor + selected_pause

    By default selected_pause is op_delay. Optional short-move timing uses
    short_op_delay for known-position moves up to short_move_mm. Mode/feed/
    spindle records and moves from an unknown position retain op_delay.

    Long moves retain their full estimated duration; the UI wait is nonblocking.
    """
    op = chunk.strip()

    if not op:
        return 0.0

    upper = op.upper()

    # Mode / init commands.
    if upper in (b"^IN;", b"IN;"):
        # IN does not supply physical position feedback. Retain our last target.
        motion.absolute = True
        motion.target_known = False
        return args.op_delay

    if upper.startswith(b"^PA") or upper.startswith(b"PA"):
        motion.absolute = True
        return args.op_delay

    if upper.startswith(b"^PR") or upper.startswith(b"PR"):
        motion.absolute = False
        return args.op_delay

    v_match = RML_V_RECORD_RE.match(op)
    if v_match:
        try:
            v = float(v_match.group(1).decode("ascii"))
            if v > 0:
                motion.feed_mm_s = v
        except Exception:
            pass
        return args.op_delay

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
    position_known = motion.target_known
    if motion.absolute and not position_known:
        # Bound the first estimate by the MDX-15 travel diagonal rather than
        # treating the process's initial (0,0,0) as a known physical position.
        dist = max(dist, math.sqrt(152.4**2 + 101.6**2 + 60.5**2))
    motion.target_known = True

    motion.x_mm, motion.y_mm, motion.z_mm = tx, ty, tz

    feed = max(0.001, motion.feed_mm_s)
    pause = args.op_delay
    if (position_known and args.short_op_delay is not None
            and dist <= args.short_move_mm + 1e-12):
        pause = args.short_op_delay
    delay = (dist / feed) * args.motion_delay_factor + pause
    return max(delay, args.motion_min_delay)


def delay_after_op(chunk: bytes, motion: MotionState, args) -> float:
    """Select the host pause while retaining the complete movement estimate."""
    return estimate_op_delay(chunk, motion, args)


def estimate_job_seconds(payload: bytes, args) -> float:
    """Offline schedule estimate; never opens serial or changes the payload."""
    motion = MotionState(feed_mm_s=args.initial_feed_mm_s,
                         target_known=args.start_at_zero)
    return sum(delay_after_op(op, motion, args) for op in records(payload))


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
        # Restore modal feed after a manual jog so the next job move is unchanged.
        cmd += b"V" + rml_num_to_bytes(motion.feed_mm_s) + b";"
        write_record(ser, cmd)
        actual = [round(v * unit_scale) / unit_scale for v in (dx_mm, dy_mm, dz_mm)]
        dx_mm, dy_mm, dz_mm = actual
        state.x_jog_mm += dx_mm
        state.y_jog_mm += dy_mm
        state.z_jog_mm += dz_mm
        motion.x_mm += dx_mm
        motion.y_mm += dy_mm
        motion.z_mm += dz_mm
        motion.absolute = True
        state.ready_at = time.monotonic() + math.sqrt(sum(v*v for v in actual)) / feed_mm_s * 1.2 + 0.1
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
        state.stopped = True
        state.playing = False


def send_z_jog(ser, state: SenderState, motion: MotionState, delta_mm: float, z_scale: float, feed_mm_s: float, flush_each_chunk: bool):
    send_xyz_jog(ser, state, motion, 0.0, 0.0, delta_mm, z_scale, feed_mm_s, flush_each_chunk)


def send_safe_abort(ser, state: SenderState, motion: MotionState, args, status_prefix: str = "Abort"):
    cmd = ABORT
    state.job_cancelled = True
    motion.target_known = False
    try:
        abort(ser)
        state.abort_sent = True
        state.current_op_offset = -5
        state.current_op = printable_op(cmd)
        state.job_cancelled = True
        state.ready_at = time.monotonic() + 0.25
        state.last_status = f"{status_prefix}: cancellation/spindle-off sent; actual position unknown"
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

    if state.job_cancelled and ch in (ord(" "), ord("p"), ord("P"), 10, 13, curses.KEY_ENTER, ord("n"), ord("N")):
        state.last_status = "Job cancelled; reopen the file after checking position"
        return None
    jog_keys = (curses.KEY_LEFT, curses.KEY_RIGHT, curses.KEY_UP, curses.KEY_DOWN, curses.KEY_NPAGE, curses.KEY_PPAGE)
    if ch in jog_keys and time.monotonic() < state.ready_at:
        state.last_status = "Wait for estimated motion completion before jogging"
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

        state.z_offset_mm = args.z_offset_mm
        state.z_offset_set = abs(args.z_offset_mm) > 1e-12
        new_payload, count = apply_z_offset(payload_base, state.z_offset_mm, args.z_scale)
        state.z_rewrite_count = count
        state.current_op_offset = -4
        state.current_op = "Z offset cleared"
        state.last_status = f"File offset restored; tool unchanged; rewrote {count} Z command(s)"
        return new_payload

    if ch in (ord("s"), ord("S"), ord("q"), ord("Q")):
        state.stopped = True
        state.playing = False
        state.paused = False
        state.step_requested = False
        state.last_status = "Stopped by user"
        send_safe_abort(ser, state, motion, args, "Stop requested")
        return None

    if ch in (ord("a"), ord("A")):
        # The interrupted job cannot be resumed; manual recovery remains available.
        state.playing = False
        state.paused = True
        state.step_requested = False
        state.job_cancelled = True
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

    if step_mode == "record":
        end = record_end(payload, start)
        if end - start > max_step:
            raise ValueError("RML record exceeds maximum length")
        return end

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
        written = write_record(ser, chunk)
        state.bytes_sent += written
        state.last_status = status_word
        return written
    except Exception as ex:
        # A timeout may have transmitted a prefix. Never replay the command.
        state.write_errors += 1
        state.last_status = f"Serial write failed; job cancelled: {ex!r}"
        state.stopped = True
        state.playing = False
        state.step_requested = False
        return 0


def send_loop(stdscr, args):
    if serial is None:
        raise RuntimeError("pyserial is not installed. Install with: python3 -m pip install pyserial")

    # Validate before opening the device or issuing startup commands.
    with open(args.file, "rb") as f:
        payload_base = f.read()
    payload, initial_rewrites = apply_z_offset(payload_base, args.z_offset_mm, args.z_scale)
    payload, _ = prepare_payload(payload, args)
    total = len(payload)
    filename = os.path.basename(args.file)
    state = SenderState(
        started_at=time.time(), last_status="Ready; press PLAY or STEP",
        z_offset_mm=args.z_offset_mm,
        z_offset_set=abs(args.z_offset_mm) > 1e-12,
        z_rewrite_count=initial_rewrites,
        short_op_delay=args.short_op_delay,
        short_move_mm=args.short_move_mm,
    )
    motion = MotionState(feed_mm_s=args.initial_feed_mm_s, target_known=args.start_at_zero)

    def redraw():
        draw(stdscr, state, filename, args.port, total, args.chunk_size,
             args.rtscts, args.step_mode, args.play_mode, args.op_delay,
             args.jog_step_mm, args.xy_jog_step_mm, args.z_scale, 0.0, motion)

    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)
    curses.use_default_colors()
    ser = open_serial(args.port)
    completed = False
    try:
        # A confirmed power cycle already cleared the device buffer. This path
        # permits testing playback independently of the cancellation sequence.
        if args.fresh_start:
            write_record(ser, b"!MC0;")
        else:
            abort(ser)
        state.ready_at = time.monotonic() + max(args.init_delay, args.op_delay)
        while not state.stopped:
            new_payload = handle_key(stdscr.getch(), ser, state, motion, args, payload_base)
            if new_payload is not None:
                payload, _ = prepare_payload(new_payload, args)
                total = len(payload)
            if state.stopped:
                break
            ready = time.monotonic() >= state.ready_at
            if state.bytes_sent >= total and ready and not state.job_cancelled:
                completed = True
                break
            if ready and not state.job_cancelled and (state.playing or state.step_requested):
                start, end, chunk = next_nonempty_step(
                    payload, state.bytes_sent, total, args.chunk_size,
                    "record", args.max_step_bytes,
                )
                if not chunk:
                    state.bytes_sent = total
                else:
                    state.bytes_sent = start
                    set_current_op(state, payload, start, chunk)
                    stepping = state.step_requested
                    written = write_chunk(ser, state, chunk, "Step sent" if stepping else "Playing", False, args.poll_delay)
                    if written:
                        state.ready_at = time.monotonic() + delay_after_op(chunk, motion, args)
                        if stepping:
                            state.steps_sent += 1
                if state.step_requested:
                    state.step_requested = False
                    state.playing = False
                    state.paused = True
            redraw()
            time.sleep(args.poll_delay)
        if state.write_errors:
            raise RuntimeError(state.last_status)
        if completed:
            # Even a file without a footer must not leave the spindle enabled.
            completed = False
            write_record(ser, b"!MC0;^PA;")
            completed = True
            state.playing = state.paused = False
            state.last_status = "File sent; estimated wait complete (no machine position feedback)"
            redraw()
            time.sleep(args.done_delay)
    finally:
        try:
            if not completed or state.stopped:
                # Includes Ctrl-C, rendering exceptions, and uncertain writes.
                abort(ser)
        finally:
            ser.close()


def apply_constant_args(args):
    """
    Attach MDX-15 workflow constants to the argparse namespace.

    Serial settings live in mdx.py. Jog sizes and timing stay fixed here.
    """
    args.rtscts = DEFAULT_RTSCTS

    args.chunk_size = DEFAULT_CHUNK_SIZE
    args.step_mode = DEFAULT_STEP_MODE
    args.play_mode = DEFAULT_PLAY_MODE
    args.op_delay = getattr(args, "op_delay", DEFAULT_OP_DELAY)
    args.short_op_delay = getattr(args, "short_op_delay", None)
    args.short_move_mm = getattr(args, "short_move_mm", 1.0)
    args.initial_feed_mm_s = DEFAULT_INITIAL_FEED_MM_S
    args.motion_overhead = DEFAULT_MOTION_OVERHEAD
    args.motion_delay_factor = DEFAULT_MOTION_DELAY_FACTOR
    args.motion_min_delay = DEFAULT_MOTION_MIN_DELAY
    args.max_step_bytes = DEFAULT_MAX_STEP_BYTES
    args.poll_delay = DEFAULT_POLL_DELAY

    args.init_delay = DEFAULT_INIT_DELAY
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
    p.add_argument("--dry-run", action="store_true", help="Validate and summarize the job without opening serial")
    p.add_argument("--allow-spindle", action="store_true", help="Permit !MC1 spindle-on commands in this job")
    p.add_argument("--op-delay", type=float, default=DEFAULT_OP_DELAY,
                   help="Base pause added to movement duration plus margin (default: 0.25 seconds)")
    p.add_argument("--short-op-delay", type=float,
                   help="Optional shorter pause for short moves; mode/feed/spindle records retain --op-delay")
    p.add_argument("--short-move-mm", type=float, default=1.0,
                   help="Maximum 3D move length using --short-op-delay (default: 1 mm)")
    p.add_argument("--start-at-zero", action="store_true",
                   help="Operator confirms the machine is at X0/Y0/Z0; calculate first movement from zero")
    p.add_argument("--fresh-start", action="store_true",
                   help="Operator confirms power-cycle startup finished and old work is cleared; send spindle-off instead of initial cancellation")
    args = p.parse_args(argv)
    if not math.isfinite(args.op_delay) or args.op_delay < 0:
        p.error("--op-delay must be finite and >= 0")
    if args.short_op_delay is not None and (
            not math.isfinite(args.short_op_delay)
            or not 0 <= args.short_op_delay <= args.op_delay):
        p.error("--short-op-delay must be finite and between 0 and --op-delay")
    if not math.isfinite(args.short_move_mm) or args.short_move_mm <= 0:
        p.error("--short-move-mm must be finite and > 0")
    return apply_constant_args(args)

def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)

    if not os.path.exists(args.file):
        print(f"File not found: {args.file}", file=sys.stderr)
        return 2

    try:
        with open(args.file, "rb") as f:
            payload, _ = apply_z_offset(f.read(), args.z_offset_mm, args.z_scale)
        payload, summary = prepare_payload(payload, args)
    except (OSError, ValueError) as ex:
        print(f"Preflight failed: {ex}", file=sys.stderr)
        return 2
    if args.dry_run:
        print(summary)
        print(f"Estimated motion-and-pause schedule: {estimate_job_seconds(payload, args) / 60:.1f} minutes")
        print("No serial connection opened. Target ranges are not machine travel validation.")
        return 0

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
