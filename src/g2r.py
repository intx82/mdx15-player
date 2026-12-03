#!/usr/bin/env python3
"""
g2r_mdx15.py

Version: 261129_01

Small G-code -> classic Roland RML-1 converter for Roland Modela MDX-15/MDX-20.

This is a practical Python rewrite/continuation of the small Haskell parser
skeleton from nickpascucci/g2r, but it emits MDX-15-friendly RML and avoids
the newer !ZE extension-axis command that the MDX-15 rejects.

Supported G-code subset:
  G0/G00       rapid linear move
  G1/G01       feed linear move
  G2/G02       clockwise XY arc with I/J center offsets, approximated as lines
  G3/G03       counter-clockwise XY arc with I/J center offsets, approximated as lines
  G17          XY plane select
  G20/G21      inches / millimeters
  G28          optional home/init behavior
  G54          input already uses the selected CAM origin; G55-G59 rejected
  G90/G91      absolute / relative distance mode
  F            feed rate, converted from mm/min to RML V mm/s
  M3/M03       spindle on only if --allow-spindle is set
  M5/M05       spindle off
  S            accepted, ignored by default

Output RML style:
  ESC.K
  ^IN;
  ^PA;
  !MC0;
  V...
  Zx,y,z;

  V is modal: emit a feed command before the first move and when speed changes.

Coordinates are emitted in MDX-15 3D RML units: 40 units = 1 mm.

Safety defaults:
  - spindle stays disabled unless --allow-spindle is used
  - G54 coordinates are used directly; G55-G59 require a separate CAM export
  - unsupported commands fail conversion before the output file is written
"""

from __future__ import annotations

import argparse
import math
import os
import re
import sys
from dataclasses import dataclass
from typing import List, Optional, Tuple


__version__ = "261129_01"

ESC_K = "\x1b.K"
WORD_RE = re.compile(r"([A-Za-z])\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))")


@dataclass
class MachineState:
    units: str = "mm"              # "mm" or "inch"
    absolute: bool = True
    plane: str = "G17"             # only G17 implemented
    x: float = 0.0                 # current position in mm
    y: float = 0.0
    z: float = 0.0
    feed_mm_min: float = 60.0      # G-code feed, mm/min
    spindle_on: bool = False
    motion: Optional[int] = None
    ended: bool = False


@dataclass
class ConvertOptions:
    scale: float = 40.0            # MDX-15/20 3D RML units per mm
    z_offset_mm: float = 0.0        # Added to every emitted Z value. Negative lowers tool.
    rapid_mm_s: float = 10.0
    default_feed_mm_s: float = 1.0
    max_feed_mm_s: float = 15.0
    arc_segment_mm: float = 0.25
    decimals: int = 0
    line_ending: str = "\r\n"
    header: bool = True
    footer: bool = True
    allow_spindle: bool = False
    ignore_g28: bool = True


class Converter:
    def __init__(self, opts: ConvertOptions):
        for name in ("scale", "rapid_mm_s", "default_feed_mm_s", "max_feed_mm_s", "arc_segment_mm"):
            value = getattr(opts, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not math.isfinite(opts.z_offset_mm):
            raise ValueError("Z offset must be finite")
        if not 0.1 <= opts.max_feed_mm_s <= 15:
            raise ValueError("max_feed_mm_s must be between 0.1 and 15")
        self.opts = opts
        self.state = MachineState(feed_mm_min=opts.default_feed_mm_s * 60.0)
        self.out: List[str] = []
        self.warn_count = 0
        self.move_count = 0
        self.last_feed_value = None

    def warn(self, msg: str) -> None:
        self.warn_count += 1
        print(f"warning: {msg}", file=sys.stderr)

    def fmt_num(self, v: float) -> str:
        if self.opts.decimals <= 0:
            return str(int(round(v)))
        return f"{v:.{self.opts.decimals}f}".rstrip("0").rstrip(".")

    def rml_coord(self, mm: float) -> str:
        return self.fmt_num(mm * self.opts.scale)

    def rml_z_coord(self, mm: float) -> str:
        # Z correction is intentionally applied only at output time.
        # Internal G-code state remains unchanged, so G90/G91/arc math stays correct.
        return self.fmt_num((mm + self.opts.z_offset_mm) * self.opts.scale)

    def emit(self, cmd: str) -> None:
        self.out.append(cmd)
        if cmd in ("^IN;", "IN;"):
            self.last_feed_value = None

    def emit_header(self) -> None:
        if not self.opts.header:
            return
        self.emit(ESC_K)
        self.emit("^IN;")
        self.emit("^PA;")
        self.emit("!MC0;")
        self.emit_feed(self.opts.default_feed_mm_s)

    def emit_footer(self) -> None:
        if not self.opts.footer:
            return
        # Keep spindle off and leave machine in absolute mode.
        self.emit("!MC0;")
        self.emit("^PA;")

    def feed_to_v(self, feed_mm_min: Optional[float] = None) -> float:
        if feed_mm_min is None:
            feed_mm_min = self.state.feed_mm_min
        feed_mm_s = feed_mm_min / 60.0
        if feed_mm_s <= 0:
            feed_mm_s = self.opts.default_feed_mm_s
        return min(self.opts.max_feed_mm_s, feed_mm_s)

    def emit_feed(self, feed_mm_s: float) -> None:
        # Coordinate precision must not round a 0.5 mm/s plunge to V0.
        feed_mm_s = min(self.opts.max_feed_mm_s, max(0.1, feed_mm_s))
        value = f"{feed_mm_s:.6f}".rstrip("0").rstrip(".")
        if value != self.last_feed_value:
            self.emit(f"V{value};")
            self.last_feed_value = value

    def emit_z_move(self, x: float, y: float, z: float) -> None:
        # MDX-15/20 3D RML move. Do not emit !ZE.
        self.emit("Z%s,%s,%s;" % (
            self.rml_coord(x),
            self.rml_coord(y),
            self.rml_z_coord(z),
        ))
        self.move_count += 1

    def emit_feed_and_z_move(self, feed_mm_s: float, x: float, y: float, z: float) -> None:
        # V is modal; preserve speed changes without redundant records and waits.
        self.emit_feed(feed_mm_s)
        self.emit_z_move(x, y, z)

    def apply_units(self, value: float) -> float:
        if self.state.units == "inch":
            return value * 25.4
        return value

    def target_axis(self, words: dict, axis: str, current: float) -> float:
        if axis not in words:
            return current

        value_mm = self.apply_units(words[axis])
        if self.state.absolute:
            return value_mm
        return current + value_mm

    def linear_move(self, words: dict, rapid: bool) -> None:
        x = self.target_axis(words, "X", self.state.x)
        y = self.target_axis(words, "Y", self.state.y)
        z = self.target_axis(words, "Z", self.state.z)

        if rapid:
            feed_mm_s = self.opts.rapid_mm_s
        else:
            feed_mm_s = self.feed_to_v()

        self.emit_feed_and_z_move(feed_mm_s, x, y, z)

        self.state.x, self.state.y, self.state.z = x, y, z

    def arc_move(self, words: dict, clockwise: bool) -> None:
        if self.state.plane != "G17":
            raise ValueError("only G17 XY-plane arcs are supported")

        if "R" in words or not ({"I", "J"} & words.keys()):
            raise ValueError("arcs require I/J center offsets; R arcs are unsupported")

        sx, sy, sz = self.state.x, self.state.y, self.state.z
        ex = self.target_axis(words, "X", sx)
        ey = self.target_axis(words, "Y", sy)
        ez = self.target_axis(words, "Z", sz)

        # I/J are center offsets from current start point.
        cx = sx + self.apply_units(words.get("I", 0.0))
        cy = sy + self.apply_units(words.get("J", 0.0))

        r0 = math.hypot(sx - cx, sy - cy)
        r1 = math.hypot(ex - cx, ey - cy)
        if r0 <= 0:
            raise ValueError("arc has zero radius")

        if abs(r0 - r1) > 0.25:
            raise ValueError(f"arc radius mismatch: start={r0:.3f}mm end={r1:.3f}mm")

        a0 = math.atan2(sy - cy, sx - cx)
        a1 = math.atan2(ey - cy, ex - cx)

        if clockwise:
            if a1 >= a0:
                a1 -= 2.0 * math.pi
        else:
            if a1 <= a0:
                a1 += 2.0 * math.pi

        sweep = a1 - a0
        length = abs(sweep) * r0
        nseg = max(1, int(math.ceil(length / max(0.01, self.opts.arc_segment_mm))))

        feed_mm_s = self.feed_to_v()

        for i in range(1, nseg + 1):
            t = i / nseg
            a = a0 + sweep * t
            x = cx + math.cos(a) * r0
            y = cy + math.sin(a) * r0
            z = sz + (ez - sz) * t
            if i == nseg:
                x, y, z = ex, ey, ez
            self.emit_feed_and_z_move(feed_mm_s, x, y, z)

        self.state.x, self.state.y, self.state.z = ex, ey, ez

    def handle_m(self, m: int) -> None:
        if m in (3, 4):
            if self.opts.allow_spindle:
                self.emit("!MC1;")
                self.state.spindle_on = True
            else:
                self.warn(f"M{m} spindle-on ignored; use --allow-spindle to emit !MC1;")
        elif m == 5:
            self.emit("!MC0;")
            self.state.spindle_on = False
        elif m in (2, 30):
            self.emit("!MC0;")
            self.state.spindle_on = False
            self.state.ended = True
        else:
            raise ValueError(f"unsupported M{m}; split manual stops/tool changes into separate jobs")

    def handle_g(self, g: int, words: dict) -> None:
        if g == 0:
            self.linear_move(words, rapid=True)
        elif g == 1:
            self.linear_move(words, rapid=False)
        elif g == 2:
            self.arc_move(words, clockwise=True)
        elif g == 3:
            self.arc_move(words, clockwise=False)
        elif g == 17:
            self.state.plane = "G17"
        elif g in (18, 19):
            self.state.plane = f"G{g}"
            self.warn(f"G{g} selected; arcs in this plane are not supported")
        elif g == 20:
            self.state.units = "inch"
        elif g == 21:
            self.state.units = "mm"
        elif g == 28:
            if self.opts.ignore_g28:
                self.warn("G28 ignored by default")
            else:
                self.emit("^IN;")
                self.state.x = self.state.y = self.state.z = 0.0
        elif g == 54:
            # Work coordinate selection. FreeCAD usually already outputs
            # coordinates relative to the chosen work origin.
            pass
        elif 55 <= g <= 59:
            raise ValueError("multiple work coordinate systems are unsupported; export one G54 origin")
        elif g == 90:
            self.state.absolute = True
            self.emit("^PA;")
        elif g == 91:
            self.state.absolute = False
            # Internally we still convert to absolute output, but preserve
            # semantics for following input coordinates.
        elif g in (40, 49, 64, 80, 94):
            # Common modal setup codes that do not need RML output here.
            pass
        else:
            raise ValueError(f"unsupported G{g}")

    def parse_words(self, line: str) -> List[Tuple[str, float]]:
        if WORD_RE.sub("", line).strip():
            raise ValueError(f"unrecognized G-code text: {line}")
        return [(m.group(1).upper(), float(m.group(2))) for m in WORD_RE.finditer(line)]

    def strip_comments(self, line: str) -> str:
        # Remove parenthesized comments.
        line = re.sub(r"\([^)]*\)", "", line)
        # Remove semicolon comments common in G-code.
        if ";" in line:
            line = line.split(";", 1)[0]
        return line.strip()

    def convert_line(self, raw_line: str, line_no: int) -> None:
        line = self.strip_comments(raw_line)
        if not line or line == "%" or self.state.ended:
            return

        words_list = self.parse_words(line)
        if not words_list:
            return

        words = {}
        g_codes: List[int] = []
        m_codes: List[int] = []

        for letter, value in words_list:
            if not math.isfinite(value):
                raise ValueError("non-finite G-code value")
            if letter == "N":
                continue
            if letter in ("G", "M"):
                if not value.is_integer():
                    raise ValueError(f"unsupported {letter}{value:g}; decimal commands are not rounded")
                (g_codes if letter == "G" else m_codes).append(int(value))
            else:
                if letter not in "XYZIJKRFST":
                    raise ValueError(f"unsupported word {letter}{value:g}")
                if letter in words:
                    raise ValueError(f"duplicate {letter} word")
                words[letter] = value

        motion_codes = [g for g in g_codes if g in (0, 1, 2, 3)]
        if len(motion_codes) > 1:
            raise ValueError("multiple motion commands in one block")
        for group in ((17, 18, 19), (20, 21), (90, 91), tuple(range(54, 60))):
            if sum(g in group for g in g_codes) > 1:
                raise ValueError("conflicting modal commands in one block")
        if any(m not in (3, 4, 5, 2, 30) for m in m_codes):
            raise ValueError("unsupported M-code; manual stops/tool changes require separate jobs")
        if "T" in words:
            self.warn(f"line {line_no}: T{words['T']:g}; install this tool manually before playback")

        # Block modes and units apply to all parameters, regardless of word order.
        for g in g_codes:
            if g not in (0, 1, 2, 3):
                self.handle_g(g, words)
        if "F" in words:
            if words["F"] <= 0:
                raise ValueError("feed must be positive")
            self.state.feed_mm_min = self.apply_units(words["F"])
        if motion_codes:
            self.state.motion = motion_codes[0]
        if 80 in g_codes:
            self.state.motion = None

        # Start/stop the spindle before the block's move; end the program after it.
        for m in m_codes:
            if m in (3, 4, 5):
                self.handle_m(m)
        has_motion = bool({"X", "Y", "Z", "I", "J", "R"} & words.keys())
        if has_motion and 28 not in g_codes:
            if self.state.motion is None:
                raise ValueError("axis words without an active G0/G1/G2/G3 motion mode")
            self.handle_g(self.state.motion, words)
        for m in m_codes:
            if m in (2, 30):
                self.handle_m(m)

    def convert_text(self, text: str) -> str:
        self.state = MachineState(feed_mm_min=self.opts.default_feed_mm_s * 60.0)
        self.warn_count = self.move_count = 0
        self.last_feed_value = None
        self.out = []
        self.emit_header()

        for idx, line in enumerate(text.splitlines(), start=1):
            try:
                self.convert_line(line, idx)
            except ValueError as ex:
                raise ValueError(f"line {idx}: {ex}") from ex

        self.emit_footer()
        return self.opts.line_ending.join(self.out) + self.opts.line_ending


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Convert a small G-code subset into classic Roland RML-1 for MDX-15/MDX-20."
    )
    p.add_argument("input", help="Input G-code file, e.g. job.nc")
    p.add_argument("-o", "--output", help="Output RML file. Default: input name with .rml")
    p.add_argument("--allow-spindle", action="store_true", help="Emit !MC1; for M3/M4. Default: spindle-on is ignored.")
    p.add_argument("--no-header", action="store_true", help="Do not emit ESC.K/IN/PA/!MC0 header")
    p.add_argument("--no-footer", action="store_true", help="Do not emit !MC0/PA footer")
    p.add_argument("--scale", type=float, default=40.0, help="RML coordinate units per mm, default: 40 for MDX-15/20 3D Z commands")
    p.add_argument("--rapid-mm-s", type=float, default=10.0, help="RML rapid feed V in mm/s, default: 10")
    p.add_argument("--default-feed-mm-s", type=float, default=1.0, help="Default feed V in mm/s, default: 1")
    p.add_argument("--max-feed-mm-s", type=float, default=15.0, help="Clamp feed V to this mm/s, default: 15")
    p.add_argument("--z-offset-mm", type=float, default=0.0, help="Add this offset to every output Z coordinate. Negative lowers tool, positive raises it. Default: 0")
    p.add_argument("--arc-segment-mm", type=float, default=0.25, help="Arc approximation segment length, default: 0.25 mm")
    p.add_argument("--line-ending", choices=("crlf", "lf", "none"), default="crlf", help="Output line ending, default: crlf")
    p.add_argument("--g28-home", action="store_true", help="Convert G28 to IN; instead of ignoring it")
    p.add_argument("--decimals", type=int, default=0, help="Coordinate decimals, default: 0 (integer 0.025 mm units); feeds retain decimals")
    p.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    return p.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)

    if not os.path.exists(args.input):
        print(f"input file not found: {args.input}", file=sys.stderr)
        return 2

    if args.output:
        output = args.output
    else:
        root, _ = os.path.splitext(args.input)
        output = root + ".rml"

    le = {"crlf": "\r\n", "lf": "\n", "none": ""}[args.line_ending]

    option_values = dict(
        scale=args.scale,
        rapid_mm_s=args.rapid_mm_s,
        default_feed_mm_s=args.default_feed_mm_s,
        max_feed_mm_s=args.max_feed_mm_s,
        z_offset_mm=args.z_offset_mm,
        arc_segment_mm=args.arc_segment_mm,
        decimals=max(0, args.decimals),
        line_ending=le,
        header=not args.no_header,
        footer=not args.no_footer,
        allow_spindle=args.allow_spindle,
        ignore_g28=not args.g28_home,
    )

    with open(args.input, "r", encoding="utf-8", errors="replace") as f:
        text = f.read()

    try:
        conv = Converter(ConvertOptions(**option_values))
        rml = conv.convert_text(text)
    except ValueError as ex:
        print(f"conversion failed: {ex}", file=sys.stderr)
        return 2

    with open(output, "w", encoding="ascii", newline="") as f:
        f.write(rml)

    print(
        f"wrote {output}: moves={conv.move_count}, warnings={conv.warn_count}, scale={args.scale}, z_offset_mm={args.z_offset_mm}, spindle={'enabled' if args.allow_spindle else 'disabled-by-default'}",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
