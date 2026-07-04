#!/usr/bin/env python3
"""
g2r_mdx15.py

Version: 260703_04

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
  G54-G59      accepted and ignored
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

  In 260703_04, every emitted Zx,y,z; move is preceded by its own V...; feed command.

Coordinates are emitted in MDX-15 3D RML units: 40 units = 1 mm.

Safety defaults:
  - spindle stays disabled unless --allow-spindle is used
  - G54/G55/etc. are ignored
  - unsupported commands are warned to stderr, not emitted
"""

from __future__ import annotations

import argparse
import math
import os
import re
import sys
from dataclasses import dataclass
from typing import Iterable, List, Optional, Tuple


__version__ = "260703_04"

ESC_K = "\x1b.K"
WORD_RE = re.compile(r"([A-Za-z])([+-]?(?:\d+(?:\.\d*)?|\.\d+))")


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
        self.opts = opts
        self.state = MachineState(feed_mm_min=opts.default_feed_mm_s * 60.0)
        self.out: List[str] = []
        self.warn_count = 0
        self.move_count = 0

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

    def emit_header(self) -> None:
        if not self.opts.header:
            return
        self.emit(ESC_K)
        self.emit("^IN;")
        self.emit("^PA;")
        self.emit("!MC0;")
        self.emit(f"V{self.fmt_num(self.opts.default_feed_mm_s)};")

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
        feed_mm_s = min(self.opts.max_feed_mm_s, max(0.01, feed_mm_s))
        self.emit(f"V{self.fmt_num(feed_mm_s)};")

    def emit_z_move(self, x: float, y: float, z: float) -> None:
        # MDX-15/20 3D RML move. Do not emit !ZE.
        self.emit("Z%s,%s,%s;" % (
            self.rml_coord(x),
            self.rml_coord(y),
            self.rml_z_coord(z),
        ))
        self.move_count += 1

    def emit_feed_and_z_move(self, feed_mm_s: float, x: float, y: float, z: float) -> None:
        # MDX-15 seems happier when each motion record carries an explicit feed.
        # Feed is emitted before Z because RML V is modal and applies to following moves.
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
            self.warn("arc ignored: only G17 XY-plane arcs are supported")
            return

        if "I" not in words or "J" not in words:
            self.warn("arc ignored: only I/J center-offset arcs are supported")
            return

        sx, sy, sz = self.state.x, self.state.y, self.state.z
        ex = self.target_axis(words, "X", sx)
        ey = self.target_axis(words, "Y", sy)
        ez = self.target_axis(words, "Z", sz)

        # I/J are center offsets from current start point.
        cx = sx + self.apply_units(words["I"])
        cy = sy + self.apply_units(words["J"])

        r0 = math.hypot(sx - cx, sy - cy)
        r1 = math.hypot(ex - cx, ey - cy)
        if r0 <= 0:
            self.warn("arc ignored: zero radius")
            return

        if abs(r0 - r1) > 0.25:
            self.warn(f"arc radius mismatch: start={r0:.3f}mm end={r1:.3f}mm")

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
        elif m in (0, 1, 2, 30):
            # Program stop/end. Keep output safe.
            self.emit("!MC0;")
            self.state.spindle_on = False
        else:
            self.warn(f"unsupported M{m}, ignored")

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
        elif 54 <= g <= 59:
            # Work coordinate selection. FreeCAD usually already outputs
            # coordinates relative to the chosen work origin.
            pass
        elif g == 90:
            self.state.absolute = True
            self.emit("^PA;")
        elif g == 91:
            self.state.absolute = False
            # Internally we still convert to absolute output, but preserve
            # semantics for following input coordinates.
        elif g in (40, 43, 49, 64, 80, 94):
            # Common modal setup codes that do not need RML output here.
            pass
        else:
            self.warn(f"unsupported G{g}, ignored")

    def parse_words(self, line: str) -> List[Tuple[str, float]]:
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
        if not line:
            return

        words_list = self.parse_words(line)
        if not words_list:
            return

        # Store last value per letter for axis params; keep all G/M commands.
        words = {}
        g_codes: List[int] = []
        m_codes: List[int] = []

        for letter, value in words_list:
            if letter == "N":
                continue
            if letter == "G":
                g_codes.append(int(round(value)))
            elif letter == "M":
                m_codes.append(int(round(value)))
            elif letter == "F":
                feed = self.apply_units(value)
                if feed > 0:
                    self.state.feed_mm_min = feed
            elif letter == "S":
                # MDX-15 speed command support is model-dependent. Ignore.
                pass
            elif letter == "T":
                # Tool changes are manual on this kind of setup.
                self.warn(f"line {line_no}: T{int(round(value))} tool-change ignored")
            else:
                words[letter] = value

        # Process modal commands in the order they appeared where possible.
        for letter, value in words_list:
            if letter.upper() == "G":
                self.handle_g(int(round(value)), words)
            elif letter.upper() == "M":
                self.handle_m(int(round(value)))

    def convert_text(self, text: str) -> str:
        self.out = []
        self.emit_header()

        for idx, line in enumerate(text.splitlines(), start=1):
            self.convert_line(line, idx)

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
    p.add_argument("--decimals", type=int, default=0, help="RML output decimals, default: 0 integer 0.01mm units")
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

    opts = ConvertOptions(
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

    conv = Converter(opts)
    rml = conv.convert_text(text)

    with open(output, "w", encoding="ascii", newline="") as f:
        f.write(rml)

    print(
        f"wrote {output}: moves={conv.move_count}, warnings={conv.warn_count}, scale={args.scale}, z_offset_mm={args.z_offset_mm}, spindle={'enabled' if args.allow_spindle else 'disabled-by-default'}",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
