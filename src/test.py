#!/usr/bin/env python3
"""Preview or explicitly send a small spindle-off MDX-15 connection test."""

import argparse
import math
import sys
import time

from mdx import abort, default_port, open_serial, write_record
from player import make_xyz_jog_cmd, printable_op


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-p", "--port", default=default_port())
    parser.add_argument("--jog-x-mm", type=float, default=0.0, help="Relative X move, at most +/-5 mm")
    parser.add_argument("--send", action="store_true", help="Open serial and send; otherwise preview only")
    args = parser.parse_args(argv)
    if not math.isfinite(args.jog_x_mm) or abs(args.jog_x_mm) > 5:
        parser.error("X jog must be finite and within +/-5 mm")
    command = b"!MC0;" + make_xyz_jog_cmd(args.jog_x_mm, 0, 0, 40, 1)
    if command == b"!MC0;":
        command += b"^PA;"
    print(f"Port: {args.port}\nCommand: {printable_op(command)}")
    if not args.send:
        print("Preview only. Use --send to execute this command.")
        return 0
    try:
        with open_serial(args.port) as ser:
            try:
                print(f"CTS={ser.cts}, DSR={ser.dsr} (not a machine acknowledgement)")
                write_record(ser, command)
                time.sleep(abs(round(args.jog_x_mm * 40) / 40) * 1.2 + 0.25)
                print("Command transmitted; confirm physical movement visually.")
            except BaseException:
                abort(ser)
                raise
    except KeyboardInterrupt:
        return 130
    except (OSError, ImportError) as ex:
        print(f"Connection test failed: {ex}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
