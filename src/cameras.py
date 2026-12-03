#!/usr/bin/env python3
"""Capture sequential MDX-15 camera snapshots without accessing serial."""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "cameras.json"
DEFAULT_OUTPUT = DEFAULT_CONFIG.parent / "captures"


def archive_frame(temporary, output_dir, name, captured_at):
    """Publish a timestamped frame without replacing an existing capture."""
    stem = f"{name}_{captured_at.strftime('%Y%m%dT%H%M%S.%fZ')}"
    suffix = 0
    while True:
        output = output_dir / (stem + (f"_{suffix}" if suffix else "") + ".jpg")
        try:
            os.link(temporary, output)
            return output
        except FileExistsError:
            suffix += 1


def capture(name, settings, output_dir):
    device = settings["device"]
    if not Path(device).exists():
        raise ValueError(f"Camera device missing: {device}")
    fd, temporary = tempfile.mkstemp(prefix=f".{name}-", suffix=".jpg", dir=output_dir)
    os.close(fd)
    try:
        # Start one stream at a time; allow exposure to settle before the snapshot.
        command = [
            "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error",
            "-f", "v4l2", "-input_format", settings["format"],
            "-video_size", settings["size"], "-framerate", str(settings["fps"]),
            "-i", device, "-vf", "select=gte(n\\,30)",
            "-frames:v", "1", "-update", "1", "-y", temporary,
        ]
        result = subprocess.run(command, capture_output=True, text=True, timeout=15)
        if result.returncode or not Path(temporary).stat().st_size:
            raise ValueError(result.stderr.strip() or "No camera frame received")
        captured_at = datetime.now(timezone.utc)
        output = archive_frame(temporary, output_dir, name, captured_at)
        return {
            "camera": name, "device": device, "resolved_device": os.path.realpath(device),
            "image": str(output.resolve()), "size": settings["size"],
            "captured_at": captured_at.isoformat(),
            "timestamp_source": "capture_completion",
        }
    finally:
        Path(temporary).unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--camera", action="append", help="Capture just this named camera (repeatable)")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--list", action="store_true", help="List connected cameras and USB speeds; do not capture")
    args = parser.parse_args(argv)
    if args.list:
        try:
            codes = [subprocess.run(cmd, check=False).returncode for cmd in (["v4l2-ctl", "--list-devices"], ["lsusb", "-t"])]
            return int(any(codes))
        except OSError as ex:
            print(ex, file=sys.stderr)
            return 1
    try:
        config = json.loads(args.config.read_text())
        selected = args.camera or list(config)
        if any(name not in config for name in selected):
            parser.error(f"Unknown camera. Available: {', '.join(config)}")
        args.output_dir.mkdir(parents=True, exist_ok=True)
        results = []
        failed = False
        for name in selected:
            try:
                item = capture(name, config[name], args.output_dir)
                print(f"{name}: {item['image']}")
            except (OSError, ValueError, KeyError, subprocess.TimeoutExpired) as ex:
                item = {"camera": name, "error": str(ex)}
                print(f"{name}: capture failed: {ex}", file=sys.stderr)
                failed = True
            results.append(item)
        # Retain every capture/error as well as the most recent batch summary.
        with (args.output_dir / "captures.jsonl").open("a") as log:
            for item in results:
                log.write(json.dumps(item) + "\n")
        (args.output_dir / "captures.json").write_text(json.dumps(results, indent=2) + "\n")
        return int(failed)
    except (OSError, ValueError) as ex:
        print(ex, file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
