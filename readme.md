# MDX-15 control, conversion, and cameras

Python tools for converting a limited G-code subset to classic Roland RML-1,
controlling the Roland Modela MDX-15 over RS-232, and capturing four camera views.

## Dependencies

Python 3.9+ with `pyserial`; FFmpeg, `v4l-utils`, and `usbutils` for camera capture
and diagnostics. On Debian, the packages are `python3-serial`, `ffmpeg`,
`v4l-utils`, and `usbutils`.

## Serial connection

The working setup uses an FTDI adapter, **9600 baud, 8 data bits, no parity,
1 stop bit, RTS/CTS hardware flow control**, and classic 3D RML at **40 units/mm**
(one integer coordinate unit is 0.025 mm).

The tools select a unique FTDI `/dev/serial/by-id/` adapter when available,
otherwise `/dev/ttyUSB0`. Override with `--port` or the `MDX15_PORT` environment
variable. With multiple FTDI adapters, select the printer adapter explicitly.
Only one process should use the machine's serial port at a time.

The adapter confirmed in this setup is:

```text
/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0
```

For permission errors, a temporary device ACL can grant the current user access:

```bash
sudo setfacl -m u:$(id -un):rw /dev/ttyUSB0
```

This ACL may disappear when the adapter is replugged. Membership in the `dialout`
group is an alternative; log in again after adding a user to that group.

## Connection test

`src/test.py` is import-safe and previews commands by default. The old repeated
`PU` movement test has been replaced with a bounded, explicit X jog.

```bash
# Preview the same command used in the successful physical test:
python3 src/test.py --jog-x-mm 1

# Send it: spindle off, +X 1 mm at 1 mm/s, no Y or Z move:
python3 src/test.py --jog-x-mm 1 --send

# Send only spindle off and absolute mode, with no motion:
python3 src/test.py --send
```

X jogs are limited to +/-5 mm. There is no automatic return move. CTS and a
successful write indicate serial transmission, not machine acknowledgement or
measured travel. In the initial physical test, +X movement was observed; exact
travel distance and the other axes have not been calibrated in this session.

## G-code conversion

```bash
# Produce an RML job with spindle-on commands omitted for an air test:
python3 src/g2r.py job.nc -o job-air.rml
python3 src/player.py job-air.rml --dry-run

# Prepare a cutting job, then inspect it without opening serial:
python3 src/g2r.py job.nc -o job.rml --allow-spindle
python3 src/player.py job.rml --allow-spindle --dry-run
```

Supported input:

| Input | Behavior |
|---|---|
| G0/G1 | Rapid/feed linear moves, including modal axis-only blocks |
| G2/G3 | G17 XY arcs with relative I/J center offsets; omitted I or J means zero |
| G17/G18/G19 | Plane selection; arcs outside G17 are rejected |
| G20/G21 | Inches/mm, applied before feeds and moves in the same block |
| G90/G91 | Absolute/relative input, converted to absolute RML output |
| G54 | Coordinates already relative to the CAM work origin; no offset lookup |
| G40/G49/G64/G80/G94 | Accepted setup modes; G80 clears modal motion |
| F | mm/min (or inches/min), converted to decimal mm/s |
| M3/M4 | Spindle on only with `--allow-spindle`; M4 does not reverse rotation |
| M5 | Spindle off |
| M2/M30 | End program; ignore subsequent blocks |
| S/T | S ignored; T warns to install the tool manually before playback |

Unsupported commands, malformed input, tool changes, and manual program stops
fail conversion before writing the output. Decimal G-codes such as G90.1 are
rejected rather than rounded. G55-G59, tool length compensation, and multiple
work offsets are unsupported. Arcs with R centers or substantial radius
mismatches are rejected; valid arcs finish at the requested endpoint.

`G28` is ignored with a warning by default. The legacy `--g28-home` flag emits
`^IN;`; this is initialization, not a verified implementation of G-code homing.
Establish the machine/work origin separately before playback.

Each Z move has an explicit V feed. Feed precision is independent of coordinate
precision: `F30` produces `V0.5;` with default integer coordinates. Feeds are
clamped to 0.1..15 mm/s, or the smaller configured maximum. `S1000` does not set
the physical spindle speed.

Other converter options are listed by `python3 src/g2r.py --help`. Z offsets are
applied to output coordinates, leaving the input coordinate state unchanged.
Compact output (`--line-ending none`) is supported by the sender.

## Interactive player

```bash
python3 src/player.py job-air.rml
# For a job containing !MC1 spindle-on commands:
python3 src/player.py job.rml --allow-spindle
# Set a minimum one-second pause after every command:
python3 src/player.py job.rml --allow-spindle --op-delay 1
```

Before opening serial, the player validates the complete job. It accepts only
the converter's absolute RML subset: ESC.K, IN/^IN, PA/^PA, !MC0/!MC1, V, and Z.
Unknown commands, relative RML jobs, invalid feeds, and malformed records are
rejected. `--dry-run` reports command counts and XYZ target ranges without
opening the port. These ranges do **not** validate machine travel, stock,
clamps, origin, or tool clearance.

Opening the live player cancels existing buffered work and requests spindle off.
It does not initialize or home the machine; the job itself may contain `^IN`.

| Key | Action |
|---|---|
| SPACE / p | Start/resume or pause sending; a sent move and the spindle may continue during pause |
| ENTER / n | Send one complete command, respecting the estimated motion wait |
| Arrows | Jog X/Y by 1 mm at 1 mm/s while idle/paused |
| Page Up / Page Down | Jog Z by +/-0.1 mm at 1 mm/s while idle/paused |
| z | Before file playback, use accumulated Z jog displacement as the file's Z offset |
| 0 | Restore the CLI file offset; does not move the tool or erase physical jog displacement |
| a | Cancel job and request spindle off; stay open for manual recovery jogging |
| s / q | Cancel job, request spindle off, and exit |
| Ctrl-C | Attempt cancellation/spindle off and close serial |

Jogging waits for the preceding estimated motion and restores the job's feed.
XY jogging moves the machine; it does not establish a new XY work origin.
The `z` key is file-offset bookkeeping relative to the starting position, not a
probe or a machine Z-zero command. The CLI `--z-offset-mm` adds an initial offset
(negative lowers the tool); avoid applying the same correction twice in the
converter and player.

Movement waits use commanded distance/feed with margin, without the former
three-second cap. `--op-delay SECONDS` sets a minimum pause after **every**
record (default 0.25 seconds), added to distance/feed multiplied by the timing
margin (1.2 by default). Non-motion records wait only that pause.
For shorter pauses on small curve segments, use:

```bash
python3 src/player.py job.rml --allow-spindle --op-delay 0.25 --short-op-delay 0.10 --short-move-mm 1
```

With these options, known-position moves up to and including 1 mm add a 100 ms
pause; longer moves and non-motion records add 250 ms. Length is the full 3D
distance, including Z. Both kinds of move still wait for distance/feed times
the 1.2 margin **plus** the selected pause. Moves from an unknown position
retain the conservative first-move estimate and base pause. Short-move timing
is optional; omitting `--short-op-delay` preserves the fixed-pause behavior.
These are host-side timing choices: the RML coordinates/feed and serial
commands are unchanged, and no custom sleep commands are sent to the CNC.
`--dry-run` also prints the estimated motion-and-pause schedule; serial transfer,
polling, acceleration and any machine-side delays can increase actual runtime.

Keys remain responsive during the wait. The first absolute
move uses a conservative full-travel-diagonal estimate because initial position
is unknown. If the machine has already been returned to X0/Y0/Z0, pass
`--start-at-zero` to calculate that first move from zero instead.
After a confirmed power-cycle startup has cleared old buffered work,
`--fresh-start` sends spindle-off instead of the initial cancellation sequence.
Stop keys and error cleanup still attempt cancellation.
Displayed coordinates are **commanded targets, not measured
positions**. Transmission timeouts and partial writes cancel playback and are
never automatically retried.

Abort clears host output buffers and sends ESC.K, !MC0, and ^PA. It does not use
IN or an automatic Z retract, because the interrupted target does not identify
actual physical position. A cancelled job cannot resume. Check the position
before manual recovery and restarting a file. Software cancellation remains
best effort; confirm the machine stopped locally.

## Four cameras

Copy `cameras.example.json` to the ignored `cameras.json` and update its device
paths for your USB ports before capturing:

```bash
cp cameras.example.json cameras.json
python3 src/cameras.py --list
python3 src/cameras.py
python3 src/cameras.py --camera head --camera right --output-dir /tmp/mdx-views
```

`cameras.json` records the current USB-port paths, which survive changes in
`/dev/videoN` numbering while the cameras stay in those ports. Edit the device
paths if cables move. The two identical side webcams cannot be distinguished
reliably using their duplicate `/dev/v4l/by-id/` identifiers.

| Name | Current node | Format | Resolution |
|---|---|---|---|
| top | /dev/video0 | MJPEG, 30 fps | 1280x720 |
| right | /dev/video2 | MJPEG, 30 fps | 1280x720 |
| rear | /dev/video6 | MJPEG, 30 fps | 1280x720 |
| head | /dev/video4 | YUYV, 30 fps | 640x480 |

Rear/right labels are inferred from the observed views. Captures run sequentially
to reduce USB bandwidth demand. Each capture has a timeout and saves a new JPG,
for example `right_20261129T122512.123456Z.jpg`. Timestamps use UTC and record
capture completion, rather than the camera's exposure time. Existing frames
are never overwritten; even a timestamp collision gets a numeric suffix.

The default destination is the project's `captures/` directory (excluded from
Git), so frames remain available for a later timelapse. `captures.jsonl` retains
the history and `captures.json` describes the most recent batch, including errors.
For each view, sort its `right_*.jpg`, `rear_*.jpg`, `top_*.jpg`, or `head_*.jpg`
filenames chronologically. Cameras capture sequentially, so their timestamps differ.

When the hub branch negotiated at 12 Mbps, the cameras advertised reduced modes
and two failed to deliver frames. At 480 Mbps, all four captured successfully;
no additional camera driver was installed. Compare `lsusb -t` and
`v4l2-ctl -d /dev/videoN --list-formats-ext` when diagnosing a reconnection.

Camera snapshots are observations, not continuous monitoring, position feedback,
or automatic collision detection. Both inside views can show the cutter near
the center, but illumination and focus still limit precise clearance judgement.

## Offline checks

```bash
python3 -m unittest discover -s tests -v
```

Tests cover conversion, compact RML offsets, serial failures, responsive aborts,
spindle permission, dry runs, and camera failure handling with mocked devices.
They do not send commands to the physical CNC.

## License

Provided as-is for personal use. See individual source files for any additional
licensing.
