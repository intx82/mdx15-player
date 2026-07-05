# mdx15 G-code → RML Converter & Serial Sender

Small Python toolchain to convert a subset of G-code into classic Roland RML-1 for Roland Modela MDX-15/MDX-20, and then send the resulting RML file to the machine over serial.

## g2r.py

Small G-code → classic Roland RML-1 converter for Roland Modela MDX-15/MDX-20.

### Supported G-code subset

| G-code | Description |
|--------|-------------|
| G0/G00 | Rapid linear move |
| G1/G01 | Feed linear move |
| G2/G02 | Clockwise XY arc with I/J center offsets, approximated as lines |
| G3/G03 | Counter-clockwise XY arc with I/J center offsets, approximated as lines |
| G17 | XY plane select |
| G20/G21 | Inches / millimeters |
| G90/G91 | Absolute / relative distance mode |
| F | Feed rate, converted from mm/min to RML V mm/s |
| M3/M5 | Spindle on/off (spindle on only if `--allow-spindle` is set) |
| S | Accepted, ignored |

### Output RML style

```
text
ESC.K
^IN;
^PA;
!MC0;
V...
Zx,y,z;
```

Every emitted `Zx,y,z;` move is preceded by its own `V...;` feed command.

Coordinates are emitted in MDX-15 3D RML units: 40 units = 1 mm.

### Safety defaults

- Spindle stays disabled unless `--allow-spindle` is used.
- G54/G55/etc. are ignored.
- Unsupported commands are warned to stderr, not emitted.

### Example usage

```bash
python3 src/g2r.py job.nc -o job.rml --allow-spindle --z-offset-mm -0.5
```

### Arguments

| Argument | Description |
|----------|-------------|
| `input` | Input G-code file, e.g. `job.nc` |
| `-o`, `--output` | Output RML file (default: input name with `.rml`) |
| `--allow-spindle` | Emit `!MC1;` for M3/M4 (spindle on) |
| `--no-header` | Do not emit ESC.K/IN/PA/!MC0 header |
| `--no-footer` | Do not emit !MC0/PA footer |
| `--scale` | RML coordinate units per mm, default: `40.0` |
| `--rapid-mm-s` | RML rapid feed V in mm/s, default: `10` |
| `--default-feed-mm-s` | Default feed V in mm/s, default: `1.0` |
| `--max-feed-mm-s` | Clamp feed V to this mm/s, default: `15` |
| `--z-offset-mm` | Add this offset to every output Z coordinate, default: `0` |
| `--arc-segment-mm` | Arc approximation segment length, default: `0.25 mm` |
| `--line-ending` | Output line ending (`crlf`, `lf`, `none`), default: `crlf` |
| `--g28-home` | Convert G28 to IN; instead of ignoring it |
| `--decimals` | RML output decimals, default: `0` (integer 0.01 mm units) |
| `--version` | Show version and exit |

## player.py

Small ncurses sender for Roland MDX/Modela style serial jobs.

### Supported serial devices

- `/dev/ttyMDX15` created by socat
- Real `/dev/ttyUSBx` serial adapter
- Any pyserial-compatible tty

### Playback defaults

One operation at a time with motion-estimated delay from movement length and V feed.

### Key bindings

| Key | Action |
|-----|--------|
| `SPACE` / `p` | Play / pause |
| `ENTER` / `n` | Step one command/record |
| `LEFT` / `RIGHT` | Jog X by `--xy-jog-step-mm` |
| `UP` / `DOWN` | Jog Y by `--xy-jog-step-mm` |
| `PAGE DOWN` | Jog Z down by `--jog-step-mm` |
| `PAGE UP` | Jog Z up by `--jog-step-mm` |
| `z` | Set current jog Z as file Z offset |
| `0` | Clear pending Z jog/offset (if no file data sent yet) |
| `s` | Stop sending (optionally send abort command) |
| `a` | Send safe abort: ESC.K, spindle off, computed Z lift |
| `q` | Quit/stop sending |

### Example usage

```bash
python3 src/player.py job.rml
```

### Arguments

| Argument | Description |
|----------|-------------|
| `file` | RML file to send, e.g. `job.rml` |
| `-p`, `--port` | Serial device, default: `/dev/ttyMDX15` |
| `--z-offset-mm` | Initial Z offset in mm (negative lowers all Z commands), default: `0` |
| `--version` | Show version and exit |

## Dependencies

- Python 3
- `pyserial` (`pip install pyserial`)

## Notes

- The converter ignores `!ZE` extension-axis commands (MDX-15 rejects them).
- Z offset is applied only at output time; internal G-code state remains unchanged.
- All tuning values in the sender are intentionally fixed defaults; changing behavior requires editing the source.

## License

This project is provided as-is for personal use. See individual source files for any additional licensing.
