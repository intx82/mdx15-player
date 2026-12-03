"""Serial transport and record boundaries shared by the MDX-15 tools."""

import glob
import os
import time

ABORT = b"\x1b.K!MC0;^PA;"


def default_port():
    override = os.environ.get("MDX15_PORT")
    if override:
        return override
    adapters = sorted(glob.glob("/dev/serial/by-id/usb-FTDI_*-port0"))
    if len(adapters) == 1:
        return adapters[0]
    return "/dev/ttyUSB0"


def open_serial(port):
    import serial

    return serial.Serial(
        port, baudrate=9600, bytesize=8, parity="N", stopbits=1,
        rtscts=True, dsrdtr=False, xonxoff=False, timeout=0,
        write_timeout=0.25, exclusive=True,
    )


def write_record(ser, command):
    """Never replay a partial/uncertain command after a write failure."""
    written = ser.write(command)
    if written != len(command):
        raise OSError(f"Incomplete serial write: {written}/{len(command)} bytes")
    return written


def abort(ser):
    # Discard host-side queued bytes before requesting device-side cancellation.
    # No IN or automatic retract: the actual physical position is unknown.
    ser.reset_output_buffer()
    write_record(ser, ABORT)
    deadline = time.monotonic() + 0.5
    while ser.out_waiting:
        if time.monotonic() >= deadline:
            raise TimeoutError("Cancellation bytes did not drain; check the machine locally")
        time.sleep(0.01)


def record_end(payload, start):
    """ESC.K has no semicolon, including in compact converter output."""
    if payload.startswith(b"\x1b.K", start):
        return start + 3
    for pos in range(start, len(payload)):
        if payload[pos] in b";\r\n":
            return pos + 1
    return len(payload)


def records(payload):
    start = 0
    while start < len(payload):
        if payload[start] in b" \t\r\n":
            start += 1
            continue
        end = record_end(payload, start)
        yield payload[start:end].strip()
        start = end
