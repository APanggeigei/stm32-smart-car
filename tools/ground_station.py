"""Interactive serial ground station for the car firmware."""

import argparse
from contextlib import ExitStack
import csv
import sys
import threading
import time


TEL_FIELDS = (
    "time_ms", "ready", "armed", "mode", "left_count", "right_count",
    "left_mps", "right_mps", "gps_valid", "latitude", "longitude",
    "imu_valid", "roll_deg", "pitch_deg", "heading_valid", "heading_deg",
    "fix_ms",
)


def frame(payload):
    body = payload.encode("ascii")
    checksum = 0
    for byte in body:
        checksum ^= byte
    return b"$%s*%02X\r\n" % (body, checksum)


def decode(line):
    try:
        body, check = line.rstrip(b"\r\n").rsplit(b"*", 1)
        if not body.startswith(b"$") or len(check) != 2:
            return None
        payload = body[1:].decode("ascii")
        if int(check, 16) == int(frame(payload)[-4:-2], 16):
            return payload
    except (ValueError, UnicodeError):
        pass
    return None


class FrameStream:
    """Resynchronize at the next frame start and keep incomplete serial reads."""

    def __init__(self):
        self.line = bytearray()

    def receive(self, data):
        for byte in data:
            if byte == ord("$"):
                self.line[:] = b"$"
            elif byte == ord("\n") and self.line:
                payload = decode(bytes(self.line))
                self.line.clear()
                if payload:
                    yield payload
            elif self.line:
                if len(self.line) < 210:
                    self.line.append(byte)
                else:
                    self.line.clear()


def telemetry_row(payload):
    values = payload.split(",")
    if values[0] == "TEL" and len(values) == len(TEL_FIELDS) + 1:
        return dict(zip(TEL_FIELDS, values[1:]))
    return None


def read_telemetry(port, running, keep, track):
    stream = FrameStream()
    last_fix = None
    last_status = 0.0
    while running.is_set():
        for payload in stream.receive(port.read(port.in_waiting or 1)):
            if payload in ("ACK", "ERR"):
                if payload == "ERR":
                    keep.clear()
                print(payload)
                continue
            row = telemetry_row(payload)
            if row is None:
                if payload.partition(",")[0] != "TEL":
                    print(payload)
                continue
            if track and row["gps_valid"] == "1" and row["fix_ms"] != last_fix:
                track.writerow(row)
                last_fix = row["fix_ms"]
            now = time.monotonic()
            if now - last_status >= 1.0:
                print(
                    f"ready={row['ready']} armed={row['armed']} mode={row['mode']} "
                    f"wheels={row['left_mps']},{row['right_mps']} m/s "
                    f"GPS({row['gps_valid']})={row['latitude']},{row['longitude']} "
                    f"IMU({row['imu_valid']})={row['roll_deg']},{row['pitch_deg']} deg"
                )
                last_status = now


def run(port, track, serial_error):
    keep = threading.Event()
    running = threading.Event()
    running.set()
    lock = threading.Lock()

    def send(payload):
        with lock:
            port.write(frame(payload))

    def receive():
        try:
            read_telemetry(port, running, keep, track)
        except (serial_error, OSError) as error:
            print(f"Telemetry stopped: {error}", file=sys.stderr)
            running.clear()

    def heartbeat():
        try:
            while running.is_set():
                time.sleep(0.25)
                with lock:
                    if running.is_set() and keep.is_set():
                        port.write(frame("KEEP"))
        except (serial_error, OSError) as error:
            print(f"Heartbeat stopped: {error}", file=sys.stderr)
            running.clear()

    threads = [
        threading.Thread(target=receive, daemon=True),
        threading.Thread(target=heartbeat, daemon=True),
    ]
    for thread in threads:
        thread.start()

    arguments = {"ARM": 0, "STOP": 0, "HEADING": 1, "SPEED": 2, "TARGET": 3}
    print("Commands: arm | stop | heading deg | speed left_mps right_mps |"
          " target lat lon mps | quit")
    try:
        send("STOP")
        while running.is_set():
            words = input("> ").split()
            if not words:
                continue
            command = words[0].upper()
            if command == "QUIT":
                break
            if arguments.get(command) != len(words) - 1:
                print("Unrecognized command or argument count.")
                continue
            try:
                numbers = [format(float(word), ".12g") for word in words[1:]]
            except ValueError:
                print("Expected numeric arguments.")
                continue
            if command in ("ARM", "STOP"):
                with lock:
                    keep.clear()
                    port.write(frame(command))
                    if command == "ARM":
                        keep.set()
            else:
                send(",".join([command, *numbers]))
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        running.clear()
        keep.clear()
        try:
            send("STOP")
        except (serial_error, OSError):
            pass
        for thread in threads:
            thread.join()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="serial port, e.g. COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--track", help="new CSV file for valid GPS fixes")
    args = parser.parse_args()
    try:
        import serial
    except ImportError:
        parser.exit(1, "pyserial is required (python -m pip install pyserial).\n")

    try:
        with ExitStack() as stack:
            port = stack.enter_context(serial.Serial(
                args.port, args.baud, timeout=0.1, write_timeout=0.25
            ))
            track = None
            if args.track:
                output = stack.enter_context(open(args.track, "x", newline="", encoding="utf-8",
                                                  buffering=1))
                track = csv.DictWriter(output, fieldnames=TEL_FIELDS)
                track.writeheader()
            run(port, track, serial.SerialException)
    except OSError as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
