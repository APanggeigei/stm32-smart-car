"""Simulated serial vehicle used by the ground station demo."""

import math
import time

from ground_station import FrameStream, frame


class DemoSerial:
    # Geometry used only to animate the demo. Never exported as car calibration.
    TRACK_M = 0.24
    COUNTS_PER_M = 1320 / (math.pi * 0.065)
    LATITUDE = 31.2304
    LONGITUDE = 121.4737
    LAT_SCALE = 111194.93
    LON_SCALE = LAT_SCALE * math.cos(math.radians(LATITUDE))

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.start = self.last_step = self.last_command = clock()
        self.last_telemetry = self.start - 1.0
        self.output = bytearray()
        self.input = FrameStream()
        self.east = self.north = 0.0
        self.heading = 0.0
        self.path_m = 0.0
        self.left_m = self.right_m = 0.0
        self.left_speed = self.right_speed = 0.0
        self.armed = False
        self.mode = 0
        self.target = (0.0, 0.0)
        self.speed = 0.0

    def _stop(self, mode=0):
        self.armed = False
        self.mode = mode
        self.speed = 0.0
        self.left_speed = self.right_speed = 0.0

    def _advance(self):
        now = self.clock()
        elapsed = now - self.last_step
        self.last_step = now
        if self.armed and now - self.last_command >= 1.0:
            self._stop()
        if self.mode == 1:
            left = self.left_speed * elapsed
            right = self.right_speed * elapsed
            self.left_m += left
            self.right_m += right
            distance = (left + right) / 2
            turn = (left - right) / self.TRACK_M
            angle = math.radians(self.heading) + turn / 2
            chord = distance * math.sin(turn / 2) / (turn / 2) if turn else distance
            self.east += chord * math.sin(angle)
            self.north += chord * math.cos(angle)
            self.heading = (self.heading + math.degrees(turn)) % 360
            self.path_m += abs(distance)
        elif self.mode == 2:
            east, north = self.target[0] - self.east, self.target[1] - self.north
            distance = math.hypot(east, north)
            step = min(self.speed * elapsed, distance)
            if distance > 0:
                self.heading = math.degrees(math.atan2(east, north)) % 360
                self.east += step * east / distance
                self.north += step * north / distance
                self.path_m += step
                self.left_m += step
                self.right_m += step
            if distance - step <= 0.25:
                self._stop(3)

        if now - self.last_telemetry >= 0.2:
            self.last_telemetry = now
            stamp = int((now - self.start) * 1000)
            left_count = -round(self.left_m * self.COUNTS_PER_M)
            right_count = round(self.right_m * self.COUNTS_PER_M)
            lat = self.LATITUDE + self.north / self.LAT_SCALE
            lon = self.LONGITUDE + self.east / self.LON_SCALE
            roll = math.sin(self.path_m * 0.8) * 3 if self.speed else 0
            pitch = math.sin(self.path_m * 0.45) * 5 if self.speed else 0
            self.output.extend(frame(
                f"TEL,{stamp},1,{int(self.armed)},{self.mode},{left_count},{right_count},"
                f"{self.left_speed:.3f},{self.right_speed:.3f},1,{lat:.7f},{lon:.7f},"
                f"1,{roll:.2f},{pitch:.2f},1,{self.heading:.2f},{stamp}"
            ))

    @property
    def in_waiting(self):
        self._advance()
        return len(self.output)

    def read(self, size):
        data = bytes(self.output[:size])
        del self.output[:size]
        return data

    def write(self, data):
        self._advance()
        for payload in self.input.receive(data):
            fields = payload.split(",")
            command = fields[0]
            accepted = False
            try:
                if command == "STOP" and len(fields) == 1:
                    self._stop()
                    accepted = True
                elif command == "ARM" and len(fields) == 1 and not self.armed:
                    self.armed, self.mode, accepted = True, 0, True
                elif command == "KEEP" and len(fields) == 1:
                    accepted = self.armed
                elif command == "HEADING" and len(fields) == 2 and not self.armed:
                    angle = float(fields[1])
                    if 0 <= angle < 360:
                        self.heading, accepted = angle, True
                elif command == "SPEED" and len(fields) == 3 and self.armed:
                    left, right = map(float, fields[1:])
                    if abs(left) <= 100 and abs(right) <= 100:
                        self.left_speed, self.right_speed = left, right
                        self.speed = (left + right) / 2
                        self.mode, accepted = 1, True
                elif command == "TARGET" and len(fields) == 4 and self.armed:
                    lat, lon, speed = map(float, fields[1:])
                    if -90 <= lat <= 90 and -180 <= lon <= 180 and 0 < speed <= 100:
                        longitude_delta = (lon - self.LONGITUDE + 180) % 360 - 180
                        self.target = (longitude_delta * self.LON_SCALE,
                                       (lat - self.LATITUDE) * self.LAT_SCALE)
                        self.speed, self.mode, accepted = speed, 2, True
                        self.left_speed = self.right_speed = speed
            except ValueError:
                pass
            if accepted:
                self.last_command = self.clock()
            if not accepted or command != "KEEP":
                self.output.extend(frame("ACK" if accepted else "ERR"))
        return len(data)

    def close(self):
        self._stop()
