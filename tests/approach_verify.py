"""Check final approach speed, feedback dropout and scale error in Unicorn only."""
import struct

import car_v6_verify as sim
from car_v6_verify import Plant, e


def start(target, speed):
    p = Plant()
    assert p.tune() == 7
    for _ in range(30):
        p.tick()
    assert e.rx("ORIGIN") == ["ACK"]
    for _ in range(24):
        p.tick()
    assert e.rx("ARM") == ["ACK"]
    assert e.rx(f"GOTO,{int(p.loc()[0])},0,{target},{speed}") == ["ACK"]
    return p


def approach(cruise, failure=None):
    p = start(.25, cruise)
    saw_ramp = False
    saw_low = False
    fault_at = None
    for step in range(1000):
        p.tick("KEEP")
        if not e.rd(e.sy["armed"], 1):
            break
        left, right = struct.unpack("<ff", e.u.mem_read(e.sy["target"], 8))
        _, y, _, _ = struct.unpack("<fffI", e.u.mem_read(e.sy["local"], 16))
        remaining = .25 - y
        if e.rd(e.sy["coasting"], 1):
            assert left == right == 0
            continue
        peak = max(left, right)
        assert 0 <= min(left, right) <= peak <= cruise + 1e-6
        if .020 < remaining < .050:
            assert abs(peak - min(cruise, remaining + .030)) < 1e-6
            saw_ramp = True
        if remaining <= .020:
            assert abs(peak - min(cruise, .050)) < 1e-6
            saw_low = True
            if failure is not None and fault_at is None and remaining <= .015:
                p.broken = failure
                fault_at = step
    e.stopped()
    assert saw_low and saw_ramp
    if failure is None:
        assert e.rd(e.sy["mode"], 1) == 3 and not e.call("Control_FeedbackFault")
        print("RAMP PASS", cruise, step)
    else:
        assert e.rd(e.sy["mode"], 1) == 0 and e.call("Control_FeedbackFault") == 1 << failure
        assert 10 <= step - fault_at <= 11
        print("DROPOUT PASS", failure, (step - fault_at) * 10, "ms")


def scale_error():
    # Only the model's distance per encoder count changes. Firmware stays nominal.
    nominal = sim.M_PER_TICK
    try:
        sim.M_PER_TICK = nominal * 1.01
        p = Plant()
        assert p.tune() == 7
        p.go(0, 5)
        estimated = p.loc()[2]
        assert abs(estimated - 5) <= .01 and .04 < p.y - 5 < .06
        print(f"SCALE PASS +1% wheel circumference, estimated {estimated:.4f} m, model {p.y:.4f} m")
    finally:
        sim.M_PER_TICK = nominal


if __name__ == "__main__":
    for cruise in (.04, .08, .20, 1.0):
        approach(cruise)
    for wheel in (0, 1):
        approach(.15, wheel)
    scale_error()
