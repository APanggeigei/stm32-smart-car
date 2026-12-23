"""Run the built HEX with simulated sensors. No serial port or physical ground truth."""
import math
import struct
from statistics import median
from car_v6_verify import Plant, e


def flag(name):
    return e.rd(e.sy[name], 1)


def coast_time():
    return struct.unpack("<f", e.u.mem_read(e.sy["coast_s"], 4))[0]


def routes():
    errors = []
    # X, Y, command speed and fraction of free-running speed lost per 10 ms.
    cases = ((0, 1, .1, .23), (0, .3, .15, .23), (.06, .03, .1, .23),
             (-.4, .6, .15, .14), (0, -.5, .25, .12), (.1, .5, 1, .35),
             (.15, 0, .3, .09), (.12, .3, .5, .10))
    for gains in ((1, .92), (.45, .38), (.18, .16)):
        p = Plant(gains=gains)
        assert p.tune() == 7
        initial = coast_time()
        assert abs(initial - .055) < 1e-6
        for x, y, speed, decay in cases:
            p.coast_response = decay
            p.go(x, y, speed)
            pos = p.loc()
            errors.append(1000 * math.hypot(x - pos[1], y - pos[2]))
            assert .01 <= coast_time() <= .11
        assert coast_time() != initial
    assert max(errors) <= 10.1
    print(f"ROUTES PASS {len(errors)} simulated stops, median {median(errors):.2f} mm, "
          f"max {max(errors):.2f} mm")


def final_stop(scenario):
    p = Plant()
    assert p.tune() == 7
    for _ in range(30):
        p.tick()
    assert e.rx("ARM") == ["ACK"]
    assert e.rx(f"GOTO,{int(p.loc()[0])},0,0.25,0.15") == ["ACK"]
    for _ in range(500):
        p.tick("KEEP")
        if flag("coasting"):
            break
    assert flag("coasting") and flag("mode") == 2 and flag("armed")
    assert not e.call("Motor_DriveMask")
    before = coast_time()
    if scenario == "stop":
        assert e.rx("STOP") == ["ACK"]
    for step in range(1, 221):
        if scenario == "overshoot" and step <= 5:
            # Roll another 150 counts (about 23 mm) after the cut.
            e.wr(e.left, e.rd(e.left, 2) - 30, 2)
            e.wr(e.right, e.rd(e.right, 2) + 30, 2)
        if scenario in ("link", "rolling"):
            e.wr(e.right, e.rd(e.right, 2) + (1 if step % 2 else -1), 2)
        p.tick(None if scenario in ("link", "stop") else "KEEP")
        assert not e.call("Motor_DriveMask")
        assert not e.rd(0x40000034, 2) and not e.rd(0x40000038, 2)
        if not flag("armed"):
            break
        assert flag("mode") == 2
    e.stopped()
    assert flag("mode") == (3 if scenario == "normal" else 0)
    if scenario == "normal":
        assert step >= 12 and coast_time() < before
    else:
        assert coast_time() == before
    if scenario == "overshoot":
        assert step >= 17
    if scenario == "link":
        assert 85 <= step <= 100
    if scenario == "rolling":
        assert step == 201
    for _ in range(30):
        p.tick()
        e.stopped()
    print("STOP PASS", scenario, step * 10, "ms", "mode", flag("mode"))


if __name__ == "__main__":
    for trial in ("normal", "overshoot", "stop", "link", "rolling"):
        final_stop(trial)
    routes()
