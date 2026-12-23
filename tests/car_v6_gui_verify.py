"""Hidden Tk -> serial frames -> actual Keil V6 image -> virtual car -> Tk."""
import csv
import io
import tkinter as tk
from types import SimpleNamespace
from car_v6_verify import Plant, e
import ground_station_gui as g


class Port:
    def __init__(self):
        self.buf = bytearray()
        self.commands = []
        self.closed = False

    def queue(self, payloads):
        for payload in payloads:
            self.buf.extend(e.frame(payload))

    def write(self, packet):
        self.commands.append(e.decode(packet))
        self.queue(e.rx(packet))
        return len(packet)

    @property
    def in_waiting(self):
        return len(self.buf)

    def read(self, n):
        data = bytes(self.buf[:n])
        del self.buf[:n]
        return data

    def close(self):
        self.closed = True


clock = 101.
g.time = SimpleNamespace(monotonic=lambda: clock)
root = tk.Tk()
root.attributes("-alpha", 0)
log = io.StringIO()
writer = csv.DictWriter(log, fieldnames=g.TEL_FIELDS+g.RUN_FIELDS)
writer.writeheader()
ui = g.GroundStation(root, SimpleNamespace(demo=False, indoor=False, local=True,
                                         port=None, baud=115200), writer)
root.after = lambda *args: None
for size in ("920x650", "1180x760"):
    root.geometry(size)
    root.update()
    for widget in (*ui.coord_inputs, ui.precise_button, ui.stop_button, ui.heading_button, ui.five_button, ui.arm_button,
                   ui.zero_btn, ui.send_button, ui.drive_buttons["前进"]):
        assert widget.winfo_ismapped() and widget.winfo_height() >= 20, (size, widget)
        assert widget.winfo_rooty()+widget.winfo_height() <= root.winfo_rooty()+root.winfo_height()
    assert ui.precise_button.winfo_width() >= 40
    assert ui.precise_button.winfo_rootx()+ui.precise_button.winfo_width() <= ui.stop_button.winfo_rootx()
port = ui.port = Port()
ui.receive("PULSE,1,700,77,0,0,100,0,0,0,X", clock)
assert "+700" in ui.pulse[3]
assert "交叉接线" in ui.pulse[3] and "左轮" in ui.pulse[4] and "未采到" in ui.pulse[4]
ui.receive("PULSE,3,350,23,0,0,100,0,0,0,X", clock)
assert "右轮" in ui.pulse[4] and "未采到" in ui.pulse[4]
ui.receive("PULSE,1,300,23,0,0,100", clock)
assert "EN 脉/低  IN 1000" in ui.pulse[3]
assert "净计数为 0" in ui.pulse[4]
for suffix, expected in [("0,100,0,0,0", "未采到"), ("0,100,2,10,20", "往返"),
                         ("3,140,3,10,40", "无变化"), ("1,100,1,90,90", "进展不足")]:
    ui.receive("PULSE,3,300,77,0,"+suffix, clock)
    assert expected in ui.pulse[4] and "右轮" in ui.pulse[4]
ui.receive("PULSE,1,300,23,0,0,100,1,20,30", clock)
assert ui.pulse[1] == 3
ui.receive("PULSE,1,300,23,0,0,100", clock)
assert "ENA" in g.pulse_failure(1, 300, 21, 0, 0, 100)
assert "ENB" in g.pulse_failure(3, 300, 73, 0, 0, 100)
assert "右轮" in g.pulse_failure(4, -300, 141, 0, 0, 100)
assert "不符" in g.pulse_failure(2, -300, 23, 0, 0, 100)
assert "另一侧" in g.pulse_failure(1, 300, 31, 0, 0, 100)
assert "反馈不足" in g.pulse_failure(6, -120, 141, 0, -3, 120)
ui.receive("PULSE,2,300,256,0,0,100", clock)
assert ui.pulse[1] == 1
ui.pulse = None
plant = Plant()
plant.frames.clear()


def run(loops, ignore=None):
    global clock
    for _ in range(loops):
        plant.tick()
        port.queue(s for s in plant.frames if not ignore or not s.startswith(ignore))
        plant.frames.clear()
        clock += .01
        if plant.calls % 4 == 0:
            ui.poll()


ui.message.set(g.WAITING_TEL)
run(60)
assert ui.message.get() == g.LIVE_TEL
ui.refresh(clock + 2)
assert ui.message.get() == g.STALE_TEL
ui.refresh(clock)
assert ui.message.get() == g.LIVE_TEL
ui.message.set("标定停止")
ui.refresh(clock)
assert ui.message.get() == "标定停止"
ui.receive("LOC,2,0,0,0,0,14", clock)
ui.receive("PULSE,1,300,23,0,0,100", clock)
ui.refresh(clock)
assert "左轮" in ui.drive_status.get() and "净计数为 0" in ui.drive_status.get()
ui.receive("LOC,2,0,0,0,0,0", clock)
assert not ui.pulse
run(25)
assert ui.can_setup(clock) and not ui.can_drive(clock)
ui.arm()
g.messagebox.askyesno = lambda *args, **kw: False
ui.start_tune()
assert not port.commands
g.messagebox.askyesno = lambda *args, **kw: True
ui.heading_button.invoke()
run(600)
print("stand", ui.drive_status.get(), ui.message.get(), ui.pose)
assert ui.pose.phase == 7 and not ui.tuning and not ui.want_armed
assert "TICK" in port.commands and "ARM" not in port.commands and "KEEP" not in port.commands
assert ui.pose.limit_mps == 1.0
assert float(ui.speed.get()) == float(ui.drive_speed.get()) == .2
before = len(port.commands)
for x, y in (("nan", "1"), ("", "1"), ("0", "0.03"), ("0", "11"), ("1","inf")):
    ui.goal_x.set(x)
    ui.goal_y.set(y)
    ui.precise_button.invoke()
    assert not ui.target
ui.goal_x.set("-0.1234")
ui.goal_y.set("0.456")
ui.precise_button.invoke()
assert ui.target == (-.123, .456) and "估距" in ui.coordinates.get()
ui.goal_y.set("0.457")
assert not ui.target and len(port.commands) == before
ui.five_button.invoke()
assert ui.target
old_epoch = ui.pose.epoch
ui.zero_btn.invoke()
run(40)
assert ui.pose.epoch != old_epoch and not ui.target
assert not ui.goal_x.get() and not ui.goal_y.get()
ui.arm_button.invoke()
run(40)
assert ui.can_drive(clock)
assert all(widget.instate(["disabled"]) for widget in (*ui.coord_inputs, ui.precise_button))
ui.press_drive("前进")
run(70)
assert e.call("Motor_DriveMask") == 3
ui.release_drive()
e.stopped()
run(80)
ui.zero_btn.invoke()
run(40)
ui.five_button.invoke()
assert abs(ui.target[1] - 5) < .001
ui.arm_button.invoke()
run(40)
ui.send_button.invoke()
run(4200)
print("5 m", ui.pose, ui.row["mode"], ui.message.get())
assert any(cmd.startswith("LINE5,") for cmd in port.commands)
assert ui.row["mode"] == "3" and 5 <= ui.pose.forward_m < 5.03 and not ui.want_armed
e.stopped()
ui.zero_btn.invoke()
run(40)
ui.arm_button.invoke()
run(40)
x,y = ui.plot._screen(.5, .5)
ui.plot._click(SimpleNamespace(x=x, y=y))
assert ui.target and abs(ui.target[0]-.5) < .001
assert port.commands[-1].startswith("GOTO,")
run(1300)
print("click", ui.pose, ui.row["mode"], ui.message.get())
assert ui.row["mode"] == "3" and not ui.want_armed
e.stopped()
ui.zero_btn.invoke()
run(40)
ui.goal_x.set("0")
ui.goal_y.set("0.305")
ui.precise_button.invoke()
assert ui.target == (0, .305) and not ui.want_armed
ui.arm_button.invoke()
run(40)
ui.send_button.invoke()
assert port.commands[-1].startswith(f"GOTO,{ui.pose.epoch},0.0000,0.3050,")
run(500)
assert ui.row["mode"] == "3" and abs(ui.pose.forward_m - .305) < .01
e.stopped()
ui.arm_button.invoke()
run(40)
ui.press_drive("前进")
run(130, ignore="LOC,")
assert not ui.want_armed and not ui.driving and port.commands[-1] == "STOP"
e.stopped()
ui.close()
assert port.closed and port.commands[-1] == "STOP"
rows = list(csv.DictReader(io.StringIO(log.getvalue())))
assert len(rows) > 200 and any(r["mode"] == "3" for r in rows)
assert any(r["last_pulse"].startswith("PULSE,") for r in rows)
assert any(r["selection"] == "LINE5" and r["line_offset_m"] and r["mode"] == "3" for r in rows)
assert any(r["selection"] == "GOTO" and r["mode"] == "3" for r in rows)
print("GUI PASS", len(rows), "rows,", len(port.commands), "commands")
