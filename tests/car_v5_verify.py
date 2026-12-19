"""Run the Keil image in Unicorn only. No serial ports, hardware or HEX writes."""
import re
import struct
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'tools'))
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_XPSR
from ground_station import decode, frame

mapping = (root / "Listings/car.map").read_text(errors="replace")
sy = {k: int(v, 16) for k, v in re.findall(
    r"^\s+(\w+)\s+(0x\w+)\s+(?:Thumb Code|Data)\s+", mapping, re.M)}
image = bytearray()
upper = 0
lines = (root / "Objects/car.hex").read_text().splitlines()
assert lines[-1] == ":00000001FF"
for line in lines:
    rec = bytes.fromhex(line[1:])
    assert line.startswith(":") and len(rec) == rec[0]+5 and not sum(rec) % 256
    if rec[3] == 4:
        upper = int.from_bytes(rec[4:6], "big") << 16
    elif rec[3] == 0:
        assert upper + int.from_bytes(rec[1:3], "big") == 0x08000000 + len(image)
        image.extend(rec[4:-1])
    else:
        assert rec[3] in (1, 5)
assert len(image) < 0x40000
for index, name in [(1,"Reset_Handler"), (15,"SysTick_Handler"), (54,"USART2_IRQHandler")]:
    assert struct.unpack_from("<I", image, index*4)[0] == sy[name]

uart = sy["buffers"] + 522
timer = sy["milliseconds"]
left, right = 0x40000424, 0x40000824


def rd(addr, n=4):
    return int.from_bytes(u.mem_read(addr, n), "little")


def wr(addr, value, n=4):
    u.mem_write(addr, (value % (1 << (8*n))).to_bytes(n, "little"))


def call(name, *args):
    for i, v in enumerate(args):
        u.reg_write(UC_ARM_REG_R0 + i, v & 0xffffffff)
    u.reg_write(UC_ARM_REG_LR, 0x803f001)
    u.emu_start(sy[name], 0x803f000, count=500000)
    assert u.reg_read(UC_ARM_REG_PC) == 0x803f000, name
    return u.reg_read(UC_ARM_REG_R0)


def init(stamp=0, *, model=False):
    global u
    u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    for addr, size in [(0x08000000,0x40000), (0x20000000,0xc000),
                       (0x40000000,0x30000), (0xe0000000,0x100000)]:
        u.mem_map(addr, size)
    u.mem_write(0x08000000, bytes(image))
    u.reg_write(UC_ARM_REG_SP, rd(0x08000000))
    u.reg_write(UC_ARM_REG_XPSR, 1 << 24)
    # Initialize scatter-loaded data and C library state for strtod/snprintf.
    entry = sy["main"] & ~1
    u.emu_start(sy["__main"], entry, count=500000)
    assert u.reg_read(UC_ARM_REG_PC) == entry
    wr(0x40021004, 0x001d040a)
    wr(sy["SystemCoreClock"], 72000000)
    for key in ("milliseconds", "last_control", "last_telemetry"):
        wr(sy[key], stamp)
    call("Motor_Init")
    call("Encoder_Init")
    assert call("Communication_Init",115200)
    wr(sy["link_ready"], 1, 1)
    assert call("Control_Blockers") == 15 and not call("Control_Ready")
    stopped()
    if model:
        # Synthetic plant for branch coverage only, in volatile emulator memory.
        # Never saved or used to configure the hardware.
        cfg = sy["car_config"]
        for offset in (12, 36):
            assert rd(cfg+offset) == 1320
            wr(cfg+offset+9, 1, 1)
            u.mem_write(cfg+offset+12, struct.pack("<f", 1000))
        wr(cfg+60, 500, 2)
        u.mem_write(cfg+64, struct.pack("<f", 1))
        wr(cfg, 0x010101)
        assert call("Control_Ready")


def stopped():
    assert not rd(sy["armed"],1) and not call("Motor_DriveMask")
    assert not rd(0x40000034,2) and not rd(0x40000038,2)
    assert rd(0x40000018,2) & 0x7878 == 0x6868


def tx():
    head, tail = rd(uart+516,2), rd(uart+518,2)
    ring = bytes(u.mem_read(uart+256,256))
    wr(uart+518,head,2)
    replies = [decode(line) for line in (ring+ring)[tail:tail+((head-tail)&255)].splitlines()]
    assert None not in replies, replies
    return replies


def rx(msg):
    for ch in frame(msg) if isinstance(msg,str) else msg:
        pos = rd(uart+512,2)
        wr(uart+pos,ch,1)
        wr(uart+512,(pos+1)&255,2)
    call("Communication_Poll", rd(timer))
    return tx()


def step(l=0, r=0, ms=10):
    wr(left,rd(left,2)+l,2)
    wr(right,rd(right,2)+r,2)
    wr(timer,rd(timer)+ms)
    # The emulated peripheral set does not include a bit-banged MPU6050.
    wr(sy["last_imu"],rd(timer))
    call("Car_Task")
    return tx()


def drive(command="SPEED,0.2,0.2", stamp=0):
    init(stamp, model=True)
    assert rx("ARM") == ["ACK"]
    assert rx(command) == ["ACK"]
    step()
    assert call("Motor_DriveMask") == 3


init()
assert rx("ARM") == ["ERR"] and rx("SPEED,0.1,0.1") == ["ERR"]
stopped()
call("Communication_Telemetry", 1000)
out = tx()
print("Stock telemetry", out)
assert "DRV,15,0" in out and any(p.startswith("TEL,1000,0,0,") for p in out)
for l,r,mask in [(0,2,1),(-2,0,2),(0,0,3),(2,-2,3)]:
    drive(stamp=0xffffffc0)
    for _ in range(9):
        step(l,r)
        assert call("Motor_DriveMask") == 3
    step(l,r)
    stopped()
    assert call("Control_FeedbackFault") == mask
    call("Communication_Telemetry", 1000)
    assert f"DRV,0,{mask}" in tx()
    assert rx("ARM") == ["ACK"] and not call("Control_FeedbackFault")
    assert not call("Motor_DriveMask")
drive()
for i in range(10):
    step((-1)**i,2)
stopped()
assert call("Control_FeedbackFault") == 1
drive("SPEED,-0.2,-0.2")
for i in range(30):
    step(2,-2)
assert call("Motor_DriveMask") == 3
assert rx("STOP") == ["ACK"]
stopped()
drive()
step(-20,20)
assert not call("Motor_DriveMask") and rd(sy["armed"],1)
for packet in [b"$KEEP*00\r\n", "SPEED,2,2", "STOP", b"$KE$KEEP*00\n"]:
    drive()
    rx(packet)
    stopped()
drive(stamp=0xffffffc0)
rx(b"$SPE")
for _ in range(9):
    step(-2,2)
assert rd(sy["armed"],1)
assert "ERR" in step(-2,2)
stopped()
drive()
wr(uart+520,1,1)
step()
stopped()
drive()
step(ms=21)
stopped()
drive(stamp=0xfffffe00)
for _ in range(98):
    step(-2,2)
assert rd(sy["armed"],1)
step(-2,2)
stopped()
print("PASS: image, lockout, PWM, feedback, reverse, STOP, packet errors, timeouts, rollover")
