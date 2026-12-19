"""Offline V6 integration test. Only sensor inputs and peripherals are modeled."""
import math
import struct
import car_v5_verify as e

M_PER_TICK = math.pi*.065/1320


class Plant:
    def __init__(self, start=0, gains=(1.0,0.92)):
        e.init(start)
        self.gains = gains
        self.v = [0., 0.]
        self.m = [0., 0.]
        self.x = self.y = self.yaw = 0.
        self.counts = [0,0]
        self.frames = []
        self.calls = 0
        self.broken = None
        self.launch = {}
        self.check_peak = [0., 0.]
        for _ in range(520):
            self.tick()
        assert self.loc()[0] > 0

    def loc(self):
        payload = next(s for s in reversed(self.frames) if s.startswith('LOC,'))
        return tuple(map(float, payload.split(',')[1:]))

    def tick(self, keep=None):
        if keep and self.calls%12 == 0:
            e.rx(keep)
        self.calls += 1
        change = []
        for i in range(2):
            assert e.rd(0x4000002c,2)==28799 and e.rd(0x40000028,2)==0
            raw = e.rd(0x40000034+(1-i)*4,2)/28800
            assert 0 <= raw <= .95
            if raw and e.call('Tune_Active'):
                assert raw <= .70
                phase = e.call('Tune_Status')
                assert phase in ((1,2,5) if i==0 else (3,4,6))
                if phase <= 4:
                    assert raw == .70
                    self.launch[phase] = self.launch.get(phase,0) + 1
                else:
                    self.check_peak[i] = max(self.check_peak[i], raw)
            direction = e.rd(e.sy['motors']+12*i+8,1)
            duty = raw if direction==1 else -raw
            # Different left/right response, reversed left wiring, friction and coasting.
            desired = self.gains[i]*math.copysign(max(0.,abs(duty)-.055),duty)*(-1 if i==0 else 1)
            self.v[i] += .23*(desired-self.v[i])
            self.m[i] += .01*self.v[i]
            total = round(self.m[i]/M_PER_TICK)*(-1 if i==0 else 1)
            change.append(total-self.counts[i] if self.broken!=i else 0)
            self.counts[i]=total
        free = e.call('Tune_Active')
        rate = 0 if free else math.degrees((self.v[0]-self.v[1])/.19)
        if not free:
            mid=math.radians(self.yaw+.005*rate)
            self.x += .005*sum(self.v)*math.sin(mid)
            self.y += .005*sum(self.v)*math.cos(mid)
        self.yaw += .01*rate
        addr=e.sy['imu']
        e.u.mem_write(addr,struct.pack('<8f',0,0,-1,0,0,.56+rate,0,0))
        e.wr(e.sy['imu_valid'],1,1)
        e.call('Nav_UpdateHeading',addr,int(free or e.rd(e.sy['armed'],1) or any(change)),e.rd(e.timer)+10)
        self.frames.extend(e.step(*change))

    def tune(self):
        assert e.rx('TUNE,STAND')==['ACK']
        seen=[]
        for _ in range(700):
            self.tick('TICK')
            phase=e.call('Tune_Status')
            if not seen or phase!=seen[-1]:
                seen.append(phase)
            if not e.call('Tune_Active'):
                break
        e.stopped()
        print('stand', seen, self.counts)
        return phase

    def go(self,x,y,speed=.15):
        assert e.rx('ORIGIN')==['ACK']
        for _ in range(24):self.tick()
        epoch=int(self.loc()[0])
        assert e.rx('ARM')==['ACK']
        assert e.rx(f'GOTO,{epoch},{x},{y},{speed}')==['ACK']
        for _ in range(6500):
            self.tick('KEEP')
            if not e.rd(e.sy['armed'],1):break
        for _ in range(50):self.tick()
        e.stopped()
        pos=self.loc()
        print('goal', x,y,'estimate',pos,'physical model',self.x,self.y,self.yaw)
        assert e.rd(e.sy['mode'],1)==3
        assert math.hypot(x-pos[1], y-pos[2]) < .065


if __name__=='__main__':
    p=Plant(start=0xffffea00)
    assert e.rx('ARM')==['ERR']
    assert p.tune()==7
    assert p.launch == {1:30,2:30,3:30,4:30}, p.launch
    assert min(p.check_peak) > .30, p.check_peak
    print('Closed-loop stand peak', p.check_peak)
    assert e.call("Control_Ready")
    p.go(0,5)
    assert abs(p.x)<.087 and abs(p.yaw)<1
    p.go(.8,.4)
    assert e.rx("ARM")==["ACK"]
    assert e.rx("GOTO,1,0,1,0.1")==["ERR"]
    e.stopped()
    assert e.rx("ARM")==["ACK"]
    assert e.rx("SPEED,0.12,0.12")==["ACK"]
    for _ in range(100): p.tick("KEEP")
    assert e.call("Motor_DriveMask")==3
    p.broken=0
    for _ in range(12):p.tick()
    e.stopped()
    assert e.call("Control_FeedbackFault")==1
    p=Plant()
    assert p.tune()==7
    for _ in range(30):p.tick()
    epoch=int(p.loc()[0])
    assert e.rx("ARM")==["ACK"]
    assert e.rx(f"LINE5,{epoch},1,5,0.14")==["ERR"]
    e.stopped()
    assert e.rx("ARM")==["ACK"]
    assert e.rx(f"LINE5,{epoch},0,5,0.14")==["ACK"]
    max_offset=0
    for i in range(5000):
        if i==130:p.gains=(.78,.92)
        if i==950:p.gains=(1,.71)
        if i==2320:p.gains=(.9,.91)
        p.tick("KEEP")
        max_offset=max(max_offset,abs(p.x))
        if not e.rd(e.sy["armed"],1):break
    for _ in range(45):p.tick()
    e.stopped()
    assert e.rx("KEEP")==[] and e.rd(e.sy["mode"],1)==3
    assert 5 <= p.y < 5.03 and max_offset < .087 and abs(p.yaw)<1
    print("LINE5 load changes",p.y,max_offset,p.yaw)
    assert e.rx("SPEED,0.12,0.12")==["ERR"]
    e.stopped()
    assert e.rx("ARM")==["ACK"]
    assert p.loc()[4] == 1.0
    assert e.rx("SPEED,1.0001,1")==["ERR"]
    e.stopped()
    assert e.rx("ARM")==["ACK"]
    assert e.rx("SPEED,1,1")==["ACK"]
    for _ in range(30):p.tick()
    assert e.call("Motor_DriveMask")==3
    assert e.rx("SPEED,-0.1,0.1")==["ACK"]
    p.tick()
    e.stopped()
    for _ in range(45):p.tick()
    assert e.rx("ARM")==["ACK"]
    assert e.rx("SPEED,0.12,0.12")==["ACK"]
    for _ in range(20):p.tick()
    e.call("Nav_UpdateHeading",0,1,e.rd(e.timer))
    e.step()
    e.stopped()
    p=Plant()
    assert e.rx("TUNE,STAND")==["ACK"]
    for _ in range(45):p.tick()
    assert e.call("Tune_Status")==11 and p.counts==[0,0]
    assert not e.call("Control_Ready")
    assert e.rx("TUNE,STAND")==["ACK"]
    for _ in range(19):p.tick("TICK")
    assert e.call("Motor_DriveMask")==1
    assert e.rx("STOP")==["ACK"]
    e.stopped()
    assert not e.call("Control_Ready")
    p=Plant()
    p.broken=0
    assert p.tune()==14
    for _ in range(55): p.tick()
    assert "PULSE,1,700,5,0,0,100,0,0,0,X" in p.frames, [f for f in p.frames if f.startswith("PULSE,")]
    assert e.rx("ARM")==["ERR"]
    for changes, expected in [([-1,1], "0,0,100,2,10,20"),
                              ([-3], "-3,0,110,3,10,10")]:
        p=Plant()
        assert e.rx("TUNE,STAND")==["ACK"]
        for _ in range(30):
            p.tick("TICK")
            if e.call("Motor_DriveMask"): break
        assert e.call("Motor_DriveMask")==1
        p.broken=0
        for i in range(55):
            if i<len(changes):
                e.wr(e.left,e.rd(e.left,2)+changes[i],2)
            p.tick()
        e.stopped()
        assert e.call("Tune_Status")==14
        assert "PULSE,1,700,5,"+expected+",X" in p.frames
    p=Plant()
    assert e.rx("TUNE,STAND")==["ACK"]
    for _ in range(19):p.tick("TICK")
    assert e.call("Motor_DriveMask")==1
    assert e.rx(b"$TICK*00\r\n")==["ERR"]
    e.stopped()
    assert not e.call("Control_Ready")
    print("V6 PASS")
