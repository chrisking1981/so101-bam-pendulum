import sys, scservo_sdk as sdk
p = sdk.PortHandler(sys.argv[1]); h = sdk.PacketHandler(0)
assert p.openPort() and p.setBaudRate(1000000)
for i in range(0, 21):
    m, c, e = h.ping(p, i)
    if c != 0: continue
    def r(reg, n):
        v, c2, e2 = getattr(h, f"read{n}ByteTxRx")(p, i, reg); return v if c2 == 0 else None
    pos = r(56, 2); off = r(31, 2); tq = r(40, 1); dirb = r(18, 1)
    print(f"ID {i:2d} model {m:5d} pos {pos:4d} ({pos*360/4096-180:+6.1f} deg van midden)  volt {r(62,1)/10:.1f}V  temp {r(63,1)}C  torque {tq}  offset {off}  phase {dirb}")
p.closePort()
