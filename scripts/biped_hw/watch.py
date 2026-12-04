import sys, time, scservo_sdk as sdk
p = sdk.PortHandler(sys.argv[1]); h = sdk.PacketHandler(0)
assert p.openPort() and p.setBaudRate(1000000)
ids = [int(x) for x in sys.argv[3].split(",")] if len(sys.argv) > 3 else [1, 3, 4, 5]
def rd(i):
    v, c, e = h.read2ByteTxRx(p, i, 56); return v if c == 0 else None
base = {i: rd(i) for i in ids}; peak = {i: 0 for i in ids}
t0 = time.time()
while time.time() - t0 < float(sys.argv[2]):
    for i in ids:
        v = rd(i)
        if v is None: continue
        d = (v - base[i] + 2048) % 4096 - 2048
        if abs(d) > abs(peak[i]): peak[i] = d
        if abs(d) > 40: print(f"{time.time()-t0:5.1f}s ID {i} {d*360/4096:+6.1f} deg", flush=True)
    time.sleep(0.25)
print("max uitslag:", {i: round(peak[i]*360/4096, 1) for i in ids})
p.closePort()
