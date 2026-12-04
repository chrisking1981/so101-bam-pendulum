import sys, time, scservo_sdk as sdk
port, ids = sys.argv[1], [int(x) for x in sys.argv[2].split(",")]
p = sdk.PortHandler(port); h = sdk.PacketHandler(0)
assert p.openPort() and p.setBaudRate(1000000)
def retry(f, *a):
    for _ in range(5):
        try:
            *v, c, e = f(p, *a)
            if c == 0: return v[0] if v else True
        except IndexError: pass
        time.sleep(0.02)
    raise RuntimeError(f"comm fail {f.__name__}{a}")
dec = lambda v: -(v & 2047) if v & 2048 else v
enc = lambda v: (abs(v) | 2048) if v < 0 else v
for i in ids:
    assert retry(h.read1ByteTxRx, i, 40) == 0, f"ID {i} torque on"
    pos = retry(h.read2ByteTxRx, i, 56); old = retry(h.read2ByteTxRx, i, 31)
    raw = (pos + dec(old)) % 4096; new = enc(raw - 2048)
    retry(h.write1ByteTxRx, i, 55, 0)
    retry(h.write2ByteTxRx, i, 31, new)
    retry(h.write1ByteTxRx, i, 55, 1)
    time.sleep(0.05)
    got = retry(h.read2ByteTxRx, i, 31); now = retry(h.read2ByteTxRx, i, 56); lock = retry(h.read1ByteTxRx, i, 55)
    ok = got == new and abs(now - 2048) <= 3 and lock == 1
    print(f"ID {i}: pos {pos} -> {now}, offset {old} -> {got}, lock {lock}  {'OK' if ok else 'CHECK!'}", flush=True)
p.closePort()
