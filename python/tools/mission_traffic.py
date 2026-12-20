"""Bench: the head's reply time with a mission's bus traffic each 20 ms cycle (head read, a
SYNC_WRITE of all 16 servos, one servo's voltage read). The SYNC_WRITE sends each servo's own
present position, read once at the start, so nothing moves even if torque were on."""
import struct, sys, time
from roz.interface import BioloidInterface, BusError, AX_PRESENT_POSITION, AX_TORQUE_ENABLE

STEPS = ('loop', 'front', 'front-left', 'front-right', 'left', 'right', 'flow', 'imu', 'table', 'bus', 'gc')

class S:
    def __init__(self, i, p): self.id, self.desired_position = i, p

bus = BioloidInterface()
blocks = bus.sync_read(list(range(1, 17)), AX_PRESENT_POSITION, 2)
if any(b is None for b in blocks):
    sys.exit('a servo did not answer: {}'.format(blocks))
servos = [S(i, struct.unpack('<H', b)[0]) for i, b in zip(range(1, 17), blocks)]
torque = [bus.read_u8(i, AX_TORQUE_ENABLE) for i in range(1, 17)]
print('positions', [s.desired_position for s in servos], 'torque on:', sum(torque))

def run(seconds, with_sync_write):
    lat, fails, servo = [], 0, 1
    gaps, steps, worst = [], {}, []
    t0 = time.monotonic(); nxt = t0
    while time.monotonic() - t0 < seconds:
        a = time.monotonic()
        try:
            data = bus.read_data(131, 26, 30, timeout_ms=60); d = (time.monotonic() - a) * 1000; lat.append(d)
            gap = (data[26] | data[27] << 8) / 10; step = data[28]; long_gaps = data[29]
            gaps.append(gap); steps[step] = max(steps.get(step, 0), gap)
            if d > 9 or gap > 9: worst.append((round(a - t0, 2), round(d, 1), gap, STEPS[step] if step < len(STEPS) else step))
        except BusError:
            fails += 1
        if with_sync_write:
            bus.sync_write_positions(servos)
        try: bus.read_data(servo, 42, 2)
        except BusError: pass
        servo = servo % 16 + 1
        nxt += 0.02; d = nxt - time.monotonic()
        if d > 0: time.sleep(d)
    lat.sort(); n = len(lat)
    over = lambda ms: sum(1 for x in lat if x > ms)
    print('{:<22} {} reads, {} fails; median {:.2f} ms, 90% {:.2f}, 99% {:.2f}, max {:.2f}; over 10 ms: {}, over 15: {}'.format(
        'with SYNC_WRITE:' if with_sync_write else 'without SYNC_WRITE:', n, fails,
        lat[n // 2], lat[int(n * .9)], lat[int(n * .99)], lat[-1], over(10), over(15)))
    gaps.sort()
    print('   head-side longest gap per cycle: median {:.1f} ms, 99% {:.1f}, max {:.1f}; over 10 ms: {}'.format(
        gaps[len(gaps) // 2], gaps[int(len(gaps) * .99)], gaps[-1], sum(1 for g in gaps if g > 10)))
    print('   worst gap by step:', {STEPS[k] if k < len(STEPS) else k: v for k, v in sorted(steps.items())})
    print('   slow replies or long gaps (t, reply ms, head gap ms, step):', worst[:30])
    hist = {}
    for x in lat: hist[int(x)] = hist.get(int(x), 0) + 1
    print('   ms histogram:', sorted(hist.items()))

seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 60
run(seconds, True)
run(seconds, False)
run(seconds, True)
bus.close()
