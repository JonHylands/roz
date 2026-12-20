"""Bench: head reply time against the delay between a SYNC_WRITE (all 16 servos, their own present
positions, so nothing moves) and the head read that follows it."""
import struct, sys, time
from roz.interface import BioloidInterface, BusError, AX_PRESENT_POSITION

class S:
    def __init__(self, i, p): self.id, self.desired_position = i, p

bus = BioloidInterface()
blocks = bus.sync_read(list(range(1, 17)), AX_PRESENT_POSITION, 2)
servos = [S(i, struct.unpack('<H', b)[0]) for i, b in zip(range(1, 17), blocks)]
bus.read_data(131, 26, 30, timeout_ms=60)  # reset the head's gap

N = int(sys.argv[1]) if len(sys.argv) > 1 else 100
for delay_ms in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 14, 16):
    lat, gaps, fails = [], [], 0
    for _ in range(N):
        bus.sync_write_positions(servos)
        t = time.monotonic() + delay_ms / 1000
        while time.monotonic() < t: pass
        a = time.monotonic()
        try:
            data = bus.read_data(131, 26, 30, timeout_ms=60)
            lat.append((time.monotonic() - a) * 1000)
            gaps.append((data[26] | data[27] << 8) / 10)
        except BusError:
            fails += 1
        time.sleep(0.03)
    lat.sort(); gaps.sort(); n = len(lat)
    print('delay {:2d} ms: reply median {:5.2f} max {:5.2f} ms; head gap median {:5.1f} max {:5.1f}; fails {}'.format(
        delay_ms, lat[n // 2], lat[-1], gaps[n // 2], gaps[-1], fails))
bus.close()
