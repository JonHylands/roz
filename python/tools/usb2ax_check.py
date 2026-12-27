"""What state the USB2AX is in: run it when the bus is stuck, before replugging anything.

The USB2AX stuck at most power-ups from 2026-12-22: its firmware v04 crashes when the first packet
it gets is one for itself, and Roz's first was a SYNC_READ (roz/interface.py's wake now reads a
servo first). If it sticks again, this shows the state, and with --watch whether unplugging only
the bus cable frees it:

    python3 tools/usb2ax_check.py              # one look (stops roz for it, then starts it again)
    python3 tools/usb2ax_check.py --watch 90   # a look every second for 90 s: meanwhile unplug
                                               # only the bus cable at the USB2AX (not its USB)

With --watch: if it starts taking data once the bus cable is out, the bus held it (a servo, a
cable, the connector). If it stays stuck until the USB end is replugged, the USB2AX itself locked
up. Each look checks, without Roz's bus code (which waits on a stuck port):

  - USB: is the USB2AX there (lsusb), and where /dev/usb2ax points
  - unasked: bytes arriving with nothing sent (a quiet bus sends none)
  - takes data: a read of servo 1 leaves the Pi's output queue, or stays queued ("not taking data"
    is the stuck state). A servo first: the USB2AX's firmware v04 crashes if its first packet is
    one for itself (roz/interface.py's wake)
  - answers: servo 1's position; the USB2AX's own firmware byte (id 253; v04 doesn't answer
    PING); the head board (131)

Each result goes on the screen and into logs/usb2ax-checks.log. Run it on the Pi, from ~/roz-py.
"""
import argparse
import datetime
import fcntl
import os
import select
import struct
import subprocess
import sys
import termios
import time
import tty

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from roz.interface import (AX_PRESENT_POSITION, READ_DATA, USB2AX_ID, build_packet,   # noqa: E402
                           find_bus_port)

HEAD_ID = 131
LOG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'logs', 'usb2ax-checks.log')


def run(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError) as e:
        return 'ERROR {}'.format(e)


def usb_state(port):
    usb = [line for line in run(['lsusb']).splitlines() if '16d0:06a7' in line or 'USB2AX' in line]
    target = os.path.realpath(port) if os.path.exists(port) else 'missing'
    return 'USB2AX {} on USB, {} -> {}'.format('is' if usb else 'NOT', port, target)


def pending_out(fd):
    return struct.unpack('i', fcntl.ioctl(fd, termios.TIOCOUTQ, b'\0' * 4))[0]


def collect(fd, seconds):
    got = b''
    end = time.time() + seconds
    while time.time() < end:
        ready, _, _ = select.select([fd], [], [], max(0, end - time.time()))
        if ready:
            try:
                got += os.read(fd, 256)
            except BlockingIOError:
                pass
    return got


def ask(fd, dev_id, address, length, wait=0.05):
    """Send a READ, without blocking. (taken: bool, reply bytes)."""
    termios.tcflush(fd, termios.TCIFLUSH)
    try:
        os.write(fd, build_packet(dev_id, READ_DATA, bytes([address, length])))
    except BlockingIOError:
        return False, b''
    end = time.time() + 0.3
    while pending_out(fd) and time.time() < end:
        time.sleep(0.005)
    taken = pending_out(fd) == 0
    return taken, collect(fd, wait) if taken else b''


def value(reply, length):
    # FF FF id len error params... checksum
    if len(reply) < 6 + length or reply[:2] != b'\xff\xff':
        return None
    return int.from_bytes(reply[5:5 + length], 'little')


def open_port(port):
    """The port, raw and non-blocking, or None. Kept open for a whole watch: while a stuck USB2AX
    leaves data queued, Linux waits up to 30 s for it at each close."""
    try:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError:
        return None
    tty.setraw(fd)
    # 1 Mbps, as Roz's bus code sets it: the USB2AX takes its bus speed from the port's, and a port
    # freshly plugged in starts slow. (Talked to at that speed, a fresh USB2AX took one packet,
    # never answered and took no more: this tool did that itself at first, 2026-12-26.)
    attrs = termios.tcgetattr(fd)
    attrs[4] = attrs[5] = termios.B1000000
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def look(port, fd, listen_s=1.0):
    parts = [usb_state(port)]
    if fd is None:
        return parts + ['cannot open {}'.format(port)], False
    try:
        unasked = collect(fd, listen_s)
        parts.append('unasked: {} bytes in {:g} s{}'.format(
            len(unasked), listen_s, ' ' + unasked[:24].hex() if unasked else ''))
        # A servo first: the USB2AX's firmware v04 crashes when its first packet after starting is
        # one for itself (roz/interface.py's wake). This tool's first version read the USB2AX first,
        # and so stuck every freshly plugged USB2AX itself (2026-12-26).
        taken, reply = ask(fd, 1, AX_PRESENT_POSITION, 2)
        if not taken:
            parts.append('NOT TAKING DATA ({} bytes still queued)'.format(pending_out(fd)))
            termios.tcflush(fd, termios.TCOFLUSH)
            return parts, False
        servo = value(reply, 2)
        _, reply = ask(fd, USB2AX_ID, 2, 1)
        parts.append('takes data; USB2AX firmware {}'.format(value(reply, 1)))
        parts.append('servo 1 at {}'.format(servo))
        _, reply = ask(fd, HEAD_ID, 0, 1)
        parts.append('head board {}'.format('answers' if value(reply, 1) is not None else 'no answer'))
        return parts, True
    except OSError as e:   # the USB2AX unplugged under us
        return parts + ['port gone: {}'.format(e)], False


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--watch', type=float, metavar='SECONDS', help='look every second for this long')
    p.add_argument('--keep-roz', action='store_true', help="don't stop and restart the roz service")
    a = p.parse_args()
    port = find_bus_port()
    stopped = False
    if not a.keep_roz and run(['systemctl', 'is-active', 'roz']) == 'active':
        print('Stopping roz (it holds the port); it starts again at the end.')
        subprocess.run(['sudo', 'systemctl', 'stop', 'roz'])
        stopped = True
    os.makedirs(os.path.dirname(LOG_FILE), exist_ok=True)
    uptime = open('/proc/uptime').read().split()[0]
    lines = ['{} check (Pi up {:.0f} s{})'.format(datetime.datetime.now().isoformat(timespec='seconds'),
                                                  float(uptime), ', watching' if a.watch else '')]
    print(lines[0])
    fd = None
    try:
        end = time.time() + (a.watch or 0)
        last_ok = None
        fd = None
        while True:
            if fd is None or not os.path.exists(port):
                if fd is not None:   # replugged: a new device behind the same name
                    os.close(fd)
                fd = open_port(port)
            parts, ok = look(port, fd, listen_s=1.0 if not a.watch else 0.3)
            if not os.path.exists(port) and fd is not None:
                os.close(fd)
                fd = None
            line = '{}  {}'.format(datetime.datetime.now().strftime('%H:%M:%S'), '; '.join(parts))
            if ok != last_ok and last_ok is not None:
                line += '   <-- {}'.format('NOW TAKING DATA' if ok else 'STUCK AGAIN')
            last_ok = ok
            print(line, flush=True)
            lines.append(line)
            if time.time() >= end:
                break
            time.sleep(max(0.0, 1.0 - 0.6))
    except KeyboardInterrupt:
        lines.append('(stopped)')
    finally:
        if fd is not None:
            termios.tcflush(fd, termios.TCOFLUSH)
            print('(closing the port: up to 30 s if data is still queued)', flush=True)
            os.close(fd)
        with open(LOG_FILE, 'a') as f:
            f.write('\n'.join(lines) + '\n\n')
        if stopped:
            subprocess.run(['sudo', 'systemctl', 'start', 'roz'])
            print('Started roz again.')


if __name__ == '__main__':
    main()
