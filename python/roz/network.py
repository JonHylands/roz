"""Which network the Pi is on, shown by the power board's heartbeat.

At boot, roz-network (python/network/) joins a known WiFi network, or starts Roz's own access
point if none is in range, and writes which it chose to MODE_FILE: "client" or "ap". Between
missions Roz copies that to the power board's register 25 (power board firmware 3), which blinks
the heartbeat green (battery) or cyan (wall) on the access point, instead of red or blue.
"""

import subprocess
import time

from .interface import BusError
from .log import log
from .sensors import POWER_BOARD_ID

MODE_FILE = '/run/roz/network-mode'
LED_REGISTER = 25


def read_mode(path=MODE_FILE):
    """'ap', 'client', or None when roz-network hasn't written the file (not installed, or the sim)."""
    try:
        with open(path) as f:
            mode = f.read().strip()
    except OSError:
        return None
    return mode if mode in ('ap', 'client') else None


class NetworkLight:
    CHECK_S = 5       # how often to look at the mode file
    REFRESH_S = 30    # write it again anyway, in case the board restarted (flashing it over rshell)

    def __init__(self, path=MODE_FILE, clock=time.monotonic):
        self.path = path
        self.clock = clock
        self.mode = None       # the mode last read
        self.written = None    # the register value last written, None before the first
        self.checked_at = None
        self.written_at = None

    def update(self, interface):
        now = self.clock()
        if self.checked_at is not None and now - self.checked_at < self.CHECK_S:
            return
        self.checked_at = now
        mode = read_mode(self.path)
        if mode != self.mode:
            if mode is not None:
                log('Network: {}'.format('Roz\'s own access point' if mode == 'ap' else 'a known network'), 'Network')
            self.mode = mode
        if mode is None and self.written is None:
            return    # nothing to show, and nothing shown yet
        value = 1 if mode == 'ap' else 0
        if value == self.written and now - self.written_at < self.REFRESH_S:
            return
        try:
            interface.write_u8(POWER_BOARD_ID, LED_REGISTER, value)
        except BusError as e:
            log('ERROR setting the network light: {}'.format(e), 'Network')
            return
        self.written, self.written_at = value, now


class PhoneClock:
    """The Pi's clock from the phone's, for Roz's own access point (no RTC, no network time).

    The web URC page posts the phone's time when it links (/urc/clock). It's used only when the
    clock isn't synced from the network, no mission is running, and it is more than TOLERANCE_S
    out, so log and run names get the real time instead of the last shutdown's. Timing inside Roz
    uses the monotonic clock, so the jump only moves timestamps.
    """
    TOLERANCE_S = 2.0
    SYNCED_COMMAND = ['timedatectl', 'show', '-p', 'NTPSynchronized', '--value']

    def __init__(self, command=None, busy=lambda: False, clock=time.time, run=None):
        self.command = command          # e.g. ['sudo', '-n', 'date', '-u', '-s'], or None (the sim): never set
        self.busy = busy                # True while a mission runs
        self.clock = clock
        self.run = run or (lambda args: subprocess.run(args, capture_output=True, text=True, timeout=5))

    def synced(self):
        try:
            return self.run(self.SYNCED_COMMAND).stdout.strip() == 'yes'
        except Exception:
            return False

    def offer(self, phone_ms):
        """The phone's time, in ms since the epoch. True if the clock was set from it."""
        if self.command is None:
            return False
        try:
            phone_s = float(phone_ms) / 1000.0
        except (TypeError, ValueError):
            return False
        if phone_s < 1.7e9:             # before late 2023: not a real clock
            return False
        off = phone_s - self.clock()
        if abs(off) <= self.TOLERANCE_S or self.busy() or self.synced():
            return False
        try:
            result = self.run(self.command + ['@{:.3f}'.format(phone_s)])
        except Exception as e:
            log('ERROR setting the clock from the phone: {}'.format(e), 'Network')
            return False
        if getattr(result, 'returncode', 0) != 0:
            log('ERROR setting the clock from the phone: {}'.format((result.stderr or '').strip()), 'Network')
            return False
        log('clock: phone (moved {:+.1f} s)'.format(off), 'Network')
        return True
