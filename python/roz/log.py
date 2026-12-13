"""Robot logging.

Matches the Smalltalk Robot class>>log:for: format so old and new logs line up:

    2024-05-31|19:57:08|<millis>|<owner>|<message>

One file per day, logs/YYYY-MM-DD-roz.log, appended to on every call.
"""

import datetime
import os
import threading
import time

_lock = threading.Lock()
_log_dir = 'logs'
_echo = False


def configure(log_dir=None, echo=None):
    """Set the log directory and whether log lines are also printed to stdout."""
    global _log_dir, _echo
    if log_dir is not None:
        _log_dir = log_dir
    if echo is not None:
        _echo = echo


def log_filename(today=None):
    today = today or datetime.date.today()
    return os.path.join(_log_dir, '{}-roz.log'.format(today.isoformat()))


def millis():
    return int(time.monotonic() * 1000)


def log(message, owner='Robot'):
    now = datetime.datetime.now()
    line = '{}|{}|{}|{}|{}\n'.format(
        now.date().isoformat(), now.strftime('%H:%M:%S'), millis(), owner, message)
    with _lock:
        os.makedirs(_log_dir, exist_ok=True)
        with open(log_filename(now.date()), 'a') as f:
            f.write(line)
    if _echo:
        print(line, end='')


def log_exception(exc, owner='Robot'):
    import traceback
    log('ERROR: {}'.format(exc), owner)
    log(''.join(traceback.format_exception(exc)).rstrip(), owner)
