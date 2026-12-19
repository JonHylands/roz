"""Which URC controls Roz.

Several URCs can be in range (handhelds, and web URCs on phones), but only one
controls Roz at a time (Jon, 2026-12-17):

- The first URC heard after Roz starts controls it.
- Another URC asks (CONTROL-REQUEST); the controller is asked to allow it and
  answers (CONTROL-ANSWER). If the controller hasn't been heard for SILENT_S
  (its battery died, it's out of range), the next URC heard takes over without
  asking.
- A web URC whose page has closed (reloaded, tab shut) is gone at once: a web page's link is an
  event stream, and the web server knows when it ends (Jon, 2026-12-19: a reload otherwise left the
  new page waiting up to SILENT_S on the old one). A reconnecting page keeps its id, so a blip in
  the link changes nothing.
- Control lasts between missions too, until it's handed over. A handover during
  a mission ends the mission (Roz lies down): the new URC starts its own.

Packets from a URC carry "urc", its id: the bridge adds the sender's MAC, the
web link "web-" and the page's id. Roz's packets carry "to", the URC they are
for (put first, so the bridge finds it cheaply); URCLinks adds the controller.
Only the controller's packets reach the robot; any other URC is told who has
control instead, except for the questions that change nothing (LISTS: the mission categories and
lists), answered to whoever asks, so a page waiting for control still shows Roz's missions. A packet without "urc" (an old bridge) is always let through.

The messages (HELLO, CONTROL-REQUEST, CONTROL-ANSWER, control, control-request) are
defined in urc_protocol.schema.json, with the rest of the protocol.
"""

import threading
import time

from .log import log

SILENT_S = 10.0   # the controller's HELLOs come every 2 s
LISTS = ('MISSION-CATEGORIES', 'MISSION-LIST')


class URCControl:

    def __init__(self, send, on_handover=None, clock=time.monotonic, open_pages=None):
        self.send = send                  # send(packet) to the URCs; its "to" picks one
        self.on_handover = on_handover or (lambda old, new: None)
        self.clock = clock
        self.controller = None
        self.asking = None                # the URC whose request is with the controller
        self.names = {}
        self.heard = {}
        self.lock = threading.RLock()     # packets come from the bridge's and the web's threads
        self.open_pages = open_pages      # () -> the ids of the web pages linked now, or None

    def name(self, urc):
        return self.names.get(urc) or urc or ''

    def controller_present(self):
        if self.controller is None:
            return False
        if self.controller.startswith('web-') and self.open_pages is not None:
            pages = self.open_pages()
            if pages is not None and self.controller not in pages:
                return False                   # its page has closed
        return self.clock() - self.heard.get(self.controller, float('-inf')) <= SILENT_S

    def admit(self, packet):
        """Whether the robot should act on this packet. Control packets are handled here."""
        with self.lock:
            return self._admit(packet)

    def _admit(self, packet):
        urc = packet.get('urc')
        if not isinstance(urc, str) or not urc:
            return True
        name = packet.get('name')
        if isinstance(name, str) and name:
            self.names[urc] = name[:24]
        kind = packet.get('type')
        if urc != self.controller and not self.controller_present():
            self.hand_to(urc)
        self.heard[urc] = self.clock()
        if urc == self.controller:
            if kind == 'CONTROL-ANSWER':
                self.answer(packet.get('for'), bool(packet.get('allow')))
                return False
            if kind in ('HELLO', 'CONTROL-REQUEST'):
                self.tell(urc)
                return False
            return True
        if kind == 'CONTROL-REQUEST':
            self.asking = urc
            log('URC {} asks for control; asking {}'.format(self.name(urc), self.name(self.controller)), 'URC')
            self.send({'to': self.controller, 'type': 'control-request', 'urc': urc, 'name': self.name(urc)})
            self.tell(urc, asking=True)
        elif kind in LISTS:
            return True                        # the robot answers it to this URC
        else:
            self.tell(urc)
        return False

    def answer(self, urc, allow):
        if urc is None or urc != self.asking:
            return
        self.asking = None
        if allow:
            self.hand_to(urc)
        else:
            log('URC {}: control refused'.format(self.name(urc)), 'URC')
            self.tell(urc, denied=True)

    def hand_to(self, urc):
        old = self.controller
        self.controller = urc
        self.asking = None
        log('URC control: {} -> {}'.format(self.name(old) or 'nobody', self.name(urc)), 'URC')
        if old is not None:
            self.tell(old)
        self.tell(urc)
        self.on_handover(old, urc)

    def tell(self, urc, **extra):
        packet = {'to': urc, 'type': 'control', 'you': urc == self.controller, 'by': self.name(self.controller)}
        packet.update(extra)
        self.send(packet)
