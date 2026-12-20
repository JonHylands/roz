import micropython

#
# Class Packet
#
# Parses Bioloid packets from the bus, and calls back with each good one.
#
# A copy of head/Packet.py (the power board sees the same bus traffic): change that one, then
# copy it here, keeping this note. The notes below are from the head, where the problems were seen.
#

# Parser states.
IDLE = 0            # waiting for the first FF
SECOND_HEADER = 1   # waiting for the second FF
ID = 2
LENGTH = 3
COMMAND = 4
PARAMETERS = 5
CRC = 6


class Packet:
  # Getting lost (2026-12-20): a byte dropped or garbled at a packet boundary gave the parser a
  # wrong length, up to 255, and it then swallowed up to 250 bytes, about 3 cycles of bus traffic,
  # the head's own requests included (head reads lost for 1 to 3 cycles on 2026-12-19). Now FF FF
  # always starts a packet, from any state: it never occurs inside a packet on Roz's bus (servo
  # positions are at most 0x3FF, and no other value reaches 0xFF twice running), so a damaged
  # packet costs only itself. And a length past MAX_LENGTH is refused (the Pi's 16-servo
  # SYNC_WRITE, the longest packet, is 52). Bytes are never read twice, so the head never
  # answers a request late, which could collide with a servo's reply.
  #
  # Speed (2026-12-20): parsing a byte at a time, with a method call per state and four bound
  # methods made per byte for the restart test, took about 70 us a byte: 8 ms a cycle for the
  # SYNC_WRITE and the servo reads, during which a request for the head waited. Now feed() takes
  # all the bytes waiting at once, in native code, with integer states and nothing allocated.
  MAX_LENGTH = 130

  def __init__(self, logger=None):
    self.id = 0
    self.length = 0
    self.command = 0
    self.parameters = bytearray(250)
    self.parameter_index = 0
    self.crc = 0
    self.parameter_count = 0
    self.total = 0      # the running sum for the checksum
    self.state = IDLE
    self.callback = None
    self.previous_byte = 0
    self.bad_checksums = 0  # packets dropped for a bad checksum (any device's): a sign of line noise

  def register_callback(self, callback_function):
    self.callback = callback_function

  def process_byte(self, data_byte):
    self.feed(bytes([data_byte]), 1)

  def process_bytes(self, data_bytes, size=None):
    self.feed(data_bytes, len(data_bytes) if size is None else size)

  def reset_state(self):
    self.state = IDLE

  @micropython.native
  def feed(self, buf, n):
    """Parse the first n bytes of buf, calling back with each good packet as it ends."""
    state = self.state
    previous = self.previous_byte
    index = self.parameter_index
    count = self.parameter_count
    total = self.total
    parameters = self.parameters
    max_length = self.MAX_LENGTH
    i = 0
    while i < n:
      b = buf[i]
      i += 1
      if state == PARAMETERS:   # most bytes: tested first
        if b == 255 and previous == 255:
          previous = b
          state = ID      # a header: the packet being read was cut short
          continue
        previous = b
        parameters[index] = b
        index += 1
        total += b
        if index >= count:
          state = CRC
        continue
      if b == 255 and previous == 255 and (state == LENGTH or state == COMMAND):
        previous = b
        state = ID
        continue
      previous = b
      if state == IDLE:
        if b == 255:
          state = SECOND_HEADER
      elif state == SECOND_HEADER:
        state = ID if b == 255 else IDLE
      elif state == ID:
        if b != 255:  # FF FF FF: the first FF ended the last packet (its checksum), or was noise
          self.id = b
          state = LENGTH
      elif state == LENGTH:
        if b < 2 or b > max_length:
          # Lost our place. An FF may start the next header.
          state = SECOND_HEADER if b == 255 else IDLE
        else:
          self.length = b
          count = b - 2
          state = COMMAND
      elif state == COMMAND:
        self.command = b
        total = self.id + self.length + b
        if count > 0:
          index = 0
          state = PARAMETERS
        else:
          state = CRC
      else:  # CRC
        self.crc = b
        if ((~total) & 255) == b:
          state = IDLE
          self.state = state
          self.previous_byte = previous
          self.parameter_index = index
          self.parameter_count = count
          self.total = total
          self.callback(self)
        else:
          self.bad_checksums += 1
          # A byte of this packet went missing, so this may already be the next header's first FF.
          state = SECOND_HEADER if b == 255 else IDLE
    self.state = state
    self.previous_byte = previous
    self.parameter_index = index
    self.parameter_count = count
    self.total = total
