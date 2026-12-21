
import pyb
from stm_uart_gpio_port import UART_GPIO_Port
from Packet import Packet
import neopixel
import sys
import gc


#================================================
#
#     Class Metro
#

class Metro:

  def __init__(self, interval_millis):
    self.interval = interval_millis
    self.previous = pyb.millis()

  def setInterval(self, interval_millis):
    self.interval = interval_millis

  def check(self):
    now = pyb.millis()
    if self.interval == 0:
      self.previous = now
      return True
    if (now - self.previous) >= self.interval:
      self.previous = now
      return True
    return False

  def reset(self):
    self.previous = pyb.millis()


#================================================
#
#       Class HeartbeatLED
#

class HeartbeatLED:

  def __init__(self, neopixel):
    self.neopixel = neopixel
    self.color = [50, 0, 0]
    self.timer = Metro(0)
    self.set(100, 900)

  def set(self, newOnInterval, newOffInterval):
    self.onInterval = newOnInterval
    self.offInterval = newOffInterval
    self.timer.setInterval(self.offInterval)
    self.ledState = 0
    self.neopixel[0] = [0, 0, 0]
    self.neopixel.write()

  def update(self):
    if self.timer.check():
      if self.ledState:
        self.ledState = 0
        self.neopixel[0] = [0, 0, 0]
        self.neopixel.write()
        if self.onInterval != self.offInterval:
          self.timer.setInterval(self.offInterval)
      else:
        self.ledState = 1
        self.neopixel[0] = self.color
        self.neopixel.write()
        if self.onInterval != self.offInterval:
          self.timer.setInterval(self.onInterval)

  def shutdown(self):
    self.neopixel[0] = [0, 0, 0]
    self.neopixel.write()


class State:

  def __init__(self, enterFunction, updateFunction, exitFunction):
    self.userEnter = enterFunction
    self.userUpdate = updateFunction
    self.userExit = exitFunction
    self.startTimeOnUpdate = self.userEnter is None

  def enter(self):
    self.startTimeMillis = pyb.millis()
    if self.userEnter is not None:
      self.userEnter()

  def update(self):
    if self.startTimeOnUpdate:
      self.startTimeMillis = pyb.millis()
      self.startTimeOnUpdate = False
    if self.userUpdate is not None:
      self.userUpdate()

  def exit(self):
    if self.userExit is not None:
      self.userExit()

  def elapsedTimeMillis(self):
    return pyb.elapsed_millis(self.startTimeMillis)


class FiniteStateMachine:

  def __init__(self, startState):
    self.currentState = startState
    self.nextState = startState
    self.needToTriggerEnter = True
    self.cycleCount = 0

  def transitionTo(self, newState):
    self.nextState = newState

  def getCycleCount(self):
    return self.cycleCount

  def getCurrentStateMillis(self):
    return self.currentState.elapsedTimeMillis()

  def update(self):
    if self.needToTriggerEnter:
      self.currentState.enter()
      self.needToTriggerEnter = False
    if self.currentState != self.nextState:
      self.currentState.exit()
      self.currentState = self.nextState
      self.currentState.enter()
      self.cycleCount = 0
    self.currentState.update()
    self.cycleCount += 1


def heartbeat_color(wall, access_point):
  # Red on battery, blue on wall power; green and cyan when the Pi is its own access point.
  if access_point:
    return [0, 50, 50] if wall else [0, 50, 0]
  return [0, 0, 50] if wall else [50, 0, 0]


#=============================================


BIOLOID_CMD_PING = 1
BIOLOID_CMD_READ = 2
BIOLOID_CMD_WRITE = 3
BIOLOID_CMD_RESET = 6

CONTROL_MODEL_NUMBER_LOW = 0
CONTROL_MODEL_NUMBER_HIGH = 1
CONTROL_FIRMWARE_VERSION = 2
CONTROL_ID = 3
CONTROL_BAUD_RATE = 4
CONTROL_RETURN_DELAY_TIME = 5
CONTROL_STATUS_RETURN_LEVEL = 16

# The heartbeat's mode (firmware 3), written by the Pi: 0 on a known network, 1 on Roz's own WiFi
# access point (the heartbeat blinks green on battery, cyan on wall power, instead of red and blue).
CONTROL_LED = 25
CONTROL_CELL_1_VOLTAGE = 26
CONTROL_CELL_2_VOLTAGE = 27
CONTROL_CELL_3_VOLTAGE = 28
CONTROL_PLUGGED_IN = 29
CONTROL_USER_SWITCH = 30
CONTROL_GPIO_A4 = 31
CONTROL_GPIO_A5 = 32
CONTROL_GPIO_A6 = 33
CONTROL_GPIO_A7 = 34
# Bus health (firmware 2), as on the head (its registers 56-57): each counts up and wraps at 256.
CONTROL_READS_ANSWERED = 35     # READs answered
CONTROL_BAD_CHECKSUMS = 36      # packets on the bus (any device's) dropped for a bad checksum

CONTROL_TABLE_SIZE = 37

FIRMWARE_VERSION = 3   # 2: the head's fast parser, reads in blocks, garbage collected after a reply
                       # 3: register 25 colours the heartbeat for the access point

PACKET_ERROR_RESERVED = 0x80         # Reserved - set to zero
PACKET_ERROR_INSTRUCTION = 0x40      # Undefined instruction
PACKET_ERROR_OVERLOAD = 0x20         # Max torque can't control applied load
PACKET_ERROR_CHECKSUM = 0x10         # Checksum of instruction packet incorrect
PACKET_ERROR_RANGE = 0x08            # Instruction is out of range
PACKET_ERROR_OVERHEATING = 0x04      # Internal temperature is too high
PACKET_ERROR_ANGLE_LIMIT = 0x02      # Goal position is outside of limit range
PACKET_ERROR_INPUT_VOLTAGE = 0x01    # Input voltage out of range
PACKET_ERROR_NONE = 0x00             # No Error

POWER_BOARD_ID = 132

POWER_BOARD_UART = 3
POWER_BOARD_CONTROL_PIN = 'B9'
POWER_SWITCH_PIN = 'D9'


class BioloidDevice:
  def __init__(self, power_board):
    self.control_pin = pyb.Pin(POWER_BOARD_CONTROL_PIN, pyb.Pin.OUT_PP)
    self.port = UART_GPIO_Port(POWER_BOARD_UART, 1000000, self.control_pin, 1000)
    self.uart = self.port.uart
    self.rx_buffer = bytearray(1000)   # the UART's own buffer size: everything waiting at once
    self.initControlTable()
    self.packet = Packet()
    self.packet.register_callback(self.packetReceived)
    self.powerBoard = power_board
    self.reads_answered = 0
    # As on the head (2026-12-20): collect garbage every 200 ms right after answering a read, when
    # the Pi's next request is furthest off, instead of at a moment that delays a reply. With no
    # reads for 300 ms after one is due (between missions the Pi doesn't read this board), anyway.
    self.gc_timer = Metro(200)
    self.gc_due = False
    self.gc_overdue_timer = Metro(300)
    # flush the UART
    while self.port.any():
      self.port.read_byte()

  def initControlTable(self):
    self.controlTable = [0] * CONTROL_TABLE_SIZE
    self.controlTable[CONTROL_MODEL_NUMBER_LOW] = 12
    self.controlTable[CONTROL_MODEL_NUMBER_HIGH] = 67
    self.controlTable[CONTROL_FIRMWARE_VERSION] = FIRMWARE_VERSION
    self.controlTable[CONTROL_ID] = POWER_BOARD_ID
    self.controlTable[CONTROL_BAUD_RATE] = 1
    self.controlTable[CONTROL_RETURN_DELAY_TIME] = 0
    self.controlTable[CONTROL_STATUS_RETURN_LEVEL] = 2

  def packetReceived(self, receivedPacket):
    if receivedPacket.id == POWER_BOARD_ID:
      if receivedPacket.command == BIOLOID_CMD_PING:
        self.handlePing(receivedPacket)
      elif receivedPacket.command == BIOLOID_CMD_READ:
        self.handleRead(receivedPacket)
      elif receivedPacket.command == BIOLOID_CMD_WRITE:
        self.handleWrite(receivedPacket)
      elif receivedPacket.command == BIOLOID_CMD_RESET:
        self.doReset(receivedPacket)

  def handlePing(self, packet):
    #print('Got ping')
    # pyb.udelay(self.controlTable[CONTROL_RETURN_DELAY_TIME] * 2)
    response_buffer = bytearray([0xFF, 0xFF, POWER_BOARD_ID, 0x02, 0, ((POWER_BOARD_ID + 2) ^ 255)])
    self.port.write_packet(response_buffer)

  def handleRead(self, packet):
    #print('Got read')
    if packet.parameter_count < 2:
      return self.sendErrorResponse(packet, PACKET_ERROR_RANGE)
    start = packet.parameters[0]
    length = packet.parameters[1]
    if start < 0 or start + length > CONTROL_TABLE_SIZE:
      print('handleRead out of range: {}: {}'.format(start, length))
      return self.sendErrorResponse(packet, PACKET_ERROR_RANGE)
    # pyb.udelay(self.controlTable[CONTROL_RETURN_DELAY_TIME] * 2)
    self.reads_answered = (self.reads_answered + 1) & 255
    self.controlTable[CONTROL_READS_ANSWERED] = self.reads_answered
    response_buffer = bytearray([0xFF, 0xFF, POWER_BOARD_ID, length + 2, 0])
    crc = POWER_BOARD_ID + length + 2
    for index in range(start, start + length):
      byte = self.controlTable[index]
      response_buffer.append(byte)
      crc += byte
    response_buffer.append((crc & 255) ^ 255)
    self.port.write_packet(response_buffer)
    if self.gc_due:
      self.collect_garbage()
    #print('Sent {} over serial port'.format(response_buffer))
    #print('{} handleRead {} bytes at {}'.format(POWER_BOARD_ID, length, start))

  def sendErrorResponse(self, packet, error):
    response_buffer = bytearray([0xFF, 0xFF, POWER_BOARD_ID, 2, error])
    crc = POWER_BOARD_ID + 2 + error
    response_buffer.append((crc & 255) ^ 255)
    self.port.write_packet(response_buffer)

  def handleWrite(self, packet):
    # print('Got write')
    # WRITE parameters are [address, data...]; there is no length byte.
    start = packet.parameters[0]
    length = packet.parameter_count - 1
    if start < 0 or length < 1 or start + length > CONTROL_TABLE_SIZE:
      print('handleWrite out of range: {}: {}'.format(start, length))
      return self.sendErrorResponse(packet, PACKET_ERROR_RANGE)
    response_buffer = bytearray([0xFF, 0xFF, POWER_BOARD_ID, 2, 0])
    crc = POWER_BOARD_ID + 2
    response_buffer.append((crc & 255) ^ 255)
    for offset in range(length):
      self.controlTable[start + offset] = packet.parameters[1 + offset]
    self.port.write_packet(response_buffer)

  def doReset(self, packet):
    # There is no factory reset; say so rather than crash (this method used to be missing).
    self.sendErrorResponse(packet, PACKET_ERROR_INSTRUCTION)

  def collect_garbage(self):
    gc.collect()
    self.gc_due = False

  def update(self):
    # Everything waiting, at once, through the head's parser (one call a block, not a byte: the
    # head's byte at a time took about 70 us a byte, while the bus carries a byte every 10 us).
    try:
      uart, rx = self.uart, self.rx_buffer
      waiting = uart.any()
      while waiting:
        count = uart.readinto(rx, min(waiting, len(rx)))
        if count:
          self.packet.feed(rx, count)
          self.controlTable[CONTROL_BAD_CHECKSUMS] = self.packet.bad_checksums & 255
        waiting = uart.any()
    except Exception as ex:
      print('Exception on packet read: {} (resetting packet state)'.format(ex))
      self.packet.reset_state()
    if self.gc_timer.check() and not self.gc_due:
      self.gc_due = True
      self.gc_overdue_timer.reset()
    if self.gc_due and self.gc_overdue_timer.check():
      self.collect_garbage()


class PowerBoard:
  def __init__(self):
    self.poweringUpState = State(self.enteringPoweringUpState, self.handlePoweringUpState, None)
    self.poweredUpWaitingState = State(self.enteringPoweredUpWaitingState, self.handlePoweredUpWaitingState, None)
    self.poweredUpState = State(self.enteringPoweredUpState, self.handlePoweredUpState, None)
    self.poweringDownState = State(self.enteringPoweringDownState, self.handlePoweringDownState, None)
    self.shutdownState = State(self.enterShutdownState, self.handleShutdownState, None)
    self.powerStateMachine = FiniteStateMachine(self.poweringUpState)
    self.gatePin = pyb.Pin(pyb.Pin('D5'), pyb.Pin.OUT_PP)
    self.gatePin.value(0)
    self.statPin = pyb.Pin(pyb.Pin('D6'), pyb.Pin.IN)
    # The power button's second pole connects 3.3 V to SWITCH_PIN, which is Feather D9 (power-r2
    # schematic). Nothing else pulls it down, so it needs the internal pull-down; pressed reads 1.
    # (This used to read Pin.cpu.A13, which isn't on the Feather header, and set D9 to pull up.)
    self.switchPin = pyb.Pin(POWER_SWITCH_PIN, pyb.Pin.IN, pyb.Pin.PULL_DOWN)
    self.gpioA4Pin = pyb.Pin(pyb.Pin('A0'), pyb.Pin.IN, pyb.Pin.PULL_UP)
    self.gpioA5Pin = pyb.Pin(pyb.Pin('A1'), pyb.Pin.IN, pyb.Pin.PULL_UP)
    self.gpioA6Pin = pyb.Pin(pyb.Pin('A2'), pyb.Pin.IN, pyb.Pin.PULL_UP)
    self.gpioA7Pin = pyb.Pin(pyb.Pin('A3'), pyb.Pin.IN, pyb.Pin.PULL_UP)
    self.lastPowerStatus = None
    self.powerStatus = 'battery' if self.statPin.value() else 'wall'
    self.sensor_timer = Metro(100)
    self.device = BioloidDevice(self)
    ledPin = pyb.Pin(pyb.Pin('D8'), pyb.Pin.OUT_PP)
    self.np = neopixel.NeoPixel(ledPin, 1)

  def update(self):
    if self.sensor_timer.check():
      self.powerStatus = 'battery' if self.statPin.value() else 'wall'
      if not self.powerStatus == self.lastPowerStatus:
        if self.lastPowerStatus is None:
          print('On {} power'.format(self.powerStatus))
        else:
          print('Switched from {} power to {} power'.format(self.lastPowerStatus, self.powerStatus))
        self.lastPowerStatus = self.powerStatus
      self.device.controlTable[CONTROL_PLUGGED_IN] = 1 if self.powerStatus == 'wall' else 0
      self.device.controlTable[CONTROL_USER_SWITCH] = self.switchPin.value()
      self.device.controlTable[CONTROL_GPIO_A4] = self.gpioA4Pin.value()
      self.device.controlTable[CONTROL_GPIO_A5] = self.gpioA5Pin.value()
      self.device.controlTable[CONTROL_GPIO_A6] = self.gpioA6Pin.value()
      self.device.controlTable[CONTROL_GPIO_A7] = self.gpioA7Pin.value()

  def enteringPoweringUpState(self):
    print("Entering powering up waiting state")
    self.ledTime = pyb.millis()
    self.pulseWidth = 0
    self.np[0] = (0, 0, 0)
    self.np.write()

  def handlePoweringUpState(self):
    if pyb.elapsed_millis(self.ledTime) >= 5:
      self.ledTime = pyb.millis()
      self.pulseWidth += 1
      self.np[0] = (self.pulseWidth, 0, 0)
      self.np.write()
    if self.powerStateMachine.getCurrentStateMillis() > 500:
      print("Powered up")
      self.gatePin.value(1)
      self.np[0] = (0, 0, 0)
      self.np.write()
      self.powerStateMachine.transitionTo(self.poweredUpWaitingState)

  def enteringPoweredUpWaitingState(self):
    print("Entering powered up waiting state")

  def handlePoweredUpWaitingState(self):
    if not self.switchPin.value():
      pyb.delay(100)  # give us a bit of debounce
      self.powerStateMachine.transitionTo(self.poweredUpState)

  def enteringPoweredUpState(self):
    print("Entering powered up state")
    self.heartbeat = HeartbeatLED(self.np)
    self.heartbeat.set(100, 900)

  def handlePoweredUpState(self):
    self.heartbeat.color = heartbeat_color(self.powerStatus == 'wall',
                                           self.device.controlTable[CONTROL_LED] == 1)
    self.heartbeat.update()
    if self.switchPin.value():
      self.powerStateMachine.transitionTo(self.poweringDownState)

  def enteringPoweringDownState(self):
    print("Entering powering down state")
    self.ledTime = pyb.millis()
    self.pulseWidth = 100
    self.np[0] = (self.pulseWidth, 0, 0)
    self.np.write()

  def handlePoweringDownState(self):
    if not self.switchPin.value():
      self.np[0] = (0, 0, 0)
      self.np.write()
      self.powerStateMachine.transitionTo(self.poweredUpState)
    if pyb.elapsed_millis(self.ledTime) >= 10:
      self.ledTime = pyb.millis()
      self.pulseWidth = max(self.pulseWidth - 1, 0)
      self.np[0] = (self.pulseWidth, 0, 0)
      self.np.write()
    if self.powerStateMachine.getCurrentStateMillis() > 1000:
      self.gatePin.value(0)  # change to zero once code is fully running
      self.np[0] = (0, 0, 0)
      self.np.write()
      self.powerStateMachine.transitionTo(self.shutdownState)

  def enterShutdownState(self):
    # (This used to call self.timer.deinit(), but there is no timer: the AttributeError
    # sent it to the crash handler, which turned the gate back on.)
    self.heartbeat.shutdown()
    self.buttonReleased = False
    print("Entering shutdown state")

  def handleShutdownState(self):
    # Power normally dies when the button is let go. If we are still running after that
    # (USB or wall keeping the board alive), a new press powers back up.
    if not self.switchPin.value():
      self.buttonReleased = True
    elif self.buttonReleased:
      self.powerStateMachine.transitionTo(self.poweringUpState)

  def isShuttingDown(self):
    state = self.powerStateMachine.currentState
    return state is self.poweringDownState or state is self.shutdownState

  def run(self):
    while True:
      self.powerStateMachine.update()
      self.update()
      self.device.update()


#=============================================

print("BIOLOID_POWER")

def crashed(power):
  # Keep Roz powered (so the Pi isn't cut off mid-run), unless the crash came while
  # powering down. Blink purple, and still let a 1 second button hold power off.
  gate = pyb.Pin(pyb.Pin('D5'), pyb.Pin.OUT_PP)
  shuttingDown = power is not None and power.isShuttingDown()
  gate.value(0 if shuttingDown else 1)
  button = pyb.Pin(POWER_SWITCH_PIN, pyb.Pin.IN, pyb.Pin.PULL_DOWN)
  np = neopixel.NeoPixel(pyb.Pin(pyb.Pin('D8'), pyb.Pin.OUT_PP), 1)
  released = False
  pressedAt = None
  ticks = 0
  while True:
    if not button.value():
      released = True
      pressedAt = None
    elif released:
      if pressedAt is None:
        pressedAt = pyb.millis()
      elif pyb.elapsed_millis(pressedAt) > 1000:
        gate.value(0)
    np[0] = (25, 0, 50) if ticks % 50 < 5 else (0, 0, 0)
    np.write()
    ticks += 1
    pyb.delay(10)


power = None
try:
  power = PowerBoard()
  power.run()
except Exception as e:
  with open('traceback.log', 'a') as f:
    sys.print_exception(e, f)
  sys.print_exception(e)
  crashed(power)
