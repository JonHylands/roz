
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
#     Class RgbLED
#

class RgbLED:

  def __init__(self, redPin, greenPin, bluePin, timerNumber, redChannelNumber, greenChannelNumber, blueChannelNumber):
    self.timer = pyb.Timer(timerNumber, freq=1000)
    self.redChannel = timer.channel(redChannelNumber, pyb.Timer.PWM, pin=redPin, pulse_width_percent=0)
    self.greenChannel = timer.channel(greenChannelNumber, pyb.Timer.PWM, pin=greenPin, pulse_width_percent=0)
    self.blueChannel = timer.channel(blueChannelNumber, pyb.Timer.PWM, pin=bluePin, pulse_width_percent=0)

  def setRed(self, intensity):
    self.redChannel.pulse_width_percent(intensity)

  def setGreen(self, intensity):
    self.greenChannel.pulse_width_percent(intensity)

  def setBlue(self, intensity):
    self.blueChannel.pulse_width_percent(intensity)

  def set(self, redIntensity, greenIntensity, blueIntensity):
    self.setRed(redIntensity)
    self.setGreen(greenIntensity)
    self.setBlue(blueIntensity)

  def white(self):
    self.set(100, 100, 100)

  def off(self):
    self.set(0, 0, 0)

  def red(self):
    self.set(100, 0, 0)

  def green(self):
    self.set(0, 100, 0)

  def blue(self):
    self.set(0, 0, 100)

  def yellow(self):
    self.set(100, 100, 0)

  def orange(self):
    self.set(100, 50, 0)

  def cyan(self):
    self.set(0, 100, 100)

  def purple(self):
    self.set(50, 0, 100)

  def pink(self):
    self.set(100, 0, 100)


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
      self.cycleCount = True
    self.currentState.update()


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

CONTROL_TABLE_SIZE = 35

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


class BioloidDevice:
  def __init__(self, power_board):
    self.control_pin = pyb.Pin(POWER_BOARD_CONTROL_PIN, pyb.Pin.OUT_PP)
    self.port = UART_GPIO_Port(POWER_BOARD_UART, 1000000, self.control_pin, 256)
    self.uart = self.port.uart
    self.uart_first_buffer = bytearray(4)
    self.uart_last_buffer = bytearray(251)
    self.initControlTable()
    self.packet = Packet()
    self.packet.register_callback(self.packetReceived)
    self.powerBoard = power_board
    self.gc_timer = Metro(10000)
    # flush the UART
    while self.port.any():
      self.port.read_byte()

  def initControlTable(self):
    self.controlTable = [0] * CONTROL_TABLE_SIZE
    self.controlTable[CONTROL_MODEL_NUMBER_LOW] = 12
    self.controlTable[CONTROL_MODEL_NUMBER_HIGH] = 67
    self.controlTable[CONTROL_FIRMWARE_VERSION] = 1
    self.controlTable[CONTROL_ID] = POWER_BOARD_ID
    self.controlTable[CONTROL_BAUD_RATE] = 1
    self.controlTable[CONTROL_RETURN_DELAY_TIME] = 250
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
    start = packet.parameters[0]
    length = packet.parameters[1]
    if start < 0 or start + length > CONTROL_TABLE_SIZE:
      print('handleRead out of range: {}: {}'.format(start, length))
      return self.sendErrorResponse(packet, PACKET_ERROR_RANGE)
    # pyb.udelay(self.controlTable[CONTROL_RETURN_DELAY_TIME] * 2)
    response_buffer = bytearray([0xFF, 0xFF, POWER_BOARD_ID, length + 2, 0])
    crc = POWER_BOARD_ID + length + 2
    for index in range(start, start + length):
      byte = self.controlTable[index]
      response_buffer.append(byte)
      crc += byte
    response_buffer.append((crc & 255) ^ 255)
    self.port.write_packet(response_buffer)
    gc.collect()
    #print('Sent {} over serial port'.format(response_buffer))
    #print('{} handleRead {} bytes at {}'.format(POWER_BOARD_ID, length, start))

  def sendErrorResponse(self, packet, error):
    response_buffer = bytearray([0xFF, 0xFF, POWER_BOARD_ID, 2, error])
    crc = POWER_BOARD_ID + 2
    response_buffer.append((crc & 255) ^ 255)
    self.port.write_packet(response_buffer)

  def handleWrite(self, packet):
    # print('Got write')
    pass

  def update(self):
    while self.port.any():
      response = self.uart.readinto(self.uart_first_buffer, 4)
      if response is not None:
        self.packet.process_bytes(self.uart_first_buffer)
        if self.packet.length is None:
          while self.port.any():
            self.port.read_byte()
        else:
          response = self.uart.readinto(self.uart_last_buffer, self.packet.length)
          # sometimes the whole packet isn't there yet, so we need to read it in pieces
          if response is None:
            self.packet.reset_state()
            return
          if response < self.packet.length:
            mv = memoryview(self.uart_last_buffer)
            while response < self.packet.length:
              count = self.uart.readinto(mv[response:self.packet.length], self.packet.length - response)
              if count is not None:
                response += count
          if self.packet.id == POWER_BOARD_ID:
            self.packet.process_bytes(self.uart_last_buffer, response)
          else:
            # if it isn't our packet, we don't care about it, so just reset the packet parser
            self.packet.reset_state()
            # We're going to do a gc here as well, if its been long enough
            if self.gc_timer.check():
              gc.collect()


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
    self.userSwitchPin = pyb.Pin(pyb.Pin('D9'), pyb.Pin.IN, pyb.Pin.PULL_UP)
    self.gpioA4Pin = pyb.Pin(pyb.Pin('A0'), pyb.Pin.IN, pyb.Pin.PULL_UP)
    self.gpioA5Pin = pyb.Pin(pyb.Pin('A1'), pyb.Pin.IN, pyb.Pin.PULL_UP)
    self.gpioA6Pin = pyb.Pin(pyb.Pin('A2'), pyb.Pin.IN, pyb.Pin.PULL_UP)
    self.gpioA7Pin = pyb.Pin(pyb.Pin('A3'), pyb.Pin.IN, pyb.Pin.PULL_UP)
    self.lastPowerStatus = None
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
      self.device.controlTable[CONTROL_USER_SWITCH] = self.userSwitchPin.value()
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
    self.switchPin = pyb.Pin(pyb.Pin.cpu.A13, pyb.Pin.IN, pyb.Pin.PULL_DOWN)

  def handlePoweredUpWaitingState(self):
    if not self.switchPin.value():
      pyb.delay(100)  # give us a bit of debounce
      self.powerStateMachine.transitionTo(self.poweredUpState)

  def enteringPoweredUpState(self):
    print("Entering powered up state")
    self.heartbeat = HeartbeatLED(self.np)
    self.heartbeat.set(100, 900)

  def handlePoweredUpState(self):
    if self.powerStatus == 'wall':
      self.heartbeat.color = [0, 0, 50]
    else:
      self.heartbeat.color = [50, 0, 0]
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
      self.pulseWidth = 1
      self.np[0] = (self.pulseWidth, 0, 0)
      self.np.write()
    if self.powerStateMachine.getCurrentStateMillis() > 1000:
      self.gatePin.value(0)  # change to zero once code is fully running
      self.np[0] = (0, 0, 0)
      self.np.write()
      self.powerStateMachine.transitionTo(self.shutdownState)

  def enterShutdownState(self):
    self.timer.deinit()
    self.heartbeat.shutdown()
    print("Entering shutdown state")

  def handleShutdownState(self):
    pyb.delay(10)

  def run(self):
    while True:
      self.powerStateMachine.update()
      self.update()
      self.device.update()


#=============================================

print("BIOLOID_POWER")

power = PowerBoard()
try:
  power.run()
except Exception as e:
  with open('traceback.log', 'a') as f:
    sys.print_exception(e, f)
  sys.print_exception(e)
  power.gatePin.value(1)
  while True:
    pyb.delay(10)
