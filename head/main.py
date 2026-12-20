
import pyb
from stm_uart_port import UART_Port
from Packet import Packet
from machine import I2C
from vl53l1x import VL53L1X
from em7180 import EM7180_Master
from pmw3901 import *
import sys
import math
import struct
import gc
import os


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
#       Class NullLogger
#
# The board used to log to a file on its SD card. Each flushed SD write takes 11-29 ms, and the
# bus isn't serviced meanwhile, so the Pi's reads timed out (Dec 2026). Logging is off; to turn it
# back on, have HeadBoard.initialize_logging() create a real logger again.

class NullLogger:

  def debug(self, message):
    pass

  def info(self, message):
    pass

  def warning(self, message):
    pass

  def error(self, message):
    pass


#================================================
#
#       Class HeartbeatLED
#

class HeartbeatLED:

    def __init__(self, ledPin):
        self.led = ledPin
        self.led.value(0)
        self.timer = Metro(0)
        self.set(100, 900)

    def set(self, newOnInterval, newOffInterval):
        self.onInterval = newOnInterval
        self.offInterval = newOffInterval
        self.timer.setInterval(self.offInterval)
        self.ledState = 0
        self.led.value(0)

    def update(self):
        if self.timer.check():
            if self.ledState:
                self.ledState = 0
                self.led.value(0)
                if self.onInterval != self.offInterval:
                    self.timer.setInterval(self.offInterval)
            else:
                self.ledState = 1
                self.led.value(1)
                if self.onInterval != self.offInterval:
                    self.timer.setInterval(self.onInterval)

    def shutdown(self):
        self.led.value(0)
    

#================================================
#
#       Class State
#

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


#================================================
#
#       Class FiniteStateMachine
#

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
CONTROL_FRONT_RANGE_LOW = 26
CONTROL_FRONT_RANGE_HIGH = 27
CONTROL_FRONT_LEFT_RANGE_LOW = 28
CONTROL_FRONT_LEFT_RANGE_HIGH = 29
CONTROL_FRONT_RIGHT_RANGE_LOW = 30
CONTROL_FRONT_RIGHT_RANGE_HIGH = 31
CONTROL_LEFT_RANGE_LOW = 32
CONTROL_LEFT_RANGE_HIGH = 33
CONTROL_RIGHT_RANGE_LOW = 34
CONTROL_RIGHT_RANGE_HIGH = 35
CONTROL_IMU_PITCH_LOW = 36
CONTROL_IMU_PITCH_HIGH = 37
CONTROL_IMU_ROLL_LOW = 38
CONTROL_IMU_ROLL_HIGH = 39
CONTROL_IMU_YAW_LOW = 40
CONTROL_IMU_YAW_HIGH = 41
CONTROL_FLOW_X_LOW = 42
CONTROL_FLOW_X_HIGH = 43
CONTROL_FLOW_Y_LOW = 44
CONTROL_FLOW_Y_HIGH = 45
CONTROL_IMU_CALIBRATE = 46
# Flow quality (firmware version 2, 2026-12-20): the last read's SQUAL, counts of reads and of
# reads rejected for low SQUAL (each wraps at 256), and the last read's shutter (16 bits).
CONTROL_FLOW_SQUAL = 47
CONTROL_FLOW_READS = 48
CONTROL_FLOW_REJECTS = 49
CONTROL_FLOW_SHUTTER_LOW = 50
CONTROL_FLOW_SHUTTER_HIGH = 51
# Timing (firmware version 3, 2026-12-20): the longest the head went without servicing the bus
# since the Pi last read these, in 0.1 ms (16 bits), what it was doing (a TIMING_ step below), and
# a count of gaps over 10 ms, the Pi's old timeout (wraps at 256). Reading 52 resets the longest.
CONTROL_TIMING_MAX_GAP_LOW = 52
CONTROL_TIMING_MAX_GAP_HIGH = 53
CONTROL_TIMING_MAX_STEP = 54
CONTROL_TIMING_LONG_GAPS = 55
# Bus counts (firmware version 4): reads the head has answered, and packets it dropped for a bad
# checksum, each wrapping at 256. Across a lost reply, the answered count tells the Pi whether the
# head heard the request (it rose by 2) or not (by 1).
CONTROL_READS_ANSWERED = 56
CONTROL_BAD_CHECKSUMS = 57
# Range sensor regions of interest (firmware version 5, 2026-12-20, task 4): two bytes per sensor,
# in the range registers' order (front, front left, front right, left, right): the centre SPAD,
# then the size as the VL53L1X keeps it, (height - 1) << 4 | (width - 1). The Pi writes them; the
# head sets a changed one on its sensor before the sensor's next read, or puts the old one back in
# the table if the new one would not fit on the 16 x 16 SPAD array. At start-up every sensor has
# the whole array, 16 x 16 at 199, as before.
CONTROL_ROI = 58
ROI_SENSOR_COUNT = 5
ROI_DEFAULT_CENTRE = 199
ROI_DEFAULT_SIZE = 0xFF

CONTROL_TABLE_SIZE = 68

# What the head was doing during a gap in servicing the bus.
TIMING_LOOP = 0          # the main loop's own work (the heartbeat LED)
TIMING_FRONT = 1         # the range sensors, one at a time
TIMING_FRONT_LEFT = 2
TIMING_FRONT_RIGHT = 3
TIMING_LEFT = 4
TIMING_RIGHT = 5
TIMING_FLOW = 6
TIMING_IMU = 7
TIMING_TABLE = 8         # filling the control table
TIMING_BUS = 9           # handling the bus itself: parsing packets and answering
TIMING_GC = 10           # garbage collection
TIMING_ROI = 11          # setting a range sensor's region of interest
TIMING_LONG_GAP_US = 10000


def roi_fits(centre, size):
  """Does a region of interest fit on the VL53L1X's 16 x 16 SPAD array, at least 4 x 4? centre is
  the SPAD up and right of the region's middle, numbered as in vl53l1x.py set_roi's table (128-255
  the upper 8 rows, 0-127 the lower 8); size is (height - 1) << 4 | (width - 1)."""
  width = (size & 15) + 1
  height = (size >> 4) + 1
  if width < 4 or height < 4 or not 0 <= centre <= 255:
    return False
  if centre >= 128:
    column, row = (centre - 128) // 8, (centre - 128) % 8          # row 0 is the table's top row
  else:
    column, row = (127 - centre) // 8, 8 + (127 - centre) % 8
  left = column - width // 2
  top = row - (height - 1) // 2
  return left >= 0 and left + width <= 16 and top >= 0 and top + height <= 16

PACKET_ERROR_RESERVED = 0x80         # Reserved - set to zero
PACKET_ERROR_INSTRUCTION = 0x40      # Undefined instruction
PACKET_ERROR_OVERLOAD = 0x20         # Max torque can't control applied load
PACKET_ERROR_CHECKSUM = 0x10         # Checksum of instruction packet incorrect
PACKET_ERROR_RANGE = 0x08            # Instruction is out of range
PACKET_ERROR_OVERHEATING = 0x04      # Internal temperature is too high
PACKET_ERROR_ANGLE_LIMIT = 0x02      # Goal position is outside of limit range
PACKET_ERROR_INPUT_VOLTAGE = 0x01    # Input voltage out of range
PACKET_ERROR_NONE = 0x00             # No Error

HEAD_BOARD_ID = 131

HEAD_BOARD_UART = 3


class BioloidDevice:
  def __init__(self, head_board):
    self.port = UART_Port(HEAD_BOARD_UART, 1000000, 1000)
    self.uart = self.port.uart
    self.uart_first_buffer = bytearray(4)
    self.uart_last_buffer = bytearray(251)
    self.rx_buffer = bytearray(1000)
    self.initControlTable()
    self.packet = Packet()
    self.packet.register_callback(self.packetReceived)
    self.head_board = head_board
    # Collect garbage every 200 ms, right after answering a read: a collection takes about 5 ms,
    # and the Pi's next read is about 18 ms away. Collected at any moment, it delays a reply by as
    # much. Once a second was not enough (2026-12-20): with 67 KB of the heap live and about 1 KB
    # allocated a cycle, the heap filled first and MicroPython collected at a moment of its own,
    # mid-sensor-read. With no reads for 300 ms after one is due, collect anyway.
    self.gc_timer = Metro(200)
    self.gc_due = False
    self.gc_overdue_timer = Metro(300)
    # Timing: how long since the bus was last serviced, and what the head was doing meanwhile.
    self.step = TIMING_LOOP
    self.last_service = pyb.micros()
    self.max_gap_us = 0
    self.max_gap_step = TIMING_LOOP
    self.long_gaps = 0
    self.reads_answered = 0
    self.gc_us = 0
    # flush the UART
    while self.port.any():
      self.port.read_byte()
    #self.trigger_1 = pyb.Pin('C2', pyb.Pin.OUT_PP)
    #self.trigger_2 = pyb.Pin('A6', pyb.Pin.OUT_PP)
    #self.trigger_3 = pyb.Pin('A7', pyb.Pin.OUT_PP)
    #self.trigger_1.value(0)
    #self.trigger_2.value(0)
    #self.trigger_3.value(0)

  def initControlTable(self):
    self.controlTable = [0] * CONTROL_TABLE_SIZE
    self.controlTable[CONTROL_MODEL_NUMBER_LOW] = 13
    self.controlTable[CONTROL_MODEL_NUMBER_HIGH] = 67
    self.controlTable[CONTROL_FIRMWARE_VERSION] = 5   # 2: flow quality (47-51); 3: timing (52-55); 4: fast parser; 5: ROI (58-67)
    self.controlTable[CONTROL_ID] = HEAD_BOARD_ID
    self.controlTable[CONTROL_BAUD_RATE] = 1
    self.controlTable[CONTROL_RETURN_DELAY_TIME] = 0
    self.controlTable[CONTROL_STATUS_RETURN_LEVEL] = 2
    self.controlTable[CONTROL_IMU_CALIBRATE] = 0
    for index in range(ROI_SENSOR_COUNT):
      self.controlTable[CONTROL_ROI + 2 * index] = ROI_DEFAULT_CENTRE
      self.controlTable[CONTROL_ROI + 2 * index + 1] = ROI_DEFAULT_SIZE

  def packetReceived(self, receivedPacket):
    # print('got packet for {}'.format(receivedPacket.id))
    if receivedPacket.id == HEAD_BOARD_ID:
      if receivedPacket.command == BIOLOID_CMD_PING:
        self.handlePing(receivedPacket)
      elif receivedPacket.command == BIOLOID_CMD_READ:
        self.handleRead(receivedPacket)
      elif receivedPacket.command == BIOLOID_CMD_WRITE:
        self.handleWrite(receivedPacket)
      elif receivedPacket.command == BIOLOID_CMD_RESET:
        self.doReset(receivedPacket)

  def handlePing(self, packet):
    # print('Got ping')
    # pyb.udelay(self.controlTable[CONTROL_RETURN_DELAY_TIME] * 2)
    response_buffer = bytearray([0xFF, 0xFF, HEAD_BOARD_ID, 0x02, 0, ((HEAD_BOARD_ID + 2) ^ 255)])
    self.port.write_packet(response_buffer)
    self.head_board.logger.info('BIOLOID_HEAD - Got ping')

  def handleRead(self, packet):
    # self.head_board.logger.info('BIOLOID_HEAD - Got read')
    start = packet.parameters[0]
    length = packet.parameters[1]
    if start < 0 or start + length > CONTROL_TABLE_SIZE:
      self.head_board.logger.error('handleRead out of range: {}: {}'.format(start, length))
      return self.sendErrorResponse(packet, PACKET_ERROR_RANGE)
    # pyb.udelay(self.controlTable[CONTROL_RETURN_DELAY_TIME] * 2)
    self.reads_answered = (self.reads_answered + 1) & 255
    self.controlTable[CONTROL_READS_ANSWERED] = self.reads_answered
    response_buffer = bytearray([0xFF, 0xFF, HEAD_BOARD_ID, length + 2, 0])
    crc = HEAD_BOARD_ID + length + 2
    for index in range(start, start + length):
      byte = self.controlTable[index]
      response_buffer.append(byte)
      crc += byte
    response_buffer.append((crc & 255) ^ 255)
    self.port.write_packet(response_buffer)
    # print('{} handleRead {} bytes at {}'.format(HEAD_BOARD_ID, length, start))
    if start <= CONTROL_TIMING_MAX_GAP_LOW < start + length:
      self.max_gap_us = 0
      self.store_timing()
    if self.gc_due:
      self.collect_garbage()

  def collect_garbage(self):
    start = pyb.micros()
    gc.collect()
    self.gc_due = False
    spent = pyb.elapsed_micros(start)
    self.gc_us += spent  # not counted as bus handling
    self.note_gap(spent, TIMING_GC)

  def note_gap(self, gap_us, step):
    if gap_us > TIMING_LONG_GAP_US:
      self.long_gaps = (self.long_gaps + 1) & 255
    if gap_us > self.max_gap_us:
      self.max_gap_us = gap_us
      self.max_gap_step = step
      self.store_timing()

  def store_timing(self):
    tenths = min(self.max_gap_us // 100, 65535)
    self.controlTable[CONTROL_TIMING_MAX_GAP_LOW] = tenths & 255
    self.controlTable[CONTROL_TIMING_MAX_GAP_HIGH] = tenths >> 8
    self.controlTable[CONTROL_TIMING_MAX_STEP] = self.max_gap_step
    self.controlTable[CONTROL_TIMING_LONG_GAPS] = self.long_gaps

  def begin(self, step):
    """What the head does next, until it services the bus again (for the timing registers)."""
    self.step = step

  def sendErrorResponse(self, packet, error):
    response_buffer = bytearray([0xFF, 0xFF, HEAD_BOARD_ID, 2, error])
    crc = HEAD_BOARD_ID + 2 + error
    response_buffer.append((crc & 255) ^ 255)
    self.port.write_packet(response_buffer)

  def handleWrite(self, packet):
    # self.head_board.logger.info('BIOLOID_HEAD - Got write')
    # WRITE parameters are [address, data...]; there is no length byte.
    start = packet.parameters[0]
    length = packet.parameter_count - 1
    if start < 0 or length < 1 or start + length > CONTROL_TABLE_SIZE:
      self.head_board.logger.error('handleWrite out of range: {}: {}'.format(start, length))
      return self.sendErrorResponse(packet, PACKET_ERROR_RANGE)
    # pyb.udelay(self.controlTable[CONTROL_RETURN_DELAY_TIME] * 2)
    response_buffer = bytearray([0xFF, 0xFF, HEAD_BOARD_ID, 2, 0])
    crc = HEAD_BOARD_ID + 2
    response_buffer.append((crc & 255) ^ 255)
    for offset in range(length):
      self.controlTable[start + offset] = packet.parameters[1 + offset]
    self.port.write_packet(response_buffer)
    # print('{} handleWrite {} bytes at {}'.format(HEAD_BOARD_ID, length, start))

  def update(self):
    start = pyb.micros()
    self.gc_us = 0
    self.note_gap(pyb.elapsed_micros(self.last_service), self.step)
    try:
      # Everything waiting at once (the buffer is the UART's own size), so no byte waits on a call.
      uart, rx = self.uart, self.rx_buffer
      waiting = uart.any()
      while waiting:
        count = uart.readinto(rx, min(waiting, len(rx)))
        if count:
          self.packet.feed(rx, count)
          self.controlTable[CONTROL_BAD_CHECKSUMS] = self.packet.bad_checksums & 255
        waiting = uart.any()
    except Exception as ex:
      self.head_board.logger.warning('Exception on packet read: {} (resetting packet state)'.format(ex))
      self.packet.reset_state()
    if self.gc_timer.check() and not self.gc_due:
      self.gc_due = True
      self.gc_overdue_timer.reset()
    if self.gc_due and self.gc_overdue_timer.check():
      self.collect_garbage()
    self.note_gap(pyb.elapsed_micros(start) - self.gc_us, TIMING_BUS)
    self.step = TIMING_LOOP
    self.last_service = pyb.micros()


HEAD_SHUTDOWN_LEFT = pyb.Pin.cpu.C3
HEAD_SHUTDOWN_FRONT_LEFT = pyb.Pin.cpu.B9
HEAD_SHUTDOWN_FRONT = pyb.Pin.cpu.B8
HEAD_SHUTDOWN_FRONT_RIGHT = pyb.Pin.cpu.C6
HEAD_SHUTDOWN_RIGHT = pyb.Pin.cpu.C7

HEAD_IMU_INT = pyb.Pin.cpu.C4
HEAD_SPI_CS = pyb.Pin('C5', pyb.Pin.OUT_PP)
HEAD_SPI_BUS = 2
HEAD_I2C_BUS = 1

HEAD_RANGE_DEFAULT_ADDRESS = 0x29
HEAD_RANGE_FRONT_ADDRESS = 0x30
HEAD_RANGE_FRONT_LEFT_ADDRESS = 0x31
HEAD_RANGE_FRONT_RIGHT_ADDRESS = 0x32
HEAD_RANGE_LEFT_ADDRESS = 0x33
HEAD_RANGE_RIGHT_ADDRESS = 0x34

# Reported in a range register when the sensor marks its reading invalid (range status not 0):
# usually nothing within range (short mode reaches about 1.3 m). The raw distance is then 0 or a
# random far value, so it is not passed on. The Pi treats this as "nothing there".
RANGE_NO_TARGET = 0xFFFF

HEAD_IMU_MAG_RATE = 100  # Hz
HEAD_IMU_ACCEL_RATE = 200  # Hz
HEAD_IMU_GYRO_RATE = 200  # Hz
HEAD_IMU_BARO_RATE = 50  # Hz
HEAD_IMU_Q_RATE_DIVISOR = 3  # 1/3 gyro rate


class HeadBoard:
  def __init__(self):
    self.pitch = 0
    self.roll = 0
    self.yaw = 0
    self.flow_x = 0
    self.flow_y = 0
    self.flow_timeout_count = 0
    self.check_flow = True
    self.flow_reads = 0     # burst reads, and those rejected for low SQUAL: both wrap at 256
    self.flow_rejects = 0
    self.initialize_logging()
    self.logger.info('Roz Head - Initializing')
    self.device = BioloidDevice(self)
    self.range_timer = Metro(50)
    self.mem_timer = Metro(100)
    self.i2c = I2C(HEAD_I2C_BUS)
    self.initializeRangeSensors()
    self.initializeImuSensor()
    self.initializeFlowSensor()
    self.logger.info('Sensors Initialized')
    redPin = pyb.Pin(pyb.Pin.cpu.C1, pyb.Pin.OUT_PP)
    self.heartbeat = HeartbeatLED(redPin)
    self.led_override = False  # True while the LED register (25) is non-zero
    self.word_buffer = bytearray(2)
    self.updateSensors()  # call it once
    self.logger.info('Roz Head - Initialized')

  def initialize_logging(self):
    self.logger = NullLogger()

  def update(self):
    led_requested = self.device.controlTable[CONTROL_LED] != 0
    if led_requested != self.led_override:
      self.led_override = led_requested
      if led_requested:
        self.heartbeat.led.value(1)
      else:
        self.heartbeat.set(100, 900)  # back to the heartbeat, starting with the LED off
    if not self.led_override:
      self.heartbeat.update()
    if self.range_timer.check():
      self.applyRoi()
      self.updateSensors()
      self.device.begin(TIMING_TABLE)
      self.updateControlTable()
    #if self.mem_timer.check():
      #print('Free memory: {}'.format(gc.mem_free()))

  def run(self):
    while True:
      self.device.update()
      self.update()

  def print_sensors(self):
    self.logger.info('PITCH: {} ROLL: {} YAW: {} L: {} FL: {} F: {} FR: {} R: {} X,Y: {},{}'.format(round(self.pitch), round(self.roll),
                                                                              round(self.yaw), self.leftRange,
                                                                              self.frontLeftRange, self.frontRange,
                                                                              self.frontRightRange, self.rightRange,
                                                                              self.flow_x, self.flow_y))

  def updateControlTable(self):
    # self.logger.debug('#updateControlTable')
    self.device.controlTable[CONTROL_FRONT_RANGE_LOW] = self.frontRange & 255
    self.device.controlTable[CONTROL_FRONT_RANGE_HIGH] = self.frontRange >> 8
    self.device.controlTable[CONTROL_FRONT_LEFT_RANGE_LOW] = self.frontLeftRange & 255
    self.device.controlTable[CONTROL_FRONT_LEFT_RANGE_HIGH] = self.frontLeftRange >> 8
    self.device.controlTable[CONTROL_FRONT_RIGHT_RANGE_LOW] = self.frontRightRange & 255
    self.device.controlTable[CONTROL_FRONT_RIGHT_RANGE_HIGH] = self.frontRightRange >> 8
    self.device.controlTable[CONTROL_LEFT_RANGE_LOW] = self.leftRange & 255
    self.device.controlTable[CONTROL_LEFT_RANGE_HIGH] = self.leftRange >> 8
    self.device.controlTable[CONTROL_RIGHT_RANGE_LOW] = self.rightRange & 255
    self.device.controlTable[CONTROL_RIGHT_RANGE_HIGH] = self.rightRange >> 8
    # Because all the following values can be negative, we'll use struct to pack them
    struct.pack_into('h', self.word_buffer, 0, int(round(self.pitch)))
    self.device.controlTable[CONTROL_IMU_PITCH_LOW] = self.word_buffer[0]
    self.device.controlTable[CONTROL_IMU_PITCH_HIGH] = self.word_buffer[1]
    struct.pack_into('h', self.word_buffer, 0, int(round(self.roll)))
    self.device.controlTable[CONTROL_IMU_ROLL_LOW] = self.word_buffer[0]
    self.device.controlTable[CONTROL_IMU_ROLL_HIGH] = self.word_buffer[1]
    struct.pack_into('h', self.word_buffer, 0, int(round(self.yaw)))
    self.device.controlTable[CONTROL_IMU_YAW_LOW] = self.word_buffer[0]
    self.device.controlTable[CONTROL_IMU_YAW_HIGH] = self.word_buffer[1]
    struct.pack_into('h', self.word_buffer, 0, int(self.flow_x))
    self.device.controlTable[CONTROL_FLOW_X_LOW] = self.word_buffer[0]
    self.device.controlTable[CONTROL_FLOW_X_HIGH] = self.word_buffer[1]
    struct.pack_into('h', self.word_buffer, 0, int(self.flow_y))
    self.device.controlTable[CONTROL_FLOW_Y_LOW] = self.word_buffer[0]
    self.device.controlTable[CONTROL_FLOW_Y_HIGH] = self.word_buffer[1]
    self.device.controlTable[CONTROL_FLOW_SQUAL] = self.flow.squal & 255
    self.device.controlTable[CONTROL_FLOW_READS] = self.flow_reads
    self.device.controlTable[CONTROL_FLOW_REJECTS] = self.flow_rejects
    self.device.controlTable[CONTROL_FLOW_SHUTTER_LOW] = self.flow.shutter & 255
    self.device.controlTable[CONTROL_FLOW_SHUTTER_HIGH] = (self.flow.shutter >> 8) & 255

  def applyRoi(self):
    """Set any region of interest the Pi has changed (registers 58-67) on its sensor. One that would
    not fit on the array, or that the sensor did not take, goes back to the old one in the table."""
    table = self.device.controlTable
    for index in range(ROI_SENSOR_COUNT):
      address = CONTROL_ROI + 2 * index
      centre, size = table[address], table[address + 1]
      wanted = (centre << 8) | size
      if wanted == self.applied_roi[index]:
        continue
      ok = roi_fits(centre, size)
      if ok:
        self.device.begin(TIMING_ROI)
        try:
          self.range_sensors[index].set_roi_centre_and_size(centre, size)
        except Exception as ex:
          self.logger.error('Setting ROI {} on range sensor {}: {}'.format(wanted, index, ex))
          ok = False
        self.device.update()
      if ok:
        self.applied_roi[index] = wanted
      else:
        table[address] = self.applied_roi[index] >> 8
        table[address + 1] = self.applied_roi[index] & 255

  def initializeRangeSensors(self):
    shutdown_left_pin = pyb.Pin(HEAD_SHUTDOWN_LEFT, pyb.Pin.OUT_PP)
    shutdown_front_left_pin = pyb.Pin(HEAD_SHUTDOWN_FRONT_LEFT, pyb.Pin.OUT_PP)
    shutdown_front_pin = pyb.Pin(HEAD_SHUTDOWN_FRONT, pyb.Pin.OUT_PP)
    shutdown_front_right_pin = pyb.Pin(HEAD_SHUTDOWN_FRONT_RIGHT, pyb.Pin.OUT_PP)
    shutdown_right_pin = pyb.Pin(HEAD_SHUTDOWN_RIGHT, pyb.Pin.OUT_PP)
    # Shut down all the sensors
    shutdown_left_pin.value(0)
    shutdown_front_left_pin.value(0)
    shutdown_front_right_pin.value(0)
    shutdown_right_pin.value(0)
    shutdown_front_pin.value(0)
    pyb.delay(100)

    shutdown_front_pin.value(1)
    pyb.delay(50)
    self.front_lidar = VL53L1X(address=HEAD_RANGE_DEFAULT_ADDRESS, i2c_driver=self.i2c)
    self.front_lidar.sensor_init()
    pyb.delay(10)
    self.front_lidar.set_i2c_address(HEAD_RANGE_FRONT_ADDRESS)
    pyb.delay(10)
    shutdown_front_left_pin.value(1)
    pyb.delay(10)
    self.front_left_lidar = VL53L1X(address=HEAD_RANGE_DEFAULT_ADDRESS, i2c_driver=self.i2c)
    self.front_left_lidar.sensor_init()
    pyb.delay(10)
    self.front_left_lidar.set_i2c_address(HEAD_RANGE_FRONT_LEFT_ADDRESS)
    pyb.delay(10)
    shutdown_front_right_pin.value(1)
    pyb.delay(10)
    self.front_right_lidar = VL53L1X(address=HEAD_RANGE_DEFAULT_ADDRESS, i2c_driver=self.i2c)
    self.front_right_lidar.sensor_init()
    pyb.delay(10)
    self.front_right_lidar.set_i2c_address(HEAD_RANGE_FRONT_RIGHT_ADDRESS)
    pyb.delay(10)
    shutdown_left_pin.value(1)
    pyb.delay(10)
    self.left_lidar = VL53L1X(address=HEAD_RANGE_DEFAULT_ADDRESS, i2c_driver=self.i2c)
    self.left_lidar.sensor_init()
    pyb.delay(10)
    self.left_lidar.set_i2c_address(HEAD_RANGE_LEFT_ADDRESS)
    pyb.delay(10)
    shutdown_right_pin.value(1)
    pyb.delay(10)
    self.right_lidar = VL53L1X(address=HEAD_RANGE_DEFAULT_ADDRESS, i2c_driver=self.i2c)
    self.right_lidar.sensor_init()
    pyb.delay(10)
    self.right_lidar.set_i2c_address(HEAD_RANGE_RIGHT_ADDRESS)
    pyb.delay(10)
    # In the range registers' order, for the ROI registers.
    self.range_sensors = [self.front_lidar, self.front_left_lidar, self.front_right_lidar, self.left_lidar, self.right_lidar]
    self.applied_roi = [(ROI_DEFAULT_CENTRE << 8) | ROI_DEFAULT_SIZE] * ROI_SENSOR_COUNT
    for lidar in self.range_sensors:
      lidar.set_distance_mode(1)
      lidar.set_inter_measurement_in_ms(20)
      lidar.set_timing_budget_in_ms(15)
      lidar.start_ranging()

  def initializeImuSensor(self):
    self.em7180 = EM7180_Master(HEAD_IMU_MAG_RATE, HEAD_IMU_ACCEL_RATE, HEAD_IMU_GYRO_RATE, 
                                HEAD_IMU_BARO_RATE, HEAD_IMU_Q_RATE_DIVISOR)
    if not self.em7180.begin(HEAD_I2C_BUS):
        self.logger.error('IMU initialization failed {}'.format(self.em7180.getErrorString()))
        self.em7180 = None

  def initializeFlowSensor(self):
    self.flow = PMW3901(spi_port=HEAD_SPI_BUS, spi_cs_gpio=HEAD_SPI_CS)

  def readRange(self, lidar):
    # The distance only if the sensor says it is valid (status, then distance, as in ST's examples).
    if lidar.get_range_status() != 0:
      return RANGE_NO_TARGET
    return lidar.get_distance()

  def updateSensors(self):
    # self.logger.debug('#updateSensors')
    # Service the bus between each sensor read, so a request never waits for the whole update.
    device = self.device
    device.begin(TIMING_FRONT)
    self.frontRange = self.readRange(self.front_lidar)
    device.update()
    device.begin(TIMING_FRONT_LEFT)
    self.frontLeftRange = self.readRange(self.front_left_lidar)
    device.update()
    device.begin(TIMING_FRONT_RIGHT)
    self.frontRightRange = self.readRange(self.front_right_lidar)
    device.update()
    device.begin(TIMING_LEFT)
    self.leftRange = self.readRange(self.left_lidar)
    device.update()
    device.begin(TIMING_RIGHT)
    self.rightRange = self.readRange(self.right_lidar)
    device.update()
    device.begin(TIMING_FLOW)
    if self.check_flow:
      # One read, no waiting: a low-quality reading is just skipped. (get_motion(100) used to
      # retry for up to 100 ms, blocking the bus.) Give up on the sensor if it keeps failing.
      try:
        motion = self.flow.get_motion_once()
        self.flow_reads = (self.flow_reads + 1) & 255
        if motion is not None:
          self.flow_x += motion[0]
          self.flow_y += motion[1]
        else:
          self.flow_rejects = (self.flow_rejects + 1) & 255
        self.flow_timeout_count = 0
      except Exception as ex:
        self.flow_timeout_count += 1
        if self.flow_timeout_count > 20:
          self.check_flow = False
        self.logger.error('Flow sensor error: {}'.format(ex))
      self.device.update()
    device.begin(TIMING_IMU)
    if self.em7180 is not None:
      self.em7180.checkEventStatus()
      if self.em7180.gotError():
        self.logger.error('IMU ERROR: {}'.format(self.em7180.getErrorString()))
      else:
        if (self.em7180.gotQuaternion()):
          qw, qx, qy, qz = self.em7180.readQuaternion()
          self.roll = math.atan2(2.0 * (qw * qx + qy * qz), qw * qw - qx * qx - qy * qy + qz * qz)
          self.pitch = -math.asin(2.0 * (qx * qz - qw * qy))
          self.yaw = math.atan2(2.0 * (qx * qy + qw * qz), qw * qw + qx * qx - qy * qy - qz * qz)   
          self.pitch *= 180.0 / math.pi
          self.roll *= 180.0 / math.pi
          self.yaw *= 180.0 / math.pi 
          self.yaw -= 9.65 # Declination at Kitchener, Ontario is -9.65 degrees on 2019-02-21
          if self.yaw < 0:
            self.yaw += 360.0  # Ensure yaw stays between 0 and 360
        else:
          self.logger.error('IMU - no quaternion')
    else:
      self.logger.error('IMU not initialized')
    device.update()


#=============================================


head = HeadBoard()
head.logger.info("BIOLOID_HEAD")
try:
  head.run()
except Exception as e:
  head.logger.error('BIOLOID_HEAD Exception: {}'.format(e))
  log_file = open('exception.log', 'w')
  sys.print_exception(e, log_file)
  log_file.close()
