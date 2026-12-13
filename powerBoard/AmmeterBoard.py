#
# This is a MicroPython file, meant to run on a custom ARM-based board.
#

import machine
import pyb
import stm
import struct
import logging
import json
from Packet import *

# Constants needed for viper bit-banged SPI

CS_MASK = const(1 << 13)
CLK_MASK = const(1 << 12)
DATA_MASK = const(1 << 14)

# The switch pin is the controller for the SIP32411 digital
# switch chip, which allows the device voltage to be read by
# the internal A/D converter (connected to the voltage pin)

SWITCH_PIN_NAME = 'C6'
VOLTAGE_PIN_NAME = 'C5'

# VOLTAGE_FACTOR is derived by the internal A/D resolution, 
# the chip voltage, and a factor of 2 to compensate for the
# resistor divider.

VOLTAGE_FACTOR = 3.3 * 2.0 / 4096.0

# SPI pin names

CS_PIN_NAME = 'B12'
CLK_PIN_NAME = 'B13'
DATA_IN_PIN_NAME = 'B14'

# LED pin names

GREEN_LED_NUMBER = 1
YELLOW_LED_NUMBER = 2
ORANGE_LED_NUMBER = 3


@micropython.viper
def data_in() -> int:
  SPI_IDR = ptr32(stm.GPIOB + stm.GPIO_IDR)
  data = int(SPI_IDR[0]) & int(DATA_MASK)
  return 1 if int(data) > 0 else 0

@micropython.viper
def do_spi_conversion() -> int:
  SPI_BSRR = ptr16(stm.GPIOB + stm.GPIO_BSRR)
  SPI_BSRR[0] = CLK_MASK  # clock_high()
  pyb.udelay(10)
  SPI_BSRR[1] = CS_MASK  # cs_low()
  # Skip the first 4 bits
  for index in range(4):
    SPI_BSRR[1] = CLK_MASK  # clock_low()
    pyb.udelay(0)
    SPI_BSRR[0] = CLK_MASK  # clock_high()
    pyb.udelay(0)
  value = 0
  # Grab the next 16 bits
  for index in range(16):
    SPI_BSRR[1] = CLK_MASK  # clock_low()
    pyb.udelay(0)
    value <<= 1
    value |= int(data_in())
    SPI_BSRR[0] = CLK_MASK  # clock_high()
    pyb.udelay(0)
  # Skip the last 4 bits
  for index in range(4):
    SPI_BSRR[1] = CLK_MASK  # clock_low()
    pyb.udelay(0)
    SPI_BSRR[0] = CLK_MASK  # clock_high()
    pyb.udelay(0)
  SPI_BSRR[0] = CS_MASK  # cs_high()
  return value


class Sample:
  def __init__(self):
    self.current = 0.0
    self.voltage = 0.0

  def as_buffer(self):
    return struct.pack('ff', self.current, self.voltage)


class Ammeter:
  def __init__(self):
    self.vcp = pyb.USB_VCP()
    # self.vcp.setinterrupt(-1)  # disable control-c interrupt
    self.green = pyb.LED(GREEN_LED_NUMBER)
    self.yellow = pyb.LED(YELLOW_LED_NUMBER)
    self.orange = pyb.LED(ORANGE_LED_NUMBER)
    self.running = True
    self.packet = Packet()  # Packet(log)
    self.packet.register_callback(self.packet_received)
    self.cs_pin = pyb.Pin('B13', pyb.Pin.OUT)
    self.clk_pin = pyb.Pin('B12', pyb.Pin.OUT)
    self.data_pin = pyb.Pin('B14', pyb.Pin.IN)
    self.switch_pin = pyb.Pin(SWITCH_PIN_NAME, pyb.Pin.OUT)
    voltage_pin = pyb.Pin(VOLTAGE_PIN_NAME)
    self.voltage_adc = pyb.ADC(voltage_pin)
    self.read_calibration()

  def read_calibration(self):
    with open('calibration.json') as fp:
      c = json.load(fp)
    self.calibration_offset = c["calibration"]["offset"]
    self.calibration_factor = c["calibration"]["factor"]

  def send_packet(self, packet_bytes):
    # log.info('sending packet with {} bytes'.format(len(packet_bytes)))
    self.vcp.write(packet_bytes)

  def correct(self, adc_value):
    """Correct the values we're getting from the A/D to be mA."""
    adc_value = max(adc_value - self.calibration_offset, 0)
    current = adc_value / self.calibration_factor
    return current

  def get_device_voltage(self):
    self.switch_pin.high()
    pyb.delay(5)
    value = self.voltage_adc.read()
    self.switch_pin.low()
    return value * VOLTAGE_FACTOR

  def get_current_sample(self):
    sample = Sample()
    total = 0.0
    for index in range(10):
      state = machine.disable_irq()
      total += do_spi_conversion()
      machine.enable_irq(state)
    current = total / 10.0
    sample.current = self.correct(current)
    sample.voltage = self.get_device_voltage()
    log.info('current: {} voltage: {}'.format(sample.current, sample.voltage))
    return sample

  def handle_oneshot(self, timer):
    self.yellow.off()
    self.orange.off()
    timer.deinit()
    timer.callback(None)

  def packet_received(self, received_packet):
    if received_packet.command == PACKET_CMD_GET_SAMPLE:
      # log.info('got PACKET_CMD_GET_SAMPLE packet')
      self.yellow.on()
      #oneshot_timer = pyb.Timer(1)
      #oneshot_timer.init(freq=4)
      #oneshot_timer.callback(self.handle_oneshot)
      sample = self.get_current_sample()
      sample_buffer = sample.as_buffer()
      sample_size = len(sample_buffer)
      packet_buffer = bytearray([255, 255, 1, sample_size + 2, PACKET_CMD_SEND_SAMPLE])
      packet_buffer.extend(sample_buffer)
      crc = 0
      for byte in packet_buffer[2:]:
        crc += byte
      crc %= 256
      crc ^= 255
      packet_buffer.append(crc)
      self.send_packet(packet_buffer)
      self.yellow.off()

  def flash(self, timer):
    self.green.toggle()

  def setup_heartbeat(self):
    self.heartbeat = pyb.Timer(4)
    self.heartbeat.init(freq=4)
    self.heartbeat.callback(self.flash)

  def run(self):
    # self.setup_heartbeat()
    self.green.on()
    pyb.delay(500)
    self.green.off()
    while self.running:
      response = self.vcp.read()
      if response is not None:
        self.packet.process_bytes(response)


class LogHandler(logging.Handler):
  def emit(self, record):
    d = record.__dict__
    log_uart.write('\n{}:{}:{}'.format(d['name'], d['levelname'], d['message']))

log_uart = pyb.UART(1, 115200)
logging.basicConfig(level=logging.INFO)
log = logging.getLogger('BOARD')
log.addHandler(LogHandler())
log.info('Ammeter Board')

# print('Ammeter Board')
ammeter = Ammeter()
ammeter.run()

# print('Done')
