
import pyb
from vl53l1x import *
from machine import I2C

DEFAULT_ADDRESS = 0x29
FRONT_ADDRESS = 0x30
FRONT_LEFT_ADDRESS = 0x31
FRONT_RIGHT_ADDRESS = 0x32
LEFT_ADDRESS = 0x33
RIGHT_ADDRESS = 0x34

shutdown_left_pin = pyb.Pin(pyb.Pin.cpu.A7, pyb.Pin.OUT_PP)
shutdown_front_left_pin = pyb.Pin(pyb.Pin.cpu.A6, pyb.Pin.OUT_PP)
shutdown_front_right_pin = pyb.Pin(pyb.Pin.cpu.A5, pyb.Pin.OUT_PP)
shutdown_right_pin = pyb.Pin(pyb.Pin.cpu.A4, pyb.Pin.OUT_PP)

shutdown_left_pin.value(0)
shutdown_front_left_pin.value(0)
shutdown_front_right_pin.value(0)
shutdown_right_pin.value(0)

# Only the center sensor should remain on now

i2c = I2C(2, I2C.MASTER)

# The following line is due to a bug in micropython - the SDA line is coming up 
# with alt function = 4 instead of 9 like it should be
pyb.Pin('B3', mode=pyb.Pin.AF_OD, af=9)
pyb.delay(200)

print('Changing front to {}'.format(FRONT_ADDRESS))
front_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
pyb.delay(100)
front_lidar.change_id(FRONT_ADDRESS)
pyb.delay(100)

print('Changing front left to {}'.format(FRONT_LEFT_ADDRESS))
shutdown_front_left_pin.value(1)
pyb.delay(100)
front_left_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
pyb.delay(100)
front_left_lidar.change_id(FRONT_LEFT_ADDRESS)
pyb.delay(100)

print('Changing front right to {}'.format(FRONT_RIGHT_ADDRESS))
shutdown_front_right_pin.value(1)
pyb.delay(100)
front_right_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
pyb.delay(100)
front_right_lidar.change_id(FRONT_RIGHT_ADDRESS)
pyb.delay(100)

print('Changing left to {}'.format(LEFT_ADDRESS))
shutdown_left_pin.value(1)
pyb.delay(100)
left_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
pyb.delay(100)
left_lidar.change_id(LEFT_ADDRESS)
pyb.delay(100)

print('Changing right to {}'.format(RIGHT_ADDRESS))
shutdown_right_pin.value(1)
pyb.delay(100)
right_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
pyb.delay(100)
right_lidar.change_id(RIGHT_ADDRESS)
pyb.delay(100)

while True:
  front = front_lidar.read()
  left = left_lidar.read()
  right = right_lidar.read()
  front_left = front_left_lidar.read()
  front_right = front_right_lidar.read()
  print('F: {} FL: {} FR: {} L: {} R: {}'.format(front, front_left, front_right, left, right))
  pyb.delay(100)
