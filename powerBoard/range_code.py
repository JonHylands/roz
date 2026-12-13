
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


  def initializeRangeSensors(self):
    shutdown_left_pin = pyb.Pin(pyb.Pin.cpu.A7, pyb.Pin.OUT_PP)
    shutdown_front_left_pin = pyb.Pin(pyb.Pin.cpu.A6, pyb.Pin.OUT_PP)
    shutdown_front_right_pin = pyb.Pin(pyb.Pin.cpu.A5, pyb.Pin.OUT_PP)
    shutdown_right_pin = pyb.Pin(pyb.Pin.cpu.A4, pyb.Pin.OUT_PP)

    shutdown_left_pin.value(0)
    shutdown_front_left_pin.value(0)
    shutdown_front_right_pin.value(0)
    shutdown_right_pin.value(0)

    # Only the center sensor should remain on now

    self.i2c = I2C(2, I2C.MASTER)

    # The following line is due to a bug in micropython - the SDA line is coming up 
    # with alt function = 4 instead of 9 like it should be
    pyb.Pin('B3', mode=pyb.Pin.AF_OD, af=9)
    pyb.delay(200)

    self.front_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
    pyb.delay(100)
    self.front_lidar.change_id(FRONT_ADDRESS)
    pyb.delay(100)

    shutdown_front_left_pin.value(1)
    pyb.delay(100)
    self.front_left_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
    pyb.delay(100)
    self.front_left_lidar.change_id(FRONT_LEFT_ADDRESS)
    pyb.delay(100)

    shutdown_front_right_pin.value(1)
    pyb.delay(100)
    self.front_right_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
    pyb.delay(100)
    self.front_right_lidar.change_id(FRONT_RIGHT_ADDRESS)
    pyb.delay(100)

    shutdown_left_pin.value(1)
    pyb.delay(100)
    self.left_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
    pyb.delay(100)
    self.left_lidar.change_id(LEFT_ADDRESS)
    pyb.delay(100)

    shutdown_right_pin.value(1)
    pyb.delay(100)
    self.right_lidar = VL53L1X(i2c, address=DEFAULT_ADDRESS)
    pyb.delay(100)
    self.right_lidar.change_id(RIGHT_ADDRESS)
    pyb.delay(100)
    self.lastRangeReadTime = pyb.millis()

  def updateSensors(self):
    if pyb.elapsed_millis(self.lastRangeReadTime) < 100:
      return
    self.frontRange = self.front_lidar.read()
    self.frontLeftRange = self.front_left_lidar.read()
    self.frontRightRange = self.front_right_lidar.read()
    self.leftRange = self.left_lidar.read()
    self.rightRange = self.right_lidar.read()
    self.lastRangeReadTime = pyb.millis()

  def update(self):
    self.updateSensors()
    self.controlTable[CONTROL_FRONT_RANGE_LOW] = self.frontRange & 255
    self.controlTable[CONTROL_FRONT_RANGE_HIGH] = self.frontRange << 8
    self.controlTable[CONTROL_FRONT_LEFT_RANGE_LOW] = self.frontLeftRange & 255
    self.controlTable[CONTROL_FRONT_LEFT_RANGE_HIGH] = self.frontLeftRange << 8
    self.controlTable[CONTROL_FRONT_RIGHT_RANGE_LOW] = self.frontRightRange & 255
    self.controlTable[CONTROL_FRONT_RIGHT_RANGE_HIGH] = self.frontRightRange << 8
    self.controlTable[CONTROL_LEFT_RANGE_LOW] = self.leftRange & 255
    self.controlTable[CONTROL_LEFT_RANGE_HIGH] = self.leftRange << 8
    self.controlTable[CONTROL_RIGHT_RANGE_LOW] = self.rightRange & 255
    self.controlTable[CONTROL_RIGHT_RANGE_HIGH] = self.rightRange << 8
