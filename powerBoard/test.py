
import pyb
from pyb import UART
from pyb import Pin


trigger = Pin('A7', Pin.OUT_PP)
trigger.value(0)
port = UART(1, 1000000)
pyb.delay(100)

print('Write test')
trigger.value(1)
port.write(bytearray('ABCDEFG'))
trigger.value(0)

