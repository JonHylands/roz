from pyb import Pin
from machine import I2C
f = Pin('B8', Pin.OUT_PP)
fl = Pin('B9', Pin.OUT_PP)
l = Pin('C3', Pin.OUT_PP)
fr = Pin('C6', Pin.OUT_PP)
r = Pin('C7', Pin.OUT_PP)
i2c = I2C(1)
print('I2C scan: ', i2c.scan())
for each in [('L:  ', l), ('FL: ', fl), ('F:  ', f), ('FR: ', fr), ('R:  ', r)]: print('{}{}'.format(each[0], each[1].value()))

