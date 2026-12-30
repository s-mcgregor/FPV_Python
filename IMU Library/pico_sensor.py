"""Run in RAM on an isolated MicroPython Pico. Never save as main.py.
Only I2C1 GP26 SDA / GP27 SCL and MPU6050 address 0x68 are accessed.
Ctrl-C stops streaming. No resets, flash writes, or other GPIO access.
"""
from machine import Pin, I2C
import utime, ujson, struct

bus = I2C(1, sda=Pin(26), scl=Pin(27), freq=100000)
address = 0x68
if bus.readfrom_mem(address, 0x75, 1)[0] != 0x68:
    raise RuntimeError('MPU6050 identity not detected at 0x68')
bus.writeto_mem(address, 0x6B, b'\x01')
bus.writeto_mem(address, 0x1B, b'\x00')  # +/-250 degrees/s
bus.writeto_mem(address, 0x1C, b'\x00')  # +/-2g
utime.sleep_ms(100)
start = utime.ticks_ms()
while True:
    data = struct.unpack('>hhhhhhh', bus.readfrom_mem(address, 0x3B, 14))
    print(ujson.dumps({'type': 'imu', 'ms': utime.ticks_diff(utime.ticks_ms(), start),
                      'accel': [v / 16384 for v in data[:3]],
                      'gyro': [v / 131 for v in data[4:]]}))
    utime.sleep_ms(20)
