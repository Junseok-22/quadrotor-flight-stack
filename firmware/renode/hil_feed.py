# Loaded by hil.resc into Renode's monitor: one call per simulation step sets the emulated
# sensors to the simulator's values, so the firmware's own SPI and I2C drivers read them.
#   feed(gx, gy, gz, ax, ay, az, p, t)
#     gyro [deg/s] and accelerometer [g] in the IMU's axes (= body FLU on this board),
#     pressure [hPa] and temperature [degC] for the barometer (and the IMU's thermometer).
# One monitor command per step instead of nine property sets: ~0.8 ms each.
from System import Decimal

_imu = monitor.Machine['sysbus.spi1.spi1Cs.imu']
_uart = monitor.Machine['sysbus.usart3']
_baro = monitor.Machine['sysbus.i2c1.baro']


def feed(gx, gy, gz, ax, ay, az, p, t):
    _imu.DefaultAngularRateX = Decimal(gx)
    _imu.DefaultAngularRateY = Decimal(gy)
    _imu.DefaultAngularRateZ = Decimal(gz)
    _imu.DefaultAccelerationX = Decimal(ax)
    _imu.DefaultAccelerationY = Decimal(ay)
    _imu.DefaultAccelerationZ = Decimal(az)
    _imu.Temperature = Decimal(t)
    _baro.Pressure = Decimal(p)
    _baro.Temperature = Decimal(t)


def rx(hexbytes):
    """Bytes for the firmware's bridge UART (USART3), queued while the emulation is paused,
    so they are all in the UART before the step's virtual time runs. (Through the socket
    terminal, bytes arriving while a step already runs enter at host-thread timing, and a
    few are lost.)"""
    for b in bytearray.fromhex(hexbytes):
        _uart.WriteChar(b)
