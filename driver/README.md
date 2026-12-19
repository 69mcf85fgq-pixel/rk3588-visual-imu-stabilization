# Direct I²C and Linux IIO experiment

This path was exercised independently of the G431. The sensor board was sold as an MPU6050 but reported WHO_AM_I = 0x70. Treat that unit as MPU6500-compatible when interpreting the result.

The [kernel module](k8c_mpu6050.c) records a timestamp in the interrupt path. The threaded handler reads 14 bytes through regmap and queues the sensor scan in an IIO buffer. The reference board captured 1,000 samples at approximately 100.13 Hz. This is a driver sampling result, not the frequency of the CAN stream.

## Inspect or build

On a Linux target with the matching prepared kernel build tree:

```bash
cd driver
make -C "/lib/modules/$(uname -r)/build" M="$PWD" modules
```

The target must provide I²C, IIO buffer, regmap and GPIO interrupt support. The original K8C Linux 6.1 scripts use the lab's prepared kernel tree under the sibling CAN build directory. That tree is not bundled. The [overlay template](mpu6050-overlay.dts.in) needs the actual board's I²C bus, GPIO mapping and interrupt polarity. Do not load it unchanged or bind two drivers to the same device.

Review [the reader](read_iio.py) and [sample statistics](stats.py) separately. The module retains its GPL-2.0 SPDX declaration.
