# RK3588 camera and IMU stabilization

[![Host checks](https://github.com/69mcf85fgq-pixel/rk3588-visual-imu-stabilization/actions/workflows/ci.yml/badge.svg)](https://github.com/69mcf85fgq-pixel/rk3588-visual-imu-stabilization/actions/workflows/ci.yml)

Estimate horizontal camera shake using sparse optical flow and a time-aligned gyroscope. The experiment targets a specific failure mode: feature tracks disappear as the camera pans across a plain wall. Gyro assistance is gated so stale samples cannot steer the output indefinitely.

[Pairing logic](src/dual_probe.py) · [Optical flow](src/flow.hpp) · [Stabilizer](src/stabilizer.py) · [Evaluation](docs/evaluation.md) · [Linux IIO driver](driver/README.md)

```mermaid
flowchart LR
  Video[USB camera] --> Frames[V4L2 timestamps] --> Pair[Host time pairing]
  Sensor[MPU6050] --> MCU[STM32G431] --> CAN[CAN samples] --> Pair
  Frames --> Flow[Forward-backward LK]
  Pair --> Align[Gyro calibration]
  Flow --> Motion[Horizontal correction]
  Align --> Motion
  Motion --> Display[GTK preview]
  Pair --> Bag[ROS 2 / MCAP]
```

The live stabilization path uses **one IMU connected to the STM32**. The Linux IIO driver in this repository is a separate direct-I²C experiment. It does not supply the measurements reported for stabilization.

## Build on Linux

Clone the projects side by side using these local names. The test suite imports the pose estimator from the CAN repository. The capture build reuses the event camera's V4L2 and frame pool sources without linking RKNN.

```bash
mkdir -p camera-lab && cd camera-lab
git clone https://github.com/69mcf85fgq-pixel/stm32g431-can-bootloader.git k8c-g431-can
git clone https://github.com/69mcf85fgq-pixel/rk3588-event-camera.git smart-camera-v2
git clone https://github.com/69mcf85fgq-pixel/rk3588-visual-imu-stabilization.git k8c-imu-iio
cd k8c-imu-iio
sudo apt-get install build-essential pkg-config python3 libopencv-dev libgdk-pixbuf-2.0-dev libjpeg-dev
bash run.sh test
bash run.sh build
```

These two commands run algorithm checks and build the capture helper and renderer. They do not open USB devices or require ROS.

## Reference hardware

The bench uses ARM64 Ubuntu on a KICKPI K8C, a 720p USB MJPEG webcam and an MPU6050 rigidly attached to the camera. The G431 sends samples over Classical CAN. Build the sibling host client with `bash ../k8c-g431-can/host/build.sh` after installing libusb. Install the GTK 3 Python bindings, Cairo and GdkPixbuf on the board. ROS modes also require ROS 2 Jazzy and MCAP support.

| Command | Purpose |
| --- | --- |
| `bash run.sh probe 8 720` | Check sample pairing on real hardware for eight seconds |
| `bash run.sh live` | Start the GTK preview with the camera held still for calibration |
| `bash run.sh ros-live` | Enable the ROS integration |
| `bash run.sh eis-report /path/to/bag` | Evaluate a compatible local recording |

The launcher checks a specific webcam by-id pattern. Adapt it to the device you actually own before using live mode. Operator messages remain in Chinese. Private recordings and board-specific binaries are excluded. The fixed historical regression mode needs the original bags.

## A bounded result

On one 12-second replay, horizontal residual RMS changed from **8.101 px to 5.390 px** on 229 jointly scorable windows. Separate holdout recordings did not trigger gyro takeover. They cannot establish the effect of fallback in a new low-texture scene. See the [measurement notes](docs/evaluation.md) for coverage and timing.

This is horizontal digital stabilization. It does not estimate a full six-degree-of-freedom trajectory or undo exposure blur.

## Related projects

- [RK3588 event recorder](https://github.com/69mcf85fgq-pixel/rk3588-event-camera)
- [STM32G431 CAN bootloader](https://github.com/69mcf85fgq-pixel/stm32g431-can-bootloader)
