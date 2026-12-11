# AeroTelem — Embedded C++17 Telemetry & Betaflight MSP Drone Driver

Lightweight real-time telemetry driver and serial communication stack written in **C++17** (POSIX Linux), tested live over USB/UART directly against an **STM32 Betaflight FPV Flight Controller** (`/dev/ttyACM0`).

## Architecture & Implemented Modules

* **POSIX Linux Serial Driver (`include/serial_port.hpp`, `src/serial_port.cpp`)**:
  * RAII C++ wrapper around Linux `<termios.h>`, `<fcntl.h>`, and `<unistd.h>` (`open`, `read`, `write`, `close`).
  * Configured in raw binary mode (`115200` baud, `8N1`, `cfmakeraw`, 200 ms read timeout via `VMIN`/`VTIME`).
* **Betaflight MSP v1 Protocol (`include/msp.hpp`, `src/msp.cpp`)**:
  * Request builder (`$M<`) for `MSP_ATTITUDE` (ID `108`) and 12-byte response decoder (`$M>`).
  * Little-Endian signed 16-bit extraction (Roll/Pitch in decidegrees, Yaw in degrees) with XOR payload checksum verification.
* **Live FPV Drone Telemetry Monitor (`src/drone_live.cpp`)**:
  * Real-time 20 Hz acquisition loop communicating directly with an STM32 flight controller over `/dev/ttyACM0` (handling partial USB serial reads).
  * Dual-axis Roll/Pitch smoothing via `MovingAverageFilter` and live `CRITICAL ANGLE` safety alerting ($> \pm 45^\circ$).
* **Custom Binary Telemetry & Concurrency Stack (`include/telemetry.hpp`, `src/telemetry.cpp`)**:
  * **Binary Frame Protocol (`encode_frame` / `decode_frame`)**: 8-byte framed protocol (`0xAA 0x55`) with XOR checksum.
  * **Byte-Stream State Machine (`FrameParser`)**: Non-blocking byte-by-byte parser (`WAIT_HEADER_1` $\rightarrow$ `WAIT_HEADER_2` $\rightarrow$ `READ_PAYLOAD`) resilient to serial noise.
  * **Real-Time Filtering (`MovingAverageFilter`)**: Configurable `std::deque<int16_t>` sliding-window filter with 32-bit signed accumulation (`int32_t`) to prevent overflow.
  * **Flight Safety & Multi-Threading (`TelemetryDriver`, `ThreadSafeTelemetry`)**: Prioritized flight diagnostics (`CRITICAL_ANGLE`, `LOW_BATTERY`, `NOMINAL`) with RAII `std::mutex` / `std::lock_guard` thread synchronization.

## Build & Run (Linux / WSL2)

```bash
mkdir -p build && cd build
cmake ..
make
```

### 1. Run Unit Test Suite (Protocol, State Machine, Filter, Safety & Multi-Threading)
```bash
./aerotelem_node
```

### 2. Run Live Telemetry Monitor on an STM32 Betaflight Flight Controller
```bash
./drone_live
```
Example real-time output captured directly from an STM32 FPV flight controller over `/dev/ttyACM0`:
```text
Roll:   -0.7 deg | Pitch:    3.0 deg | Yaw:  29 deg
Roll:  -31.4 deg | Pitch:  -14.0 deg | Yaw:  18 deg
Roll:  -55.0 deg | Pitch:  -41.7 deg | Yaw: 352 deg  [ALERT: CRITICAL ANGLE!]
```

## Next Steps (Roadmap)
* Wrap the live MSP / serial acquisition thread into a **ROS 2 Jazzy** publisher node (`/telemetry/attitude`, `/telemetry/safety`).
