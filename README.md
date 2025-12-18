<div align="center">

<img src="docs/assets/logo.svg" alt="Logo" width="600">

*Real-time Robot Control Framework for constrainted Linux board*

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-RISC--V%20C906-green.svg)](https://wiki.sipeed.com/hardware/en/lichee/RV_Nano/1_intro.html)
[![Kernel](https://img.shields.io/badge/Kernel-PREEMPT__RT-orange.svg)](https://wiki.linuxfoundation.org/realtime/start)

English | [简体中文](./docs/README.zh_CN.md)

</div>

---

## Prerequisites for Devlopment
please refer [dev setup guidance](./docs/DEV_SETUP.md) to build your own developing environment, this is **quite essential**!

## Overview

miniAWARCH is a lightweight, real-time robot control framework designed for the constrainted Linux board. It leverages Linux PREEMPT_RT for soft real-time performance, enabling precise motor control, sensor fusion, and AI inference on a single low-cost RISC-V platform.

### Key Features

- **Real-Time Control**: PREEMPT_RT kernel with SCHED_FIFO scheduling (50-150μs latency).
- **Heterogeneous Processing**: RT nodes for time-critical tasks, NRT nodes for computation-heavy tasks.
- **Zero-Copy IPC**: Lock-free SPSC queues + POSIX SHM with Seqlock synchronization.
- **AI Integration**: NPU acceleration via MaixCDK for object detection.
- **Modern C++20**: Clean, type-safe codebase with Xmake build system
- **Remote Monitoring**:  Zenoh-Pico networking + WebSocket for PlotJuggler visualization.
- **Async Logging**: Integration with [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger).

---

## Architecture

main framework is like:
![Architecture](docs/assets/miniAWARCH-main_framework.png)

### Communication Flow

you can quickly figure out how data flows inside this framework:
![Data Flow](docs/assets/miniAWARCH-dataflow.png)

---

## Hardware Requirements

| Component  | Specification                   |
| ---------- | ------------------------------- |
| **Board**  | LicheeRV Nano (SG2002 SoC)      |
| **CPU**    | C906 @ 1GHz (RISC-V 64GCV)      |
| **NPU**    | 1 TOPS INT8                     |
| **RAM**    | 256MB DDR3                      |
| **IMU**    | ICM45686 (SPI)                  |
| **Servo**  | PWM 333Hz, 500-2500μs pulse     |
| **Camera** | MIPI CSI (OV5640 or compatible) |

## Software Requirements

- Linux Kernel 5.10+ with **PREEMPT_RT** patch
- Xmake >= 2.9.8
- GCC >= 13 (C++20 support)
- nanopb (Protobuf)
- Zenoh-Pico 1.7+

---

## Roadmap

in the future, we will focus on extreme performance within inside dual core, which are Linux core and RTOS core:
![Roadmap](docs/assets/miniAWARCH-roadmap.png)

| Phase       | Status    | Description                    |
| ----------- | --------- | ------------------------------ |
| **Phase 1** | ✅ Current | Pure Linux + PREEMPT_RT        |
| **Phase 2** | 🔜 Planned | Linux + FreeRTOS (Dual Core)   |
| **Phase 3** | 💭 Future  | Totally enhanced for dual core |

---

## Dependencies

| Library                                                                     | Purpose                |
| --------------------------------------------------------------------------- | ---------------------- |
| [Zenoh-Pico](https://github.com/eclipse-zenoh/zenoh-pico)                   | Network communication  |
| [nanopb](https://github.com/nanopb/nanopb)                                  | Protobuf serialization |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Async logging          |
| [MaixCDK](https://github.com/sipeed/MaixCDK)                                | NPU inference          |

---

## Contributing

Contributions are welcome!  Please read [CONTRIBUTING.md](CONTRIBUTING.md) before submitting PRs.

---

## Acknowledgments

- [Sipeed](https://sipeed.com/) for specific performance of LicheeRV Nano
- [PREEMPT_RT](https://wiki.linuxfoundation.org/realtime/start)
- [Eclipse Zenoh](https://zenoh.io/)
- [AwakeLion Robot Lab](https://github.com/AwakeLion-Robot-Lab)
