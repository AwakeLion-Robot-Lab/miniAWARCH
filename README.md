<div align="center">

<img src="docs/assets/logo.svg" alt="Logo" width="600">

*Real-time Robot Control Framework for SG2002 / LicheeRV Nano boards*

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE) 
[![Platform](https://img.shields.io/badge/Platform-LicheeRV%20Nano%20(A53)-green.svg)](https://wiki.sipeed.com/hardware/zh/lichee/RV_Nano/1_intro.html)
[![Kernel](https://img.shields.io/badge/Kernel-PREEMPT__RT-orange.svg)](https://wiki.linuxfoundation.org/realtime/start)

English | [简体中文](./docs/README.zh_CN.md)

</div>

---

## Prerequisites for Development
Please refer to [dev setup guidance](./docs/DEV_SETUP.md) to build your own developing environment.

## Overview

miniAWARCH is a lightweight, real-time robot control framework designed for constrained Linux boards, specifically the **LicheeRV Nano** (SG2002 SoC). It runs Linux on the **Cortex-A53 (arm64)** core with **PREEMPT_RT** for soft real-time performance. The RISC-V C906 core is reserved for Phase 2 FreeRTOS-based hard real-time control.

This framework enables precise motor control, sensor fusion, and on-board vision on a single low-cost board.

### Key Features
- **Real-Time Control**: PREEMPT_RT kernel with SCHED_FIFO on Cortex-A53 (50-150μs latency).
- **Heterogeneous Processing**: RT nodes for time-critical tasks, NRT for heavy computation; hard RT offloaded to C906 FreeRTOS (Phase 2).
- **SIMD Acceleration**: Eigen matrix operations (ESKF / sensor fusion) with arm64 NEON backend.
- **Zero-Copy IPC**: Lock-free SPSC queues + POSIX SHM with Seqlock synchronization.
- **On-board Vision**: Lightweight OpenCV via opencv-mobile (arm64 prebuilt).
- **Modern C++20**: Type-safe codebase with Xmake build system.
- **Remote Monitoring**: Zenoh-Pico + WebSocket for PlotJuggler visualization.
- **Async Logging**: Integration with awakelion-logger.

### Architecture
Linux runs on Cortex-A53 core. C906 reserved for FreeRTOS (Phase 2).

(Architecture diagram and data flow images available in `docs/assets/`)

### Roadmap
| Phase       | Status    | Description                             |
| ----------- | --------- | --------------------------------------- |
| **Phase 1** | ✅ Current | Pure Linux + PREEMPT_RT (Cortex-A53)    |
| **Phase 2** | 🔜 Planned | Linux (A53) + FreeRTOS (C906) Dual Core |
| **Phase 3** | 💭 Future  | Enhanced dual-core                    |

### Dependencies
- Zenoh-Pico (network)
- nanopb (protobuf)
- awakelion-logger (async logging)
- opencv-mobile (vision)

## Notes on Board Focus
- **Primary focus**: Development on **LicheeRV Nano** using A53 Linux path (as requested).
- The RISC-V path (LicheeRV-Nano-Build) is supported but not the main development target at this stage.
- No existing mature robot control frameworks were found for this board via search — miniAWARCH fills this gap.

---

## Contributing
See [CONTRIBUTING.md](CONTRIBUTING.md).

