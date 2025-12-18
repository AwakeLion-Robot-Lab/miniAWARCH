<div align="center">

<img src="assets/logo.svg" alt="Logo" width="600">

*面向资源受限 Linux 开发板的实时机器人控制框架*

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-RISC--V%20C906-green.svg)](https://wiki.sipeed.com/hardware/zh/lichee/RV_Nano/1_intro.html)
[![Kernel](https://img.shields.io/badge/Kernel-PREEMPT__RT-orange.svg)](https://wiki.linuxfoundation.org/realtime/start)

[English](../README.md) | 简体中文

</div>

---

## 开发前提
请**务必**看[开发设置手册](./DEV_SETUP.zh_CN.md)，请**务必**看[开发设置手册](./DEV_SETUP.zh_CN.md)，请**务必**看[开发设置手册](./DEV_SETUP.zh_CN.md)，重要的事情说三遍！

## 概述

miniAWARCH 是一个专为资源受限 Linux 开发板设计的轻量级实时机器人控制框架。基于 Linux PREEMPT_RT 实现软实时性能，在单一低成本 RISC-V 平台上实现精确的电机控制、传感器融合和 AI 推理。

### 主要特性

- **实时控制**：PREEMPT_RT 内核 + SCHED_FIFO 调度（50-150μs 延迟）
- **异构处理**：RT 节点处理时间敏感任务，NRT 节点处理计算密集任务
- **零拷贝 IPC**：无锁 SPSC 队列 + POSIX SHM + Seqlock 同步机制
- **AI 集成**：通过 MaixCDK 使用 NPU 加速目标检测
- **现代 C++20**：简洁、类型安全的代码，使用 Xmake 构建系统
- **远程监控**：Zenoh-Pico 网络通信 + WebSocket 支持 PlotJuggler 可视化
- **异步日志**：集成 [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger)

---

## 系统架构

整体框架如下所示：

![架构图](assets/miniAWARCH-main_framework_zh-CN.png)

### 通信流程

通过下图可以快速了解框架内部的数据流向：

![数据流图](assets/miniAWARCH-dataflow_zh-CN.png)

---

## 硬件要求

| 组件       | 规格                         |
| ---------- | ---------------------------- |
| **开发板** | LicheeRV Nano (SG2002 SoC)   |
| **CPU**    | C906 @ 1GHz (RISC-V 64GCV)   |
| **NPU**    | 1 TOPS INT8                  |
| **内存**   | 256MB DDR3                   |
| **IMU**    | ICM45686 (SPI 接口)          |
| **舵机**   | PWM 333Hz，脉宽 500-2500μs   |
| **摄像头** | MIPI CSI (OV5640 或兼容型号) |

## 软件要求

- Linux 内核 5.10+ 并打上**PREEMPT_RT**实时补丁
- Xmake >= 2.9.8
- GCC >= 13（支持 C++20）
- nanopb (Protobuf)
- Zenoh-Pico 1.7+

---

## 路线图

未来我们将专注于在 Linux 核心和 RTOS 核心双核架构下实现极致性能：

![路线图](assets/miniAWARCH-roadmap_zh-CN.png)

| 阶段       | 状态     | 描述                         |
| ---------- | -------- | ---------------------------- |
| **阶段 1** | ✅ 当前   | 纯 Linux + PREEMPT_RT        |
| **阶段 2** | 🔜 计划中 | Linux + FreeRTOS（双核异构） |
| **阶段 3** | 💭 远期   | 双核架构全面优化             |

---

## 依赖库

| 库                                                                          | 用途            |
| --------------------------------------------------------------------------- | --------------- |
| [Zenoh-Pico](https://github.com/eclipse-zenoh/zenoh-pico)                   | 网络通信        |
| [nanopb](https://github.com/nanopb/nanopb)                                  | Protobuf 序列化 |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | 异步日志        |
| [MaixCDK](https://github.com/sipeed/MaixCDK)                                | NPU 推理        |

---

## 贡献

欢迎贡献代码！请先阅读 [CONTRIBUTING.md](../CONTRIBUTING.md)。

---

## 致谢

- [Sipeed](https://sipeed.com/) - LicheeRV Nano 的出色性能表现
- [PREEMPT_RT](https://wiki.linuxfoundation.org/realtime/start)
- [Eclipse Zenoh](https://zenoh.io/)
- [醒狮机器人实验室](https://github.com/AwakeLion-Robot-Lab)