<div align="center">

<img src="assets/logo.svg" alt="Logo" width="600">

*面向 LicheeRV Nano 的实时机器人控制框架*

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE) 
[![Platform](https://img.shields.io/badge/Platform-LicheeRV%20Nano%20(A53)-green.svg)](https://wiki.sipeed.com/hardware/zh/lichee/RV_Nano/1_intro.html)
[![Kernel](https://img.shields.io/badge/Kernel-PREEMPT__RT-orange.svg)](https://wiki.linuxfoundation.org/realtime/start)

[English](../README.md) | 简体中文

</div>

---

## 开发前提
请务必阅读 [开发设置手册](./DEV_SETUP.zh_CN.md)！

## 概述

miniAWARCH 是一个专为 **LicheeRV Nano**（SG2002 SoC）设计的轻量级实时机器人控制框架。它在 Cortex-A53（arm64）核心上运行 Linux，通过 PREEMPT_RT 实现软实时性能。RISC-V C906 核心保留给 Phase 2 的 FreeRTOS 硬实时控制。

此框架支持精确的电机控制、传感器融合和板上视觉处理。

### 主要特性
- **实时控制**：PREEMPT_RT 内核 + SCHED_FIFO（50-150μs 延迟）
- **异构处理**：RT 节点处理时间敏感任务，NRT 处理计算密集任务；硬实时任务卸载到 C906 FreeRTOS（阶段 2）
- **SIMD 加速**：Eigen 矩阵运算（ESKF / 传感器融合）由 arm64 NEON 后端加速
- **零拷贝 IPC**：无锁 SPSC 队列 + POSIX SHM + Seqlock 同步
- **板上视觉**：通过 opencv-mobile（arm64 预编译）实现轻量级 OpenCV
- **现代 C++20**：使用 Xmake 构建系统
- **远程监控**：Zenoh-Pico + WebSocket 支持 PlotJuggler
- **异步日志**：集成 awakelion-logger

### 架构
Linux 运行在 Cortex-A53 核心上，C906 核心保留给 FreeRTOS（阶段 2）。

（架构图和数据流图见 `docs/assets/`）

### 路线图
| 阶段       | 状态     | 描述                                |
| ---------- | -------- | ----------------------------------- |
| **阶段 1** | ✅ 当前   | 纯 Linux + PREEMPT_RT（Cortex-A53） |
| **阶段 2** | 🔜 计划中 | Linux（A53）+ FreeRTOS（C906）双核  |
| **阶段 3** | 💭 远期   | 双核架构全面优化                    |

### 依赖库
- Zenoh-Pico（网络）
- nanopb（Protobuf）
- awakelion-logger（异步日志）
- opencv-mobile（视觉）

## 板卡重点说明
- **主要开发目标**：**LicheeRV Nano** 的 A53 Linux 路径（按您的指示）。
- RISC-V 路径（LicheeRV-Nano-Build）作为可选参考，但非主线。
- 通过搜索，未找到该板卡上成熟的机器人控制框架，miniAWARCH 将填补这一空白。

---

## 贡献
请先阅读 [CONTRIBUTING.md](../CONTRIBUTING.md)。

