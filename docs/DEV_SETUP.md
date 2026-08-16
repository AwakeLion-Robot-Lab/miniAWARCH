# Development Environment Setup

*For LicheeRV Nano (SG2002 SoC) — Linux on the Cortex-A53 core (primary focus)*

## 1. Introduction

The LicheeRV Nano is a mini development board based on the **SG2002 SoC**. It has heterogeneous cores:

| Core         | ISA                        | Freq.  | Role in miniAWARCH                                          |
| :----------- | :------------------------- | :----- | :---------------------------------------------------------- |
| **Cortex-A53** | ARMv8-A (arm64)          | 1 GHz  | **Primary development target** — Linux core — runs miniAWARCH with PREEMPT_RT |
| **C906**     | RISC-V (RV64GCV + XThead)  | 1 GHz  | Reserved for Phase 2 FreeRTOS hard real-time control       |
| **C906L**    | RISC-V                     | 700 MHz| low-power / auxiliary core                                  |

> **IMPORTANT**: We are focusing on **A53 Linux development** (as per current task). The RISC-V path is secondary.

## 2. Hardware Specifications

![sg2002-arch](./assets/sg2002_arch.jpg)

| Feature     | Description                                                            |
| :---------- | :--------------------------------------------------------------------- |
| **SoC**     | SG2002 (Cortex-A53 @ 1GHz + C906 @ 1GHz + C906L)                       |
| **Memory**  | 256MB DDR3                                                             |
| **NPU**     | 1 TOPS @ INT8                                                          |
| **Network** | Built-in WiFi / Ethernet (variant dependent)                           |

## STEP 1: Build & Flash the A53 System Image

The A53 image is built from the **LicheeRV-Nano-Build** BSP (supports `sg2002_licheea53nano_sd` target). 

```bash
git clone --recursive https://github.com/sipeed/LicheeRV-Nano-Build
cd LicheeRV-Nano-Build
```

Build the A53 target:

```bash
./build_all
# Or specifically for A53:
# Edit or set the defconfig for sg2002_licheea53nano_sd
```

Then flash the generated image to SD card (see official guide in `build/boards/.../readme.md`).

## STEP 2: Enable PREEMPT_RT (Essential for miniAWARCH)

The base kernel is v5.10. The latest RT patchset for 5.10 is `5.10.262-rt158`.

```bash
cd linux_5.10
# Apply incremental patches + RT patchset (as in original guide)
cd ../build
# Enable CONFIG_PREEMPT_RT=y in the A53 defconfig
vi boards/.../sg2002_licheea53nano_sd_defconfig
```

Rebuild and flash.

## STEP 3: Host Development Environment

- Arm GNU Toolchain (aarch64-none-linux-gnu) for A53.
- opencv-mobile for vision.
- xmake for building.

## STEP 4: Build with xmake

See `xmake.lua` for targets. Run:

```bash
xmake f -m release -a arm64
xmake
```

Test binaries are static, ready to deploy to the board.

## Notes
- The RISC-V path (LicheeRV-Nano-Build) is also supported but not the main development line.
- Any search results show no existing robot control frameworks for this board — miniAWARCH is pioneering this area.

