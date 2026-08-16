# 开发环境搭建指南

*适用于 SG2002 系列开发板（LicheeSG Nano、LicheeRV Nano 与 MilkV Duo 256M）—— Linux 运行在 Cortex-A53 核心上*

## 1. 简介

这些开发板均由 **SG2002** SoC 驱动，该 SoC 拥有**三个异构核心**：

| 核心           | 指令集                      | 频率   | 在 miniAWARCH 中的角色                                  |
| :------------- | :-------------------------- | :----- | :------------------------------------------------------ |
| **Cortex-A53** | ARMv8-A (arm64)             | 1 GHz  | **Linux 核心** —— 运行 miniAWARCH，搭载 PREEMPT_RT      |
| **C906**       | RISC-V (RV64GCV + XThead)   | 1 GHz  | **FreeRTOS 核心** —— 硬实时控制（阶段 2）               |
| **C906L**      | RISC-V                      | 700MHz | 低功耗 / 辅助核心                                       |

> [!IMPORTANT]
> **为什么把 Linux 从 C906（RISC-V）迁移到 Cortex-A53？**
>
> 1. **真正的 PREEMPT_RT** —— 厂商 5.10 内核只有 arm64 能打 RT 补丁集。`5.10-rt` 补丁集完全不支持 RISC-V（riscv 直到 `6.6-rt` 才有 RT 支持），这正是之前给官方 Buildroot 镜像打补丁后 cyclictest 延迟毫无变化的根本原因。
> 2. **NEON 加速估计** —— Eigen（ESKF / 传感器融合）有成熟的 arm64 NEON 后端；C906 的 RVV 0.7.1 草案版没有。
> 3. **成熟的工具链** —— Arm GNU / Linaro arm64 工具链一手支持，`perf` / `trace-cmd` 开箱即用。
> 4. **腾出整个 C906** —— Linux 迁到 A53 后，C906 可完整用于 FreeRTOS 硬实时飞控（1–4 kHz）。
>
> *坦白说：C906 的标量整数 CoreMark 略高于 A53（约 3.2/MHz 对 2.3–2.5/MHz）。但 A53 在 miniAWARCH 的实际负载上胜出——真实 RT 内核下的 SIMD 矩阵运算。*

## 2. 硬件规格

![sg2002-arch](./assets/sg2002_arch.jpg)

| 特性     | 说明                                                                 |
| :------- | :------------------------------------------------------------------- |
| **SoC**  | SG2002（Cortex-A53 @ 1GHz + C906 @ 1GHz + C906L）                    |
| **内存** | 256MB DDR3 (SIP)                                                     |
| **NPU**  | 1 TOPS @ INT8                                                        |
| **网络** | 板载 WiFi 或以太网（仅限特定版本/板型）                              |

> [!TIP]
> **对于 MilkV Duo (256M) 用户：**
> 由于 MilkV Duo (256M) 缺少板载网络功能，除非你外接 USB WiFi 适配器或以太网扩展板，否则初始设置需要依赖 USB-C RNDIS（模拟网卡）。建议直接参考 MilkV Duo (256M) 的[官方教程](https://milkv.io/zh/docs/duo/getting-started/duo256m)。

### LicheeRV Nano 引脚图
![licheerv-nano-pinout](./assets/licheerv_nano_pinout.jpg)

## 步骤 1：构建并烧录 A53 系统镜像

A53 镜像由官方 [LicheeSG-Nano-Build](https://github.com/scpcom/LicheeSG-Nano-Build) BSP 构建（u-boot + Linux 5.10 + Buildroot arm64 根文件系统）。由于 miniAWARCH 需要 PREEMPT_RT 内核——而目前没有现成的 RT 镜像——从源码构建是主要流程。

### 1.1 克隆 BSP

```bash
git clone --recursive https://github.com/scpcom/LicheeSG-Nano-Build
cd LicheeSG-Nano-Build
```

关键子模块：`linux_5.10`（厂商内核，分支 `licheervnano-merged-5.10.y`，当前为 **v5.10.260**）和 `buildroot`（分支 `nanokvm-2025.02`）。

### 1.2 构建 A53 镜像

```bash
./build-licheea53nano.sh
```

该脚本构建板级目标 `sg2002_licheea53nano_sd`，使用 Buildroot 配置 `cvitek_SG200X_64bit_defconfig`（`BR2_aarch64=y`，目标编译参数 `-mcpu=cortex-a53`）。产物位于 `install/soc_sg2002_licheea53nano_sd/`。

### 1.3 启用 PREEMPT_RT（miniAWARCH 必需）

厂商内核为 v5.10.260；5.10 系列最新的 RT 补丁集是 **`5.10.262-rt158`**。arm64 被 5.10 RT 补丁集完整支持，因此 CONFIG_PREEMPT_RT 可以正常开启。

```bash
cd linux_5.10
# 1. 用两个 stable 增量补丁把 v5.10.260 升级到 v5.10.262
wget https://cdn.kernel.org/pub/linux/kernel/v5.x/incr/patch-5.10.260-261.xz
wget https://cdn.kernel.org/pub/linux/kernel/v5.x/incr/patch-5.10.261-262.xz
xz -d patch-5.10.260-261.xz && git apply patch-5.10.260-261
xz -d patch-5.10.261-262.xz && git apply patch-5.10.261-262

# 2. 打 RT 补丁集
wget https://cdn.kernel.org/pub/linux/kernel/projects/rt/5.10/patch-5.10.262-rt158.patch.xz
xz -d patch-5.10.262-rt158.patch.xz
git apply patch-5.10.262-rt158.patch

cd ../build
# 3. 在板级 defconfig 中启用 RT（该文件即内核 arm64 defconfig 的来源）
vi boards/sg200x/sg2002_licheea53nano_sd/sg2002_licheea53nano_sd_defconfig
#     CONFIG_PREEMPT=y      ->  CONFIG_PREEMPT_RT=y
#     添加 CONFIG_HZ_1000=y     （可选，用于 1 kHz 节拍循环）
cd ..

# 4. 重新构建内核和系统镜像
./build-licheea53nano.sh
```

> [!TIP]
> 如果某个补丁应用失败，先检查厂商内核树的状态（`git log --oneline -3`）——部分 stable 提交可能已经存在。

启动后验证：

```bash
uname -a                          # 应包含 "PREEMPT_RT"
zcat /proc/config.gz | grep CONFIG_PREEMPT
cyclictest -l 1000000 -m -S -p 95 -i 200 -h 4000 -q
```

> 重新构建前在 `buildroot/configs/cvitek_SG200X_64bit_defconfig` 中加入 `BR2_PACKAGE_RT_TESTS=y`，即可让根文件系统自带 `cyclictest`。

### 1.4 烧录到 SD 卡

**警告：** 使用 `of=/dev/sdX` 命令时要极其小心。选错磁盘将会擦除你电脑上的数据。

1.  **确认你的 SD 卡设备名：**
    运行 `lsblk` 并寻找与你的 SD 卡容量相符的设备（例如 `/dev/sdb` 或 `/dev/mmcblk0`）。

2.  **烧录镜像：**
    ```bash
    # 将 <image> 替换为 install/soc_sg2002_licheea53nano_sd/ 下生成的 *.img
    sudo dd if=install/soc_sg2002_licheea53nano_sd/<image> of=/dev/sdX bs=1M status=progress conv=fsync
    ```

3.  **验证成功：**
    *   **无错误信息：** `dd` 应该报告读写记录和传输速度。
    *   **分区检查：** 再次运行 `lsblk`。你应该能看到 SD 卡上出现了多个分区（FAT32 boot 分区和 EXT4 root 分区）。

### 1.5 启动与 SSH 设置

将 SD 卡插入开发板，通过 USB-C 接口连接到你的电脑。

> Buildroot 镜像默认登录账号为 `root` / `root`。开发板会作为 USB RNDIS 网卡出现——常见地址为 `192.168.137.2`，实际 IP 以串口日志为准。

1.  **主机网络设置 (RNDIS)：**
    ```bash
    # 找到新的 USB 网络接口名称 (例如 enx..., usb0)
    ip addr

    # 分配开发板期望的网关 IP
    sudo ip addr add 192.168.137.1/24 dev ${USB_PORT_NAME}
    sudo ip link set ${USB_PORT_NAME} up
    ```

2.  **SSH 连接：**
    ```bash
    ssh root@192.168.137.2
    ```

3.  **安装后设置（可选但推荐）：**
    规范化你的开发环境（例如命名为 "Awakelion Dart Board"）。

    ```bash
    # 创建名为 'rm' 的新用户
    useradd -m -s /bin/sh rm
    passwd rm

    # 设置主机名
    hostnamectl set-hostname awakelion-dartboard
    ```

    现在你可以通过以下方式登录：`ssh rm@awakelion-dartboard.local`

> [!NOTE]
> **Buildroot 镜像的 WiFi 配置：** 官方 Buildroot 根文件系统没有 netplan。WiFi 请通过厂商自带的网络工具（如 `wpa_supplicant`）或串口控制台配置。旧版 Ubuntu 镜像的 netplan 步骤不适用于此。

## 步骤 2：主机开发环境

### 2.1 Arm GNU 工具链 11.3.rel1（`aarch64-none-linux-gnu`）

BSP 构建时已自动将该工具链下载到 `host-tools/gcc/`——直接复用，或从 Arm 官网安装：

```bash
# 方式一：复用 BSP 已下载的工具链
export PATH="$PWD/host-tools/gcc/arm-gnu-toolchain-11.3.rel1-x86_64-aarch64-none-linux-gnu/bin:$PATH"

# 方式二：从 Arm Developer 下载（与 BSP 使用的地址一致）
wget https://developer.arm.com/-/media/Files/downloads/gnu/11.3.rel1/binrel/arm-gnu-toolchain-11.3.rel1-x86_64-aarch64-none-linux-gnu.tar.xz
tar -xf arm-gnu-toolchain-11.3.rel1-x86_64-aarch64-none-linux-gnu.tar.xz
export PATH="$PWD/arm-gnu-toolchain-11.3.rel1-x86_64-aarch64-none-linux-gnu/bin:$PATH"

# 验证
aarch64-none-linux-gnu-gcc --version
```

> [!TIP]
> A53 核心运行的是标准 ARMv8-A——中立的 **Arm GNU 工具链** 就足够了，不再需要 SoC 专用工具链（如 RISC-V 的 XuanTie 工具链）。

### 2.2 opencv-mobile（板上视觉）

MaixCDK 在 A53 Linux 核心上不可用——板上视觉基于 [opencv-mobile](https://github.com/nihui/opencv-mobile)，这是一个精简版 OpenCV，提供 arm64（glibc）预编译包，无需交叉编译：

```bash
wget https://github.com/nihui/opencv-mobile/releases/download/v36/opencv-mobile-4.13.0-armlinux.zip
unzip opencv-mobile-4.13.0-armlinux.zip
# 解压后包含 aarch64 的 include/ 与 lib/
```

## 步骤 3：使用 `xmake` 构建

### 3.1 安装 XMake

```bash
curl -fsSL https://xmake.io/shget.text | bash
source ~/.bashrc
```

### 3.2 集成到你自己的项目中

请参考本仓库提供的 [xmake.lua](./../xmake.lua)。`aarch64-none-linux-gnu` 工具链已接入：`set_defaultarchs("arm64")`、添加 `-mcpu=cortex-a53` + 静态链接的 `toolchain()` 块，以及 AwakeLion 远程包仓库（`awakelion-xmake-repo`，提供 rapidyaml）。

> [!NOTE]
> 如果 PATH 中找不到工具链，xmake 会直接报错 `error: Arm GNU Toolchain (aarch64-none-linux-gnu) not found in PATH`，而不是静默回退到本机编译器。

**1. 确保工具链在 PATH 中**（见步骤 2.1）

**2. 编译**
```bash
xmake f -m release -a arm64 && xmake
```

测试目标设置了 `set_default(false)`，需要显式构建：

```bash
xmake build miniawarch-test-logger_modernization_test
```

### 3.3 部署与运行

将二进制文件传输到开发板。测试二进制为静态链接，板上的根文件系统无需任何运行时库。

```bash
# 1. 上传
scp build/linux/arm64/release/miniawarch-test-logger_modernization_test root@192.168.137.2:/root/

# 2. 在板子上运行
ssh root@192.168.137.2
/root/miniawarch-test-logger_modernization_test
```

现在你可以在板子上成功运行你的项目了！

## 步骤 4：VS Code 集成（可选）

在扩展市场安装 [xmake-vscode](https://github.com/xmake-io/xmake-vscode) 扩展，然后打开项目——扩展会自动识别 `xmake.lua` 并集成构建/运行任务。
