# 配置 miniAWARCH 开发环境

[English](DEV_SETUP.md) | 简体中文

在 `x86_64` 或 `aarch64` Linux 上可以直接编译并运行测试。从 `x86_64` 主机为 ARM 开发板构建程序时，安装交叉编译器并指定目标系统的 `sysroot`。

## 前置条件

- Linux 操作系统（`x86_64` 或 `aarch64`）。在 Windows 主机上使用 WSL2 或 Linux 容器。
- 支持 `C17`（`gnu17`）与 `C++20`（`gnuxx20`）的 GCC 或 Clang 编译器。
- `xmake >= 2.9.8`。
- Git 和可访问 `awakelion-xmake-repo` 与 `xmake-repo` 的网络环境。[xmake.lua](../xmake.lua) 固定了依赖版本：`eigen 5.0.1`、`manif 0.0.5`、`rapidyaml 0.16.0`、`tinyxml2 11.0.0`、`flatbuffers v25.12.19`、`zenoh-pico 1.10.2` 和 `gtest 1.17.0`。
- 用于代码格式校验的 `clang-format` 与 `pre-commit`。

## 在 amd64（x86_64）Linux 上安装构建工具

以下命令适用于 Ubuntu 与 Debian 系统：

1. 安装基础编译工具链与格式化工具：

   ```bash
   sudo apt update
   sudo apt install -y build-essential git curl unzip clang-format python3-pip
   ```

2. 安装 `xmake`（要求 `>= 2.9.8`）：

   ```bash
   curl -fsSL https://xmake.io/shget.text | bash
   source ~/.xmake/profile
   xmake --version
   ```

3. 安装 `pre-commit`：

   ```bash
   pip install --user pre-commit
   ```

## 在 arm64（aarch64）Linux 上安装构建工具

### 在 aarch64 开发板上本机编译

直接在 `aarch64` Linux 开发板上执行上述 `amd64` 章节中的系统包与 `xmake` 安装命令即可。

### 在 x86_64 Linux 主机上交叉编译

1. 安装 `aarch64` GNU 交叉编译工具链：

   ```bash
   sudo apt update
   sudo apt install -y gcc-aarch64-linux-gnu g++-aarch64-linux-gnu
   ```

2. 若目标开发板使用定制根文件系统或特定版本的 `glibc`，将其 `sysroot` 目录解压至开发主机（例如 `/opt/sysroot/aarch64`），并在配置时通过 `--sysroot` 参数传入。

## 在本机编译并运行测试

1. 克隆仓库：

   ```bash
   git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
   cd miniAWARCH
   ```

2. 本机配置与编译（适用于 `amd64` 或 `arm64` 本机）：

   ```bash
   # 发布模式编译
   xmake f -m release -y
   xmake

   # 调试模式编译（-g 与 -O0）
   xmake f -m debug -y
   xmake
   ```

   需要针对特定处理器架构优化时，附加 `--target_cpu=<arch>`（`x86_64` 对应 `-march`，`aarch64` 对应 `-mcpu`）。

3. 编译并运行本机测试：

   ```bash
   xmake build -g tests
   xmake test -g tests -v
   ```

   构建流程会在主机端根据 `.fbs` Schema 文件自动生成 C++ 消息头文件与编译期通道特征，交叉编译同样在主机端执行该生成步骤。生成工具细节见[通信 IPC 设计](design/comm-ipc.zh_CN.md)。

## 为 aarch64 开发板交叉编译

1. 根据开发板设置目标处理器和 `sysroot` 路径。例如：

   ```bash
   xmake f -p linux -a arm64 -m release \
       --sdk=/usr \
       --cross=aarch64-linux-gnu- \
       --target_cpu=cortex-a53 \
       --sysroot=/opt/sysroot/aarch64
   xmake
   ```

   需要静态链接可执行文件时附加 `--static_link=y`；留空 `--target_cpu` 时默认使用通用 `-march=armv8-a`。

2. 为开发板编译测试程序：

   ```bash
   xmake build -g tests
   ```

   将测试程序和运行时依赖复制到开发板。运行测试时，确保当前用户有权写入工作目录和 `/dev/shm`。

## 安装当前构建目标

确认当前配置的目标架构后，指定安装目录：

```bash
xmake install -o /path/to/prefix
```

安装内容包括公共头文件、`miniawarch/comm/msg/` 下生成的消息头文件、CMake 配置文件（`miniAWARCHConfig.cmake`、`miniAWARCHConfigVersion.cmake`、`*Targets.cmake`）和 `pkg-config` 的 `.pc` 文件。多架构系统可指定 `--libdir=lib64` 或 `--libdir=lib/aarch64-linux-gnu`。

CMake 包（`find_package(miniAWARCH REQUIRED COMPONENTS ...)`）通过 `find_dependency()` 自动解析内部组件与第三方依赖（`Eigen3`、`manif`、`ryml`、`tinyxml2`、`flatbuffers`、`zenohpico`）。生成的 `.pc` 文件声明内部 `miniawarch-*` 组件依赖、编译选项与系统库；使用 `pkg-config` 接入 `miniawarch-utils`、`miniawarch-comm-ipc`、`miniawarch-comm-web` 或 `miniawarch-core` 时，需同时提供对应的第三方头文件与库路径。

## 实时内核与运行权限说明

共享内存通信可以在标准 Linux 内核上运行。部署到开发板时，检查以下设置：

- 对使用实时 FIFO 或轮转调度的强实时任务，在预期负载下评估 `PREEMPT_RT`，并同步记录周期抖动、超时跳过数、缺页计数与消息使用时的样本年龄。
- 启动阶段调用 `mar::lockProcessMemory()` 锁定进程内存，并为实时线程配置受限的线程内存空间与预触页，避免实时循环内触发缺页中断。线程与锁内存配置细节见[OSAL 设计](design/osal.zh_CN.md)。
- 确认 `/dev/shm` 已挂载为 `tmpfs` 且运行用户具备读取与写入权限。
- 若以非 `root` 用户运行实时线程，在 `/etc/security/limits.conf` 中配置实时优先级与锁定内存上限：

  ```text
  @realtime   -   rtprio     95
  @realtime   -   memlock    unlimited
  ```

> [!IMPORTANT]
> 修改 `/etc/security/limits.conf` 后需重新登录会话，并执行 `ulimit -r -l` 确认配置已生效。

## 代码格式化与提交前检查

克隆仓库后在项目根目录安装 `pre-commit` 钩子：

```bash
pre-commit install
```

按 [.clang-format](../.clang-format) 格式化修改后的 C/C++ 文件，并在提交前执行全量钩子检查：

```bash
clang-format -i include/miniawarch/utils/mpmc_queue.hpp
pre-commit run --all-files
```

## 下一步

- [miniAWARCH 项目概览](README.zh_CN.md)
- [产品需求文档](PRD.zh_CN.md)
- [设计与架构总览](design/README.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
