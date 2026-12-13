# 配置 miniAWARCH 开发环境

本文档说明如何在 `amd64`（`x86_64`）Linux、原生 `arm64`（`aarch64`）Linux 以及 `aarch64` 交叉编译主机上配置 `miniAWARCH` 的开发与构建环境。

## 前置条件

- Linux 操作系统（`x86_64` 或 `aarch64`）。在 Windows 主机上请使用 WSL2 或 Linux 容器。
- 支持 `C17`（`gnu17`）与 `C++20`（`gnuxx20`）的 GCC 或 Clang 编译器。
- `xmake >= 2.9.8`。
- `git` 以及可访问 `awakelion-xmake-repo` 与 `xmake-repo` 的网络环境，用于下载固定版本的第三方依赖包（`eigen 5.0.0`、`rapidyaml 0.16.0`、包含 `flatc` 的 `flatbuffers v25.12.19` 与 `gtest 1.17.0`）。当构建目标启用 `rule("miniawarch.flatbuffers")` 时，`xmake` 自动在主机端编译运行 `tools/fbs_traits_gen.cpp`，由 `.fbs` 生成 `*_generated.h` 与 `*_traits.hpp`（`aarch64` 交叉编译时自动下载主机端 `flatbuffers` 包）。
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

2. 若目标开发板使用定制根文件系统或特定版本的 `glibc`，请将其 `sysroot` 目录解压至开发主机（例如 `/opt/sysroot/aarch64`），并在配置时通过 `--sysroot` 参数传入。

## 配置与编译仓库

1. 克隆仓库：

   ```bash
   git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
   cd miniAWARCH
   ```

2. 本机配置与编译（适用于 `amd64` 或 `arm64` 本机）：

   ```bash
   # 发布模式编译
   xmake f -m release
   xmake

   # 调试模式编译（-g 与 -O0）
   xmake f -m debug
   xmake
   ```

3. 配置并执行 `aarch64` 交叉编译：

   ```bash
   xmake f -p linux -a arm64 -m release \
       --sdk=/usr \
       --cross=aarch64-linux-gnu- \
       --target_cpu=cortex-a53 \
       --sysroot=/opt/sysroot/aarch64
   xmake
   ```

   需要静态链接可执行文件时附加 `--static_link=y`；留空 `--target_cpu` 时默认使用通用 `-march=armv8-a`。

4. 编译并运行 `test/` 目录下的测试目标（`tests` 分组）：

   ```bash
   xmake build -g tests
   xmake test -g tests -v
   ```

5. 将公共头文件、自动生成的内置标准消息头文件（`miniawarch/comm/msg/*_generated.h` 与 `*_traits.hpp`）、CMake 配置与目标导入文件（`miniAWARCHConfig.cmake`、`miniAWARCHConfigVersion.cmake`、`*Targets.cmake`）以及 `pkg-config` `.pc` 文件安装至指定前缀目录或目标 `sysroot`：

   ```bash
   xmake install -o /path/to/prefix
   ```

   若需安装到多架构库目录，可附加 `--libdir=lib64` 或 `--libdir=lib/aarch64-linux-gnu`。

## 实时内核与运行权限说明

`miniAWARCH` 在标准 Linux 内核下即可运行普通线程与共享内存进程间通信。在目标开发板上部署 `rt_thread` 实时任务时建议完成以下配置：

- 推荐搭配 `PREEMPT_RT` 实时 Linux 内核以控制调度延迟上界。
- 确认 `/dev/shm` 已挂载为 `tmpfs` 且运行用户具备读取与写入权限，供 `osal::SHM<SHMType::Normal>` 使用。
- 若以非 `root` 用户运行实时线程，请在 `/etc/security/limits.conf` 中配置实时优先级与锁定内存上限：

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
- [分层架构与设计方案](ARCHITECTURE.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [Read the English setup guide](DEV_SETUP.md)
