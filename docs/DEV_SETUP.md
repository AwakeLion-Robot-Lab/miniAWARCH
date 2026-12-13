# Set up the miniAWARCH development environment

This guide explains how to prepare a build environment for `miniAWARCH` on `amd64` (`x86_64`) Linux, native `arm64` (`aarch64`) Linux, and `aarch64` cross-compilation hosts.

## Prerequisites

- Linux (`x86_64` or `aarch64`). On Windows hosts, run inside WSL2 or a Linux container.
- GCC or Clang supporting `C17` (`gnu17`) and `C++20` (`gnuxx20`).
- `xmake >= 2.9.8`.
- `git` and network access to pull pinned packages (`eigen 5.0.0`, `rapidyaml 0.16.0`, `flatbuffers v25.12.19` including `flatc`, and `gtest 1.17.0`) from `awakelion-xmake-repo` and `xmake-repo`. When targets attach `rule("miniawarch.flatbuffers")`, `xmake` automatically compiles `tools/fbs_traits_gen.cpp` on the host and generates `*_generated.h` and `*_traits.hpp` from `.fbs` files (including host `flatbuffers` resolution during `aarch64` cross-compilation).
- `clang-format` and `pre-commit` for formatting and pre-commit verification.

## Install build tools on amd64 (x86_64) Linux

The commands below apply to Ubuntu and Debian systems:

1. Install the base toolchain and formatting tools:

   ```bash
   sudo apt update
   sudo apt install -y build-essential git curl unzip clang-format python3-pip
   ```

2. Install `xmake` (`>= 2.9.8`):

   ```bash
   curl -fsSL https://xmake.io/shget.text | bash
   source ~/.xmake/profile
   xmake --version
   ```

3. Install `pre-commit`:

   ```bash
   pip install --user pre-commit
   ```

## Install build tools on arm64 (aarch64) Linux

### Native build on an aarch64 board

Run the same package and `xmake` installation commands listed in the `amd64` section directly on the `aarch64` Linux board.

### Cross-compilation from an x86_64 Linux host

1. Install the `aarch64` GNU cross-compiler:

   ```bash
   sudo apt update
   sudo apt install -y gcc-aarch64-linux-gnu g++-aarch64-linux-gnu
   ```

2. If your target board ships a custom root filesystem or libc version, extract its sysroot directory onto the host (for example, `/opt/sysroot/aarch64`) so you can pass `--sysroot` to `xmake`.

## Configure and build the repository

1. Clone the repository:

   ```bash
   git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
   cd miniAWARCH
   ```

2. Configure and build natively (on `amd64` or `arm64`):

   ```bash
   # Release build
   xmake f -m release
   xmake

   # Debug build (-g, -O0)
   xmake f -m debug
   xmake
   ```

3. Configure and build for `aarch64` cross-compilation:

   ```bash
   xmake f -p linux -a arm64 -m release \
       --sdk=/usr \
       --cross=aarch64-linux-gnu- \
       --target_cpu=cortex-a53 \
       --sysroot=/opt/sysroot/aarch64
   xmake
   ```

   Pass `--static_link=y` if you need statically linked executables. Leave `--target_cpu` empty to compile with generic `-march=armv8-a`.

4. Build and run test targets under `test/` (group `tests`):

   ```bash
   xmake build -g tests
   xmake test -g tests -v
   ```

5. Install public headers, generated built-in message headers (`miniawarch/comm/msg/*_generated.h` and `*_traits.hpp`), CMake config and target import files (`miniAWARCHConfig.cmake`, `miniAWARCHConfigVersion.cmake`, `*Targets.cmake`), and `pkg-config` `.pc` files to a custom prefix or target sysroot:

   ```bash
   xmake install -o /path/to/prefix
   ```

   Use `--libdir=lib64` or `--libdir=lib/aarch64-linux-gnu` when installing into multiarch library directories.

## Real-time kernel and runtime permissions

`miniAWARCH` runs on standard Linux kernels for both regular threads and shared-memory IPC. When deploying `rt_thread` real-time tasks on a target board:

- Use a `PREEMPT_RT` Linux kernel to bound scheduling latency.
- Verify that `/dev/shm` is mounted as `tmpfs` and writable by the runtime user for `osal::SHM<SHMType::Normal>`.
- Grant real-time priority and memory-lock limits in `/etc/security/limits.conf` if running without root privileges:

  ```text
  @realtime   -   rtprio     95
  @realtime   -   memlock    unlimited
  ```

> [!IMPORTANT]
> After editing `/etc/security/limits.conf`, start a new login session and verify the active limits with `ulimit -r -l`.

## Formatting and pre-commit checks

Install the repository hooks once after cloning:

```bash
pre-commit install
```

Format modified C and C++ files according to [.clang-format](../.clang-format) and run all hooks before committing:

```bash
clang-format -i include/miniawarch/utils/mpmc_queue.hpp
pre-commit run --all-files
```

## Next steps

- [miniAWARCH overview](../README.md)
- [Product requirements](PRD.md)
- [Layered architecture and design](ARCHITECTURE.md)
- [Contribute to miniAWARCH](../CONTRIBUTING.md)
- [阅读中文开发环境配置指南](DEV_SETUP.zh_CN.md)
