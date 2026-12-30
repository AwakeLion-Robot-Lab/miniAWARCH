# Set up the miniAWARCH development environment

English | [简体中文](DEV_SETUP.zh_CN.md)

Build and run the tests on `x86_64` or `aarch64` Linux. To build for an ARM board from an `x86_64` host, install the cross-compiler and use the target sysroot.

## Prerequisites

- Linux (`x86_64` or `aarch64`). On Windows hosts, run inside WSL2 or a Linux container.
- GCC or Clang supporting `C17` (`gnu17`) and `C++20` (`gnuxx20`).
- `xmake >= 2.9.8`.
- Git and network access to `awakelion-xmake-repo` and `xmake-repo`. [xmake.lua](../xmake.lua) pins `eigen 5.0.1`, `manif 0.0.5`, `rapidyaml 0.16.0`, `tinyxml2 11.0.0`, `flatbuffers v25.12.19`, `zenoh-pico 1.10.2`, and `gtest 1.17.0`.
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

## Build and test on the host

1. Clone the repository:

   ```bash
   git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
   cd miniAWARCH
   ```

2. Configure and build natively (on `amd64` or `arm64`):

   ```bash
   # Release build
   xmake f -m release -y
   xmake

   # Debug build (-g, -O0)
   xmake f -m debug -y
   xmake
   ```

   Pass `--target_cpu=<arch>` to tune code generation (`-march` on `x86_64`, `-mcpu` on `aarch64`).

3. Build and run the native tests:

   ```bash
   xmake build -g tests
   xmake test -g tests -v
   ```

   The build generates C++ message headers and compile-time channel traits on the host from each `.fbs` schema, including during cross-compilation. See [Comm IPC Design](design/comm-ipc.md) for schema generator details.

## Cross-compile for aarch64

1. Set the target CPU and sysroot to match the board. For example:

   ```bash
   xmake f -p linux -a arm64 -m release \
       --sdk=/usr \
       --cross=aarch64-linux-gnu- \
       --target_cpu=cortex-a53 \
       --sysroot=/opt/sysroot/aarch64
   xmake
   ```

   Pass `--static_link=y` if you need statically linked executables. Leave `--target_cpu` empty to compile with generic `-march=armv8-a`.

2. Build the tests for the board:

   ```bash
   xmake build -g tests
   ```

   Copy the test binaries and their runtime dependencies to the board. Run them there with a writable working directory and access to `/dev/shm`.

## Install the configured build

Run the following command for the active target architecture:

```bash
xmake install -o /path/to/prefix
```

The installation includes public headers, generated message headers under `miniawarch/comm/msg/`, CMake package files (`miniAWARCHConfig.cmake`, `miniAWARCHConfigVersion.cmake`, `*Targets.cmake`), and `pkg-config` files. Set `--libdir=lib64` or `--libdir=lib/aarch64-linux-gnu` for a multiarch layout.

CMake packages (`find_package(miniAWARCH REQUIRED COMPONENTS ...)`) resolve both internal components and third-party libraries (`Eigen3`, `manif`, `ryml`, `tinyxml2`, `flatbuffers`, `zenohpico`) through `find_dependency()`. Installed `.pc` files declare internal `miniawarch-*` component dependencies, compile flags, and system libraries; pass third-party include and library flags alongside `pkg-config` when consuming `miniawarch-utils`, `miniawarch-comm-ipc`, `miniawarch-comm-web`, or `miniawarch-core`.

## Real-time kernel and runtime permissions

Shared-memory IPC runs on a standard Linux kernel. Check these settings on the target board:

- For real-time FIFO or round-robin control threads, evaluate `PREEMPT_RT` under the expected board load and monitor timer jitter, missed ticks, page faults, and sample age together.
- Lock process memory during startup via `mar::lockProcessMemory()` and set bounded thread memory reservations and prefaulting so periodic loops stay free of page faults. See [OSAL Design](design/osal.md) for threading and memory-locking details.
- Verify that `/dev/shm` is mounted as `tmpfs` and writable by the runtime user.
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
- [Design and architecture guide](design/README.md)
- [Contribute to miniAWARCH](../CONTRIBUTING.md)
