# miniAWARCH Multi-Framework IPC & Linux HAL Benchmarks

Reproducible cross-process IPC benchmark suites comparing `miniAWARCH` against `Eclipse iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy` (`rmw_fastrtps_cpp`, `rmw_fastrtps_cpp` with Fast DDS DataSharing `LoanedMessage`, and `rmw_cyclonedds_cpp`), and OS baselines (`raw_shm_seqlock`, `AF_UNIX`, `ZeroMQ`, and `pthread_rwlock_shm`), alongside bare-metal Linux peripheral driver (`hal/`) benchmarks comparing `mar::hal` (`UART`, `GPIO`, `SPI`, `PWM`) against `libgpiod v2.3.2`, `c-periphery v2.5.2`, `Asio 1.32.0`, and raw Linux kernel uAPI baselines.

Only benchmark source code, container definitions, and execution scripts are stored in this directory. Generated outputs (`benchmark/results/`) are gitignored; summary charts and reference numbers are published in [README.md](../README.md) and [docs/README.zh_CN.md](../docs/README.zh_CN.md).

## Latency & Serialization Benchmarks (S1–S5)

### Methodology & Reference Standards

The latency and serialization protocol adopts practices established across five public robotics and IPC benchmark projects:

- **[ApexAI/performance_test](https://gitlab.com/ApexAI/performance_test)**: independent OS processes for publishers and subscribers, explicit separation of same-host `CLOCK_MONOTONIC` one-way latency and full round-trip relay latency, standard robotics payload ladder (`16 B` to `4 MiB`), fixed-rate paced workloads (`1 kHz`, `100 Hz`, `30 Hz`), and `rclcpp::WaitSet` plus `LoanedMessage` evaluation.
- **[OSRF TSC-RMW-Reports](https://osrf.github.io/TSC-RMW-Reports/humble/eclipse-cyclonedds-report.html) & [ROS 2 REP-2014](https://reps.openrobotics.org/rep-2014/)**: side-by-side comparison of default DDS transport and zero-copy `LoanedMessage` at `4 MiB @ 30 Hz`, 1-to-N subscriber fan-out scaling with `PSS`/`RSS` accounting, and simultaneous reporting of tail latency, drops, and resource usage.
- **[ros-realtime/reference-system](https://github.com/ros-realtime/reference-system)**: full hardware, kernel, CPU governor, scheduler policy, and compiler provenance recorded alongside every run (`env.json`).
- **[Eclipse iceoryx2 benchmarks](https://github.com/eclipse-iceoryx/iceoryx2/blob/main/benchmarks/README.md)**: in-place shared-memory FlatBuffers pub/sub (`loan_flatbuffer` and `payload_root`) and cross-process `Blackboard` benchmarking.
- **[softmata/horus benchmarks](https://github.com/softmata/horus/blob/main/benchmarks/README.md)**: complete unfiltered order statistics (`min`, `p50`, `p95`, `p99`, `p99.9`, `max`), full RTT reporting without tail halving, separate publisher/subscriber handles with live `Topic::backend_name()` assertions, same-machine raw shared-memory hardware floor (`raw_shm_seqlock`), and per-run host quietness evidence (`ru_minflt`, `ru_majflt`, `ru_nvcsw`, `ru_nivcsw`).

### Scenarios

| Scenario | Metric Definition | Payloads & Topology | Frameworks Covered |
| :--- | :--- | :--- | :--- |
| **S1: Cross-Process Ping-Pong Full RTT** | Independent process A→B→A full round-trip time on a single `CLOCK_MONOTONIC` clock | `16 B`, `64 B`, `256 B`, `4 KiB`, `64 KiB`, `1 MiB`, `4 MiB` (zero-copy and value-copy separated) | `miniAWARCH`, `iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy` (`FastDDS`, `FastDDS Loan`, `CycloneDDS`), `raw_shm_seqlock`, `AF_UNIX`, `ZeroMQ` |
| **S2: Fixed-Rate Paced One-Way** | Same-host `CLOCK_MONOTONIC` `t_recv - t_send` under `clock_nanosleep(TIMER_ABSTIME)` | `1 kHz × 64 B` (10k), `100 Hz × 1 MiB` (1k), `30 Hz × 4 MiB` (300) | `miniAWARCH`, `iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy`, `AF_UNIX` |
| **S3: 1-to-N Fan-Out & Memory Sharing** | Per-frame worst-subscriber latency plus aggregate `PSS` and `RSS` (`smaps_rollup`) | `64 B` & `1 MiB`, `N ∈ {1, 2, 4, 5, 8}` clamped to `nproc - 1` (1 process per core) | `miniAWARCH`, `iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy` |
| **S4: Cross-Process Structured Serialization** | E2E one-way latency and symmetric `SubReadOnly` decode cost on identical `Nested4K` schema | `NestedFrame` (~4 KiB: 4 chunks × 32 `Vec3` + 2 KiB blob) & `LogT` | `miniAWARCH` (FlatBuffers `tryView`/`subscribe`), `iceoryx2 v0.11.0` (FlatBuffers `loan_flatbuffer`), `HORUS v0.4.1` (Serde/Bincode), `ROS 2 Jazzy` (CDR) |
| **S5: Cross-Process `Blackboard`** | Uncontended, cached-time/generation-check, overwrite `set`, 4-level alias, and contended reads (`10 kHz` & busy writer) | `64 B` POD state struct | `mar::comm::Blackboard`, `iceoryx2 v0.11.0` `Blackboard`, `pthread_rwlock_shm` |

### Reproducing Locally (`S1–S5`)

Build the unified container image once from the repository root:

```bash
docker build -f benchmark/Dockerfile -t miniawarch-bench:jazzy benchmark/
```

For mainland China networks, pass `--build-arg APT_MIRROR=tuna` (or `ustc`). For environments outside mainland China, pass `--build-arg CARGO_MIRROR=none` to use default `crates.io`.

Run the latency and serialization suite directly on the host Linux kernel with shared `/dev/shm`:

```bash
docker run --rm --ipc=host --net=host --pid=host \
  -v "$(pwd)":/work \
  miniawarch-bench:jazzy \
  bash /work/benchmark/run_benchmarks.sh
```

Results are written locally to `benchmark/results/` (`env.json`, `peer_status.txt`, `raw_results.csv`, `raw_results.json`, `local_report.md`).

## Memory, Leak & Stress Benchmarks (M0–M5)

### Methodology & Reference Standards

The memory and stress suite (`M0`–`M5`) targets memory-constrained embedded Linux boards and measures real multi-process physical footprints, long-run leak behavior, crash reclamation, and memory-pressure determinism:

- **Kernel-exact multi-process memory accounting ([Linux `procfs` `smaps_rollup`](https://docs.kernel.org/filesystems/proc.html) & `smem`)**: probes `/proc/<pid>/smaps_rollup` across every live process in a topology for `Pss`, `Pss_Anon`, `Pss_File`, `Pss_Shmem`, `USS` (`Private_Clean + Private_Dirty`), `SwapPss`, and `Locked`, alongside `/proc/<pid>/status` (`VmRSS`, `VmHWM`, `Threads`), open file descriptors (`/proc/<pid>/fd`), and `/dev/shm` live allocation plus post-exit residual bytes.
- **Heap allocator fragmentation ([glibc `mallinfo2()`](https://man7.org/linux/man-pages/man3/mallinfo.3.html))**: records active allocated heap (`uordblks`) alongside retained allocator arena (`arena`) across publisher and subscriber processes to distinguish live heap growth from arena retention.
- **Leak oracle & deterministic sanitizer verification**: pairs an ordinary least squares (OLS) linear regression oracle on post-warmup aggregate `PSS` and `Pss_Anon` time series (`slope`, 95% confidence interval, `R²`, and `p99` drift ratio) with an AddressSanitizer + LeakSanitizer + UndefinedBehaviorSanitizer (`ASan + LSan + UBSan`) verification binary covering all three `miniAWARCH` channels and `Blackboard`.
- **Crash & churn reclamation**: injects repeated graceful restarts, mid-borrow subscriber `SIGKILL`, and live publisher `SIGKILL` under `1 MiB` pooled transport, verifying slot reclamation, reconnection latency, zero pool starvation, and `/dev/shm` cleanup.
- **Backpressure & memory-pressure determinism ([Linux `PREEMPT_RT` `mlockall`](https://wiki.linuxfoundation.org/realtime/documentation/howto/applications/memory))**: combines a slow-subscriber backpressure test (`M4a`) with a concurrent anonymous memory stressor (`M4b`, `mem_stressor.cpp`) that allocates, touches, and releases pages while comparing default and `mlockall(MCL_CURRENT | MCL_FUTURE)` major page faults (`ru_majflt`) and `p50`/`p99`/`p99.9`/`max` tail latencies.

### Scenarios

| Scenario | Metric Definition | Payloads & Topology | Frameworks Covered |
| :--- | :--- | :--- | :--- |
| **M0: Host Memory & Kernel Provenance** | `MemTotal`, `MemAvailable`, `SwapTotal`, `/dev/shm` capacity, `smaps_rollup` fields, `mlockall` probe, PSI/cgroup availability | Single host snapshot (`env_mem.json`) | Host kernel & toolchain |
| **M1: Multi-Process Footprint & Scaling** | `M1a` 2-proc baseline (`idle` / `active`), `M1b` N-proc ring (`N = 2..32` at `256 B`, `N = 2..16` at `64 KiB`), `M1c` 1-to-N fan-out (`1 MiB` / `4 MiB`, `N = 1..8`) | `64 B`, `256 B`, `64 KiB`, `1 MiB`, `4 MiB` | `miniAWARCH` (+ `mlock`), `raw_shm_seqlock`, `pthread_rwlock_shm`, `iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy` (`FastDDS`, `FastDDS Loan`, `CycloneDDS`) |
| **M2: Sustained Soak & Sanitizer Gate** | `M2a` `15 s` warmup + `75 s` soak sampled at `1 Hz` with OLS slope oracle (`m2_oracle.json`, `m2_timeseries_1hz.csv`); `M2b` `ASan + LSan + UBSan` gate | `64 B @ 1000 Hz`, `1 MiB @ 100 Hz` (`M2a`); `64 B` inline, `1 MiB` pool, `Nested4K` FlatBuffers, `Blackboard` (`M2b`) | All 6 transports (`M2a`); `miniAWARCH` (`M2b`) |
| **M3: Churn & `SIGKILL` Crash Recovery** | `M3a` graceful subscriber churn (`30×`), `M3b` mid-borrow `sub_kill` (`20×`), `M3c` `pub_kill` restart (`15×`): reclaim %, reconnect time, starvation, `/dev/shm` residual | `1 MiB @ 100 Hz` | `miniAWARCH`, `iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy` |
| **M4: Backpressure & Memory Pressure** | `M4a` slow subscriber (`100 ms` delay) peak footprint; `M4b` concurrent `mem_stressor` (`~660 MiB`) `p50`/`p99`/`p99.9`/`max`, `ru_majflt`, `Locked` | `64 B` & `1 MiB` (`M4a`); `64 B @ 1000 Hz` & `1 MiB @ 100 Hz` (`M4b`) | All 6 transports + `miniAWARCH_ipc_mlock` |
| **M5: Cross-Process `Blackboard` Scaling & Recovery** | `M5a` aggregate `PSS`, `/dev/shm`, `open_fds`, hot-path `uordblks` delta, read `p50`/`p99`; `M5b` `20×` `SIGKILL` writer OFD lock recovery | `16`, `128`, `1024` keys × `2`, `8`, `16` independent processes | `mar::comm::Blackboard`, `iceoryx2 v0.11.0` `Blackboard`, `pthread_rwlock_shm` |

### Reproducing Locally (`M0–M5`)

Grant `CAP_IPC_LOCK` and unlimited `memlock` so the `mlockall` profiles (`M1a`, `M4b`) can lock pages:

```bash
docker run --rm --ipc=host --net=host --pid=host \
  --cap-add=IPC_LOCK --ulimit memlock=-1:-1 \
  -v "$(pwd)":/work \
  miniawarch-bench:jazzy \
  bash /work/benchmark/run_memory_benchmarks.sh --phase all
```

Optional flags forwarded to `benchmark/run_memory_benchmarks.py`:

- `--phase {all,build,m0,m1,m2a,m2b,m3,m4,m5}`: run a single phase or all phases.
- `--skip-build`: reuse prebuilt binaries under `.tmp/benchmark/`.
- `--soak-warmup <sec> --soak-duration <sec>`: configure the `M2a` warmup and post-warmup regression window (defaults: `15 s` warmup + `75 s` soak).
- `--m4a-payloads <csv>`: configure `M4a` slow-subscriber payload sizes in bytes (default: `64,1048576`).

Outputs are written to `benchmark/results/memory/` (`env_mem.json`, `m2_sanitizer.txt`, `raw_memory_m1.csv`, `raw_memory_m2_summary.csv`, `m2_oracle.json`, `m2_timeseries_1hz.csv`, `m2_timeseries_5s.csv`, `raw_memory_m3.csv`, `raw_memory_m4.csv`, `raw_memory_m5.csv`).

### Jetson Orin Nano Super Reference Results (`M0`–`M5`)

Captured on bare-metal **NVIDIA Jetson Orin Nano Super** (`aarch64`, 6× Cortex-A78AE, Linux `5.15.148-tegra`, `MAXN_SUPER`, `schedutil` at `1.73 GHz`, `MemTotal = 7.44 GiB`, `SwapTotal = 16.0 GiB`, `/dev/shm = 3.72 GiB`, GCC `13.3.0`, Clang `18.1.3`, `rustc 1.100.1`, commit `9edc66b`, `v0.0.1-alpha`). Kernel probe (`M0`) confirmed full `smaps_rollup` breakdown (`Pss_Anon`, `Pss_File`, `Pss_Shmem`, `SwapPss`, `Locked`), `mlockall(MCL_CURRENT | MCL_FUTURE)` support (`errno = 0`), and absent `/proc/pressure/memory`.

#### M1a: 2-Process Baseline (`64 B`, `active_steady`)

| Transport | Agg. `PSS` (`KiB`) | `Pss_Anon` / `File` / `Shmem` (`KiB`) | `USS` (`KiB`) | `/dev/shm` | Residual | FDs | Threads | `p50` |
| :--- | ---: | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `miniAWARCH_ipc` | `2,188` | `560 / 1,624 / 4` | `560` | `832 B` | `0 B` | `8` | `2` | `832 ns` |
| `miniAWARCH_ipc_mlock` | `4,628` | `1,068 / 3,556 / 4` | `1,068` | `832 B` | `0 B` | `8` | `2` | `688 ns` |
| `horus` | `1,758` | `464 / 1,282 / 12` | `464` | `9.72 KiB` | `0 B` | `8` | `2` | `960 ns` |
| `iceoryx2` | `3,534` | `1,504 / 2,010 / 20` | `1,504` | `6.70 KiB` | `16 B` | `12` | `2` | `1.89 µs` |
| `ros2_cyclonedds` | `18,958` | `7,984 / 10,966 / 8` | `8,228` | `8.00 KiB` | `8.00 KiB` | `22` | `24` | `164 µs` |
| `ros2_fastrtps` | `34,723` | `16,596 / 16,855 / 1,272` | `17,820` | `1.26 MiB` | `8.00 KiB` | `60` | `30` | `199 µs` |
| `ros2_fastrtps_loan` | `36,922` | `18,696 / 16,922 / 1,304` | `19,900` | `1.28 MiB` | `8.00 KiB` | `60` | `31` | `190 µs` |

#### M1b: Multi-Process `N`-Topic Ring Scaling (`256 B` at `N = 2..32`, `64 KiB` at `N = 2..16`)

| Transport | `256 B` `N=2` `PSS` | `256 B` `N=16` `PSS` | `256 B` `N=32` `PSS` | `256 B` `N=32` `/dev/shm` | `256 B` `N=32` FDs / Threads | `64 KiB` `N=16` `PSS` | `64 KiB` `N=16` `/dev/shm` |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `miniAWARCH_ipc` | `2.37 MiB` | `8.49 MiB` | **`14.5 MiB`** | `122 KiB` | `160 / 32` | **`16.5 MiB`** | `8.03 MiB` |
| `horus` | `1.92 MiB` | `7.64 MiB` | `13.4 MiB` | `1.05 MiB` | `160 / 32` | `141.1 MiB` | `128.0 MiB` |
| `iceoryx2` | `4.12 MiB` | `20.3 MiB` | `38.1 MiB` | `442 KiB` | `192 / 32` | `21.3 MiB` | `38.1 MiB` |
| `ros2_cyclonedds` | `16.1 MiB` | `82.5 MiB` | `200.7 MiB` | `8.00 KiB` | `352 / 384` | `123.6 MiB` | `8.00 KiB` |
| `ros2_fastrtps` | `28.4 MiB` | `175.3 MiB` | `405.5 MiB` | `20.0 MiB` | `960 / 480` | `260.8 MiB` | `9.99 MiB` |
| `ros2_fastrtps_loan` | `28.7 MiB` | `177.0 MiB` | `410.4 MiB` | `20.9 MiB` | `960 / 512` | `266.8 MiB` | `27.4 MiB` |

#### M1c: 1-to-N Large-Payload Fan-Out (`4 MiB`, `N = 1, 2, 4, 8` Subscribers)

| Transport | `/dev/shm` `N = 1 → 2 → 4 → 8` | Agg. `PSS` `N = 1 → 2 → 4 → 8` | Residual (`N=8`) | FDs / Threads (`N=8`) |
| :--- | :--- | :--- | ---: | ---: |
| `miniAWARCH_ipc` | **`32.0 → 32.0 → 32.0 → 32.0 MiB`** | **`34.2 → 34.8 → 35.8 → 37.5 MiB`** | `0 B` | `36 / 9` |
| `iceoryx2` | `152 → 224 → 368 → 656 MiB` | `7.42 → 8.73 → 11.2 → 15.7 MiB` | `16 B` | `54 / 9` |
| `horus` | `1,024 → 1,024 → 1,024 → 1,024 MiB` | `81.9 → 82.4 → 83.2 → 84.7 MiB` | `1,024 MiB` | `45 / 9` |
| `ros2_fastrtps_loan` | `69.3 → 69.9 → 71.2 → 73.8 MiB` | `108.6 → 123.5 → 148.0 → 207.9 MiB` | `8.00 KiB` | `270 / 143` |
| `ros2_fastrtps` | `1.26 → 1.88 → 3.13 → 5.62 MiB` | `58.6 → 75.5 → 107.8 → 173.4 MiB` | `8.00 KiB` | `270 / 135` |
| `ros2_cyclonedds` | `8.00 KiB` | `42.1 → 65.0 → 99.0 → 169.4 MiB` | `8.00 KiB` | `99 / 108` |

#### M2a / M2b: 90 s Sustained Soak (`15 s` Warmup + `75 s` Soak) & Sanitizer Gate

`M2b` (`bench_m2_sanitizer`, `ASAN_OPTIONS=detect_leaks=1:halt_on_error=1:exitcode=77`, `UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1`): `inline_64=PASS`, `rawpool_1m=PASS`, `serialized_nested4k=PASS`, `blackboard=PASS`, `lifecycle=PASS`, `shm_residual_bytes=0`, exit code `0`.

| Transport | Payload @ Rate | End `PSS` | Post-Warmup Δ`PSS` | OLS `PSS` Slope (`KiB/h`) | `pub_arena` (`KiB`) | `p50` / `p99` | Drops | `/dev/shm` Residual |
| :--- | :--- | ---: | ---: | ---: | ---: | :--- | ---: | ---: |
| `miniAWARCH_ipc` | `64 B @ 1000 Hz` | `2.11 MiB` | `0.0 KiB` | **`0.0`** | `132` | `0.74 / 1.18 µs` | `0` | `0 B` |
| `miniAWARCH_ipc` | `1 MiB @ 100 Hz` | `10.1 MiB` | `0.0 KiB` | **`0.0`** | `132` | `1.66 / 2.18 µs` | `0` | `0 B` |
| `iceoryx2` | `64 B @ 1000 Hz` | `3.38 MiB` | `0.0 KiB` | `0.0` | `-` | `1.22 / 1.60 µs` | `0` | `16 B` |
| `iceoryx2` | `1 MiB @ 100 Hz` | `4.38 MiB` | `0.0 KiB` | `0.0` | `-` | `2.11 / 4.48 µs` | `0` | `16 B` |
| `horus` | `64 B @ 1000 Hz` | `1.68 MiB` | `0.0 KiB` | `0.0` | `-` | `0.80 / 1.12 µs` | `0` | `0 B` |
| `horus` | `1 MiB @ 100 Hz` | `130.9 MiB` | `0.0 KiB` | `0.0` | `-` | `2.37 / 4.90 µs` | `0` | `1,024 MiB` |
| `ros2_fastrtps` | `64 B @ 1000 Hz` | `33.9 MiB` | `0.0 KiB` | `0.0` | `5,792` | `70.2 / 176 µs` | `53` | `8.00 KiB` |
| `ros2_fastrtps` | `1 MiB @ 100 Hz` | `43.6 MiB` | `-15,194 KiB` (oscillating) | `-56,941.3` | `24,296` | `1.24 / 11.4 ms` | `0` | `8.00 KiB` |
| `ros2_fastrtps_loan` | `64 B @ 1000 Hz` | `32.1 MiB` | `0.0 KiB` | `0.0` | `5,828` | `80.3 / 163 µs` | `87` | `8.00 KiB` |
| `ros2_fastrtps_loan` | `1 MiB @ 100 Hz` | `51.5 MiB` | `0.0 KiB` | `0.0` | `6,856` | `177 / 299 µs` | `9` | `8.00 KiB` |
| `ros2_cyclonedds` | `64 B @ 1000 Hz` | `16.5 MiB` | `+52.0 KiB` (`R²=0.972`) | `2,238.4` | `4,040` | `40.4 / 112 µs` | `0` | `8.00 KiB` |
| `ros2_cyclonedds` | `1 MiB @ 100 Hz` | `51.9 MiB` | `+364.0 KiB` (oscillating) | `-48,371.3` | `23,580` | `2.55 / 115 ms` | `18` | `8.00 KiB` |

#### M3: Process Churn & `SIGKILL` Crash Recovery (`1 MiB @ 100 Hz`)

| Transport | `M3a` Graceful (`30×`) | `M3b` Mid-Borrow `sub_kill` (`20×`) | `M3c` `pub_kill` (`15×`) | `M3c` Avg / Max Reconnect | Peak `/dev/shm` Residual |
| :--- | :--- | :--- | :--- | :--- | ---: |
| `miniAWARCH_ipc` | `30/30 PASS` (`0` starvation) | `20/20 PASS` (`100%` reclaim) | `15/15 PASS` | `94.7 / 96.5 ms` (`10`-frame window) | **`0 B`** |
| `iceoryx2` | `30/30 PASS` | `20/20 PASS` (`100%` reclaim) | `15/15 PASS` | `100.3 / 104.3 ms` (`10`-frame window) | `16 B` |
| `horus` | `30/30 PASS` | `20/20 PASS` | `15/15 PASS` | `282.7 / 2,755 ms` | `1,024 MiB` |
| `ros2_cyclonedds` | `30/30 PASS` | `20/20 PASS` | `15/15 PASS` | `142.5 / 149.3 ms` | `8.00 KiB` |
| `ros2_fastrtps` | `30/30 PASS` | **`FAILED` (`0/20`, did not hold msg)** | `15/15 PASS` | `738.0 / 3,032 ms` | `4.82 MiB` |
| `ros2_fastrtps_loan` | `30/30 PASS` | `20/20 PASS` | `15/15 PASS` | `1,014 / 2,943 ms` | `257.8 MiB` |

#### M4a / M4b: Slow Subscriber Backpressure & Concurrent Memory Pressure (`~2.18–2.44 GiB` Stressor, `0` OOM Kills)

- **`M4a_slow_sub` (`100 ms` delay) peak aggregate `PSS`**:
  - `64 B`: `miniAWARCH_ipc_latest` `2.14 MiB` (`p50 366 µs`, `0 B` residual), `miniAWARCH_ipc_seq` `2.14 MiB` (`p50 7.27 ms`, `0 B`), `horus` `1.68 MiB` (`p50 1.42 s`, `0 B`), `iceoryx2` `3.38 MiB` (`p50 15.5 ms`, `16 B`), `ros2_cyclonedds` `17.0 MiB` (`p50 15.6 ms`, `8.00 KiB`), `ros2_fastrtps` `32.3 MiB` (`p50 15.6 ms`, `8.00 KiB`), `ros2_fastrtps_loan` `32.6 MiB` (`p50 15.7 ms`, `8.00 KiB`).
  - `1 MiB`: `miniAWARCH_ipc_latest` `10.1 MiB` (`p50 2.19 ms`, `0 B` residual), `miniAWARCH_ipc_seq` `10.1 MiB` (`p50 61.4 ms`, `0 B`), `iceoryx2` `20.4 MiB` (`p50 155 ms`, `16 B`), `ros2_fastrtps_loan` `51.9 MiB` (`p50 154 ms`, `8.00 KiB`), `ros2_fastrtps` `62.9 MiB` (`p50 156 ms`, `8.00 KiB`), `ros2_cyclonedds` `72.5 MiB` (`p50 158 ms`, `8.00 KiB`), `horus` `130.9 MiB` (`p50 1.27 s`, `1,024 MiB`).
- **`M4b_mem_pressure` (`1 MiB @ 100 Hz` & `64 B @ 1000 Hz`)**:

| Transport | Payload | Peak `PSS` | `Locked` | `pub_majflt` | `p50` | `p99` | `p99.9` | `max` | Drops | `/dev/shm` Residual |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `miniAWARCH_ipc_mlock` | `1 MiB` | `12.1 MiB` | `12.1 MiB` | **`65`** | `1.60 µs` | **`1.66 ms`** | `11.7 ms` | `21.7 ms` | `0` | `0 B` |
| `miniAWARCH_ipc` | `1 MiB` | `9.80 MiB` | `0 B` | `2,112` | **`1.18 µs`** | `2.84 ms` | `8.02 ms` | `16.4 ms` | `0` | `0 B` |
| `horus` | `1 MiB` | `130.8 MiB` | `0 B` | `16,694` | `3.30 µs` | `343 µs` | `3.47 ms` | `8.35 ms` | `0` | `1,024 MiB` |
| `iceoryx2` | `1 MiB` | `5.31 MiB` | `0 B` | `577` | `3.30 µs` | `1.89 ms` | `4.47 ms` | `8.41 ms` | `0` | `16 B` |
| `ros2_fastrtps_loan` | `1 MiB` | `53.0 MiB` | `0 B` | `177` | `189 µs` | `4.94 ms` | `13.7 ms` | `21.9 ms` | `8` | `8.00 KiB` |
| `ros2_fastrtps` | `1 MiB` | `61.6 MiB` | `0 B` | `165` | `1.46 ms` | `51.8 ms` | `119 ms` | `123 ms` | `0` | `8.00 KiB` |
| `ros2_cyclonedds` | `1 MiB` | `58.6 MiB` | `0 B` | `424` | `113 ms` | `189 ms` | `245 ms` | `259 ms` | `445` | `8.00 KiB` |
| `miniAWARCH_ipc` | `64 B` | `1.80 MiB` | `0 B` | `72` | **`352 ns`** | `3.59 ms` | **`7.16 ms`** | **`14.2 ms`** | `0` | `0 B` |
| `miniAWARCH_ipc_mlock` | `64 B` | `4.12 MiB` | `4.12 MiB` | `137` | **`352 ns`** | `3.79 ms` | `7.76 ms` | `24.0 ms` | `0` | `0 B` |
| `horus` | `64 B` | `1.62 MiB` | `0 B` | `64` | `576 ns` | `3.03 ms` | `10.0 ms` | `18.2 ms` | `0` | `0 B` |
| `iceoryx2` | `64 B` | `3.32 MiB` | `0 B` | `70` | `896 ns` | `6.26 ms` | `13.2 ms` | `16.0 ms` | `31` | `16 B` |
| `ros2_fastrtps_loan` | `64 B` | `31.6 MiB` | `0 B` | `194` | `93.9 µs` | `8.48 ms` | `14.4 ms` | `26.2 ms` | `68` | `8.00 KiB` |
| `ros2_cyclonedds` | `64 B` | `16.1 MiB` | `0 B` | `91` | `50.0 µs` | `8.63 ms` | `14.9 ms` | `16.2 ms` | `322` | `8.00 KiB` |
| `ros2_fastrtps` | `64 B` | `32.9 MiB` | `0 B` | `66` | `78.3 µs` | `12.5 ms` | `25.9 ms` | `41.3 ms` | `140` | `8.00 KiB` |

#### M5a / M5b: Cross-Process `Blackboard` Scaling (`1024` Keys × `2 / 8 / 16` Procs) & `SIGKILL` Recovery

| Transport | `P=2` `PSS` | `P=8` `PSS` | `P=16` `PSS` | `/dev/shm` (+ root) | FDs (`P=16`) | Hot `uordblks` Δ | `p50` / `p99` (`P=16`) | Residual |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- | ---: |
| `miniAWARCH_blackboard` | `3.43 MiB` | `5.48 MiB` | **`7.85 MiB`** | `270 KiB` | `64` | `0 B` | `96 / 128 ns` | `0 B` |
| `pthread_rwlock_shm` | `3.05 MiB` | `5.10 MiB` | `7.48 MiB` | `80.1 KiB` | `48` | `0 B` | `64 / 320 ns` | `0 B` |
| `iceoryx2_blackboard` | `3.53 MiB` | `6.74 MiB` | `10.5 MiB` | `570 KiB` (+ `25.1 KiB`) | `96` | `0 B` | `64 / 320 ns` | `16 B` |

`M5b` (`miniAWARCH_blackboard`, `20` consecutive writer `SIGKILL` cycles under `fcntl(F_OFD_SETLK)`): `20/20 PASS`, `hot_uordblks_delta_b = 0`, `residual_files = 0`, recovery `p50 / p99 = 2.05 / 2.95 ms`.

### Measurement Notes & Observed Methodological Boundaries

- **Ring topology (`M1b`)**: all six transports run an `N`-process, `N`-topic ring (`topic_i -> topic_(i+1)%N`) at `20 Hz` per hop with identical process counts (`N = 2..32` at `256 B`, `N = 2..16` at `64 KiB`).
- **Page residency & slot recycling (`M1c`, `M2a`, `M4a`, `M4b`)**: both `miniAWARCH` and `iceoryx2` touch every `4 KiB` page of `1 MiB` and `4 MiB` payloads before publishing. `miniAWARCH` `RawPool` cycles through its fixed 8-slot shared-memory ring (`8 MiB` / `32 MiB`), so aggregate `PSS` includes all 8 resident frame slots while `/dev/shm` stays constant across `N = 1..8`. `iceoryx2` allocates subscriber-scaled `/dev/shm` pools (`152 → 656 MiB` at `4 MiB`) and recycles hot slots when subscribers keep up (`Pss_Shmem ≈ 4.1 MiB` in `M1c`), faulting additional pool pages in when subscribers lag (`M4a` `1 MiB` `PSS` rises to `20.4 MiB`).
- **ROS 2 `/dev/shm` residuals**: every `ROS 2 Jazzy` run leaves two `4,096 B` `lttng-ust-wait-*` tracing files (`8.00 KiB`) in `/dev/shm`, reflected in `shm_residual_bytes`. Under `M3c` publisher `SIGKILL` (`15×`), `ros2_fastrtps` leaves `4.82 MiB` and `ros2_fastrtps_loan` leaves `257.8 MiB` of orphaned Fast DDS shared-memory segments.
- **Leak oracle & Linux `SPLIT_RSS_COUNTING` (`M2a`)**: all 12 cells pass the critical-metric OLS leak oracle (`agg_pss_kb`, `pss_anon_kb`, `shm_bytes`, `open_fds`, `threads`), and both `miniAWARCH_ipc` cells record `0.0 KiB/h` (`CI [0.0, 0.0]`) for `agg_pss_kb` and `pss_anon_kb`. On Linux `5.15`, deferred per-thread RSS counter flushes trigger non-critical `agg_vmhwm_kb` flags on four cells (`miniAWARCH_ipc` `64 B`/`1 MiB`, `iceoryx2` `64 B`, `ros2_cyclonedds` `1 MiB`) while `smaps_rollup` `Pss` tracks exact resident pages.
- **Reconnect confirmation window (`M3c`)**: all transports confirm `10` epoch-tagged post-restart frames at `100 Hz` after each publisher `SIGKILL`, so reported averages (`94.7 ms` in `miniAWARCH`, `100.3 ms` in `iceoryx2`) include the `~90 ms` confirmation window, giving sub-10 ms net reconnection for both `miniAWARCH` and `iceoryx2`.
- **Concurrent memory pressure under `SCHED_OTHER` (`M4b`)**: `mem_stressor` scales dynamically to `MemAvailable`, reaching `2,179–2,435 MiB` anonymous pressure with `0` OOM kills. Enabling `mlockall(MCL_CURRENT | MCL_FUTURE)` locks `12.1 MiB` (`1 MiB` workload), cutting publisher major page faults by `32.5×` (`2,112 → 65`) and lowering `p99` from `2.84 ms` to `1.66 ms`; `p99.9` and `max` under standard `SCHED_OTHER` include host direct-reclaim and scheduler preemption.

## Linux HAL Peripheral Benchmarks (H0–H5)

### Methodology & Scenarios

The HAL suite (`benchmark/hal/`, driven by [run_hal_benchmarks.py](run_hal_benchmarks.py) and [run_hal_benchmarks.sh](run_hal_benchmarks.sh)) runs directly on bare-metal Linux hardware with real `/dev/gpiochip*`, `/dev/spidev*`, `/sys/class/pwm/pwmchip*`, and Linux `openpty` + `termios2` paths. Cooling-fan and tachometer PWM chips are automatically rejected before any write, and GPIO benchmarking runs read-only unless `--gpio-allow-output` is explicitly passed. All peers (`c-periphery v2.5.2`, `libgpiod v2.3.2` C and C++, standalone `Asio 1.32.0`, plus raw kernel uAPI, `spidev_test`-style `calloc`, and `std::ofstream` baselines) are built from source on the target with `-O3 -mcpu=native`. Every measurement records unfiltered order statistics (`min`, `p50`, `p95`, `p99`, `p99.9`, `max`), exact hot-path heap allocations (`--wrap=malloc/calloc/realloc`), open file descriptor delta, and `getrusage` page-fault/context-switch counters.

| Scenario | Peripheral & Path | Metric & Parameters | Libraries Covered |
| :--- | :--- | :--- | :--- |
| **H0: Hardware Provenance** | Board, kernel, governor, compiler, accessible `/dev/*` & `/sys/*` paths | Host environment snapshot (`env_hal.json`) | Host kernel & toolchain |
| **H1: UART (`H1a`–`H1d`)** | `openpty` + `termios2` (`420 kbps` / `2 Mbps`) | `H1a` PTY RTT (`16..1024 B`), `H1b` `1 kHz × 64 B` paced wait, `H1c` non-blocking empty poll, `H1d` queued `64 B` drain | `miniAWARCH` (`UART` + `WaitSet`), `raw_termios2`, `c-periphery v2.5.2`, `Asio 1.32.0` |
| **H2: GPIO v2 (`H2a`, `H2c`, `H2d`)** | `/dev/gpiochip0` character device v2 | `H2a` multi-line `GET_VALUES` (`1, 4, 8, 16` lines), `H2c` in-place `active_low` reconfigure, `H2d` open/request/close lifecycle | `miniAWARCH` (`GPIO`), `raw_gpio_v2`, `libgpiod v2.3.2` (C, C++ prealloc, C++ vector), `c-periphery v2.5.2` |
| **H3: SPI (`H3a`–`H3c`)** | `/dev/spidev0.0` (`10 MHz`) | `H3a` single transfer (`4 B..4 KiB`), `H3b` atomic batch (`2..16 × 16 B`) vs unbatched `N` ioctls, `H3c` `1 kHz` `writeThenRead(1 B + 14 B)` IMU burst | `miniAWARCH` (`SPI` batch & unbatched), `raw_spidev`, `c-periphery v2.5.2`, `spidev_test_calloc` |
| **H4: PWM (`H4a`–`H4c`)** | `/sys/class/pwm/pwmchip0/pwm0` | `H4a` duty update (`10k` ticks), `H4b` ordered `setPeriodAndDuty()` (`2k` ticks), `H4c` sysfs `get_duty_ns` readback (`5k` reads) | `miniAWARCH` (`PWM`), `raw_pwm_pwrite` / `pread`, `c-periphery v2.5.2`, `naive_pwm_ofstream` |
| **H5: Audit & Combined Loop (`H5a`–`H5b`)** | All four peripherals together | `H5a` object size, held FDs, and hot-path heap allocations (`1k` calls); `H5b` combined 4-peripheral tick + `ASan/LSan/UBSan` gate | All libraries (`H5a`), `miniAWARCH` (`H5b` & sanitizer) |

### Reproducing Locally (`H0–H5`)

Run on a bare-metal Linux board with read/write access to the target `/dev/gpiochip*`, `/dev/spidev*`, and `/sys/class/pwm/pwmchip*` nodes:

```bash
bash benchmark/run_hal_benchmarks.sh
```

Results are written to `benchmark/results/hal/` (`env_hal.json`, `raw_hal_results.csv`, `raw_hal_results.json`, `hal_audit.csv`, `hal_sanitizer.txt`, `local_hal_report.md`).

### Jetson Orin Nano Super Reference Results (`H0`–`H5`)

Captured bare-metal on **NVIDIA Jetson Orin Nano Super** (`aarch64`, 6× Cortex-A78AE across 2×3 clusters, Linux `5.15.148-tegra`, `schedutil` `1.19–1.73 GHz`, standard `SCHED_OTHER`, GCC `13.4.0`, commit `9edc66b`, `v0.0.1-alpha`, real `/dev/gpiochip0`, `/dev/spidev0.0` at `10 MHz`, and `/sys/class/pwm/pwmchip0/pwm0`). All 118 benchmark rows recorded `0` errors and `0` steady-state page faults; `bench_h5_sanitizer` (`ASan + LSan + UBSan`) passed with `0` errors, `0` leaks, and `0 B` hot-path heap allocations.

#### H1: UART (`openpty` + `termios2`)

| Sub-Scenario | Library | `p50` | `p99` | `p99.9` | Throughput (`ops/s`) | Hot Allocs | FDs | Notes |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| **H1d** `64 B` buffered drain | `miniAWARCH_uart` | **`1.60 µs`** | `2.78 µs` | `7.27 µs` | `44,269` | `0 B` | `1` | `1` syscall `readSome()` |
| **H1d** `64 B` buffered drain | `raw_termios2` | `2.37 µs` | `2.78 µs` | `5.22 µs` | `42,425` | `0 B` | `1` | `1` syscall `read()` |
| **H1d** `64 B` buffered drain | `asio_serial_sync` | `2.43 µs` | `2.62 µs` | `4.16 µs` | `41,898` | `0 B` | `4` | `io_context` + serial fd |
| **H1d** `64 B` buffered drain | `c_periphery_serial` | `3.84 µs` | `4.51 µs` | `12.9 µs` | `43,845` | `0 B` | `1` | `2` syscalls (`select` + `read`) |
| **H1b** `1 kHz × 64 B` wait | `raw_termios2` | `20.8 µs` | `128 µs` | `2.12 ms` | `1,000` | `0 B` | `1` | `ppoll` non-blocking |
| **H1b** `1 kHz × 64 B` wait | `miniAWARCH_uart_waitset` | `25.0 µs` | **`57.2 µs`** | `570 µs` | `1,000` | `0 B` | `1` | `UART` + `WaitSet` |
| **H1b** `1 kHz × 64 B` wait | `miniAWARCH_uart_event_mux` | `31.3 µs` | `318 µs` | `8.84 ms` | `1,001` | `0 B` | `2` | `WaitSet` (`Event` + `UART` fd) |
| **H1b** `1 kHz × 64 B` wait | `asio_serial_async` | `32.6 µs` | `212 µs` | `515 µs` | `1,001` | `0 B` | `4` | `Asio 1.32.0` epoll async |
| **H1b** `1 kHz × 64 B` wait | `c_periphery_serial` | `33.9 µs` | `341 µs` | `2.09 ms` | `1,000` | `0 B` | `1` | `select()` loop |
| **H1c** empty poll (`420 kbps`) | `miniAWARCH_uart` | `1.63 µs` | `1.70 µs` | `2.21 µs` | `569,761` | `0 B` | `1` | `termios2` arbitrary baud |
| **H1c** empty poll (`420 kbps`) | `raw_termios2` | `1.34 µs` | `—` | `—` | `—` | `0 B` | `1` | `termios2` `read(2)` `EAGAIN` |
| **H1c** empty poll (fallback `115200`) | `c_periphery_serial` | `928 ns` | `—` | `—` | `—` | `0 B` | `1` | POSIX `termios` rejects `420 kbps`; `select(0)` |
| **H1a** PTY RTT (`64 B` / `1 KiB`) | `miniAWARCH_uart` | `37.7 / 48.4 µs` | `52.1 / 69.7 µs` | `107 / 127 µs` | `25,631 / 19,367` | `0 B` | `1` | Parity with `raw_termios2` (`37.7 / 42.6 µs`) |

#### H2: GPIO v2 (`/dev/gpiochip0`, Input-Only Safe Probe)

| Sub-Scenario | Library | `p50` | `p99` | `p99.9` | Hot Allocs (`calls / bytes`) | FDs | Notes |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| **H2a** `1` / `4` / `8` / `16` lines | `raw_gpio_v2` | `2.72 / 9.18 / 17.4 / 33.9 µs` | `2.94 / 9.22 / 17.5 / 34.3 µs` | `38.3 µs` (`16L`) | `0 / 0 B` | `1` | `1` atomic `GET_VALUES` ioctl |
| **H2a** `1` / `4` / `8` / `16` lines | `miniAWARCH_gpio` | **`2.62 / 9.18 / 17.4 / 33.9 µs`** | `2.69 / 9.25 / 17.5 / 36.3 µs` | `47.6 µs` (`16L`) | **`0 / 0 B`** | **`1`** | Matches raw kernel uAPI |
| **H2a** `1` / `4` / `8` / `16` lines | `libgpiod_c` (`v2.3.2`) | `2.59 / 9.22 / 17.4 / 34.1 µs` | `2.66 / 9.54 / 17.6 / 34.4 µs` | `38.6 µs` (`16L`) | `0 / 0 B` | `1` | C API opaque heap handle |
| **H2a** `1` / `4` / `8` / `16` lines | `libgpiod_cxx_prealloc` | `2.72 / 9.31 / 17.6 / 34.1 µs` | `2.75 / 9.41 / 17.7 / 34.7 µs` | `39.8 µs` (`16L`) | `20,000 / 1.22 MiB` (`16L`) | `1` | Prealloc overload still allocates `2×/call` |
| **H2a** `4` / `8` / `16` lines | `libgpiod_cxx_vec` | `9.38 / 17.6 / 34.2 µs` | `9.44 / 17.7 / 34.8 µs` | `40.0 µs` (`16L`) | `30,000 / 1.83 MiB` (`16L`) | `1` | Returns new `std::vector` per call |
| **H2a** `1` / `4` / `8` / `16` lines | `c_periphery_gpio` | `2.59 / 10.4 / 20.4 / 40.4 µs` | `2.66 / 10.5 / 20.5 / 42.9 µs` | `103 µs` (`16L`) | `0 / 0 B` | `32` (`2N`) | `N` non-atomic single-line ioctls |
| **H2c** `active_low` reconfigure | `miniAWARCH_gpio` | **`4.80 µs`** | `4.90 µs` | `5.99 µs` | `0 / 0 B` | `1` | In-place `SET_CONFIG` (`3.64×` vs `c-periphery`) |
| **H2c** `active_low` reconfigure | `libgpiod_c` / `libgpiod_cxx` | `4.87 / 4.90 µs` | `4.93 / 4.90 µs` | `7.88 / 7.01 µs` | `0 / 0 B` | `1` | In-place `SET_CONFIG` |
| **H2c** `active_low` reconfigure | `c_periphery_gpio` | `17.5 µs` | `20.2 µs` | `103 µs` | `0 / 0 B` | `2` | Closes and reopens line fd |
| **H2d** open/request/close (`400×`) | `miniAWARCH_gpio` | **`27.2 µs`** | `29.1 µs` | `36.5 µs` | **`0 / 0 B`** | `1` | `2.10×` vs `libgpiod_c`, `2.23×` vs `libgpiod_cxx` |
| **H2d** open/request/close (`400×`) | `libgpiod_c` / `libgpiod_cxx` | `57.1 / 60.6 µs` | `64.4 / 72.5 µs` | `156 / 316 µs` | `3.2k (686 KiB)` / `9.2k (1.31 MiB)` | `1` | Heap-allocated request objects |
| **H2d** open/request/close (`400×`) | `c_periphery_gpio` | `22.8 µs` | `24.0 µs` | `30.6 µs` | `400 / 71.9 KiB` | `2` | Holds chip + line fd |

#### H3: SPI (`/dev/spidev0.0` at `10 MHz`)

| Sub-Scenario | Library | `p50` | `p99` | `p99.9` | Throughput (`ops/s`) | Hot Allocs (`calls / bytes`) | Notes |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| **H3b** `2×` / `4×` / `8×` / `16×16 B` | `raw_spidev_batch` | `443 / 534 / 715 µs / 1.08 ms` | `979 µs / 1.09 / 1.18 / 1.29 ms` | `1.77 ms` (`16×`) | `938` (`16×`) | `0 / 0 B` | `1` `SPI_IOC_MESSAGE(N)` ioctl |
| **H3b** `2×` / `4×` / `8×` / `16×16 B` | `miniAWARCH_spi_batch` | **`446 / 533 / 712 µs / 1.08 ms`** | `979 µs / 1.07 / 1.24 / 1.50 ms` | `2.23 ms` (`16×`) | `933` (`16×`) | **`0 / 0 B`** | Inline 16-seg array, **`6.81×`** vs unbatched |
| **H3b** `2×` / `4×` / `8×` / `16×16 B` | `c_periphery_spi_batch` | `438 / 536 / 707 µs / 1.07 ms` | `1.02 / 1.07 / 1.19 / 1.45 ms` | `1.81 ms` (`16×`) | `942` (`16×`) | `0 / 0 B` | C99 VLA batching |
| **H3b** `2×` / `4×` / `8×` / `16×16 B` | `spidev_test_calloc_batch` | `449 / 533 / 712 µs / 1.08 ms` | `1.01 / 1.10 / 1.28 / 1.33 ms` | `2.70 ms` (`16×`) | `932` (`16×`) | `1,000 / 500 KiB` (`16×`) | Per-batch `calloc()` |
| **H3b** `2×` / `4×` / `8×` / `16×16 B` | `miniAWARCH_spi_unbatched` | `770 µs / 1.97 / 1.45 / 7.36 ms` | `1.49 / 2.62 / 5.21 / 9.11 ms` | `10.6 ms` (`16×`) | `159` (`16×`) | `0 / 0 B` | `N` separate ioctls |
| **H3a** `4 B` / `256 B` / `4 KiB` | `miniAWARCH_spi` | `44.3 / 713 µs / 3.79 ms` | `899 µs / 1.27 / 4.43 ms` | `1.10 / 1.70 / 4.53 ms` | `5,177 / 1,361 / 262` | `0 / 0 B` | Tracks `raw_spidev` (`37.3 / 711 µs / 3.50 ms`) |
| **H3c** `1 kHz` IMU `1 B + 14 B` | `miniAWARCH_spi` | `258 µs` | `739 µs` | `817 µs` | `1,000` | `0 / 0 B` | `writeThenRead()`, `3` missed ticks on `SCHED_OTHER` |

#### H4: PWM (`/sys/class/pwm/pwmchip0/pwm0`)

| Sub-Scenario | Library | `p50` | `p99` | `p99.9` | Throughput (`ops/s`) | Hot Allocs (`calls / bytes`) | FDs | Notes |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| **H4c** `get_duty_ns` readback | `raw_pwm_pread` | `1.25 µs` | `1.92 µs` | `2.98 µs` | `613,787` | `0 / 0 B` | `3` | Pre-opened fd `pread(0)` |
| **H4c** `get_duty_ns` readback | `miniAWARCH_pwm` | **`1.31 µs`** | **`2.02 µs`** | **`2.66 µs`** | `570,744` | **`0 / 0 B`** | `4` | **`13.2×`** vs `c-periphery` |
| **H4c** `get_duty_ns` readback | `c_periphery_pwm` | `17.3 µs` | `25.3 µs` | `312 µs` | `54,284` | `0 / 0 B` | `0` | `open` + `read` + `close` per call |
| **H4a** `set_duty_ns` (`10k` ticks) | `raw_pwm_pwrite` | `293 µs` | `439 µs` | `1.05 ms` | `3,346` | `0 / 0 B` | `3` | `1` `pwrite` syscall |
| **H4a** `set_duty_ns` (`10k` ticks) | `miniAWARCH_pwm` | **`294 µs`** | `471 µs` | `1.09 ms` | `3,318` | **`0 / 0 B`** | `4` | `to_chars` + `pwrite` (`-28.7 µs` vs `c-periphery`) |
| **H4a** `set_duty_ns` (`10k` ticks) | `c_periphery_pwm` | `322 µs` | `468 µs` | `954 µs` | `3,048` | `0 / 0 B` | `0` | `open` + `write` + `close` per tick |
| **H4a** `set_duty_ns` (`10k` ticks) | `naive_pwm_ofstream` | `332 µs` | `549 µs` | `1.07 ms` | `2,936` | `10,000 / 78.1 MiB` | `0` | `8 KiB` filebuf churn per tick |
| **H4b** `setPeriodAndDuty()` (`2k`) | `miniAWARCH_pwm` | **`586 µs`** | `1.12 ms` | `1.48 ms` | `1,665` | **`0 / 0 B`** | `4` | Matches `raw_pwm` (`586 µs`), `-57.7 µs` vs `c-periphery` (`644 µs`) |

#### H5a / H5b: Resource Audit (`1,000` Hot Calls) & Combined 4-Peripheral Tick

| Peripheral | Library | Object Size | Held FDs | Hot Allocs (`calls / bytes`) | Implementation Summary |
| :--- | :--- | ---: | ---: | ---: | :--- |
| `UART` | `miniAWARCH_uart` / `c-periphery` / `Asio` | `4 B` / `8 B` / `80 B` | `1` / `1` / `4` | `0` / `0` / `0` | `termios2` arbitrary baud vs `termios` vs `io_context` |
| `GPIO` (`4L`) | `miniAWARCH_gpio` / `libgpiod C` / `libgpiod C++ vec` / `c-periphery` | `16 B` / `8 B` / `8 B` / `32 B` | **`1`** / `1` / `1` / `8` | **`0`** / `0` / `3,000 (46.9 KiB)` / `0` | Single-fd atomic bitmask (`0 B` hot heap) |
| `SPI` (`4Seg`) | `miniAWARCH_spi` / `c-periphery` / `spidev_test_calloc` | `4 B` / `8 B` / `4 B` | `1` / `1` / `1` | **`0`** / `0` / `1,000 (125 KiB)` | Inline 16-segment array (`0 B` hot heap) |
| `PWM` | `miniAWARCH_pwm` / `c-periphery` / `std::ofstream` | `56 B` / `8 B` / `520 B` | `4` / `0` / `0` | **`0`** / `0` / `1,000 (7.81 MiB)` | Pre-opened sysfs fds (`0 B` hot heap) |

- **`H5b` Combined 4-Peripheral Loop (`SPI 15 B` + `GPIO 4L` + `UART 32 B` + `PWM` in one thread)**: `p50 = 978 µs`, `p99 = 1.56 ms`, `973.8 Hz` sustained, `0 B` hot allocations, `0/0` page faults, `7` total held FDs, `0` errors. On Tegra Linux `5.15`, `pwm-tegra` `pwrite` (`~293 µs` with `2` voluntary context switches per update) and `spidev0.0` `writeThenRead` (`~258 µs`) place a serialized 4-peripheral tick right at the `1 ms` boundary (`867/1000` missed 1 kHz ticks on `SCHED_OTHER`), showing why slow sysfs PWM or multi-segment SPI I/O should run in a dedicated `Executor` group rather than blocking a 1 kHz IMU thread.
- **Hardware and methodological boundaries**:
  - The `9edc66b` reference capture ran under `schedutil` (`1.19–1.73 GHz`) and standard `SCHED_OTHER` with `1,000` `H1b` samples; under those conditions `H1b` `p99` tails reflect OS scheduling jitter (note `miniAWARCH_uart_event_mux` `p99 = 318 µs` alongside `miniAWARCH_uart_waitset` `57.2 µs`), and fixed-order runs in `H1d` and `H3b` reflect DVFS frequency ramping (`raw_termios2` `2.37 µs` vs `miniAWARCH_uart` `1.60 µs`; unbatched `4×16 B` `1.97 ms` vs `8×16 B` `1.45 ms`). Lock CPU clocks (`jetson_clocks` / `performance` governor) and pass `--fifo` where permitted when running the interleaved harness.
  - In `H5a`, opaque C handle libraries (`c-periphery`, `libgpiod` C) show `sizeof(void*) = 8 B` for the stack pointer while allocating their internal handle structures on the heap at construction; `bench_h5_hal_audit` splits stack handle size from construction-time heap allocations.
  - `H1c` empty-poll `c_periphery_serial` (`928 ns`) runs on POSIX `termios` (unable to configure arbitrary `420 kbps`, falling back to `115200` and polling via `select(0)`), whereas `miniAWARCH_uart` (`1.63 µs`) and `raw_termios2` (`1.34 µs`) execute real `termios2` `420 kbps` configuration and `read(2)` `EAGAIN` classification.
  - `H4a` Tegra `pwm-tegra` hardware register/PM synchronization sets a `~293 µs` floor per write (`raw_pwm_pwrite`), so pre-opened descriptors remove the full `~29 µs` per-tick `open`+`close` VFS overhead (`-28.7 µs` on `H4a`, `-57.7 µs` on `H4b`) and yield `13.2×` speedup on `H4c` readback where no hardware register wait occurs.
  - `H2` runs input-only on `/dev/gpiochip0` (`--gpio-allow-output=false`) to avoid driving floating Jetson 40-pin header nets.
