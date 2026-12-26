# miniAWARCH Multi-Framework IPC Benchmarks

Reproducible cross-process IPC benchmark suites comparing `miniAWARCH` against `Eclipse iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy` (`rmw_fastrtps_cpp`, `rmw_fastrtps_cpp` with Fast DDS DataSharing `LoanedMessage`, and `rmw_cyclonedds_cpp`), and OS baselines (`raw_shm_seqlock`, `AF_UNIX`, `ZeroMQ`, and `pthread_rwlock_shm`).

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
| **S5: Cross-Process `Blackboard`** | Uncontended, cached-time/generation-check, overwrite `set`, 4-level alias, and contended reads (`10 kHz` & busy writer) | `64 B` POD state struct | `miniAWARCH::comm::Blackboard`, `iceoryx2 v0.11.0` `Blackboard`, `pthread_rwlock_shm` |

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
| **M5: Cross-Process `Blackboard` Scaling & Recovery** | `M5a` aggregate `PSS`, `/dev/shm`, `open_fds`, hot-path `uordblks` delta, read `p50`/`p99`; `M5b` `20×` `SIGKILL` writer OFD lock recovery | `16`, `128`, `1024` keys × `2`, `8`, `16` independent processes | `miniAWARCH::comm::Blackboard`, `iceoryx2 v0.11.0` `Blackboard`, `pthread_rwlock_shm` |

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

Captured on bare-metal **NVIDIA Jetson Orin Nano Super** (`aarch64`, 6× Cortex-A78AE, Linux `5.15.148-tegra`, `schedutil`, `MemTotal = 7.44 GiB`, `SwapTotal = 16.0 GiB`, `/dev/shm = 3.72 GiB`, GCC `13.3.0`, Clang `18.1.3`, `rustc 1.100.1`, commit `84ff07b2`). Kernel probe (`M0`) confirmed full `smaps_rollup` breakdown (`Pss_Anon`, `Pss_File`, `Pss_Shmem`, `SwapPss`, `Locked`), `mlockall(MCL_CURRENT | MCL_FUTURE)` support (`errno = 0`), and absent `/proc/pressure/memory`.

#### M1a: 2-Process Baseline (`64 B`, `active_steady`)

| Transport | Agg. `PSS` (`KiB`) | `Pss_Anon` / `File` / `Shmem` (`KiB`) | `USS` (`KiB`) | `/dev/shm` | Residual | FDs | Threads | `p50` |
| :--- | ---: | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `miniAWARCH_ipc` | `2,131` | `520 / 1,607 / 4` | `520` | `832 B` | `0 B` | `12` | `2` | `960 ns` |
| `miniAWARCH_ipc_mlock` | `4,696` | `1,204 / 3,488 / 4` | `1,204` | `832 B` | `0 B` | `12` | `2` | `384 ns` |
| `horus` | `1,629` | `300 / 1,311 / 18` | `312` | `9.73 KiB` | `0 B` | `9` | `2` | `1.28 µs` |
| `iceoryx2` | `3,474` | `1,356 / 2,098 / 20` | `1,356` | `6.70 KiB` | `16 B` | `14` | `2` | `896 ns` |
| `ros2_cyclonedds` | `19,516` | `7,832 / 11,676 / 8` | `7,960` | `0 B` | `0 B` | `31` | `24` | `141 µs` |
| `ros2_fastrtps_loan` | `36,237` | `16,712 / 18,221 / 1,304` | `17,884` | `1.30 MiB` | `0 B` | `87` | `31` | `110 µs` |
| `ros2_fastrtps` | `37,910` | `18,532 / 18,106 / 1,272` | `19,680` | `1.25 MiB` | `0 B` | `87` | `30` | `151 µs` |

#### M1b: Multi-Process Ring Scaling (`256 B` at `N = 2..32`, `64 KiB` at `N = 2..16`)

| Transport | `256 B` `N=2` `PSS` | `256 B` `N=16` `PSS` | `256 B` `N=32` `PSS` | `256 B` `N=32` `/dev/shm` | `256 B` `N=32` FDs / Threads | `64 KiB` `N=16` `PSS` | `64 KiB` `N=16` `/dev/shm` |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `miniAWARCH_ipc` | `2.23 MiB` | `7.66 MiB` | **`12.8 MiB`** | `122 KiB` | `224 / 32` | **`15.7 MiB`** | `8.03 MiB` |
| `horus` | `1.66 MiB` | `5.01 MiB` | `7.97 MiB` | `1.05 MiB` | `192 / 32` | `139.5 MiB` | `128.0 MiB` |
| `iceoryx2` | `3.90 MiB` | `18.1 MiB` | `34.0 MiB` | `442 KiB` | `224 / 32` | `18.0 MiB` | `38.1 MiB` |
| `ros2_cyclonedds` | `21.0 MiB` | `109.9 MiB` | `202.5 MiB` | `0 B` | `601 / 384` | `116.1 MiB` | `0 B` |
| `ros2_fastrtps` | `35.1 MiB` | `169.8 MiB` | `424.4 MiB` | `20.0 MiB` | `1,767 / 480` | `261.1 MiB` | `9.98 MiB` |
| `ros2_fastrtps_loan` | `39.4 MiB` | `180.3 MiB` | `447.4 MiB` | `20.6 MiB` | `1,767 / 512` | `257.3 MiB` | `11.4 MiB` |

#### M1c: 1-to-N Large-Payload Fan-Out (`4 MiB`, `N = 1, 2, 4, 8` Subscribers)

| Transport | `/dev/shm` `N = 1 → 2 → 4 → 8` | Agg. `PSS` `N = 1 → 2 → 4 → 8` | Residual (`N=8`) | FDs / Threads (`N=8`) |
| :--- | :--- | :--- | ---: | ---: |
| `miniAWARCH_ipc` | **`32.0 → 32.0 → 32.0 → 32.1 MiB`** | **`34.1 → 34.9 → 35.6 → 36.5 MiB`** | `0 B` | `54 / 9` |
| `iceoryx2` | `152 → 224 → 368 → 656 MiB` | `3.39 → 4.54 → 6.64 → 10.4 MiB` | `16 B` | `63 / 9` |
| `horus` | `1,024 → 1,024 → 1,024 → 1,024 MiB` | `65.7 → 66.0 → 66.6 → 67.1 MiB` | `1,024 MiB` | `54 / 9` |
| `ros2_fastrtps_loan` | `69.3 → 69.9 → SIGABRT (71.2 MiB res.) → 73.8 MiB` | `41.8 → 52.4 → SIGABRT → 112.3 MiB` | `0 B` (`71.2 MiB` at `N=4`) | `479 / 136` |
| `ros2_fastrtps` | `1.25 → 1.87 → 3.12 → 5.62 MiB` | `61.8 → 70.4 → 104.5 → 158.8 MiB` | `51.2 KiB` | `419 / 92` |
| `ros2_cyclonedds` | `0 B` | `50.8 → 80.1 → 199.7 → 170.2 MiB` | `0 B` | `164 / 100` |

#### M2a / M2b: 90 s Sustained Soak (`15 s` Warmup + `75 s` Soak) & Sanitizer Gate

`M2b` (`bench_m2_sanitizer`, `ASAN_OPTIONS=detect_leaks=1:halt_on_error=1:exitcode=77`, `UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1`): `inline_64=PASS`, `rawpool_1m=PASS`, `serialized_nested4k=PASS`, `blackboard=PASS`, `shm_residual_bytes=0`, exit code `0`.

| Transport | Payload @ Rate | End `PSS` | Post-Warmup Δ`PSS` | OLS `PSS` Slope (`KiB/h`) | `pub_arena` (`KiB`) | `p50` / `p99` | Drops | `/dev/shm` Residual |
| :--- | :--- | ---: | ---: | ---: | ---: | :--- | ---: | ---: |
| `miniAWARCH_ipc` | `64 B @ 1000 Hz` | `2.10 MiB` | `0.0 KiB` | **`0.0`** | `132` | `0.86 / 1.15 µs` | `0` | `0 B` |
| `miniAWARCH_ipc` | `1 MiB @ 100 Hz` | `10.1 MiB` | `+20.0 KiB` (flat `30..90 s`) | `458.9` | `132` | `9.44 / 11.5 µs` | `0` | `0 B` |
| `iceoryx2` | `64 B @ 1000 Hz` | `3.52 MiB` | `+12.0 KiB` | `59.9` | `-` | `0.90 / 1.41 µs` | `0` | `16 B` |
| `iceoryx2` | `1 MiB @ 100 Hz` | `3.44 MiB` | `+60.0 KiB` | `2,811.9` | `-` | `0.93 / 1.38 µs` | `0` | `16 B` |
| `horus` | `64 B @ 1000 Hz` | `1.63 MiB` | `0.0 KiB` | `0.0` | `-` | `0.90 / 2.82 µs` | `0` | `0 B` |
| `horus` | `1 MiB @ 100 Hz` | `130.7 MiB` | `+2.0 KiB` | `55.5` | `-` | `2.69 / 4.96 µs` | `0` | `1,024 MiB` |
| `ros2_fastrtps` | `64 B @ 1000 Hz` | `33.8 MiB` | `+4.0 KiB` | `15.0` | `6,332` | `116 / 182 µs` | `91` | `0 B` |
| `ros2_fastrtps` | `1 MiB @ 100 Hz` | `71.5 MiB` | `0.0 KiB` | `0.0` | `129,480` | `1.56 / 2.23 ms` | `0` | `0 B` |
| `ros2_fastrtps_loan`* | `64 B @ 1000 Hz` | `37.8 MiB` | `+8.0 KiB` | `30.0` | `6,332` | `107 / 210 µs` | `192` | `0 B` |
| `ros2_fastrtps_loan`* | `1 MiB @ 100 Hz` | `57.5 MiB` | `0.0 KiB` | `0.0` | `129,480` | `1.36 / 1.84 ms` | `0` | `0 B` |
| `ros2_cyclonedds` | `64 B @ 1000 Hz` | `21.5 MiB` | `+64.0 KiB` (`R²=0.959`) | `2,228.5` | `4,448` | `89.4 / 181 µs` | `0` | `0 B` |
| `ros2_cyclonedds` | `1 MiB @ 100 Hz` | `49.7 MiB` (peak `57.4`) | `-824.0 KiB` (oscillating) | `38,236.4` | `18,608` | `2.61 / 4.63 ms` | `131` | `0 B` |

#### M3: Process Churn & `SIGKILL` Crash Recovery (`1 MiB @ 100 Hz`)

| Transport | `M3a` Graceful (`30×`) | `M3b` Mid-Borrow `sub_kill` (`20×`) | `M3c` `pub_kill` (`15×`) | `M3c` Avg / Max Reconnect | Peak `/dev/shm` Residual |
| :--- | :--- | :--- | :--- | :--- | ---: |
| `miniAWARCH_ipc` | `30/30 PASS` (`0` starvation) | `20/20 PASS` (`100%` reclaim) | `15/15 PASS` | `44.7 / 46.9 ms` (`5`-frame window) | **`0 B`** |
| `iceoryx2` | `30/30 PASS` | `20/20 PASS` (`100%` reclaim) | `15/15 PASS` | `97.2 / 98.0 ms` (`10`-frame window) | `16 B` |
| `horus` | `30/30 PASS` | `20/20 PASS` | `15/15 PASS` | `-` (see notes) | `1,024 MiB` |
| `ros2_cyclonedds` | `30/30 PASS` | `20/20 PASS` | `15/15 PASS` | `158.6 / 204.0 ms` | `0 B` |
| `ros2_fastrtps` | `30/30 PASS` | **`FAILED` (`0/20`, did not hold msg)** | `15/15 PASS` | `1,960 / 2,946 ms` | `1.25 MiB` |
| `ros2_fastrtps_loan`* | `30/30 PASS` | `20/20 PASS` | `15/15 PASS` | `1,769 / 2,949 ms` | `2.25 MiB` |

#### M4a / M4b: Slow Subscriber Backpressure & Concurrent Memory Pressure (`~634–670 MiB` Stressor, `0` OOM Kills)

- **`M4a_slow_sub` (`64 B`, `100 ms` delay) peak aggregate `PSS`**: `miniAWARCH_ipc` `2.11 MiB` (`0 B` residual), `horus` `1.65 MiB` (`0 B`), `iceoryx2` `3.48 MiB` (`16 B`), `ros2_cyclonedds` `21.5 MiB` (`0 B`), `ros2_fastrtps` `35.9 MiB` (`0 B`), `ros2_fastrtps_loan`* `37.8 MiB` (`0 B`).
- **`M4b_mem_pressure` (`1 MiB @ 100 Hz` & `64 B @ 1000 Hz`)**:

| Transport | Payload | Peak `PSS` | `Locked` | `pub_majflt` | `p50` | `p99` | `p99.9` | `max` | `/dev/shm` Residual |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `miniAWARCH_ipc_mlock` | `1 MiB` | `12.3 MiB` | `12.3 MiB` | **`1`** | `8.83 µs` | **`13.4 µs`** | **`128 µs`** | **`877 µs`** | `0 B` |
| `miniAWARCH_ipc` | `1 MiB` | `9.78 MiB` | `0 B` | `2,052` | `8.99 µs` | `25.1 µs` | `2.15 ms` | `5.56 ms` | `0 B` |
| `horus` | `1 MiB` | `130.6 MiB` | `0 B` | `16,641` | `2.66 µs` | `17.3 µs` | `4.30 ms` | `12.6 ms` | `1,024 MiB` |
| `ros2_fastrtps_loan`* | `1 MiB` | `53.9 MiB` | `0 B` | `0` | `1.45 ms` | `3.04 ms` | `5.89 ms` | `7.98 ms` | `0 B` |
| `ros2_fastrtps` | `1 MiB` | `69.8 MiB` | `0 B` | `0` | `1.56 ms` | `5.38 ms` | `7.85 ms` | `8.32 ms` | `0 B` |
| `iceoryx2` | `1 MiB` | `3.29 MiB` | `0 B` | `1` | `0.74 µs` | `51.8 µs` | `7.97 ms` | `9.62 ms` | `16 B` |
| `ros2_cyclonedds` | `1 MiB` | `62.2 MiB` | `0 B` | `0` | `2.56 ms` | `7.52 ms` | `13.2 ms` | `15.4 ms` | `0 B` |
| `miniAWARCH_ipc` | `64 B` | `1.77 MiB` | `0 B` | `2` | `352 ns` | `416 ns` | **`896 ns`** | **`109 µs`** | `0 B` |
| `miniAWARCH_ipc_mlock` | `64 B` | `4.34 MiB` | `4.34 MiB` | `1` | `352 ns` | `416 ns` | `77.2 µs` | `142 µs` | `0 B` |
| `horus` | `64 B` | `1.39 MiB` | `0 B` | `1` | `736 ns` | `49.9 µs` | `339 µs` | `761 µs` | `0 B` |
| `iceoryx2` | `64 B` | `3.38 MiB` | `0 B` | `0` | `448 ns` | `65.0 µs` | `3.57 ms` | `8.08 ms` | `16 B` |
| `ros2_cyclonedds` | `64 B` | `18.8 MiB` | `0 B` | `0` | `82.3 µs` | `329 µs` | `533 µs` | `6.69 ms` | `0 B` |
| `ros2_fastrtps` | `64 B` | `39.2 MiB` | `0 B` | `0` | `107 µs` | `375 µs` | `1.07 ms` | `8.60 ms` | `0 B` |

#### M5a / M5b: Cross-Process `Blackboard` Scaling (`1024` Keys × `2 / 8 / 16` Procs) & `SIGKILL` Recovery

| Transport | `P=2` `PSS` | `P=8` `PSS` | `P=16` `PSS` | `/dev/shm` (+ root) | FDs (`P=16`) | Hot `uordblks` Δ | `p50` / `p99` (`P=16`) | Residual |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- | ---: |
| `miniAWARCH_blackboard` | `3.12 MiB` | `4.59 MiB` | **`6.13 MiB`** | `270 KiB` | `64` | `0 B` | `160 / 192 ns` | `0 B` |
| `pthread_rwlock_shm` | `2.94 MiB` | `4.40 MiB` | `5.96 MiB` | `80.1 KiB` | `49` | `0 B` | `96 / 128 ns` | `0 B` |
| `iceoryx2_blackboard` | `3.57 MiB` | `6.90 MiB` | `10.9 MiB` | `570 KiB` (+ `25.1 KiB`) | `112` | `0 B` | `64 / 128 ns` | `16 B` |

`M5b` (`miniAWARCH_blackboard`, `20` consecutive writer `SIGKILL` cycles under `fcntl(F_OFD_SETLK)`): `20/20 PASS`, `hot_uordblks_delta_b = 0`, `residual_files = 0`.

### Measurement Notes & Observed Methodological Boundaries

- **Ring topology & wait strategy (`M1b`)**: in the recorded Jetson dataset, `miniAWARCH` (`50 µs` backoff polling, `p50 ≈ 66–95 µs`), `iceoryx2` (busy-yield polling, `p50 ≈ 1.3–21 µs`), and `horus` (`20 Hz` per-hop pacing, `p50 ≈ 50 ms`) ran an `N`-process ring while `ros2_bench` ran a 1-to-`(N-1)` single-topic fan-out across `N` processes. The current `benchmark/ros2_bench/app/src/mem_bench.cpp` implements an `N`-topic `N`-process ring (`topic_i -> topic_(i+1)%N`).
- **Full-page touching vs. header-only writes (`M1c`, `M2a`, `M4b`)**: in the recorded Jetson dataset, `miniAWARCH` touched every `4 KiB` page of `1 MiB` and `4 MiB` payloads so aggregate `PSS` included resident frame pages (`8 MiB` / `32 MiB`), while `iceoryx2_bench` wrote only the 16-byte header into its `38–656 MiB` `/dev/shm` pools. The current `benchmark/iceoryx2_bench/src/mem_bench.rs` touches every `4 KiB` page before stamping and publishing.
- **Soak page-in & Linux `SPLIT_RSS_COUNTING` (`M2a`)**: in the recorded Jetson dataset, `miniAWARCH` `1 MiB` `+20 KiB` post-warmup delta came from latency-sample vectors finishing demand-paging by `t = 30.2 s` (`PSS` stayed strictly constant at `10,374 KiB` from `30.2 s` to `89.6 s`), and `iceoryx2` `1 MiB` `+60 KiB` (`R² = 0.9954`) matched `8 B × 100 Hz × 75 s` of untouched sample-vector growth. Current benchmark binaries pre-touch fixed-capacity ring latency buffers before `CASE_READY`. On Linux `5.15`, `VmHWM` reflects deferred per-thread RSS counter flushes while `smaps_rollup` `Pss` tracks exact resident pages.
- **Fast DDS Loan profile (`M2a`, `M3`, `M4`)**: rows marked `*` in the recorded Jetson dataset ran `ros2_fastrtps_loan` without the Fast DDS DataSharing XML profile environment variables (default SHM transport path); `benchmark/run_memory_benchmarks.py` exports `FASTRTPS_DEFAULT_PROFILES_FILE` for all `ros2_fastrtps_loan` phases and fails fast when `can_loan_messages()` is false.
- **Reconnect timing window (`M3c`)**: in the recorded Jetson dataset, `miniAWARCH` confirmed post-restart delivery across `5` paced frames (`100 Hz` → `44.7 ms` total, `<10 ms` net reconnection), while `iceoryx2` and `ROS 2` confirmed across `10` paced frames (`97.2 ms` total for `iceoryx2`, `1.77–1.96 s` for `FastDDS`). Current `M3c` benchmark code verifies `10` epoch-tagged post-restart frames across all transports.
- **Backpressure scope (`M4a`)**: the recorded `M4a` summary ran at `64 B` (`100 ms` subscriber delay) and captured peak `PSS`/`RSS`/`VmHWM` plus `/dev/shm` residual bytes; the default `M4a` sweep covers both `64 B` and `1 MiB` (`--m4a-payloads`).
