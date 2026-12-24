# miniAWARCH Multi-Framework IPC Benchmarks

Reproducible cross-process IPC benchmark suite comparing `miniAWARCH` against `Eclipse iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy` (`rmw_fastrtps_cpp`, `rmw_fastrtps_cpp` with Fast DDS DataSharing `LoanedMessage`, and `rmw_cyclonedds_cpp`), and OS baselines (`raw_shm_seqlock`, `AF_UNIX`, `ZeroMQ`, and `pthread_rwlock_shm`).

Only benchmark source code, container definitions, and execution scripts are stored in this directory. Generated outputs (`benchmark/results/`) are gitignored; summary charts and reference numbers are published in the repository [README.md](../README.md) and [docs/README.zh_CN.md](../docs/README.zh_CN.md).

## Methodology & Reference Standards

The benchmark protocol adopts practices established across five public robotics and IPC benchmark projects:

- **[ApexAI/performance_test](https://gitlab.com/ApexAI/performance_test)**: independent OS processes for publishers and subscribers, explicit separation of same-host `CLOCK_MONOTONIC` one-way latency and full round-trip relay latency, standard robotics payload ladder (`16 B` to `4 MiB`), fixed-rate paced workloads (`1 kHz`, `100 Hz`, `30 Hz`), and `rclcpp::WaitSet` plus `LoanedMessage` evaluation.
- **[OSRF TSC-RMW-Reports](https://osrf.github.io/TSC-RMW-Reports/humble/eclipse-cyclonedds-report.html) & [ROS 2 REP-2014](https://reps.openrobotics.org/rep-2014/)**: side-by-side comparison of default DDS transport and zero-copy `LoanedMessage` at `4 MiB @ 30 Hz`, 1-to-N subscriber fan-out scaling with `PSS`/`RSS` accounting, and simultaneous reporting of tail latency, drops, and resource usage.
- **[ros-realtime/reference-system](https://github.com/ros-realtime/reference-system)**: full hardware, kernel, CPU governor, scheduler policy, and compiler provenance recorded alongside every run (`env.json`).
- **[Eclipse iceoryx2 benchmarks](https://github.com/eclipse-iceoryx/iceoryx2/blob/main/benchmarks/README.md)**: in-place shared-memory FlatBuffers pub/sub (`loan_flatbuffer` and `payload_root`) and cross-process `Blackboard` benchmarking.
- **[softmata/horus benchmarks](https://github.com/softmata/horus/blob/main/benchmarks/README.md)**: complete unfiltered order statistics (`min`, `p50`, `p95`, `p99`, `p99.9`, `max`), full RTT reporting without tail halving, separate publisher/subscriber handles with live `Topic::backend_name()` assertions, same-machine raw shared-memory hardware floor (`raw_shm_seqlock`), and per-run host quietness evidence (`ru_minflt`, `ru_majflt`, `ru_nvcsw`, `ru_nivcsw`).

## Scenarios

| Scenario | Metric Definition | Payloads & Topology | Frameworks Covered |
| :--- | :--- | :--- | :--- |
| **S1 — Cross-Process Ping-Pong Full RTT** | Independent process A→B→A full round-trip time on a single `CLOCK_MONOTONIC` clock | `16 B`, `64 B`, `256 B`, `4 KiB`, `64 KiB`, `1 MiB`, `4 MiB` (zero-copy and value-copy separated) | `miniAWARCH`, `iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy` (`FastDDS`, `FastDDS Loan`, `CycloneDDS`), `raw_shm_seqlock`, `AF_UNIX`, `ZeroMQ` |
| **S2 — Fixed-Rate Paced One-Way** | Same-host `CLOCK_MONOTONIC` `t_recv - t_send` under `clock_nanosleep(TIMER_ABSTIME)` | `1 kHz × 64 B` (10k), `100 Hz × 1 MiB` (1k), `30 Hz × 4 MiB` (300) | `miniAWARCH`, `iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy`, `AF_UNIX` |
| **S3 — 1-to-N Fan-Out & Memory Sharing** | Per-frame worst-subscriber latency plus aggregate `PSS` and `RSS` (`smaps_rollup`) | `64 B` & `1 MiB`, `N ∈ {1, 2, 4, 5, 8}` clamped to `nproc - 1` (1 process per core) | `miniAWARCH`, `iceoryx2 v0.11.0`, `HORUS v0.4.1`, `ROS 2 Jazzy` |
| **S4 — Cross-Process Structured Serialization** | E2E one-way latency and symmetric `SubReadOnly` decode cost on identical `Nested4K` schema | `NestedFrame` (~4 KiB: 4 chunks × 32 `Vec3` + 2 KiB blob) & `LogT` | `miniAWARCH` (FlatBuffers `tryView`/`subscribe`), `iceoryx2 v0.11.0` (FlatBuffers `loan_flatbuffer`), `HORUS v0.4.1` (Serde/Bincode), `ROS 2 Jazzy` (CDR) |
| **S5 — Cross-Process `Blackboard`** | Uncontended, cached-time/generation-check, overwrite `set`, 4-level alias, and contended reads (`10 kHz` & busy writer) | `64 B` POD state struct | `miniAWARCH::comm::Blackboard`, `iceoryx2 v0.11.0` `Blackboard`, `pthread_rwlock_shm` |

## Reproducing Locally (Linux `x86_64` or `aarch64`)

Build the unified container image once from the repository root:

```bash
docker build -f benchmark/Dockerfile -t miniawarch-bench:jazzy benchmark/
```

For mainland China networks, pass `--build-arg APT_MIRROR=tuna` (or `ustc`). For environments outside mainland China, pass `--build-arg CARGO_MIRROR=none` to use default `crates.io`.

Run the full multi-framework suite directly on the host Linux kernel with shared `/dev/shm`:

```bash
docker run --rm --ipc=host --net=host --pid=host \
  -v "$(pwd)":/work \
  miniawarch-bench:jazzy \
  bash /work/benchmark/run_benchmarks.sh
```

Results are written locally to `benchmark/results/` (`env.json`, `peer_status.txt`, `raw_results.csv`, `raw_results.json`, `local_report.md`).
