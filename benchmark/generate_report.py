import argparse
import csv
import json
import os
import platform
import re
import subprocess
import sys
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")


def run_cmd(cmd: str) -> str:
    # 执行单条环境探测命令并返回清理后的输出文本
    try:
        out = subprocess.check_output(
            cmd, shell=True, stderr=subprocess.STDOUT, text=True
        )
        return ANSI_RE.sub("", out).strip()
    except Exception:
        return "unavailable"


def read_first_line(path: str) -> str:
    p = Path(path)
    if not p.exists():
        return "unavailable"
    try:
        return p.read_text(encoding="utf-8", errors="ignore").replace("\x00", "").strip()
    except Exception:
        return "unavailable"


def collect_env(repo_root: Path) -> None:
    results_dir = repo_root / "benchmark" / "results"
    results_dir.mkdir(parents=True, exist_ok=True)
    env_json = results_dir / "env.json"

    board_model = read_first_line("/proc/device-tree/model")
    if board_model == "unavailable":
        board_model = read_first_line("/sys/devices/virtual/dmi/id/product_name")

    rt_sysfs = read_first_line("/sys/kernel/realtime")
    governor = read_first_line(
        "/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"
    )
    cur_freq = read_first_line(
        "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq"
    )
    max_freq = read_first_line(
        "/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq"
    )
    isolcpus = read_first_line("/sys/devices/system/cpu/isolated")

    env = {
        "git_sha": run_cmd(f"git -c safe.directory='*' -C '{repo_root}' rev-parse --short HEAD"),
        "git_full_sha": run_cmd(f"git -c safe.directory='*' -C '{repo_root}' rev-parse HEAD"),
        "uname": run_cmd("uname -a"),
        "kernel": run_cmd("uname -r"),
        "arch": platform.machine(),
        "nproc": run_cmd("nproc"),
        "board_model": board_model,
        "cpu_model": run_cmd(
            "lscpu | grep -E 'Model name|Architecture|CPU\\(s\\):|Thread\\(s\\)|Core\\(s\\)|Cluster'"
        ),
        "measurement_quality": {
            "scaling_governor": governor,
            "scaling_cur_freq_khz": cur_freq,
            "scaling_max_freq_khz": max_freq,
            "isolated_cores": isolcpus,
            "preempt_rt_sysfs": rt_sysfs,
            "rtprio_limit": run_cmd("ulimit -r"),
            "memlock_limit": run_cmd("ulimit -l"),
            "scheduler_policy": "SCHED_OTHER",
        },
        "gpp_version": run_cmd("g++ --version | head -n 1"),
        "flatc_version": run_cmd("flatc --version"),
        "libzmq_version": run_cmd("pkg-config --modversion libzmq"),
        "rustc_version": run_cmd("rustc --version"),
        "cargo_version": run_cmd("cargo --version"),
        "ros_distro": os.environ.get("ROS_DISTRO", run_cmd("ls /opt/ros | head -n 1")),
        "iceoryx2_tag": "v0.11.0",
        "horus_tag": "v0.4.1",
        "ram": run_cmd("free -h"),
        "shm_df": run_cmd("df -h /dev/shm | tail -n 1"),
    }
    env_json.write_text(json.dumps(env, indent=2), encoding="utf-8")
    print(json.dumps(env, indent=2))


def fmt_lat(ns_val: float) -> str:
    # 按量级格式化为 ns、us 或 ms
    if ns_val >= 1_000_000.0:
        return f"{ns_val / 1_000_000.0:.2f} ms"
    if ns_val >= 10_000.0:
        return f"{ns_val / 1000.0:.2f} us"
    return f"{ns_val:.1f} ns"


def fmt_size(b: int) -> str:
    if b >= 1024 * 1024 and b % (1024 * 1024) == 0:
        return f"{b // (1024 * 1024)} MiB"
    if b >= 1024 and b % 1024 == 0:
        return f"{b // 1024} KiB"
    return f"{b} B"


def load_rows(raw_csv: Path):
    rows = []
    with raw_csv.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(
                {
                    "scenario": r["scenario"],
                    "transport": r["transport"],
                    "mode": r["mode"],
                    "payload_bytes": int(r["payload_bytes"]),
                    "subscribers": int(r["subscribers"]),
                    "samples": int(r["samples"]),
                    "min_ns": float(r["min_ns"]),
                    "p50_ns": float(r["p50_ns"]),
                    "p95_ns": float(r["p95_ns"]),
                    "p99_ns": float(r["p99_ns"]),
                    "p999_ns": float(r["p999_ns"]),
                    "max_ns": float(r["max_ns"]),
                    "mean_ns": float(r["mean_ns"]),
                    "throughput_msg_s": float(r["throughput_msg_s"]),
                    "dropped": int(r["dropped"]),
                    "missed": int(r["missed"]),
                    "missed_ticks": int(r["missed_ticks"]),
                    "pub_minflt": int(r["pub_minflt"]),
                    "pub_majflt": int(r["pub_majflt"]),
                    "sub_minflt": int(r["sub_minflt"]),
                    "sub_majflt": int(r["sub_majflt"]),
                    "pub_nvcsw": int(r["pub_nvcsw"]),
                    "pub_nivcsw": int(r["pub_nivcsw"]),
                    "sub_nvcsw": int(r["sub_nvcsw"]),
                    "sub_nivcsw": int(r["sub_nivcsw"]),
                    "agg_pss_kb": int(r["agg_pss_kb"]),
                    "agg_rss_kb": int(r["agg_rss_kb"]),
                    "backend_note": r["backend_note"],
                }
            )
    return rows


def validate_rows(rows) -> None:
    if not rows:
        raise RuntimeError("No benchmark rows recorded in raw_results.csv")
    for r in rows:
        if r["samples"] <= 0:
            raise RuntimeError(f"Row has zero samples: {r}")
        if r["min_ns"] > r["p50_ns"] or r["p50_ns"] > r["p99_ns"] or r["p99_ns"] > r["max_ns"]:
            raise RuntimeError(f"Monotonic quantile check failed: {r}")
        if r["scenario"] != "S5_Blackboard" and r["dropped"] > 0:
            raise RuntimeError(f"Unexpected dropped frames in {r['scenario']}: {r}")
        if r["scenario"] == "S5_Blackboard" and "contended" not in r["mode"] and r["missed"] > 0:
            raise RuntimeError(f"Unexpected uncontended Blackboard miss: {r}")


def generate_report(repo_root: Path) -> None:
    results_dir = repo_root / "benchmark" / "results"
    raw_csv = results_dir / "raw_results.csv"
    raw_json = results_dir / "raw_results.json"
    env_json = results_dir / "env.json"
    peer_txt = results_dir / "peer_status.txt"
    report_md = results_dir / "local_report.md"

    env = json.loads(env_json.read_text(encoding="utf-8"))
    peer_status = peer_txt.read_text(encoding="utf-8").strip() if peer_txt.exists() else ""
    rows = load_rows(raw_csv)
    validate_rows(rows)

    raw_json.write_text(
        json.dumps({"environment": env, "peer_status": peer_status, "results": rows}, indent=2),
        encoding="utf-8",
    )

    mq = env.get("measurement_quality", {})
    lines = [
        "# miniAWARCH Multi-Framework IPC Benchmark Report",
        "",
        "## Environment & Measurement Quality",
        "",
        "| Field | Value |",
        "| :--- | :--- |",
        f"| Git SHA | `{env.get('git_sha', '')}` (`{env.get('git_full_sha', '')}`) |",
        f"| Board | `{env.get('board_model', '')}` |",
        f"| Kernel | `{env.get('kernel', '')}` (`{env.get('arch', '')}`, {env.get('nproc', '')} CPUs) |",
        f"| Governor / Freq | `{mq.get('scaling_governor', '')}` ({mq.get('scaling_cur_freq_khz', '')} / {mq.get('scaling_max_freq_khz', '')} kHz) |",
        f"| Scheduler / RT | `{mq.get('scheduler_policy', '')}`, `rtprio={mq.get('rtprio_limit', '')}`, `PREEMPT_RT={mq.get('preempt_rt_sysfs', '')}` |",
        f"| Compilers | `{env.get('gpp_version', '')}` / `{env.get('rustc_version', '')}` |",
        f"| Peer Versions | `iceoryx2 {env.get('iceoryx2_tag', '')}`, `HORUS {env.get('horus_tag', '')}`, `ROS 2 {env.get('ros_distro', '')}`, `{env.get('flatc_version', '')}`, `libzmq {env.get('libzmq_version', '')}` |",
        "",
    ]
    if peer_status:
        lines.extend(["```text", peer_status, "```", ""])

    transport_order = {
        "raw_shm_seqlock": 0,
        "miniAWARCH_ipc": 1,
        "iceoryx2_ipc": 2,
        "horus_ipc": 3,
        "ros2_fastrtps_loan": 4,
        "ros2_fastrtps": 5,
        "ros2_cyclonedds": 6,
        "miniAWARCH_ipc_copy": 7,
        "iceoryx2_ipc_copy": 8,
        "horus_ipc_copy": 9,
        "AF_UNIX": 10,
        "ZeroMQ_ipc": 11,
    }

    # S1: 跨进程往返完整 RTT
    s1 = [r for r in rows if r["scenario"] == "S1_PingPong_RTT"]
    lines.extend([
        "## S1 — Cross-Process Ping-Pong Full RTT (Unfiltered)",
        "",
        "| Payload | Transport | Mode | Samples | Min | p50 | p95 | p99 | p99.9 | Max | Throughput (RT/s) | Faults (pub/sub) | nivcsw (pub/sub) | Backend |",
        "| ---: | :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: | :---: | :--- |",
    ])
    for r in sorted(
        s1, key=lambda x: (x["payload_bytes"], transport_order.get(x["transport"], 99), x["mode"])
    ):
        lines.append(
            f"| {fmt_size(r['payload_bytes'])} | `{r['transport']}` | `{r['mode']}` | {r['samples']} "
            f"| {fmt_lat(r['min_ns'])} | {fmt_lat(r['p50_ns'])} | {fmt_lat(r['p95_ns'])} "
            f"| {fmt_lat(r['p99_ns'])} | {fmt_lat(r['p999_ns'])} | {fmt_lat(r['max_ns'])} "
            f"| {r['throughput_msg_s']:,.0f} "
            f"| {r['pub_minflt']}/{r['sub_minflt']} | {r['pub_nivcsw']}/{r['sub_nivcsw']} | `{r['backend_note']}` |"
        )
    lines.append("")

    # S2: 定频单向端到端延迟
    s2 = [r for r in rows if r["scenario"] == "S2_Paced_OneWay"]
    lines.extend([
        "## S2 — Fixed-Rate Paced One-Way Latency (`CLOCK_MONOTONIC`)",
        "",
        "| Payload | Transport | Mode | Samples | p50 | p95 | p99 | p99.9 | Max | Dropped | Missed | MissedTicks | Faults (pub/sub) | nivcsw (pub/sub) |",
        "| ---: | :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: | :---: |",
    ])
    for r in sorted(
        s2, key=lambda x: (x["payload_bytes"], transport_order.get(x["transport"], 99), x["mode"])
    ):
        lines.append(
            f"| {fmt_size(r['payload_bytes'])} | `{r['transport']}` | `{r['mode']}` | {r['samples']} "
            f"| {fmt_lat(r['p50_ns'])} | {fmt_lat(r['p95_ns'])} | {fmt_lat(r['p99_ns'])} "
            f"| {fmt_lat(r['p999_ns'])} | {fmt_lat(r['max_ns'])} "
            f"| {r['dropped']} | {r['missed']} | {r['missed_ticks']} "
            f"| {r['pub_minflt']}/{r['sub_minflt']} | {r['pub_nivcsw']}/{r['sub_nivcsw']} |"
        )
    lines.append("")

    # S3: 1 对 N 扇出与物理内存共享
    s3 = [r for r in rows if r["scenario"] == "S3_FanOut"]
    lines.extend([
        "## S3 — 1-to-N Fan-Out Scaling & Shared Physical Memory (`PSS` vs `RSS`)",
        "",
        "| Payload | Subs | Transport | Mode | Frames | p50 | p99 | p99.9 | Max | Agg PSS (KiB) | Agg RSS (KiB) |",
        "| ---: | ---: | :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ])
    for r in sorted(
        s3, key=lambda x: (x["payload_bytes"], x["subscribers"], transport_order.get(x["transport"], 99))
    ):
        lines.append(
            f"| {fmt_size(r['payload_bytes'])} | {r['subscribers']} | `{r['transport']}` | `{r['mode']}` | {r['samples']} "
            f"| {fmt_lat(r['p50_ns'])} | {fmt_lat(r['p99_ns'])} | {fmt_lat(r['p999_ns'])} | {fmt_lat(r['max_ns'])} "
            f"| {r['agg_pss_kb']:,} | {r['agg_rss_kb']:,} |"
        )
    lines.append("")

    # S4: 结构化序列化
    s4 = [r for r in rows if r["scenario"] == "S4_Serialized"]
    lines.extend([
        "## S4 — Cross-Process Structured Serialization (`Nested4K` & `LogT`)",
        "",
        "| Transport | Mode | Wire Bytes | Samples | p50 | p95 | p99 | p99.9 | Max | Throughput (msg/s) |",
        "| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ])
    for r in s4:
        lines.append(
            f"| `{r['transport']}` | `{r['mode']}` | {r['payload_bytes']} B | {r['samples']} "
            f"| {fmt_lat(r['p50_ns'])} | {fmt_lat(r['p95_ns'])} | {fmt_lat(r['p99_ns'])} "
            f"| {fmt_lat(r['p999_ns'])} | {fmt_lat(r['max_ns'])} | {r['throughput_msg_s']:,.0f} |"
        )
    lines.append("")

    # S5: Blackboard 读写与竞争
    s5 = [r for r in rows if r["scenario"] == "S5_Blackboard"]
    lines.extend([
        "## S5 — Cross-Process `Blackboard` Read/Write & Contention (64 B POD)",
        "",
        "| Implementation | Mode | Samples | p50 | p95 | p99 | p99.9 | Max | Missed | Throughput (ops/s) | Notes |",
        "| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |",
    ])
    for r in s5:
        lines.append(
            f"| `{r['transport']}` | `{r['mode']}` | {r['samples']} "
            f"| {fmt_lat(r['p50_ns'])} | {fmt_lat(r['p95_ns'])} | {fmt_lat(r['p99_ns'])} "
            f"| {fmt_lat(r['p999_ns'])} | {fmt_lat(r['max_ns'])} | {r['missed']} "
            f"| {r['throughput_msg_s']:,.0f} | `{r['backend_note']}` |"
        )
    lines.append("")

    report_md.write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--collect-env", action="store_true")
    parser.add_argument("--repo-root", default="/work")
    args = parser.parse_args()
    root = Path(args.repo_root)
    if args.collect_env:
        collect_env(root)
    else:
        generate_report(root)
