import argparse
import csv
import json
import os
import platform
import selectors
import shlex
import shutil
import signal
import stat
import subprocess
import threading
import time
from pathlib import Path

from memory_probe import read_meminfo

FLOOR_BYTES = int(1.8 * 1024 * 1024 * 1024)

BASE_TRANSPORTS = (
    "miniAWARCH_ipc",
    "iceoryx2",
    "horus",
    "ros2_fastrtps",
    "ros2_fastrtps_loan",
    "ros2_cyclonedds",
)

SHM_CLEANUP_PREFIXES = (
    "horus",
    "iox2",
    "fastrtps",
    "fastdds",
    "miniAWARCH",
    "aw_bench_memory",
    "aw_bb_",
    "bench_m5_",
)

COORD_CLEANUP_PREFIXES = ("iox2_", "ros2_", "horus_", "coord_")

M1_FIELDS = (
    "subscenario",
    "transport",
    "payload_bytes",
    "procs",
    "subs",
    "nodes_up",
    "msg_delivery",
    "discovery_ms",
    "agg_pss_kb",
    "pss_anon_kb",
    "pss_file_kb",
    "pss_shmem_kb",
    "agg_uss_kb",
    "agg_private_dirty_kb",
    "agg_rss_kb",
    "agg_vmhwm_kb",
    "shm_bytes",
    "shm_files",
    "shm_residual_bytes",
    "open_fds",
    "threads",
    "cpu_pct",
    "p50_ns",
    "p99_ns",
    "status",
    "note",
)

M2_SERIES_FIELDS = (
    "cell",
    "transport",
    "payload_bytes",
    "t_s",
    "agg_pss_kb",
    "pss_anon_kb",
    "pss_file_kb",
    "pss_shmem_kb",
    "agg_uss_kb",
    "agg_rss_kb",
    "agg_vmhwm_kb",
    "swap_pss_kb",
    "locked_kb",
    "shm_bytes",
    "open_fds",
    "threads",
    "p99_ns",
    "p99_first_ns",
    "p99_last_ns",
)

M2_SUMMARY_FIELDS = (
    "transport",
    "payload_bytes",
    "rate_hz",
    "warmup_s",
    "soak_s",
    "samples_n",
    "pss_start_kb",
    "pss_end_kb",
    "delta_pss_kb",
    "pss_slope_kb_h",
    "pss_slope_ci95_kb_h",
    "anon_slope_kb_h",
    "anon_slope_ci95_kb_h",
    "r2_pss",
    "verdict",
    "p50_ns",
    "p99_ns",
    "p999_ns",
    "max_ns",
    "p99_first_ns",
    "p99_last_ns",
    "p99_drift_ratio",
    "pub_uordblks_kb",
    "pub_arena_kb",
    "sub_uordblks_kb",
    "sub_arena_kb",
    "pub_minflt",
    "sub_minflt",
    "pub_majflt",
    "sub_majflt",
    "shm_bytes",
    "shm_residual_bytes",
    "open_fds",
    "threads",
    "msg_delivery",
    "dropped",
    "missed_ticks",
    "status",
    "note",
)

M3_FIELDS = (
    "scenario",
    "transport",
    "payload_bytes",
    "returncode",
    "completed_cycles",
    "reclaim_success_pct",
    "avg_reconnect_ms",
    "max_reconnect_ms",
    "pool_starvation_events",
    "agg_pss_kb",
    "agg_rss_kb",
    "shm_residual_bytes",
    "status",
    "note",
)

M4_FIELDS = (
    "scenario",
    "transport",
    "payload_bytes",
    "peak_agg_pss_kb",
    "peak_rss_kb",
    "peak_vmhwm_kb",
    "swap_pss_kb",
    "locked_kb",
    "pub_majflt",
    "sub_majflt",
    "pub_minflt",
    "sub_minflt",
    "sent",
    "received",
    "dropped",
    "missed",
    "p50_ns",
    "p99_ns",
    "p999_ns",
    "max_ns",
    "missed_ticks",
    "stressor_peak_mb",
    "oom_killed",
    "harness_killed",
    "shm_bytes",
    "shm_residual_bytes",
    "returncode",
    "status",
    "note",
)

M5_FIELDS = (
    "subscenario",
    "transport",
    "keys",
    "procs",
    "agg_pss_kb",
    "pss_anon_kb",
    "pss_file_kb",
    "pss_shmem_kb",
    "agg_uss_kb",
    "agg_rss_kb",
    "agg_vmhwm_kb",
    "shm_bytes",
    "iceoryx2_root_bytes",
    "shm_residual_bytes",
    "open_fds",
    "hot_uordblks_delta_b",
    "sigkill_recovery_ok",
    "p50_ns",
    "p99_ns",
    "status",
    "note",
)


def meminfo_bytes():
    return {key: value * 1024 for key, value in read_meminfo().items()}


def ensure_memory_available():
    available = meminfo_bytes().get("MemAvailable", 0)
    if available < FLOOR_BYTES:
        raise RuntimeError(f"MemAvailable below 1.8 GiB: {available} bytes")


def fastdds_loan_env(root):
    return {
        "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
        "ROS_DISABLE_LOANED_MESSAGES": "0",
        "RMW_FASTRTPS_USE_QOS_FROM_XML": "1",
        "FASTRTPS_DEFAULT_PROFILES_FILE": str(root / "benchmark/ros2_bench/fastdds_datasharing.xml"),
    }


def peer_spec(root, transport):
    specs = {
        "miniAWARCH_ipc": (False, {}),
        "miniAWARCH_ipc_mlock": (False, {}),
        "miniAWARCH_ipc_latest": (False, {}),
        "miniAWARCH_ipc_seq": (False, {}),
        "raw_shm_seqlock": (False, {}),
        "pthread_rwlock_shm": (False, {}),
        "iceoryx2": (False, {}),
        "horus": (False, {}),
        "ros2_fastrtps": (False, {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}),
        "ros2_fastrtps_loan": (True, fastdds_loan_env(root)),
        "ros2_cyclonedds": (False, {"RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp"}),
    }
    if transport not in specs:
        raise ValueError(f"unknown transport: {transport}")
    return specs[transport]


def build_env(root, scratch, transport=None, domain_id=None):
    env = os.environ.copy()
    env["ICEORYX2_BENCH_ROOT"] = str(scratch / "iox2")
    env["BENCH_SCRATCH_DIR"] = str(scratch)
    if transport is not None:
        _, extra = peer_spec(root, transport)
        env.update(extra)
        if domain_id is not None and transport.startswith("ros2_"):
            env["ROS_DOMAIN_ID"] = str(domain_id)
    return env


def parse_kv_line(line):
    fields = {}
    for token in line.split()[1:]:
        if "=" in token:
            key, value = token.split("=", 1)
            fields[key] = value
    return fields


def find_last_kv(lines, prefix):
    for line in reversed(lines):
        if line.startswith(prefix):
            return parse_kv_line(line)
    return {}


SMAPS_FIELDS = frozenset(
    {
        "Pss",
        "Pss_Anon",
        "Pss_File",
        "Pss_Shmem",
        "Private_Clean",
        "Private_Dirty",
        "Rss",
        "SwapPss",
        "Locked",
    }
)


def parse_int(value, fallback=0):
    if value is None:
        return fallback
    text = str(value).strip()
    if not text:
        return fallback
    return int(float(text))


def read_proc(pid):
    fields = {}
    try:
        for line in Path(f"/proc/{pid}/smaps_rollup").read_text(encoding="utf-8").splitlines():
            key, sep, value = line.partition(":")
            if sep and key in SMAPS_FIELDS:
                fields[key] = int(value.strip().split()[0])
        for line in Path(f"/proc/{pid}/status").read_text(encoding="utf-8").splitlines():
            key, sep, value = line.partition(":")
            if sep and key in ("VmHWM", "Threads"):
                fields[key] = int(value.split()[0])
        fields["open_fds"] = len(list(Path(f"/proc/{pid}/fd").iterdir()))
        stat_text = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
        close_idx = stat_text.rfind(")")
        if close_idx < 0:
            return None
        tail = stat_text[close_idx + 2 :].split()
        if len(tail) < 13:
            return None
        fields["cpu_ticks"] = int(tail[11]) + int(tail[12])
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return None
    return fields


def snapshot_tree(root):
    snapshot = {}
    roots = ["/dev/shm"]
    if root and Path(root).exists():
        roots.append(str(root))
    for directory in roots:
        for current, _, names in os.walk(directory):
            for name in names:
                path = os.path.join(current, name)
                try:
                    info = os.stat(path, follow_symlinks=False)
                    if stat.S_ISREG(info.st_mode):
                        snapshot[path] = info.st_size
                except (FileNotFoundError, PermissionError):
                    pass
    return snapshot


def snapshot_pids(pids):
    records = [record for record in (read_proc(pid) for pid in pids) if record is not None]
    totals = {}
    fields = (
        "Pss",
        "Pss_Anon",
        "Pss_File",
        "Pss_Shmem",
        "Private_Clean",
        "Private_Dirty",
        "Rss",
        "VmHWM",
        "open_fds",
        "Threads",
        "SwapPss",
        "Locked",
    )
    for field in fields:
        totals[field] = sum(record.get(field, 0) for record in records)
    totals["live_pids_sampled"] = len(records)
    totals["cpu_ticks"] = sum(record.get("cpu_ticks", 0) for record in records)
    return totals


def snapshot_bytes(snapshot, prefix):
    return sum(size for path, size in snapshot.items() if path.startswith(prefix))


def compute_tree_delta(before, current, iox2_root):
    iox2_prefix = iox2_root.rstrip("/") + "/"
    return {
        "shm_bytes": max(0, snapshot_bytes(current, "/dev/shm/") - snapshot_bytes(before, "/dev/shm/")),
        "shm_files": sum(path.startswith("/dev/shm/") and path not in before for path in current),
        "iox2_root_bytes": max(
            0,
            snapshot_bytes(current, iox2_prefix) - snapshot_bytes(before, iox2_prefix),
        ),
    }


def finalize_case_cleanup(before, after, env):
    cleanup_case(before, after)
    cleanup_stale(env["ICEORYX2_BENCH_ROOT"])


def cleanup_stale(iox2_root):
    shm = Path("/dev/shm")
    if shm.exists():
        for path in shm.iterdir():
            if path.name.startswith(SHM_CLEANUP_PREFIXES):
                try:
                    if path.is_dir() and not path.is_symlink():
                        shutil.rmtree(path)
                    else:
                        path.unlink()
                except (FileNotFoundError, PermissionError):
                    pass
    coord = Path(iox2_root).parent / "coord" if iox2_root else None
    if coord and coord.exists():
        for path in coord.iterdir():
            if path.name.startswith(COORD_CLEANUP_PREFIXES):
                try:
                    path.unlink()
                except (FileNotFoundError, PermissionError, IsADirectoryError):
                    pass


def cleanup_case(before, after):
    for path in sorted(
        (Path(p) for p in after if p not in before),
        key=lambda item: len(item.parts),
        reverse=True,
    ):
        try:
            if path.is_file() or path.is_symlink():
                path.unlink()
        except FileNotFoundError:
            pass


def safe_killpg(pid, sig):
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        pass


def detect_flatbuffers_include():
    for candidate in (Path("/usr/local/include"), Path("/usr/include")):
        if (candidate / "flatbuffers/flatbuffers.h").exists():
            return str(candidate)
    raise RuntimeError("flatbuffers/flatbuffers.h not found under /usr/local/include or /usr/include")


def build_targets(root, scratch):
    env = build_env(root, scratch)
    env["REPO_ROOT"] = str(root)
    subprocess.run(["bash", str(root / "benchmark/run_benchmarks.sh"), "--build-only"], check=True, env=env)
    build = scratch / "build"
    generated = scratch / "gen"
    build.mkdir(parents=True, exist_ok=True)
    fb_inc = detect_flatbuffers_include()
    arch = platform.machine()
    cpu_flag = ["-mcpu=native"] if arch == "aarch64" else (["-march=native"] if arch == "x86_64" else [])
    include = [
        f"-I{root / 'include'}",
        f"-I{root / 'benchmark/src'}",
        f"-I{generated}",
        "-isystem",
        fb_inc,
    ]
    common = [
        "g++",
        "-std=c++20",
        "-O3",
        *cpu_flag,
        "-DNDEBUG",
        "-Wall",
        "-Wextra",
        "-Werror",
        *include,
    ]
    commands = [
        (
            "memory_case",
            [*common, str(root / "benchmark/src/memory_case.cpp"), "-o", str(build / "memory_case"), "-lpthread", "-lrt"],
        ),
        (
            "mem_stressor",
            [*common, str(root / "benchmark/src/mem_stressor.cpp"), "-o", str(build / "mem_stressor"), "-lpthread", "-lrt"],
        ),
        (
            "bench_m5_blackboard",
            [
                *common,
                str(root / "benchmark/src/bench_m5_blackboard.cpp"),
                "-o",
                str(build / "bench_m5_blackboard"),
                "-lpthread",
                "-lrt",
            ],
        ),
        (
            "bench_m2_sanitizer",
            [
                "g++",
                "-std=c++20",
                "-O1",
                "-g",
                "-fsanitize=address,leak,undefined",
                "-fno-omit-frame-pointer",
                "-Wall",
                "-Wextra",
                "-Werror",
                *include,
                str(root / "benchmark/src/bench_m2_sanitizer.cpp"),
                "-o",
                str(build / "bench_m2_sanitizer"),
                "-lpthread",
                "-lrt",
            ],
        ),
    ]
    for _, command in commands:
        subprocess.run(command, check=True, env=env)
    manifest = {
        "targets": {name: str(build / name) for name, _ in commands},
        "iceoryx2_bench": str(scratch / "cargo_target/release/iceoryx2_bench"),
        "horus_bench": str(scratch / "cargo_target/release/horus_bench"),
        "ros2_bench": str(scratch / "ros2_ws/install/ros2_bench_app/lib/ros2_bench_app/ros2_bench"),
    }
    (scratch / "memory_build_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


def load_manifest(scratch):
    return json.loads((scratch / "memory_build_manifest.json").read_text(encoding="utf-8"))


def case_failure_note(lines, fallback=""):
    timeout_line = next((line for line in reversed(lines) if line.startswith("CASE_TIMEOUT stage=")), "")
    pipe_line = next((line for line in reversed(lines) if line.startswith("HARNESS_INPUT_BROKEN_PIPE ")), "")
    stderr_line = next(
        (line.removeprefix("LAST_STDERR=") for line in reversed(lines) if line.startswith("LAST_STDERR=")),
        "",
    )
    parts = []
    if timeout_line:
        parts.append("timeout:" + timeout_line.split("=", 1)[1])
    if pipe_line:
        parts.append(pipe_line)
    if fallback and not parts:
        parts.append(fallback)
    if stderr_line:
        parts.append("last_stderr=" + stderr_line)
    return ";".join(parts).replace(",", ";")


def run_case(command, output_path, env, duration_s=None, timeout=180.0, interval=0.5):
    output_path.parent.mkdir(parents=True, exist_ok=True)
    iox2_root = env["ICEORYX2_BENCH_ROOT"]
    cleanup_stale(iox2_root)
    before = snapshot_tree(iox2_root)
    process = subprocess.Popen(
        command,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=False,
        bufsize=0,
        env=env,
        start_new_session=True,
    )
    selector = selectors.DefaultSelector()
    selector.register(process.stdout, selectors.EVENT_READ)
    stderr_lines = []
    stderr_lock = threading.Lock()
    log_lock = threading.Lock()
    log_file = output_path.open("w", encoding="utf-8")

    def write_log(text):
        with log_lock:
            log_file.write(text)
            log_file.flush()

    def drain_stderr():
        pending_err = b""
        while True:
            chunk = process.stderr.read(4096)
            if not chunk:
                break
            pending_err += chunk
            while b"\n" in pending_err:
                raw, pending_err = pending_err.split(b"\n", 1)
                line = raw.decode("utf-8", errors="replace").rstrip("\r")
                with stderr_lock:
                    stderr_lines.append(line)
                write_log(line + "\n")
        if pending_err:
            line = pending_err.decode("utf-8", errors="replace").rstrip("\r")
            with stderr_lock:
                stderr_lines.append(line)
            write_log(line + "\n")

    stderr_thread = threading.Thread(target=drain_stderr, daemon=True)
    stderr_thread.start()

    lines = []
    pending = b""
    pids = []
    idle = {}
    final = {}
    peak_pss = 0
    peak_private = 0
    peak_shm = 0
    active_start = None
    cpu_start = 0
    next_sample = 0.0
    series = []
    active_budget = float(duration_s) if duration_s is not None else float(timeout)
    stage = "CASE_READY"
    stage_deadline = time.monotonic() + 40.0
    done_seen = False
    stdout_eof = False
    broken_pipe = False

    def handle_line(line):
        nonlocal pids, idle, final, active_start, cpu_start, next_sample, stage, stage_deadline
        nonlocal done_seen, broken_pipe
        write_log(line + "\n")
        lines.append(line)
        if line.startswith("CASE_READY"):
            values = parse_kv_line(line)
            pids = [int(pid) for pid in values.get("pidlist", "").split(",") if pid]
            idle = snapshot_pids(pids)
            idle["discovery_ms"] = values.get("discovery_ms", "0")
            idle.update(compute_tree_delta(before, snapshot_tree(iox2_root), iox2_root))
            try:
                process.stdin.write(b"GO\n")
                process.stdin.flush()
            except (BrokenPipeError, OSError):
                lines.append("HARNESS_INPUT_BROKEN_PIPE stage=GO")
                broken_pipe = True
                return
            stage = "CASE_ACTIVE"
            stage_deadline = time.monotonic() + active_budget + 25.0
        elif line.startswith("CASE_ACTIVE"):
            active_start = time.monotonic()
            cpu_start = snapshot_pids(pids).get("cpu_ticks", 0)
            next_sample = active_start
            stage = "CASE_STEADY_END"
            stage_deadline = time.monotonic() + active_budget + 25.0
        elif line.startswith("CASE_STEADY_END"):
            values = parse_kv_line(line)
            if values.get("pidlist"):
                pids = [int(pid) for pid in values["pidlist"].split(",") if pid]
            final = snapshot_pids(pids)
            end = time.monotonic()
            clk_tck = os.sysconf("SC_CLK_TCK")
            final["cpu_pct"] = (
                100.0
                * max(0, final.get("cpu_ticks", 0) - cpu_start)
                / clk_tck
                / max(0.001, end - (active_start or end))
            )
            final.update(compute_tree_delta(before, snapshot_tree(iox2_root), iox2_root))
            try:
                process.stdin.write(b"STOP\n")
                process.stdin.flush()
            except (BrokenPipeError, OSError):
                lines.append("HARNESS_INPUT_BROKEN_PIPE stage=STOP")
                broken_pipe = True
                return
            stage = "CASE_DONE"
            stage_deadline = time.monotonic() + 15.0
        elif line.startswith("CASE_DONE"):
            done_seen = True

    try:
        while True:
            now = time.monotonic()
            if now >= stage_deadline:
                lines.append(f"CASE_TIMEOUT stage={stage}")
                write_log(f"CASE_TIMEOUT stage={stage}\n")
                safe_killpg(process.pid, signal.SIGKILL)
                break
            events = selector.select(timeout=min(0.1, stage_deadline - now)) if not stdout_eof else []
            for key, _ in events:
                chunk = os.read(key.fd, 65536)
                if not chunk:
                    selector.unregister(key.fileobj)
                    stdout_eof = True
                    if pending:
                        handle_line(pending.decode("utf-8", errors="replace").rstrip("\r"))
                        pending = b""
                    continue
                pending += chunk
                while b"\n" in pending:
                    raw, pending = pending.split(b"\n", 1)
                    handle_line(raw.decode("utf-8", errors="replace").rstrip("\r"))
                    if broken_pipe:
                        break
            if broken_pipe:
                safe_killpg(process.pid, signal.SIGKILL)
                break
            now = time.monotonic()
            if active_start is not None and not done_seen and now >= next_sample:
                sample = snapshot_pids(pids)
                current = snapshot_tree(iox2_root)
                shm = max(0, snapshot_bytes(current, "/dev/shm/") - snapshot_bytes(before, "/dev/shm/"))
                peak_pss = max(peak_pss, sample.get("Pss", 0))
                peak_private = max(peak_private, sample.get("Private_Dirty", 0))
                peak_shm = max(peak_shm, shm)
                series.append(
                    {
                        "t_s": round(now - active_start, 3),
                        "agg_pss_kb": sample.get("Pss", 0),
                        "pss_anon_kb": sample.get("Pss_Anon", 0),
                        "pss_file_kb": sample.get("Pss_File", 0),
                        "pss_shmem_kb": sample.get("Pss_Shmem", 0),
                        "agg_uss_kb": sample.get("Private_Clean", 0) + sample.get("Private_Dirty", 0),
                        "agg_rss_kb": sample.get("Rss", 0),
                        "agg_vmhwm_kb": sample.get("VmHWM", 0),
                        "swap_pss_kb": sample.get("SwapPss", 0),
                        "locked_kb": sample.get("Locked", 0),
                        "shm_bytes": shm,
                        "open_fds": sample.get("open_fds", 0),
                        "threads": sample.get("Threads", 0),
                    }
                )
                next_sample = now + interval
            if stdout_eof and process.poll() is not None:
                break
            if done_seen and process.poll() is not None and not pending:
                break
            if stdout_eof:
                time.sleep(0.02)

        if process.poll() is None:
            try:
                process.stdin.close()
            except (BrokenPipeError, OSError):
                pass
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                safe_killpg(process.pid, signal.SIGKILL)
        process.wait()
    finally:
        selector.close()
        for pipe in (process.stdin, process.stdout):
            try:
                if pipe is not None:
                    pipe.close()
            except OSError:
                pass
        stderr_thread.join(timeout=2)
        try:
            if process.stderr is not None:
                process.stderr.close()
        except OSError:
            pass
        time.sleep(0.2)
        after = snapshot_tree(iox2_root)
        new_files = sorted((path, size) for path, size in after.items() if path not in before)
        residual_details = "ARTIFACTS " + " ".join(f"{path}={size}" for path, size in new_files)
        lines.append(residual_details)
        write_log(residual_details + "\n")
        log_file.close()

    final["discovery_ms"] = idle.get("discovery_ms", "0")
    final["shm_residual_bytes"] = max(0, snapshot_bytes(after, "/dev/shm/") - snapshot_bytes(before, "/dev/shm/"))
    final["shm_residual_files"] = sum(path.startswith("/dev/shm/") and path not in before for path in after)
    final["peak_pss_kb"] = peak_pss
    final["peak_private_dirty_kb"] = peak_private
    final["peak_shm_bytes"] = peak_shm
    final["series"] = series
    with stderr_lock:
        if stderr_lines:
            lines.append("LAST_STDERR=" + stderr_lines[-1])
    return process.returncode, lines, idle, final, before, after, peak_shm


def peer_command(manifest, transport, mode, payload, subs, tag, loan=False, nodes=2, duration=1.0, rate=100, handshake=True):
    if transport in (
        "miniAWARCH_ipc",
        "miniAWARCH_ipc_mlock",
        "raw_shm_seqlock",
        "pthread_rwlock_shm",
    ):
        binary = manifest["targets"]["memory_case"]
    elif transport == "iceoryx2":
        binary = manifest["iceoryx2_bench"]
    elif transport == "horus":
        binary = manifest["horus_bench"]
    else:
        binary = manifest["ros2_bench"]
    command = [
        binary,
        f"--mem-{mode}",
        "--payload",
        str(payload),
        "--subs",
        str(subs),
        "--nodes",
        str(nodes),
        "--id",
        tag,
        "--transport",
        transport,
        "--duration-s",
        str(duration),
        "--rate",
        str(rate),
    ]
    if loan:
        command.append("--loan")
    if handshake:
        command.append("--handshake")
    return command


def ros_command(command, scratch):
    return [
        "bash",
        "-lc",
        "source /opt/ros/jazzy/setup.bash && source "
        + shlex.quote(str(scratch / "ros2_ws/install/setup.bash"))
        + " && exec "
        + shlex.join(command),
    ]


def write_csv(path, fieldnames, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames, extrasaction="raise")
        writer.writeheader()
        for row in rows:
            if not isinstance(row, dict):
                raise TypeError(f"write_csv expects dict rows, got {type(row).__name__}")
            writer.writerow(row)
    integrity_check(path, fieldnames)


def integrity_check(path, fieldnames):
    with path.open(newline="", encoding="utf-8") as stream:
        raw = list(csv.reader(stream))
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    pss_col = next((col for col in ("agg_pss_kb", "peak_agg_pss_kb", "pss_end_kb") if col in fieldnames), None)
    has_lat = "p50_ns" in fieldnames and "p99_ns" in fieldnames
    bad = 0
    huge = 0
    for row in rows:
        if row.get("status") != "PASS":
            continue
        if pss_col and parse_int(row.get(pss_col)) <= 0:
            bad += 1
        elif has_lat and row.get("subscenario") != "M1a_idle_after_init":
            if parse_int(row.get("p50_ns")) <= 0 or parse_int(row.get("p99_ns")) <= 0:
                bad += 1
            if parse_int(row.get("p99_ns")) > 1_000_000_000_000:
                huge += 1
    exact = bool(raw) and len(raw[0]) == len(fieldnames) and all(len(r) == len(fieldnames) for r in raw[1:])
    print(
        f"CSV integrity {path.name}: rows={len(rows)} exact_column_count={str(exact).lower()} "
        f"columns={len(fieldnames)} pass_rows_with_zero_pss_or_latency={bad} pass_rows_p99_over_1000s={huge}"
    )
    if not exact or bad > 0 or huge > 0:
        raise RuntimeError(
            f"CSV integrity failed for {path.name}: exact={exact} bad={bad} huge={huge}"
        )


def selected_transports(only, transports):
    if not only:
        return list(transports)
    requested = {item.strip() for item in only.split(",") if item.strip()}
    unknown = requested - set(transports)
    if unknown:
        raise ValueError("unknown --only transport(s): " + ",".join(sorted(unknown)))
    return [item for item in transports if item in requested]


def make_m1_row(subscenario, transport, payload, procs, subs, metrics, done_fields, shm_bytes, residual, status, note, idle_row=False):
    return {
        "subscenario": subscenario,
        "transport": transport,
        "payload_bytes": payload,
        "procs": procs,
        "subs": subs,
        "nodes_up": procs if idle_row else parse_int(done_fields.get("nodes_up", procs)),
        "msg_delivery": 0 if idle_row else parse_int(done_fields.get("received", 0)),
        "discovery_ms": metrics.get("discovery_ms", done_fields.get("discovery_ms", 0)),
        "agg_pss_kb": metrics.get("Pss", 0),
        "pss_anon_kb": metrics.get("Pss_Anon", 0),
        "pss_file_kb": metrics.get("Pss_File", 0),
        "pss_shmem_kb": metrics.get("Pss_Shmem", 0),
        "agg_uss_kb": metrics.get("Private_Clean", 0) + metrics.get("Private_Dirty", 0),
        "agg_private_dirty_kb": metrics.get("Private_Dirty", 0),
        "agg_rss_kb": metrics.get("Rss", 0),
        "agg_vmhwm_kb": metrics.get("VmHWM", 0),
        "shm_bytes": shm_bytes,
        "shm_files": metrics.get("shm_files", 0),
        "shm_residual_bytes": 0 if idle_row else residual,
        "open_fds": metrics.get("open_fds", 0),
        "threads": metrics.get("Threads", 0),
        "cpu_pct": 0 if idle_row else round(float(metrics.get("cpu_pct", 0.0)), 3),
        "p50_ns": 0 if idle_row else parse_int(done_fields.get("p50_ns", 0)),
        "p99_ns": 0 if idle_row else parse_int(done_fields.get("p99_ns", 0)),
        "status": status,
        "note": note.replace(",", ";"),
    }


def make_m1_skipped_row(subscenario, transport, payload, procs, subs, note):
    return {
        "subscenario": subscenario,
        "transport": transport,
        "payload_bytes": payload,
        "procs": procs,
        "subs": subs,
        "nodes_up": 0,
        "msg_delivery": 0,
        "discovery_ms": 0,
        "agg_pss_kb": 0,
        "pss_anon_kb": 0,
        "pss_file_kb": 0,
        "pss_shmem_kb": 0,
        "agg_uss_kb": 0,
        "agg_private_dirty_kb": 0,
        "agg_rss_kb": 0,
        "agg_vmhwm_kb": 0,
        "shm_bytes": 0,
        "shm_files": 0,
        "shm_residual_bytes": 0,
        "open_fds": 0,
        "threads": 0,
        "cpu_pct": 0,
        "p50_ns": 0,
        "p99_ns": 0,
        "status": "SKIPPED",
        "note": note.replace(",", ";"),
    }


def validate_proc_metrics(metrics, expected_procs):
    if metrics.get("live_pids_sampled", 0) != expected_procs:
        return f"live_pids={metrics.get('live_pids_sampled', 0)}/{expected_procs}"
    if (
        metrics.get("Pss", 0) <= 0
        or metrics.get("Threads", 0) < expected_procs
        or metrics.get("open_fds", 0) < expected_procs * 2
    ):
        return "hard_validation:pss_threads_or_fds"
    return ""


def validate_active_case(metrics, done_fields, expected_procs):
    err = validate_proc_metrics(metrics, expected_procs)
    if not err and (parse_int(done_fields.get("p50_ns", 0)) <= 0 or parse_int(done_fields.get("p99_ns", 0)) <= 0):
        return "hard_validation:latency_missing"
    return err


def make_m4_row(scenario, transport, payload, rc, lines, final, done, stress_mb=0, oom_killed=0, harness_killed=0):
    series = final.get("series", [])
    peak_pss = max((int(item["agg_pss_kb"]) for item in series), default=final.get("Pss", 0))
    peak_rss = max((int(item["agg_rss_kb"]) for item in series), default=final.get("Rss", 0))
    peak_vmhwm = max((int(item["agg_vmhwm_kb"]) for item in series), default=final.get("VmHWM", 0))
    err = validate_active_case(final, done, 2)
    status = "PASS" if rc == 0 and not err and peak_pss > 0 else "FAILED"
    return {
        "scenario": scenario,
        "transport": transport,
        "payload_bytes": payload,
        "peak_agg_pss_kb": peak_pss,
        "peak_rss_kb": peak_rss,
        "peak_vmhwm_kb": peak_vmhwm,
        "swap_pss_kb": max((int(item["swap_pss_kb"]) for item in series), default=final.get("SwapPss", 0)),
        "locked_kb": max((int(item["locked_kb"]) for item in series), default=final.get("Locked", 0)),
        "pub_majflt": parse_int(done.get("pub_majflt", 0)),
        "sub_majflt": parse_int(done.get("sub_majflt", 0)),
        "pub_minflt": parse_int(done.get("pub_minflt", 0)),
        "sub_minflt": parse_int(done.get("sub_minflt", 0)),
        "sent": parse_int(done.get("sent", 0)),
        "received": parse_int(done.get("received", 0)),
        "dropped": parse_int(done.get("dropped", 0)),
        "missed": parse_int(done.get("missed", 0)),
        "p50_ns": parse_int(done.get("p50_ns", 0)),
        "p99_ns": parse_int(done.get("p99_ns", 0)),
        "p999_ns": parse_int(done.get("p999_ns", 0)),
        "max_ns": parse_int(done.get("max_ns", 0)),
        "missed_ticks": parse_int(done.get("missed_ticks", 0)),
        "stressor_peak_mb": stress_mb,
        "oom_killed": oom_killed,
        "harness_killed": harness_killed,
        "shm_bytes": final.get("shm_bytes", 0),
        "shm_residual_bytes": final.get("shm_residual_bytes", 0),
        "returncode": rc,
        "status": status,
        "note": case_failure_note(lines, err or ("" if rc == 0 else f"returncode={rc}")),
    }


def apply_m5_proc_stats(row, stats):
    row["agg_pss_kb"] = stats.get("Pss", 0)
    row["pss_anon_kb"] = stats.get("Pss_Anon", 0)
    row["pss_file_kb"] = stats.get("Pss_File", 0)
    row["pss_shmem_kb"] = stats.get("Pss_Shmem", 0)
    row["agg_uss_kb"] = stats.get("Private_Clean", 0) + stats.get("Private_Dirty", 0)
    row["agg_rss_kb"] = stats.get("Rss", 0)
    row["agg_vmhwm_kb"] = stats.get("VmHWM", 0)
    row["open_fds"] = stats.get("open_fds", 0)


def make_m5_row(subscenario, transport, keys, procs, stats, done, lines, status, note, iox2_bytes=0):
    row = {
        "subscenario": subscenario,
        "transport": transport,
        "keys": keys,
        "procs": procs,
        "shm_bytes": stats.get("shm_bytes", 0),
        "iceoryx2_root_bytes": iox2_bytes,
        "shm_residual_bytes": stats.get("shm_residual_bytes", 0),
        "hot_uordblks_delta_b": 0,
        "sigkill_recovery_ok": 0,
        "p50_ns": parse_int(done.get("p50_ns", 0)),
        "p99_ns": parse_int(done.get("p99_ns", 0)),
        "status": status,
        "note": case_failure_note(lines, note),
    }
    apply_m5_proc_stats(row, stats)
    return row


def phase_smoke(root, scratch):
    manifest = load_manifest(scratch)
    results = root / "benchmark/results/memory"
    results.mkdir(parents=True, exist_ok=True)
    smoke_transports = (
        "miniAWARCH_ipc",
        "iceoryx2",
        "horus",
        "ros2_fastrtps",
        "ros2_fastrtps_loan",
        "ros2_cyclonedds",
    )
    statuses = []
    for idx, transport in enumerate(smoke_transports):
        loan, _ = peer_spec(root, transport)
        env = build_env(root, scratch, transport, domain_id=50 + idx)
        cmd = peer_command(
            manifest,
            transport,
            "pubsub",
            64,
            1,
            f"smoke_{transport}",
            loan,
            duration=0.5,
            rate=100,
        )
        if transport.startswith("ros2_"):
            cmd = ros_command(cmd, scratch)
        rc, lines, _, final, before, after, _ = run_case(
            cmd,
            results / f"smoke_{transport}.txt",
            env=env,
            duration_s=0.5,
            timeout=30.0,
            interval=0.25,
        )
        done_fields = find_last_kv(lines, "CASE_DONE")
        received = parse_int(done_fields.get("received", 0))
        ok = rc == 0 and final.get("live_pids_sampled", 0) == 2 and final.get("Pss", 0) > 0 and received > 0
        statuses.append(
            {
                "transport": transport,
                "returncode": rc,
                "received": received,
                "agg_pss_kb": final.get("Pss", 0),
                "ok": ok,
                "note": case_failure_note(lines),
            }
        )
        finalize_case_cleanup(before, after, env)
        if not ok:
            raise RuntimeError(f"peer smoke failed for {transport}: rc={rc} received={received} note={statuses[-1]['note']}")
    (results / "peer_smoke.json").write_text(json.dumps(statuses, indent=2) + "\n", encoding="utf-8")


def phase_m0(root, scratch):
    results = root / "benchmark/results/memory"
    results.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        ["python3", str(root / "benchmark/memory_probe.py"), "--repo-root", str(root), "--output", str(results / "env_mem.json")],
        check=True,
    )
    manifest = load_manifest(scratch)
    cases = (
        ("miniAWARCH_ipc", "sequential"),
        ("miniAWARCH_ipc_mlock", "sequential"),
        ("miniAWARCH_ipc", "latest"),
        ("raw_shm_seqlock", "sequential"),
        ("pthread_rwlock_shm", "sequential"),
    )
    all_samples = []
    for transport, policy in cases:
        ensure_memory_available()
        env = build_env(root, scratch, transport)
        command = [
            manifest["targets"]["memory_case"],
            "--transport",
            transport,
            "--payload",
            "64",
            "--rate",
            "100",
            "--duration-s",
            "1",
            "--subs",
            "1",
            "--policy",
            policy,
            "--id",
            f"m0_{transport}_{policy}",
            "--handshake",
        ]
        rc, lines, idle, final, before, after, _ = run_case(
            command,
            results / f"m0_{transport}_{policy}.txt",
            env=env,
            duration_s=1.0,
            timeout=30.0,
            interval=0.25,
        )
        finalize_case_cleanup(before, after, env)
        if rc != 0 or final.get("live_pids_sampled", 0) != 2:
            raise RuntimeError(f"M0 sanity failed for {transport}/{policy}: rc={rc} note={case_failure_note(lines)}")
        all_samples.append(
            {
                "transport": transport,
                "policy": policy,
                "idle_pss_kb": idle.get("Pss", 0),
                "active_pss_kb": final.get("Pss", 0),
                "series": final.get("series", []),
            }
        )
    (results / "m0_monitor.json").write_text(json.dumps(all_samples, indent=2) + "\n", encoding="utf-8")


def phase_m2b(root, scratch):
    ensure_memory_available()
    results = root / "benchmark/results/memory"
    results.mkdir(parents=True, exist_ok=True)
    manifest = load_manifest(scratch)
    output = results / "m2_sanitizer.txt"
    env = build_env(root, scratch)
    env["ASAN_OPTIONS"] = "detect_leaks=1:halt_on_error=1:exitcode=77"
    env["UBSAN_OPTIONS"] = "print_stacktrace=1:halt_on_error=1"
    with output.open("w", encoding="utf-8") as stream:
        subprocess.run(
            [manifest["targets"]["bench_m2_sanitizer"]],
            check=True,
            env=env,
            stdout=stream,
            stderr=subprocess.STDOUT,
        )


def phase_m1(root, scratch):
    ensure_memory_available()
    results = root / "benchmark/results/memory"
    results.mkdir(parents=True, exist_ok=True)
    manifest = load_manifest(scratch)
    rows = []

    m1a_transports = (
        "miniAWARCH_ipc",
        "miniAWARCH_ipc_mlock",
        "raw_shm_seqlock",
        "pthread_rwlock_shm",
        "iceoryx2",
        "horus",
        "ros2_fastrtps",
        "ros2_fastrtps_loan",
        "ros2_cyclonedds",
    )
    for idx, transport in enumerate(m1a_transports):
        ensure_memory_available()
        loan, _ = peer_spec(root, transport)
        env = build_env(root, scratch, transport, domain_id=60 + (idx % 40))
        cmd = peer_command(manifest, transport, "pubsub", 64, 1, f"m1a_{transport}", loan, duration=2.0, rate=200)
        if transport.startswith("ros2_"):
            cmd = ros_command(cmd, scratch)
        rc, lines, idle, final, before, after, peak_shm = run_case(
            cmd,
            results / f"m1a_{transport}.txt",
            env=env,
            duration_s=2.0,
            timeout=60.0,
            interval=0.5,
        )
        done_fields = find_last_kv(lines, "CASE_DONE")
        residual = final.get("shm_residual_bytes", 0)

        idle_err = validate_proc_metrics(idle, 2)
        idle_status = "PASS" if rc == 0 and not idle_err else "FAILED"
        idle_note = "64B" if idle_status == "PASS" else case_failure_note(lines, idle_err or f"returncode={rc}")
        rows.append(
            make_m1_row(
                "M1a_idle_after_init",
                transport,
                64,
                2,
                1,
                idle,
                done_fields,
                idle.get("shm_bytes", 0),
                0,
                idle_status,
                idle_note,
                idle_row=True,
            )
        )

        active_err = validate_active_case(final, done_fields, 2)
        active_status = "PASS" if rc == 0 and done_fields.get("status", "PASS") == "PASS" and not active_err else "FAILED"
        active_note = "64B" if active_status == "PASS" else case_failure_note(lines, active_err or f"returncode={rc}")
        rows.append(
            make_m1_row(
                "M1a_active_steady",
                transport,
                64,
                2,
                1,
                final,
                done_fields,
                peak_shm,
                residual,
                active_status,
                active_note,
                idle_row=False,
            )
        )
        finalize_case_cleanup(before, after, env)

    ring_cells = (
        [(256, n) for n in (2, 4, 8, 16, 24)]
        + ([(256, 32)] if meminfo_bytes().get("MemAvailable", 0) >= 2 * 1024 * 1024 * 1024 else [])
        + [(65536, n) for n in (2, 4, 8, 16)]
    )
    failed_ring = set()
    for payload, nodes in ring_cells:
        low_mem = meminfo_bytes().get("MemAvailable", 0) < FLOOR_BYTES
        for transport in BASE_TRANSPORTS:
            if low_mem and transport != "miniAWARCH_ipc":
                rows.append(make_m1_skipped_row("M1b_ring", transport, payload, nodes, 1, "MemAvailable below 1.8 GiB"))
                continue
            if (transport, payload) in failed_ring:
                rows.append(make_m1_skipped_row("M1b_ring", transport, payload, nodes, 1, "smaller ring cell failed for payload"))
                continue
            loan, _ = peer_spec(root, transport)
            domain = 60 + (nodes + (0 if payload == 256 else 20)) % 40
            env = build_env(root, scratch, transport, domain_id=domain)
            cmd = peer_command(
                manifest,
                transport,
                "ring",
                payload,
                1,
                f"m1b_{transport}_{payload}_{nodes}",
                loan,
                nodes=nodes,
                duration=3.0,
                rate=20,
            )
            if transport.startswith("ros2_"):
                cmd = ros_command(cmd, scratch)
            rc, lines, _, final, before, after, peak_shm = run_case(
                cmd,
                results / f"m1b_{transport}_{payload}_{nodes}.txt",
                env=env,
                duration_s=3.0,
                timeout=60.0,
                interval=0.5,
            )
            done_fields = find_last_kv(lines, "CASE_DONE")
            err = validate_active_case(final, done_fields, nodes)
            status = "PASS" if rc == 0 and done_fields.get("status", "PASS") == "PASS" and not err else "FAILED"
            note = f"nodes={nodes}" if status == "PASS" else case_failure_note(lines, err or f"returncode={rc}")
            rows.append(
                make_m1_row(
                    "M1b_ring",
                    transport,
                    payload,
                    nodes,
                    1,
                    final,
                    done_fields,
                    peak_shm,
                    final.get("shm_residual_bytes", 0),
                    status,
                    note,
                )
            )
            if status != "PASS":
                failed_ring.add((transport, payload))
            finalize_case_cleanup(before, after, env)

    for payload in (1_048_576, 4_194_304):
        for subs in (1, 2, 4, 8):
            for transport in BASE_TRANSPORTS:
                ensure_memory_available()
                loan, _ = peer_spec(root, transport)
                domain = 60 + (subs + (0 if payload == 1_048_576 else 20)) % 40
                env = build_env(root, scratch, transport, domain_id=domain)
                cmd = peer_command(
                    manifest,
                    transport,
                    "pubsub",
                    payload,
                    subs,
                    f"m1c_{transport}_{payload}_{subs}",
                    loan,
                    duration=2.0,
                    rate=20 if payload == 1_048_576 else 10,
                )
                if transport.startswith("ros2_"):
                    cmd = ros_command(cmd, scratch)
                rc, lines, _, final, before, after, peak_shm = run_case(
                    cmd,
                    results / f"m1c_{transport}_{payload}_{subs}.txt",
                    env=env,
                    duration_s=2.0,
                    timeout=60.0,
                    interval=0.5,
                )
                done_fields = find_last_kv(lines, "CASE_DONE")
                procs = 1 + subs
                err = validate_active_case(final, done_fields, procs)
                status = "PASS" if rc == 0 and done_fields.get("status", "PASS") == "PASS" and not err else "FAILED"
                note = f"payload={payload};subs={subs}" if status == "PASS" else case_failure_note(lines, err or f"returncode={rc}")
                rows.append(
                    make_m1_row(
                        "M1c_fanout",
                        transport,
                        payload,
                        procs,
                        subs,
                        final,
                        done_fields,
                        peak_shm,
                        final.get("shm_residual_bytes", 0),
                        status,
                        note,
                    )
                )
                finalize_case_cleanup(before, after, env)

    write_csv(results / "raw_memory_m1.csv", M1_FIELDS, rows)


def phase_m2a(root, scratch, warmup, duration, only=None, out_dir=None):
    results = Path(out_dir) if out_dir else root / "benchmark/results/memory"
    results.mkdir(parents=True, exist_ok=True)
    manifest = load_manifest(scratch)
    transports = selected_transports(only, BASE_TRANSPORTS)
    series_rows = []
    runs = []

    for transport in transports:
        loan, _ = peer_spec(root, transport)
        for payload, rate in ((64, 1000), (1_048_576, 100)):
            ensure_memory_available()
            env = build_env(root, scratch, transport, domain_id=70 + len(runs) % 40)
            total_s = warmup + duration
            cmd = peer_command(
                manifest,
                transport,
                "pubsub",
                payload,
                1,
                f"m2a_{transport}_{payload}",
                loan,
                duration=total_s,
                rate=rate,
            )
            if transport.startswith("ros2_"):
                cmd = ros_command(cmd, scratch)
            rc, lines, _, final, before, after, _ = run_case(
                cmd,
                results / f"m2a_{transport}_{payload}.txt",
                env=env,
                duration_s=total_s,
                timeout=total_s + 60.0,
                interval=1.0,
            )
            done_fields = find_last_kv(lines, "CASE_DONE")
            cell = f"{transport}:{payload}"
            series = final.get("series", [])
            for item in series:
                series_rows.append(
                    {
                        "cell": cell,
                        "transport": transport,
                        "payload_bytes": payload,
                        **item,
                        "p99_ns": parse_int(done_fields.get("p99_ns", 0)),
                        "p99_first_ns": parse_int(done_fields.get("p99_first_ns", 0)),
                        "p99_last_ns": parse_int(done_fields.get("p99_last_ns", 0)),
                    }
                )
            err = validate_active_case(final, done_fields, 2)
            status = "PASS" if rc == 0 and not err else "FAILED"
            note = case_failure_note(lines, err or ("" if rc == 0 else f"returncode={rc}"))
            runs.append(
                {
                    "cell": cell,
                    "transport": transport,
                    "payload_bytes": payload,
                    "rate_hz": rate,
                    "final": final,
                    "done_fields": done_fields,
                    "series": series,
                    "status": status,
                    "note": note,
                }
            )
            finalize_case_cleanup(before, after, env)

    write_csv(results / "m2_timeseries_1hz.csv", M2_SERIES_FIELDS, series_rows)
    sampled = []
    for cell in sorted({row["cell"] for row in series_rows}):
        cell_rows = [row for row in series_rows if row["cell"] == cell]
        for idx, row in enumerate(cell_rows):
            if idx % 5 == 0 or idx == len(cell_rows) - 1:
                sampled.append(row)
    write_csv(results / "m2_timeseries_5s.csv", M2_SERIES_FIELDS, sampled)

    subprocess.run(
        [
            "python3",
            str(root / "benchmark/memory_analyze.py"),
            "--input",
            str(results / "m2_timeseries_1hz.csv"),
            "--output",
            str(results / "m2_oracle.json"),
            "--warmup-sec",
            str(warmup),
        ],
        check=True,
    )
    oracle = json.loads((results / "m2_oracle.json").read_text(encoding="utf-8"))

    merged = []
    for run in runs:
        analysis = oracle.get("cells", {}).get(run["cell"], {})
        metrics = analysis.get("metrics", {})
        pss_fit = metrics.get("agg_pss_kb", {})
        anon_fit = metrics.get("pss_anon_kb", {})
        series = run["series"]
        done = run["done_fields"]
        final = run["final"]
        end_sample = series[-1] if series else {}
        drift = analysis.get("p99_drift_ratio")
        merged.append(
            {
                "transport": run["transport"],
                "payload_bytes": run["payload_bytes"],
                "rate_hz": run["rate_hz"],
                "warmup_s": warmup,
                "soak_s": duration,
                "samples_n": len(series),
                "pss_start_kb": series[0].get("agg_pss_kb", 0) if series else 0,
                "pss_end_kb": end_sample.get("agg_pss_kb", final.get("Pss", 0)),
                "delta_pss_kb": pss_fit.get("delta", 0),
                "pss_slope_kb_h": pss_fit.get("slope_per_hour", 0),
                "pss_slope_ci95_kb_h": json.dumps(pss_fit.get("ci95_per_hour", []), separators=(",", ":")),
                "anon_slope_kb_h": anon_fit.get("slope_per_hour", 0),
                "anon_slope_ci95_kb_h": json.dumps(anon_fit.get("ci95_per_hour", []), separators=(",", ":")),
                "r2_pss": pss_fit.get("r_squared", 0),
                "verdict": analysis.get("verdict", "INCONCLUSIVE"),
                "p50_ns": parse_int(done.get("p50_ns", 0)),
                "p99_ns": parse_int(done.get("p99_ns", 0)),
                "p999_ns": parse_int(done.get("p999_ns", 0)),
                "max_ns": parse_int(done.get("max_ns", 0)),
                "p99_first_ns": parse_int(done.get("p99_first_ns", 0)),
                "p99_last_ns": parse_int(done.get("p99_last_ns", 0)),
                "p99_drift_ratio": round(float(drift), 4) if drift is not None else "",
                "pub_uordblks_kb": parse_int(done.get("pub_uordblks_kb", 0)),
                "pub_arena_kb": parse_int(done.get("pub_arena_kb", 0)),
                "sub_uordblks_kb": parse_int(done.get("sub_uordblks_kb", 0)),
                "sub_arena_kb": parse_int(done.get("sub_arena_kb", 0)),
                "pub_minflt": parse_int(done.get("pub_minflt", 0)),
                "sub_minflt": parse_int(done.get("sub_minflt", 0)),
                "pub_majflt": parse_int(done.get("pub_majflt", 0)),
                "sub_majflt": parse_int(done.get("sub_majflt", 0)),
                "shm_bytes": end_sample.get("shm_bytes", final.get("shm_bytes", 0)),
                "shm_residual_bytes": final.get("shm_residual_bytes", 0),
                "open_fds": end_sample.get("open_fds", final.get("open_fds", 0)),
                "threads": end_sample.get("threads", final.get("Threads", 0)),
                "msg_delivery": parse_int(done.get("received", 0)),
                "dropped": parse_int(done.get("dropped", 0)),
                "missed_ticks": parse_int(done.get("missed_ticks", 0)),
                "status": run["status"],
                "note": run["note"],
            }
        )
    write_csv(results / "raw_memory_m2_summary.csv", M2_SUMMARY_FIELDS, merged)


def phase_m3(root, scratch, args, only=None, out_dir=None):
    results = Path(out_dir) if out_dir else root / "benchmark/results/memory"
    results.mkdir(parents=True, exist_ok=True)
    manifest = load_manifest(scratch)
    transports = selected_transports(only, BASE_TRANSPORTS)
    cycles = {
        "M3a_graceful": args.cycles_graceful,
        "M3b_sub_kill": args.cycles_sub_kill,
        "M3c_pub_kill": args.cycles_pub_kill,
    }
    rows = []
    for transport in transports:
        loan, _ = peer_spec(root, transport)
        for scenario, kind in (("M3a_graceful", "graceful"), ("M3b_sub_kill", "sub_kill"), ("M3c_pub_kill", "pub_kill")):
            ensure_memory_available()
            env = build_env(root, scratch, transport, domain_id=87)
            cmd = peer_command(
                manifest,
                transport,
                "churn",
                1_048_576,
                1,
                f"{scenario}_{transport}",
                loan,
                duration=1.0,
                rate=100,
            )
            cmd += ["--kind", kind, "--cycles", str(cycles[scenario])]
            if transport.startswith("ros2_"):
                cmd = ros_command(cmd, scratch)
            rc, lines, _, final, before, after, _ = run_case(
                cmd,
                results / f"{scenario}_{transport}.txt",
                env=env,
                duration_s=180.0,
                timeout=180.0,
                interval=1.0,
            )
            done = find_last_kv(lines, "CASE_DONE")
            completed = parse_int(done.get("completed_cycles", 0))
            expected_live = 2 if kind == "pub_kill" else 1
            err = ""
            if rc != 0:
                err = f"returncode={rc}"
            elif completed != cycles[scenario]:
                err = f"completed_cycles={completed}/{cycles[scenario]}"
            elif final.get("Pss", 0) <= 0 or final.get("live_pids_sampled", 0) != expected_live:
                err = f"live_pids={final.get('live_pids_sampled', 0)}/{expected_live};pss={final.get('Pss', 0)}"
            status = "PASS" if not err else "FAILED"
            rows.append(
                {
                    "scenario": scenario,
                    "transport": transport,
                    "payload_bytes": 1_048_576,
                    "returncode": rc,
                    "completed_cycles": completed,
                    "reclaim_success_pct": done.get("reclaim_success_pct", 0),
                    "avg_reconnect_ms": done.get("avg_reconnect_ms", 0),
                    "max_reconnect_ms": done.get("max_reconnect_ms", 0),
                    "pool_starvation_events": parse_int(done.get("pool_starvation_events", 0)),
                    "agg_pss_kb": final.get("Pss", 0),
                    "agg_rss_kb": final.get("Rss", 0),
                    "shm_residual_bytes": final.get("shm_residual_bytes", 0),
                    "status": status,
                    "note": case_failure_note(lines, err),
                }
            )
            finalize_case_cleanup(before, after, env)
    write_csv(results / "raw_memory_m3.csv", M3_FIELDS, rows)


def phase_m4a(root, scratch, manifest, results, args, requested):
    m4a_list = list(requested)
    if "miniAWARCH_ipc" in m4a_list:
        m4a_list = [t for t in m4a_list if t != "miniAWARCH_ipc"]
        for extra in ("miniAWARCH_ipc_latest", "miniAWARCH_ipc_seq"):
            if extra not in m4a_list:
                m4a_list.append(extra)
    payloads = [int(item.strip()) for item in args.m4a_payloads.split(",") if item.strip()]
    rows = []
    for transport in [t for t in m4a_list if t != "miniAWARCH_ipc_mlock"]:
        real = "miniAWARCH_ipc" if transport.startswith("miniAWARCH") else transport
        loan, _ = peer_spec(root, real)
        for payload in payloads:
            ensure_memory_available()
            rate = 1000 if payload <= 64 else 100
            env = build_env(root, scratch, real, domain_id=88)
            cmd = peer_command(
                manifest,
                real,
                "pubsub",
                payload,
                1,
                f"m4a_{transport}_{payload}",
                loan,
                duration=args.m4a_duration,
                rate=rate,
            )
            if transport == "miniAWARCH_ipc_latest":
                cmd += ["--policy", "latest"]
            elif transport == "miniAWARCH_ipc_seq":
                cmd += ["--policy", "sequential"]
            cmd += ["--sub-delay-ms", "100"]
            if real.startswith("ros2_"):
                cmd = ros_command(cmd, scratch)
            rc, lines, _, final, before, after, _ = run_case(
                cmd,
                results / f"M4a_{transport}_{payload}.txt",
                env=env,
                duration_s=args.m4a_duration,
                timeout=args.m4a_duration + 60.0,
                interval=1.0,
            )
            done = find_last_kv(lines, "CASE_DONE")
            rows.append(make_m4_row("M4a_slow_sub", transport, payload, rc, lines, final, done))
            finalize_case_cleanup(before, after, env)
    return rows


def phase_m4b(root, scratch, manifest, results, args, requested):
    rows = []
    for transport in [t for t in requested if t not in ("miniAWARCH_ipc_latest", "miniAWARCH_ipc_seq")]:
        real = "miniAWARCH_ipc" if transport == "miniAWARCH_ipc_mlock" else transport
        loan, _ = peer_spec(root, real)
        env = build_env(root, scratch, real, domain_id=89)
        for payload, rate in ((64, 1000), (1_048_576, 100)):
            ensure_memory_available()
            stressor = subprocess.Popen(
                [manifest["targets"]["mem_stressor"], "--duration-s", str(int(args.m4b_duration + 20))],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                env=env,
                start_new_session=True,
            )
            time.sleep(0.25)
            stress_peak_rss_kb = [0]
            stress_monitor_stop = threading.Event()

            def monitor_stressor():
                while not stress_monitor_stop.is_set() and stressor.poll() is None:
                    proc = read_proc(stressor.pid)
                    if proc is not None:
                        stress_peak_rss_kb[0] = max(stress_peak_rss_kb[0], proc.get("Rss", 0), proc.get("Pss", 0))
                    stress_monitor_stop.wait(1.0)

            stress_monitor = threading.Thread(target=monitor_stressor, daemon=True)
            stress_monitor.start()
            harness_killed = False
            stress_out = ""
            try:
                cmd = peer_command(
                    manifest,
                    transport,
                    "pubsub",
                    payload,
                    1,
                    f"m4b_{transport}_{payload}",
                    loan,
                    duration=args.m4b_duration,
                    rate=rate,
                )
                if real.startswith("ros2_"):
                    cmd = ros_command(cmd, scratch)
                rc, lines, _, final, before, after, _ = run_case(
                    cmd,
                    results / f"M4b_{transport}_{payload}.txt",
                    env=env,
                    duration_s=args.m4b_duration,
                    timeout=args.m4b_duration + 60.0,
                    interval=1.0,
                )
            finally:
                safe_killpg(stressor.pid, signal.SIGTERM)
                try:
                    stress_out, _ = stressor.communicate(timeout=5)
                except subprocess.TimeoutExpired:
                    harness_killed = True
                    safe_killpg(stressor.pid, signal.SIGKILL)
                    stress_out, _ = stressor.communicate()
                stress_monitor_stop.set()
                stress_monitor.join(timeout=2)

            stress_mb = stress_peak_rss_kb[0] // 1024
            for line in (stress_out or "").splitlines():
                for token in line.split():
                    if token.startswith("allocated_bytes="):
                        stress_mb = max(stress_mb, parse_int(token.split("=", 1)[1]) // (1024 * 1024))
            done = find_last_kv(lines, "CASE_DONE")
            rows.append(
                make_m4_row(
                    "M4b_mem_pressure",
                    transport,
                    payload,
                    rc,
                    lines,
                    final,
                    done,
                    stress_mb=stress_mb,
                    oom_killed=int(not harness_killed and stressor.returncode == -signal.SIGKILL),
                    harness_killed=int(harness_killed),
                )
            )
            finalize_case_cleanup(before, after, env)
    return rows


def phase_m4(root, scratch, args, only=None, out_dir=None):
    results = Path(out_dir) if out_dir else root / "benchmark/results/memory"
    results.mkdir(parents=True, exist_ok=True)
    manifest = load_manifest(scratch)
    allowed = (
        "miniAWARCH_ipc_latest",
        "miniAWARCH_ipc_seq",
        "miniAWARCH_ipc_mlock",
        *BASE_TRANSPORTS,
    )
    requested = selected_transports(only, allowed)
    rows = []
    rows.extend(phase_m4a(root, scratch, manifest, results, args, requested))
    rows.extend(phase_m4b(root, scratch, manifest, results, args, requested))
    write_csv(results / "raw_memory_m4.csv", M4_FIELDS, rows)


def phase_m5(root, scratch):
    ensure_memory_available()
    results = root / "benchmark/results/memory"
    results.mkdir(parents=True, exist_ok=True)
    manifest = load_manifest(scratch)
    rows = []
    env = build_env(root, scratch)

    for transport in ("miniAWARCH_blackboard", "pthread_rwlock_shm"):
        for keys in (16, 128, 1024):
            for procs in (2, 8, 16):
                command = [
                    manifest["targets"]["bench_m5_blackboard"],
                    "--mode",
                    "m5a",
                    "--transport",
                    transport,
                    "--keys",
                    str(keys),
                    "--procs",
                    str(procs),
                    "--handshake",
                ]
                rc, lines, _, stats, before, after, _ = run_case(
                    command,
                    results / f"m5_{transport}_{keys}_{procs}.txt",
                    env=env,
                    duration_s=30.0,
                    timeout=30.0,
                    interval=0.5,
                )
                done = find_last_kv(lines, "CASE_DONE")
                data_lines = [line for line in lines if line.startswith("M5a,")]
                if not data_lines:
                    rows.append(
                        make_m5_row(
                            "M5a",
                            transport,
                            keys,
                            procs,
                            stats,
                            done,
                            lines,
                            "FAILED",
                            f"missing_m5a_row;returncode={rc}",
                        )
                    )
                else:
                    for line in data_lines:
                        row = dict(zip(M5_FIELDS, next(csv.reader([line]))))
                        apply_m5_proc_stats(row, stats)
                        row["p50_ns"] = parse_int(done.get("p50_ns", row["p50_ns"]))
                        row["p99_ns"] = parse_int(done.get("p99_ns", row["p99_ns"]))
                        err = validate_proc_metrics(stats, procs)
                        if not err and (row["p50_ns"] <= 0 or row["p99_ns"] <= 0):
                            err = "hard_validation:latency_missing"
                        if rc != 0 or err or row["status"] != "PASS":
                            row["status"] = "FAILED"
                            row["note"] = case_failure_note(lines, err or f"returncode={rc}")
                        rows.append(row)
                finalize_case_cleanup(before, after, env)

    for keys in (16, 128, 1024):
        for procs in (2, 8, 16):
            command = [
                manifest["iceoryx2_bench"],
                "--mem-blackboard",
                "--keys",
                str(keys),
                "--procs",
                str(procs),
                "--id",
                f"m5_{keys}_{procs}",
                "--handshake",
            ]
            rc, lines, _, stats, before, after, _ = run_case(
                command,
                results / f"m5_iceoryx2_{keys}_{procs}.txt",
                env=env,
                duration_s=30.0,
                timeout=30.0,
                interval=0.5,
            )
            done = find_last_kv(lines, "CASE_DONE")
            err = validate_active_case(stats, done, procs)
            status = "PASS" if rc == 0 and not err else "FAILED"
            rows.append(
                make_m5_row(
                    "M5a",
                    "iceoryx2_blackboard",
                    keys,
                    procs,
                    stats,
                    done,
                    lines,
                    status,
                    err or f"live_pids={stats.get('live_pids_sampled', 0)}/{procs}",
                    iox2_bytes=stats.get("iox2_root_bytes", 0),
                )
            )
            finalize_case_cleanup(before, after, env)

    command = [manifest["targets"]["bench_m5_blackboard"], "--mode", "m5b", "--handshake"]
    rc, lines, _, stats, before, after, _ = run_case(
        command,
        results / "m5_blackboard_recovery.txt",
        env=env,
        duration_s=40.0,
        timeout=40.0,
        interval=0.5,
    )
    done = find_last_kv(lines, "CASE_DONE")
    data_lines = [line for line in lines if line.startswith("M5b,")]
    if not data_lines:
        rows.append(
            make_m5_row(
                "M5b",
                "miniAWARCH_blackboard",
                1,
                20,
                stats,
                done,
                lines,
                "FAILED",
                f"missing_m5b_row;returncode={rc}",
            )
        )
    else:
        for line in data_lines:
            row = dict(zip(M5_FIELDS, next(csv.reader([line]))))
            apply_m5_proc_stats(row, stats)
            row["shm_bytes"] = parse_int(row.get("shm_bytes", 0)) or stats.get("shm_bytes", 0)
            row["p50_ns"] = parse_int(done.get("p50_ns", row["p50_ns"]))
            row["p99_ns"] = parse_int(done.get("p99_ns", row["p99_ns"]))
            if (
                rc != 0
                or stats.get("live_pids_sampled", 0) != 1
                or stats.get("Pss", 0) <= 0
                or parse_int(row["sigkill_recovery_ok"]) != 1
                or row["p50_ns"] <= 0
                or row["p99_ns"] <= 0
                or row["status"] != "PASS"
            ):
                row["status"] = "FAILED"
                row["note"] = case_failure_note(lines, f"recovery_or_metrics_validation;returncode={rc}")
            rows.append(row)
    finalize_case_cleanup(before, after, env)
    write_csv(results / "raw_memory_m5.csv", M5_FIELDS, rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--skip-build", action="store_true")
    parser.add_argument("--phase", choices=["build", "m0", "m1", "m2a", "m2b", "m3", "m4", "m5", "all"], required=True)
    parser.add_argument("--soak-warmup", type=float, default=15.0)
    parser.add_argument("--soak-duration", type=float, default=75.0)
    parser.add_argument("--only")
    parser.add_argument("--out-dir", default=None)
    parser.add_argument("--cycles-graceful", type=int, default=30)
    parser.add_argument("--cycles-sub-kill", type=int, default=20)
    parser.add_argument("--cycles-pub-kill", type=int, default=15)
    parser.add_argument("--m4a-duration", type=float, default=15.0)
    parser.add_argument("--m4a-payloads", default="64,1048576")
    parser.add_argument("--m4b-duration", type=float, default=30.0)
    args = parser.parse_args()
    root = Path(os.environ.get("REPO_ROOT", "/work"))
    scratch = root / ".tmp/benchmark"
    scratch.mkdir(parents=True, exist_ok=True)

    if args.phase in ("build", "all") and not args.skip_build:
        build_targets(root, scratch)
        phase_smoke(root, scratch)
    if args.phase in ("m0", "all"):
        phase_m0(root, scratch)
    if args.phase in ("m2b", "all"):
        phase_m2b(root, scratch)
    if args.phase in ("m5", "all"):
        phase_m5(root, scratch)
    if args.phase in ("m1", "all"):
        phase_m1(root, scratch)
    if args.phase in ("m2a", "all"):
        phase_m2a(root, scratch, args.soak_warmup, args.soak_duration, args.only, args.out_dir)
    if args.phase in ("m3", "all"):
        phase_m3(root, scratch, args, args.only, args.out_dir)
    if args.phase in ("m4", "all"):
        phase_m4(root, scratch, args, args.only, args.out_dir)


if __name__ == "__main__":
    main()
