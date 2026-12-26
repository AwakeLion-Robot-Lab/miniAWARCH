import argparse
import ctypes
import json
import os
import platform
import subprocess
from pathlib import Path

MCL_CURRENT = 1
MCL_FUTURE = 2


def command_output(command):
    result = subprocess.run(command, check=False, capture_output=True, text=True)
    if result.returncode != 0:
        detail = result.stderr.strip() or result.stdout.strip()
        raise RuntimeError(f"command failed ({result.returncode}): {' '.join(command)}: {detail}")
    return result.stdout.strip()


def read_meminfo():
    values = {}
    for line in Path("/proc/meminfo").read_text(encoding="utf-8").splitlines():
        name, sep, value = line.partition(":")
        if not sep:
            continue
        fields = value.strip().split()
        if fields:
            values[name] = int(fields[0])
    return values


def shm_info():
    info = os.statvfs("/dev/shm")
    block = info.f_frsize
    used = (info.f_blocks - info.f_bfree) * block
    return {
        "size_bytes": info.f_blocks * block,
        "used_bytes": used,
        "free_bytes": info.f_bavail * block,
    }


def smaps_fields():
    fields = set()
    path = Path("/proc/self/smaps_rollup")
    if path.exists():
        for line in path.read_text(encoding="utf-8").splitlines():
            key, sep, _ = line.partition(":")
            if sep and " " not in key:
                fields.add(key)
    return {
        "has_pss_anon": "Pss_Anon" in fields,
        "has_pss_file": "Pss_File" in fields,
        "has_pss_shmem": "Pss_Shmem" in fields,
        "has_pss_dirty": "Pss_Dirty" in fields,
        "has_swap_pss": "SwapPss" in fields,
        "has_locked": "Locked" in fields,
    }


def cgroup_info():
    root = Path("/sys/fs/cgroup")
    mounted = (root / "cgroup.controllers").exists()
    high = root / "memory.high"
    maximum = root / "memory.max"
    delegated = (
        mounted
        and (root / "memory.current").exists()
        and (root / "memory.events").exists()
    )
    return {
        "cgroup_v2_mounted": mounted,
        "cgroup_memory_delegated": delegated,
        "memory_high_exists": high.exists(),
        "memory_high_writable": os.access(high, os.W_OK),
        "memory_max_exists": maximum.exists(),
        "memory_max_writable": os.access(maximum, os.W_OK),
        "memory_high": high.read_text(encoding="utf-8").strip() if high.exists() else None,
        "memory_max": maximum.read_text(encoding="utf-8").strip() if maximum.exists() else None,
    }


def mlockall_test():
    libc = ctypes.CDLL(None, use_errno=True)
    libc.mlockall.argtypes = [ctypes.c_int]
    libc.mlockall.restype = ctypes.c_int
    libc.munlockall.argtypes = []
    libc.munlockall.restype = ctypes.c_int
    result = libc.mlockall(MCL_CURRENT | MCL_FUTURE)
    error = ctypes.get_errno() if result != 0 else 0
    if result == 0 and libc.munlockall() != 0:
        raise OSError(ctypes.get_errno(), "munlockall failed")
    return {"mlockall_ok": result == 0, "errno": error}


def cpu_metadata():
    lines = Path("/proc/cpuinfo").read_text(encoding="utf-8").splitlines()
    model = ""
    for target in ("model name", "hardware", "cpu part", "model"):
        for line in lines:
            key, sep, value = line.partition(":")
            if sep and key.strip().lower() == target and value.strip():
                model = value.strip()
                break
        if model:
            break
    governors = sorted(
        {
            path.read_text(encoding="utf-8").strip()
            for path in Path("/sys/devices/system/cpu").glob("cpu*/cpufreq/scaling_governor")
            if path.exists()
        }
    )
    return {
        "model": model,
        "logical_cores": os.cpu_count(),
        "governors": governors,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo-root", default="/work")
    parser.add_argument("--output", default=None)
    args = parser.parse_args()
    root = Path(args.repo_root)
    output = Path(args.output) if args.output else root / "benchmark/results/memory/env_mem.json"
    memory = read_meminfo()
    psi_path = Path("/proc/pressure/memory")
    gcc_ver = command_output(["g++", "--version"]).splitlines()
    clang_ver = command_output(["clang++", "--version"]).splitlines()
    rustc_ver = command_output(["rustc", "--version"]).splitlines()
    result = {
        "hardware": cpu_metadata(),
        "os": {
            "uname": platform.uname()._asdict(),
            "kernel": command_output(["uname", "-a"]),
        },
        "memory": {
            "MemTotal_kb": memory.get("MemTotal", 0),
            "MemAvailable_kb": memory.get("MemAvailable", 0),
            "SwapTotal_kb": memory.get("SwapTotal", 0),
            "dev_shm": shm_info(),
        },
        "repository": {
            "git_head": command_output(
                ["git", "-c", f"safe.directory={root}", "-C", str(root), "rev-parse", "HEAD"]
            ),
        },
        "compilers": {
            "gcc": gcc_ver[0] if gcc_ver else "",
            "clang": clang_ver[0] if clang_ver else "",
            "rustc": rustc_ver[0] if rustc_ver else "",
        },
        "smaps_rollup": smaps_fields(),
        "psi_memory": {
            "has_psi_memory": psi_path.exists(),
            "initial_snapshot": psi_path.read_text(encoding="utf-8").strip() if psi_path.exists() else None,
        },
        "cgroup": cgroup_info(),
        "mlockall": mlockall_test(),
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()
