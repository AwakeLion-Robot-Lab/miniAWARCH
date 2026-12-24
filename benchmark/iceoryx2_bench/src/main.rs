use iceoryx2::config::Config;
use iceoryx2::prelude::*;
use iceoryx2::service::marker::Flatbuffer;
use iceoryx2_bb_system_types::file_path::{FilePath, SemanticString};
use iceoryx2_bb_system_types::path::Path as IoxPath;
use std::env;
use std::ffi::CString;
use std::fs;
use std::io::{Read, Write};
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::Duration;

#[allow(dead_code, unused_imports, clippy::all)]
mod bench_nested_fb {
    include!(concat!(env!("OUT_DIR"), "/bench_nested_generated.rs"));
}

use bench_nested_fb::miniawarch::bench::{
    NestedFrame, NestedFrameArgs, SensorChunk, SensorChunkArgs, Vec3,
};

const BFBS_BYTES: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/bench_nested.bfbs"));

#[repr(C)]
#[derive(Debug, Clone, Copy, ZeroCopySend)]
struct Pod64 {
    seq: u64,
    send_ns: u64,
    data: [u8; 48],
}

#[repr(C, align(64))]
struct PaddedAtomicU64 {
    value: AtomicU64,
    _pad: [u8; 56],
}

#[repr(C, align(64))]
struct ShmCoord {
    ready_count: PaddedAtomicU64,
    hold_phase: PaddedAtomicU64,
    pub_done: PaddedAtomicU64,
    pub_dropped: PaddedAtomicU64,
    pub_missed_ticks: PaddedAtomicU64,
    pub_elapsed_ns: PaddedAtomicU64,
    pub_minflt: PaddedAtomicU64,
    pub_majflt: PaddedAtomicU64,
    pub_nvcsw: PaddedAtomicU64,
    pub_nivcsw: PaddedAtomicU64,
    wire_bytes: PaddedAtomicU64,
    ack: [PaddedAtomicU64; 16],
    sub_minflt: [PaddedAtomicU64; 16],
    sub_majflt: [PaddedAtomicU64; 16],
    sub_nvcsw: [PaddedAtomicU64; 16],
    sub_nivcsw: [PaddedAtomicU64; 16],
}

#[derive(Clone, Copy, Default)]
struct RusageSnap {
    minflt: i64,
    majflt: i64,
    nvcsw: i64,
    nivcsw: i64,
}

fn scratch_dir() -> PathBuf {
    PathBuf::from(
        env::var("BENCH_SCRATCH_DIR").unwrap_or_else(|_| "/work/.tmp/benchmark".to_string()),
    )
}

fn build_iox2_config() -> Result<Config, Box<dyn std::error::Error>> {
    if let Ok(root_dir) = env::var("ICEORYX2_BENCH_ROOT") {
        let mut cfg = Config::default();
        let path = IoxPath::new(root_dir.as_bytes())?;
        cfg.global.set_root_path(&path);
        return Ok(cfg);
    }
    if let Ok(cfg_path) = env::var("ICEORYX2_BENCH_CONFIG") {
        let path = FilePath::new(cfg_path.as_bytes())?;
        return Ok(Config::from_file(&path)?);
    }
    Ok(Config::default())
}

#[inline(always)]
fn now_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
    }
    (ts.tv_sec as u64) * 1_000_000_000u64 + (ts.tv_nsec as u64)
}

fn num_cpus() -> usize {
    let n = unsafe { libc::sysconf(libc::_SC_NPROCESSORS_ONLN) };
    if n > 0 { n as usize } else { 1 }
}

fn pin_to_core(requested_core: usize) {
    unsafe {
        let ncpus = num_cpus();
        let core = requested_core % ncpus;
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        libc::CPU_ZERO(&mut set);
        libc::CPU_SET(core, &mut set);
        libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set);
    }
}

fn fanout_counts_for_host() -> Vec<usize> {
    let max_subs = num_cpus().saturating_sub(1).max(1);
    let mut out = Vec::new();
    for &c in &[1usize, 2, 4, 5, 8] {
        if c <= max_subs {
            out.push(c);
        }
    }
    if out.is_empty() {
        out.push(1);
    }
    out
}

fn read_rusage() -> RusageSnap {
    unsafe {
        let mut ru: libc::rusage = std::mem::zeroed();
        libc::getrusage(libc::RUSAGE_SELF, &mut ru);
        RusageSnap {
            minflt: ru.ru_minflt as i64,
            majflt: ru.ru_majflt as i64,
            nvcsw: ru.ru_nvcsw as i64,
            nivcsw: ru.ru_nivcsw as i64,
        }
    }
}

fn diff_rusage(start: RusageSnap, end: RusageSnap) -> RusageSnap {
    RusageSnap {
        minflt: end.minflt - start.minflt,
        majflt: end.majflt - start.majflt,
        nvcsw: end.nvcsw - start.nvcsw,
        nivcsw: end.nivcsw - start.nivcsw,
    }
}

fn write_rusage_file(path: &str, snap: RusageSnap) -> Result<(), Box<dyn std::error::Error>> {
    fs::write(
        path,
        format!("{} {} {} {}\n", snap.minflt, snap.majflt, snap.nvcsw, snap.nivcsw),
    )?;
    Ok(())
}

fn read_rusage_file(path: &str) -> RusageSnap {
    let mut snap = RusageSnap::default();
    if let Ok(content) = fs::read_to_string(path) {
        let parts: Vec<i64> = content
            .split_whitespace()
            .filter_map(|s| s.parse::<i64>().ok())
            .collect();
        if parts.len() >= 4 {
            snap = RusageSnap {
                minflt: parts[0],
                majflt: parts[1],
                nvcsw: parts[2],
                nivcsw: parts[3],
            };
        }
    }
    let _ = fs::remove_file(path);
    snap
}

fn read_process_mem(pid: u32) -> (u64, u64) {
    let path = format!("/proc/{}/smaps_rollup", pid);
    let mut pss_kb = 0u64;
    let mut rss_kb = 0u64;
    if let Ok(content) = fs::read_to_string(path) {
        for line in content.lines() {
            if let Some(rest) = line.strip_prefix("Pss:") {
                if let Some(tok) = rest.split_whitespace().next() {
                    pss_kb = tok.parse().unwrap_or(0);
                }
            } else if let Some(rest) = line.strip_prefix("Rss:") {
                if let Some(tok) = rest.split_whitespace().next() {
                    rss_kb = tok.parse().unwrap_or(0);
                }
            }
        }
    }
    (pss_kb, rss_kb)
}

fn pre_touch_samples(n: usize) -> Vec<u64> {
    let mut v = vec![1u64; n];
    for idx in (0..n).step_by(512) {
        std::hint::black_box(&mut v[idx]);
    }
    if let Some(last) = v.last_mut() {
        std::hint::black_box(last);
    }
    std::hint::black_box(v.as_ptr());
    v.clear();
    v
}

fn percentile(sorted: &[u64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = p * ((sorted.len() - 1) as f64);
    let lo = idx.floor() as usize;
    let hi = (lo + 1).min(sorted.len() - 1);
    let frac = idx - (lo as f64);
    (sorted[lo] as f64) * (1.0 - frac) + (sorted[hi] as f64) * frac
}

struct CsvRow<'a> {
    scenario: &'a str,
    transport: &'a str,
    mode: &'a str,
    payload_bytes: usize,
    subscribers: usize,
    samples: &'a mut Vec<u64>,
    elapsed_ns: u64,
    tp_count_override: Option<usize>,
    dropped: u64,
    missed: u64,
    missed_ticks: u64,
    pub_ru: RusageSnap,
    sub_ru: RusageSnap,
    agg_pss_kb: u64,
    agg_rss_kb: u64,
    backend_note: &'a str,
}

fn emit_csv(row: CsvRow<'_>) {
    row.samples.sort_unstable();
    let n = row.samples.len();
    let (min_ns, p50_ns, p95_ns, p99_ns, p999_ns, max_ns, mean_ns) = if n == 0 {
        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    } else {
        let sum: f64 = row.samples.iter().map(|&v| v as f64).sum();
        (
            row.samples[0] as f64,
            percentile(row.samples, 0.50),
            percentile(row.samples, 0.95),
            percentile(row.samples, 0.99),
            percentile(row.samples, 0.999),
            row.samples[n - 1] as f64,
            sum / (n as f64),
        )
    };
    let tp = if row.elapsed_ns > 0 {
        let tp_n = row.tp_count_override.unwrap_or(n) as f64;
        tp_n / ((row.elapsed_ns as f64) / 1e9)
    } else {
        0.0
    };
    println!(
        "CSV,{},{},{},{},{},{},{:.1},{:.1},{:.1},{:.1},{:.1},{:.1},{:.1},{:.2},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
        row.scenario,
        row.transport,
        row.mode,
        row.payload_bytes,
        row.subscribers,
        n,
        min_ns,
        p50_ns,
        p95_ns,
        p99_ns,
        p999_ns,
        max_ns,
        mean_ns,
        tp,
        row.dropped,
        row.missed,
        row.missed_ticks,
        row.pub_ru.minflt,
        row.pub_ru.majflt,
        row.sub_ru.minflt,
        row.sub_ru.majflt,
        row.pub_ru.nvcsw,
        row.pub_ru.nivcsw,
        row.sub_ru.nvcsw,
        row.sub_ru.nivcsw,
        row.agg_pss_kb,
        row.agg_rss_kb,
        row.backend_note
    );
}

struct ShmCoordHandle {
    name: CString,
    ptr: *mut ShmCoord,
    owner: bool,
}

impl ShmCoordHandle {
    fn create(name: &str) -> Result<Self, Box<dyn std::error::Error>> {
        let cname = CString::new(name)?;
        unsafe {
            libc::shm_unlink(cname.as_ptr());
            let fd = libc::shm_open(
                cname.as_ptr(),
                libc::O_CREAT | libc::O_EXCL | libc::O_RDWR,
                0o600,
            );
            if fd < 0 {
                return Err("shm_open create failed".into());
            }
            let sz = std::mem::size_of::<ShmCoord>();
            if libc::ftruncate(fd, sz as libc::off_t) != 0 {
                libc::close(fd);
                libc::shm_unlink(cname.as_ptr());
                return Err("ftruncate failed".into());
            }
            let mem = libc::mmap(
                std::ptr::null_mut(),
                sz,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            );
            libc::close(fd);
            if mem == libc::MAP_FAILED {
                libc::shm_unlink(cname.as_ptr());
                return Err("mmap failed".into());
            }
            std::ptr::write_bytes(mem as *mut u8, 0, sz);
            Ok(Self {
                name: cname,
                ptr: mem as *mut ShmCoord,
                owner: true,
            })
        }
    }

    fn open(name: &str) -> Result<Self, Box<dyn std::error::Error>> {
        let cname = CString::new(name)?;
        unsafe {
            let fd = libc::shm_open(cname.as_ptr(), libc::O_RDWR, 0o600);
            if fd < 0 {
                return Err("shm_open open failed".into());
            }
            let sz = std::mem::size_of::<ShmCoord>();
            let mem = libc::mmap(
                std::ptr::null_mut(),
                sz,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            );
            libc::close(fd);
            if mem == libc::MAP_FAILED {
                return Err("mmap open failed".into());
            }
            Ok(Self {
                name: cname,
                ptr: mem as *mut ShmCoord,
                owner: false,
            })
        }
    }

    fn get(&self) -> &ShmCoord {
        unsafe { &*self.ptr }
    }
}

impl Drop for ShmCoordHandle {
    fn drop(&mut self) {
        unsafe {
            libc::munmap(self.ptr as *mut libc::c_void, std::mem::size_of::<ShmCoord>());
            if self.owner {
                libc::shm_unlink(self.name.as_ptr());
            }
        }
    }
}

struct AbsPeriodicTimer {
    period_ns: u64,
    next_ns: u64,
    missed_ticks: u64,
}

impl AbsPeriodicTimer {
    fn from_freq(freq_hz: f64) -> Self {
        let period_ns = (1_000_000_000.0 / freq_hz).round() as u64;
        Self {
            period_ns,
            next_ns: now_ns() + period_ns,
            missed_ticks: 0,
        }
    }

    fn wait(&mut self) {
        let ts = libc::timespec {
            tv_sec: (self.next_ns / 1_000_000_000) as libc::time_t,
            tv_nsec: (self.next_ns % 1_000_000_000) as libc::c_long,
        };
        unsafe {
            while libc::clock_nanosleep(
                libc::CLOCK_MONOTONIC,
                libc::TIMER_ABSTIME,
                &ts,
                std::ptr::null_mut(),
            ) == libc::EINTR
            {}
        }
        let now = now_ns();
        self.next_ns += self.period_ns;
        if now > self.next_ns {
            let skipped = (now - self.next_ns) / self.period_ns + 1;
            self.missed_ticks += skipped;
            self.next_ns += skipped * self.period_ns;
        }
    }
}

// ============================================================================
// S1: Cross-Process Ping-Pong Full RTT (ZeroCopy_Slice & SendCopy_Slice)
// ============================================================================
fn run_s1_initiator(
    exe: &str,
    payload_bytes: usize,
    tag: &str,
    warmup: usize,
    iters: usize,
    send_copy: bool,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;

    let ab_name = ServiceName::new(&format!("bench/iox2_s1_{}_ab", tag))?;
    let ba_name = ServiceName::new(&format!("bench/iox2_s1_{}_ba", tag))?;

    let svc_ab = node
        .service_builder(&ab_name)
        .publish_subscribe::<[u8]>()
        .max_publishers(1)
        .max_subscribers(1)
        .subscriber_max_buffer_size(4)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let svc_ba = node
        .service_builder(&ba_name)
        .publish_subscribe::<[u8]>()
        .max_publishers(1)
        .max_subscribers(1)
        .subscriber_max_buffer_size(4)
        .enable_safe_overflow(true)
        .open_or_create()?;

    let pub_ab = svc_ab
        .publisher_builder()
        .initial_max_slice_len(payload_bytes)
        .create()?;
    let sub_ba = svc_ba.subscriber_builder().create()?;

    let mpath = scratch_dir()
        .join(format!("iox2_s1_ru_{}.txt", tag))
        .to_string_lossy()
        .to_string();

    let mut child = Command::new(exe)
        .args([
            "--s1-worker",
            &payload_bytes.to_string(),
            tag,
            &warmup.to_string(),
            &iters.to_string(),
            if send_copy { "1" } else { "0" },
            &mpath,
        ])
        .spawn()?;

    for _ in 0..5000 {
        if svc_ab.dynamic_config().number_of_subscribers() > 0
            && svc_ba.dynamic_config().number_of_publishers() > 0
        {
            break;
        }
        thread::sleep(Duration::from_millis(1));
    }
    if svc_ab.dynamic_config().number_of_subscribers() == 0
        || svc_ba.dynamic_config().number_of_publishers() == 0
    {
        return Err("iceoryx2 S1 worker did not attach within 5s".into());
    }

    let total = warmup + iters;
    let mut samples = pre_touch_samples(iters);
    let mut local_tx = vec![0xA5u8; payload_bytes];
    let mut local_rx = vec![0u8; payload_bytes];
    let mut t_start_all = 0u64;
    let mut ru_start = RusageSnap::default();

    for i in 1..=(total as u64) {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
            t_start_all = now_ns();
        }
        let seq_bytes = i.to_ne_bytes();
        let tail = (i & 0xFF) as u8;
        let t0 = now_ns();
        if send_copy {
            local_tx[0..8].copy_from_slice(&seq_bytes);
            local_tx[payload_bytes - 1] = tail;
            let sample = pub_ab.loan_slice_uninit(payload_bytes)?;
            let sample = sample.write_from_slice(&local_tx);
            sample.send()?;
        } else {
            let mut sample = pub_ab.loan_slice_uninit(payload_bytes)?;
            let bytes = sample.payload_mut();
            if i <= warmup as u64 {
                let mut off = 0usize;
                while off < payload_bytes {
                    bytes[off].write(tail);
                    off += 4096;
                }
            }
            for k in 0..8 {
                bytes[k].write(seq_bytes[k]);
            }
            bytes[payload_bytes - 1].write(tail);
            let sample = unsafe { sample.assume_init() };
            sample.send()?;
        }

        let rx = loop {
            if let Some(s) = sub_ba.receive()? {
                break s;
            }
            std::hint::spin_loop();
        };
        let rx_payload = rx.payload();
        let (rx_seq, rx_tail) = if send_copy {
            local_rx.copy_from_slice(rx_payload);
            let mut sb = [0u8; 8];
            sb.copy_from_slice(&local_rx[0..8]);
            (u64::from_ne_bytes(sb), local_rx[payload_bytes - 1])
        } else {
            let mut sb = [0u8; 8];
            sb.copy_from_slice(&rx_payload[0..8]);
            (u64::from_ne_bytes(sb), rx_payload[payload_bytes - 1])
        };
        drop(rx);
        let t1 = now_ns();

        if rx_seq != i || rx_tail != tail {
            return Err("iceoryx2 S1 sequence/tail mismatch".into());
        }
        if i > warmup as u64 {
            samples.push(t1 - t0);
        }
    }

    let t_end_all = now_ns();
    let pub_ru = diff_rusage(ru_start, read_rusage());
    let status = child.wait()?;
    if !status.success() {
        return Err(format!("iceoryx2 S1 worker exited with {:?}", status).into());
    }
    let sub_ru = read_rusage_file(&mpath);

    emit_csv(CsvRow {
        scenario: "S1_PingPong_RTT",
        transport: if send_copy {
            "iceoryx2_ipc_copy"
        } else {
            "iceoryx2_ipc"
        },
        mode: if send_copy {
            "SendCopy_Slice"
        } else {
            "ZeroCopy_Slice"
        },
        payload_bytes,
        subscribers: 1,
        samples: &mut samples,
        elapsed_ns: t_end_all - t_start_all,
        tp_count_override: None,
        dropped: 0,
        missed: 0,
        missed_ticks: 0,
        pub_ru,
        sub_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: "iceoryx2_v0.11.0",
    });

    Ok(())
}

fn run_s1_worker(
    payload_bytes: usize,
    tag: &str,
    warmup: usize,
    iters: usize,
    send_copy: bool,
    mpath: &str,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(1);
    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;

    let ab_name = ServiceName::new(&format!("bench/iox2_s1_{}_ab", tag))?;
    let ba_name = ServiceName::new(&format!("bench/iox2_s1_{}_ba", tag))?;

    let svc_ab = node
        .service_builder(&ab_name)
        .publish_subscribe::<[u8]>()
        .max_publishers(1)
        .max_subscribers(1)
        .subscriber_max_buffer_size(4)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let svc_ba = node
        .service_builder(&ba_name)
        .publish_subscribe::<[u8]>()
        .max_publishers(1)
        .max_subscribers(1)
        .subscriber_max_buffer_size(4)
        .enable_safe_overflow(true)
        .open_or_create()?;

    let sub_ab = svc_ab.subscriber_builder().create()?;
    let pub_ba = svc_ba
        .publisher_builder()
        .initial_max_slice_len(payload_bytes)
        .create()?;

    let mut local_buf = vec![0u8; payload_bytes];
    let total = warmup + iters;
    let mut ru_start = RusageSnap::default();

    for i in 1..=(total as u64) {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
        }
        let rx = loop {
            if let Some(s) = sub_ab.receive()? {
                break s;
            }
            std::hint::spin_loop();
        };
        let rx_payload = rx.payload();
        if send_copy {
            local_buf.copy_from_slice(rx_payload);
            drop(rx);
            let tx = pub_ba.loan_slice_uninit(payload_bytes)?;
            let tx = tx.write_from_slice(&local_buf);
            tx.send()?;
        } else {
            let mut seq_bytes = [0u8; 8];
            seq_bytes.copy_from_slice(&rx_payload[0..8]);
            let tail = rx_payload[payload_bytes - 1];
            drop(rx);

            let mut tx = pub_ba.loan_slice_uninit(payload_bytes)?;
            let bytes = tx.payload_mut();
            if i <= warmup as u64 {
                let mut off = 0usize;
                while off < payload_bytes {
                    bytes[off].write(tail);
                    off += 4096;
                }
            }
            for k in 0..8 {
                bytes[k].write(seq_bytes[k]);
            }
            bytes[payload_bytes - 1].write(tail);
            let tx = unsafe { tx.assume_init() };
            tx.send()?;
        }
    }

    write_rusage_file(mpath, diff_rusage(ru_start, read_rusage()))?;
    Ok(())
}

// ============================================================================
// S2: Fixed-Rate Paced One-Way Latency (1kHz 64B, 100Hz 1MiB, 30Hz 4MiB)
// ============================================================================
fn s2_mode_label(freq_hz: f64, payload_bytes: usize) -> String {
    if freq_hz >= 999.0 && payload_bytes == 64 {
        "1kHz_64B_ZeroCopy".to_string()
    } else if freq_hz >= 99.0 && payload_bytes == 1_048_576 {
        "100Hz_1MB_ZeroCopy".to_string()
    } else if freq_hz >= 29.0 && payload_bytes == 4_194_304 {
        "30Hz_4MB_ZeroCopy".to_string()
    } else {
        "Paced_ZeroCopy".to_string()
    }
}

fn run_s2_subscriber(
    exe: &str,
    payload_bytes: usize,
    tag: &str,
    freq_hz: f64,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(1);
    let coord_name = format!("/bench_iox2_s2_{}", tag);
    let coord = ShmCoordHandle::create(&coord_name)?;

    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;
    let svc_name = ServiceName::new(&format!("bench/iox2_s2_{}", tag))?;
    let svc = node
        .service_builder(&svc_name)
        .publish_subscribe::<[u8]>()
        .max_publishers(1)
        .max_subscribers(1)
        .subscriber_max_buffer_size(8)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let sub = svc.subscriber_builder().create()?;

    let mut samples = pre_touch_samples(iters);

    let mut child = Command::new(exe)
        .args([
            "--s2-pub",
            &payload_bytes.to_string(),
            tag,
            &freq_hz.to_string(),
            &warmup.to_string(),
            &iters.to_string(),
        ])
        .spawn()?;

    coord.get().ready_count.value.store(1, Ordering::Release);

    let total = (warmup + iters) as u64;
    let mut last_seq = 0u64;
    let mut ru_start = RusageSnap::default();
    let mut ru_started = false;
    let mut missed = 0u64;

    while last_seq < total {
        if let Some(s) = sub.receive()? {
            let recv_ns = now_ns();
            let p = s.payload();
            let mut sb = [0u8; 8];
            sb.copy_from_slice(&p[0..8]);
            let seq = u64::from_ne_bytes(sb);
            let mut tb = [0u8; 8];
            tb.copy_from_slice(&p[8..16]);
            let send_ns = u64::from_ne_bytes(tb);
            if seq <= warmup as u64 {
                let mut acc = 0u8;
                let mut off = 0usize;
                while off < payload_bytes {
                    acc ^= p[off];
                    off += 4096;
                }
                std::hint::black_box(acc);
            }
            drop(s);
            if seq > last_seq + 1 {
                missed += seq - last_seq - 1;
            }
            last_seq = seq;
            if seq > warmup as u64 {
                if !ru_started {
                    ru_start = read_rusage();
                    ru_started = true;
                }
                samples.push(recv_ns.saturating_sub(send_ns));
            }
        } else if coord.get().pub_done.value.load(Ordering::Acquire) != 0 {
            if sub.receive()?.is_none() {
                break;
            }
        } else {
            std::hint::spin_loop();
        }
    }

    let sub_ru = diff_rusage(ru_start, read_rusage());
    let status = child.wait()?;
    if !status.success() {
        return Err(format!("iceoryx2 S2 pub exited with {:?}", status).into());
    }

    let c = coord.get();
    let pub_ru = RusageSnap {
        minflt: c.pub_minflt.value.load(Ordering::Acquire) as i64,
        majflt: c.pub_majflt.value.load(Ordering::Acquire) as i64,
        nvcsw: c.pub_nvcsw.value.load(Ordering::Acquire) as i64,
        nivcsw: c.pub_nivcsw.value.load(Ordering::Acquire) as i64,
    };
    let mode = s2_mode_label(freq_hz, payload_bytes);
    emit_csv(CsvRow {
        scenario: "S2_Paced_OneWay",
        transport: "iceoryx2_ipc",
        mode: &mode,
        payload_bytes,
        subscribers: 1,
        samples: &mut samples,
        elapsed_ns: c.pub_elapsed_ns.value.load(Ordering::Acquire),
        tp_count_override: None,
        dropped: c.pub_dropped.value.load(Ordering::Acquire),
        missed,
        missed_ticks: c.pub_missed_ticks.value.load(Ordering::Acquire),
        pub_ru,
        sub_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: "iceoryx2_v0.11.0",
    });

    Ok(())
}

fn run_s2_publisher(
    payload_bytes: usize,
    tag: &str,
    freq_hz: f64,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    let coord_name = format!("/bench_iox2_s2_{}", tag);
    let coord = ShmCoordHandle::open(&coord_name)?;

    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;
    let svc_name = ServiceName::new(&format!("bench/iox2_s2_{}", tag))?;
    let svc = node
        .service_builder(&svc_name)
        .publish_subscribe::<[u8]>()
        .max_publishers(1)
        .max_subscribers(1)
        .subscriber_max_buffer_size(8)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let pub_ep = svc
        .publisher_builder()
        .initial_max_slice_len(payload_bytes)
        .create()?;

    while coord.get().ready_count.value.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_micros(500));
    }

    let mut timer = AbsPeriodicTimer::from_freq(freq_hz);
    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();
    let mut t_start = 0u64;

    for i in 1..=total {
        timer.wait();
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
            t_start = now_ns();
        }
        let mut sample = pub_ep.loan_slice_uninit(payload_bytes)?;
        let bytes = sample.payload_mut();
        let tail = (i & 0xFF) as u8;
        if i <= warmup as u64 {
            let mut off = 0usize;
            while off < payload_bytes {
                bytes[off].write(tail);
                off += 4096;
            }
        }
        let seq_bytes = i.to_ne_bytes();
        let send_bytes = now_ns().to_ne_bytes();
        for k in 0..8 {
            bytes[k].write(seq_bytes[k]);
            bytes[8 + k].write(send_bytes[k]);
        }
        bytes[payload_bytes - 1].write(tail);
        let sample = unsafe { sample.assume_init() };
        sample.send()?;
    }

    let t_end = now_ns();
    let pub_ru = diff_rusage(ru_start, read_rusage());
    let c = coord.get();
    c.pub_missed_ticks.value.store(timer.missed_ticks, Ordering::Release);
    c.pub_minflt.value.store(pub_ru.minflt as u64, Ordering::Release);
    c.pub_majflt.value.store(pub_ru.majflt as u64, Ordering::Release);
    c.pub_nvcsw.value.store(pub_ru.nvcsw as u64, Ordering::Release);
    c.pub_nivcsw.value.store(pub_ru.nivcsw as u64, Ordering::Release);
    c.pub_elapsed_ns.value.store(t_end - t_start, Ordering::Release);
    thread::sleep(Duration::from_millis(20));
    c.pub_done.value.store(1, Ordering::Release);
    Ok(())
}

// ============================================================================
// S3: 1-to-N Fan-Out Scaling & Aggregate PSS/RSS
// ============================================================================
fn run_s3_coordinator(
    exe: &str,
    payload_bytes: usize,
    num_subs: usize,
    tag: &str,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    let coord_name = format!("/bench_iox2_s3_{}", tag);
    let coord = ShmCoordHandle::create(&coord_name)?;

    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;
    let svc_name = ServiceName::new(&format!("bench/iox2_s3_{}", tag))?;
    let svc = node
        .service_builder(&svc_name)
        .publish_subscribe::<[u8]>()
        .max_publishers(1)
        .max_subscribers(num_subs)
        .subscriber_max_buffer_size(4)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let pub_ep = svc
        .publisher_builder()
        .initial_max_slice_len(payload_bytes)
        .create()?;

    let mut children = Vec::with_capacity(num_subs);
    for k in 0..num_subs {
        let ch = Command::new(exe)
            .args([
                "--s3-sub",
                &payload_bytes.to_string(),
                &k.to_string(),
                &num_subs.to_string(),
                tag,
                &warmup.to_string(),
                &iters.to_string(),
            ])
            .spawn()?;
        children.push(ch);
    }

    while coord.get().ready_count.value.load(Ordering::Acquire) < num_subs as u64 {
        thread::sleep(Duration::from_micros(500));
    }

    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();
    let mut t_start_all = 0u64;

    for i in 1..=total {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
            t_start_all = now_ns();
        }
        let mut sample = pub_ep.loan_slice_uninit(payload_bytes)?;
        let bytes = sample.payload_mut();
        let tail = (i & 0xFF) as u8;
        if i <= warmup as u64 {
            let mut off = 0usize;
            while off < payload_bytes {
                bytes[off].write(tail);
                off += 4096;
            }
        }
        let seq_bytes = i.to_ne_bytes();
        let send_bytes = now_ns().to_ne_bytes();
        for k in 0..8 {
            bytes[k].write(seq_bytes[k]);
            bytes[8 + k].write(send_bytes[k]);
        }
        bytes[payload_bytes - 1].write(tail);
        let sample = unsafe { sample.assume_init() };
        sample.send()?;

        for k in 0..num_subs {
            while coord.get().ack[k].value.load(Ordering::Acquire) < i {
                std::hint::spin_loop();
            }
        }
    }

    let t_end_all = now_ns();
    let pub_ru = diff_rusage(ru_start, read_rusage());

    let (mut agg_pss_kb, mut agg_rss_kb) = read_process_mem(std::process::id());
    for ch in &children {
        let (p, r) = read_process_mem(ch.id());
        agg_pss_kb += p;
        agg_rss_kb += r;
    }

    coord.get().hold_phase.value.store(1, Ordering::Release);
    for mut ch in children {
        let st = ch.wait()?;
        if !st.success() {
            return Err(format!("iceoryx2 S3 sub exited with {:?}", st).into());
        }
    }

    let mut sub_ru = RusageSnap::default();
    let mut frame_max = vec![0u64; iters];
    let s3_dir = scratch_dir().join("s3");
    for k in 0..num_subs {
        sub_ru.minflt += coord.get().sub_minflt[k].value.load(Ordering::Acquire) as i64;
        sub_ru.majflt += coord.get().sub_majflt[k].value.load(Ordering::Acquire) as i64;
        sub_ru.nvcsw += coord.get().sub_nvcsw[k].value.load(Ordering::Acquire) as i64;
        sub_ru.nivcsw += coord.get().sub_nivcsw[k].value.load(Ordering::Acquire) as i64;

        let fpath = s3_dir.join(format!("iox2_s3_{}_{}.bin", tag, k));
        let mut f = fs::File::open(&fpath)?;
        let mut raw = vec![0u8; iters * 8];
        f.read_exact(&mut raw)?;
        let _ = fs::remove_file(&fpath);
        for idx in 0..iters {
            let v = u64::from_ne_bytes(raw[idx * 8..(idx + 1) * 8].try_into()?);
            if v > frame_max[idx] {
                frame_max[idx] = v;
            }
        }
    }

    emit_csv(CsvRow {
        scenario: "S3_FanOut",
        transport: "iceoryx2_ipc",
        mode: "ZeroCopy_Slice",
        payload_bytes,
        subscribers: num_subs,
        samples: &mut frame_max,
        elapsed_ns: t_end_all - t_start_all,
        tp_count_override: Some(iters),
        dropped: 0,
        missed: 0,
        missed_ticks: 0,
        pub_ru,
        sub_ru,
        agg_pss_kb,
        agg_rss_kb,
        backend_note: "iceoryx2_v0.11.0",
    });

    Ok(())
}

fn run_s3_subscriber(
    payload_bytes: usize,
    sub_idx: usize,
    num_subs: usize,
    tag: &str,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    let ncpus = num_cpus();
    let core = if ncpus > 1 {
        1 + (sub_idx % (ncpus - 1))
    } else {
        0
    };
    pin_to_core(core);

    let coord_name = format!("/bench_iox2_s3_{}", tag);
    let coord = ShmCoordHandle::open(&coord_name)?;

    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;
    let svc_name = ServiceName::new(&format!("bench/iox2_s3_{}", tag))?;
    let svc = node
        .service_builder(&svc_name)
        .publish_subscribe::<[u8]>()
        .max_publishers(1)
        .max_subscribers(num_subs)
        .subscriber_max_buffer_size(4)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let sub = svc.subscriber_builder().create()?;

    let mut samples = pre_touch_samples(iters);
    coord.get().ready_count.value.fetch_add(1, Ordering::AcqRel);

    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();
    for i in 1..=total {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
        }
        let s = loop {
            if let Some(v) = sub.receive()? {
                break v;
            }
            std::hint::spin_loop();
        };
        let recv_ns = now_ns();
        let p = s.payload();
        let mut tb = [0u8; 8];
        tb.copy_from_slice(&p[8..16]);
        let send_ns = u64::from_ne_bytes(tb);
        if i <= warmup as u64 {
            let mut acc = 0u8;
            let mut off = 0usize;
            while off < payload_bytes {
                acc ^= p[off];
                off += 4096;
            }
            std::hint::black_box(acc);
        }
        std::hint::black_box(p[payload_bytes - 1]);
        drop(s);
        if i > warmup as u64 {
            samples.push(recv_ns.saturating_sub(send_ns));
        }
        coord.get().ack[sub_idx].value.store(i, Ordering::Release);
    }

    let ru = diff_rusage(ru_start, read_rusage());
    let c = coord.get();
    c.sub_minflt[sub_idx].value.store(ru.minflt as u64, Ordering::Release);
    c.sub_majflt[sub_idx].value.store(ru.majflt as u64, Ordering::Release);
    c.sub_nvcsw[sub_idx].value.store(ru.nvcsw as u64, Ordering::Release);
    c.sub_nivcsw[sub_idx].value.store(ru.nivcsw as u64, Ordering::Release);

    while c.hold_phase.value.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_micros(500));
    }

    let fpath = scratch_dir()
        .join("s3")
        .join(format!("iox2_s3_{}_{}.bin", tag, sub_idx));
    let mut f = fs::File::create(&fpath)?;
    for v in &samples {
        f.write_all(&v.to_ne_bytes())?;
    }
    Ok(())
}

// ============================================================================
// S4: FlatBuffers Zero-Copy Publish-Subscribe (Nested4K, matching bench_nested.fbs)
// ============================================================================
fn write_bfbs_file() -> Result<FilePath, Box<dyn std::error::Error>> {
    let p = scratch_dir().join("iox2_bench_nested.bfbs");
    fs::write(&p, BFBS_BYTES)?;
    Ok(FilePath::new(p.to_string_lossy().as_bytes())?)
}

fn build_nested_4k<'a, A: flatbuffers::Allocator + 'a>(
    builder: &mut flatbuffers::FlatBufferBuilder<'a, A>,
    seq: u64,
    send_ns: u64,
    blob_data: &[u8],
) -> flatbuffers::WIPOffset<NestedFrame<'a>> {
    let mut chunk_offsets = Vec::with_capacity(4);
    for c in 0u32..4 {
        let label = match c {
            0 => builder.create_string("imu_lidar_chunk_0"),
            1 => builder.create_string("imu_lidar_chunk_1"),
            2 => builder.create_string("imu_lidar_chunk_2"),
            _ => builder.create_string("imu_lidar_chunk_3"),
        };
        let mut samples = [Vec3::new(0.0, 0.0, 0.0); 32];
        for (s, item) in samples.iter_mut().enumerate() {
            *item = Vec3::new((c as f32) + 0.1, (s as f32) * 0.25, -1.5);
        }
        let samples_vec = builder.create_vector(&samples);
        let chunk = SensorChunk::create(
            builder,
            &SensorChunkArgs {
                sensor_id: c + 1,
                label: Some(label),
                samples: Some(samples_vec),
            },
        );
        chunk_offsets.push(chunk);
    }
    let chunks_vec = builder.create_vector(&chunk_offsets);
    let frame_id = builder.create_string("sensor_fusion_frame_4kb");
    let blob_vec = builder.create_vector(blob_data);
    NestedFrame::create(
        builder,
        &NestedFrameArgs {
            seq,
            send_ns,
            frame_id: Some(frame_id),
            chunks: Some(chunks_vec),
            blob: Some(blob_vec),
        },
    )
}

fn run_s4_flatbuffer_subscriber(
    exe: &str,
    tag: &str,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(1);
    let schema_path = write_bfbs_file()?;
    let coord_name = format!("/bench_iox2_s4_{}", tag);
    let coord = ShmCoordHandle::create(&coord_name)?;

    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;
    let svc_name = ServiceName::new(&format!("bench/iox2_s4_{}", tag))?;
    let svc = node
        .service_builder(&svc_name)
        .publish_subscribe::<Flatbuffer<NestedFrame<'static>>>()
        .flatbuffer_schema_path(&schema_path)
        .max_publishers(1)
        .max_subscribers(1)
        .subscriber_max_buffer_size(4)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let sub = svc.subscriber_builder().create()?;

    let mut samples = pre_touch_samples(iters);
    let mut child = Command::new(exe)
        .args([
            "--s4-pub",
            tag,
            &warmup.to_string(),
            &iters.to_string(),
        ])
        .spawn()?;

    coord.get().ready_count.value.store(1, Ordering::Release);

    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();
    let mut t_start_all = 0u64;
    let mut sink = 0u64;

    for i in 1..=total {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
            t_start_all = now_ns();
        }
        let s = loop {
            if let Some(v) = sub.receive()? {
                break v;
            }
            std::hint::spin_loop();
        };
        let view = s.payload_root()?;
        let send_ns = view.send_ns();
        let chunk0_len = view
            .chunks()
            .and_then(|c| c.get(0).samples())
            .map(|v| v.len())
            .unwrap_or(0) as u64;
        let blob_len = view.blob().map(|b| b.len()).unwrap_or(0) as u64;
        sink = sink.wrapping_add(view.seq() + chunk0_len + blob_len);
        drop(s);
        let t_done = now_ns();
        if i > warmup as u64 {
            samples.push(t_done.saturating_sub(send_ns));
        }
        coord.get().ack[0].value.store(i, Ordering::Release);
    }
    std::hint::black_box(sink);

    let t_end_all = now_ns();
    let sub_ru = diff_rusage(ru_start, read_rusage());
    let status = child.wait()?;
    if !status.success() {
        return Err(format!("iceoryx2 S4 pub exited with {:?}", status).into());
    }

    let c = coord.get();
    let wire_sz = c.wire_bytes.value.load(Ordering::Acquire) as usize;
    let pub_ru = RusageSnap {
        minflt: c.pub_minflt.value.load(Ordering::Acquire) as i64,
        majflt: c.pub_majflt.value.load(Ordering::Acquire) as i64,
        nvcsw: c.pub_nvcsw.value.load(Ordering::Acquire) as i64,
        nivcsw: c.pub_nivcsw.value.load(Ordering::Acquire) as i64,
    };

    emit_csv(CsvRow {
        scenario: "S4_Serialized",
        transport: "iceoryx2_FlatBuffers",
        mode: "Nested4K_loan_flatbuffer_E2E",
        payload_bytes: wire_sz,
        subscribers: 1,
        samples: &mut samples,
        elapsed_ns: t_end_all - t_start_all,
        tp_count_override: None,
        dropped: 0,
        missed: 0,
        missed_ticks: 0,
        pub_ru,
        sub_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: "iceoryx2_v0.11.0_Flatbuffer",
    });

    // Symmetric SubReadOnly microbenchmark: flatbuffers::root::<NestedFrame> verification + read
    let mut fbb = flatbuffers::FlatBufferBuilder::with_capacity(8192);
    let blob_data = vec![0x5Au8; 2048];
    let root = build_nested_4k(&mut fbb, 1, 1735020000000000, &blob_data);
    fbb.finish(root, Some("BNST"));
    let wire = fbb.finished_data().to_vec();

    let mut read_samples = pre_touch_samples(iters);
    let mut r_start = 0u64;
    let mut r_ru_start = RusageSnap::default();
    let mut rsink = 0u64;
    for i in 0..(warmup + iters) {
        if i == warmup {
            r_ru_start = read_rusage();
            r_start = now_ns();
        }
        let r0 = now_ns();
        let view = flatbuffers::root::<NestedFrame>(&wire)?;
        let chunk0_len = view
            .chunks()
            .and_then(|c| c.get(0).samples())
            .map(|v| v.len())
            .unwrap_or(0) as u64;
        let blob_len = view.blob().map(|b| b.len()).unwrap_or(0) as u64;
        rsink = rsink.wrapping_add(view.seq() + chunk0_len + blob_len);
        let r1 = now_ns();
        if i >= warmup {
            read_samples.push(r1.saturating_sub(r0));
        }
    }
    let r_end = now_ns();
    let r_ru = diff_rusage(r_ru_start, read_rusage());
    std::hint::black_box(rsink);

    emit_csv(CsvRow {
        scenario: "S4_Serialized",
        transport: "iceoryx2_FlatBuffers",
        mode: "Nested4K_payload_root_SubReadOnly",
        payload_bytes: wire.len(),
        subscribers: 1,
        samples: &mut read_samples,
        elapsed_ns: r_end - r_start,
        tp_count_override: None,
        dropped: 0,
        missed: 0,
        missed_ticks: 0,
        pub_ru: RusageSnap::default(),
        sub_ru: r_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: "flatbuffers_rust_root_verify",
    });

    Ok(())
}

fn run_s4_flatbuffer_publisher(
    tag: &str,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    let schema_path = write_bfbs_file()?;
    let coord_name = format!("/bench_iox2_s4_{}", tag);
    let coord = ShmCoordHandle::open(&coord_name)?;

    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;
    let svc_name = ServiceName::new(&format!("bench/iox2_s4_{}", tag))?;
    let svc = node
        .service_builder(&svc_name)
        .publish_subscribe::<Flatbuffer<NestedFrame<'static>>>()
        .flatbuffer_schema_path(&schema_path)
        .max_publishers(1)
        .max_subscribers(1)
        .subscriber_max_buffer_size(4)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let pub_ep = svc
        .publisher_builder()
        .initial_reserved_memory(8192)
        .allocation_strategy(AllocationStrategy::PowerOfTwo)
        .create()?;

    let blob_data = vec![0x5Au8; 2048];
    {
        let mut fbb = flatbuffers::FlatBufferBuilder::with_capacity(8192);
        let root = build_nested_4k(&mut fbb, 1, 1735020000000000, &blob_data);
        fbb.finish(root, Some("BNST"));
        coord
            .get()
            .wire_bytes
            .value
            .store(fbb.finished_data().len() as u64, Ordering::Release);
    }

    while coord.get().ready_count.value.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_micros(500));
    }

    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();
    for i in 1..=total {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
        }
        let t0 = now_ns();
        let mut sample = pub_ep.loan_flatbuffer()?;
        let builder = sample.flatbuffer_builder();
        let root = build_nested_4k(builder, i, t0, &blob_data);
        sample.assume_init(root).send()?;
        while coord.get().ack[0].value.load(Ordering::Acquire) < i {
            std::hint::spin_loop();
        }
    }

    let ru = diff_rusage(ru_start, read_rusage());
    let c = coord.get();
    c.pub_minflt.value.store(ru.minflt as u64, Ordering::Release);
    c.pub_majflt.value.store(ru.majflt as u64, Ordering::Release);
    c.pub_nvcsw.value.store(ru.nvcsw as u64, Ordering::Release);
    c.pub_nivcsw.value.store(ru.nivcsw as u64, Ordering::Release);
    Ok(())
}

// ============================================================================
// S5: Cross-Process Blackboard (iceoryx2 v0.11.0 Blackboard vs miniAWARCH)
// ============================================================================
fn run_s5_suite(exe: &str, pid_str: &str) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    const WARMUP: usize = 10_000;
    const ITERS: usize = 500_000;
    const KEY: u64 = 1;

    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;
    let svc_name_str = format!("bench/iox2_s5_{}", pid_str);
    let svc_name = ServiceName::new(&svc_name_str)?;
    let init_val = Pod64 {
        seq: 42,
        send_ns: 0,
        data: [0x5A; 48],
    };

    let svc = node
        .service_builder(&svc_name)
        .blackboard_creator::<u64>()
        .add::<Pod64>(KEY, init_val)
        .create()?;

    let reader = svc.reader_builder().create()?;
    let entry_read = reader.entry::<Pod64>(&KEY)?;

    // 1. Uncontended get()
    {
        let mut samples = pre_touch_samples(ITERS);
        let mut sink = 0u64;
        let mut t_start = 0u64;
        let mut ru_start = RusageSnap::default();
        for i in 0..(WARMUP + ITERS) {
            if i == WARMUP {
                ru_start = read_rusage();
                t_start = now_ns();
            }
            let t0 = now_ns();
            let v = entry_read.get();
            let t1 = now_ns();
            sink = sink.wrapping_add(v.seq);
            if i >= WARMUP {
                samples.push(t1 - t0);
            }
        }
        let elapsed = now_ns() - t_start;
        let ru = diff_rusage(ru_start, read_rusage());
        std::hint::black_box(sink);
        emit_csv(CsvRow {
            scenario: "S5_Blackboard",
            transport: "iceoryx2_Blackboard",
            mode: "get_uncontended",
            payload_bytes: std::mem::size_of::<Pod64>(),
            subscribers: 1,
            samples: &mut samples,
            elapsed_ns: elapsed,
            tp_count_override: None,
            dropped: 0,
            missed: 0,
            missed_ticks: 0,
            pub_ru: RusageSnap::default(),
            sub_ru: ru,
            agg_pss_kb: 0,
            agg_rss_kb: 0,
            backend_note: "iceoryx2_v0.11.0_UnrestrictedAtomic",
        });
    }

    // 2. Uncontended is_up_to_date() check (skip copy when unchanged)
    {
        let mut samples = pre_touch_samples(ITERS);
        let mut cached = entry_read.get();
        let mut sink = 0u64;
        let mut t_start = 0u64;
        let mut ru_start = RusageSnap::default();
        for i in 0..(WARMUP + ITERS) {
            if i == WARMUP {
                ru_start = read_rusage();
                t_start = now_ns();
            }
            let t0 = now_ns();
            if !entry_read.is_up_to_date(&cached) {
                cached = entry_read.get();
            }
            let t1 = now_ns();
            sink = sink.wrapping_add(cached.seq);
            if i >= WARMUP {
                samples.push(t1 - t0);
            }
        }
        let elapsed = now_ns() - t_start;
        let ru = diff_rusage(ru_start, read_rusage());
        std::hint::black_box(sink);
        emit_csv(CsvRow {
            scenario: "S5_Blackboard",
            transport: "iceoryx2_Blackboard",
            mode: "get_is_up_to_date",
            payload_bytes: std::mem::size_of::<Pod64>(),
            subscribers: 1,
            samples: &mut samples,
            elapsed_ns: elapsed,
            tp_count_override: None,
            dropped: 0,
            missed: 0,
            missed_ticks: 0,
            pub_ru: RusageSnap::default(),
            sub_ru: ru,
            agg_pss_kb: 0,
            agg_rss_kb: 0,
            backend_note: "iceoryx2_v0.11.0_generation_check",
        });
    }

    // 3. set_overwrite (update_with_copy) - drop writer before spawning external writer
    {
        let writer = svc.writer_builder().create()?;
        let entry_mut = writer.entry::<Pod64>(&KEY)?;
        let mut val = init_val;
        let mut samples = pre_touch_samples(ITERS);
        let mut t_start = 0u64;
        let mut ru_start = RusageSnap::default();
        for i in 0..(WARMUP + ITERS) {
            if i == WARMUP {
                ru_start = read_rusage();
                t_start = now_ns();
            }
            val.seq = i as u64;
            let t0 = now_ns();
            entry_mut.update_with_copy(val);
            let t1 = now_ns();
            if i >= WARMUP {
                samples.push(t1 - t0);
            }
        }
        let elapsed = now_ns() - t_start;
        let ru = diff_rusage(ru_start, read_rusage());
        emit_csv(CsvRow {
            scenario: "S5_Blackboard",
            transport: "iceoryx2_Blackboard",
            mode: "set_overwrite",
            payload_bytes: std::mem::size_of::<Pod64>(),
            subscribers: 1,
            samples: &mut samples,
            elapsed_ns: elapsed,
            tp_count_override: None,
            dropped: 0,
            missed: 0,
            missed_ticks: 0,
            pub_ru: ru,
            sub_ru: RusageSnap::default(),
            agg_pss_kb: 0,
            agg_rss_kb: 0,
            backend_note: "iceoryx2_v0.11.0_single_writer_atomic",
        });
    }

    // 4 & 5. Contended cross-process reads (10 kHz writer & busy writer)
    for &(label, freq_str, reads) in &[
        ("get_contended_10kHz_writer", "10000", 500_000usize),
        ("get_contended_busy_writer", "0", 200_000usize),
    ] {
        let coord_name = format!("/bench_iox2_s5_{}_{}", pid_str, freq_str);
        let coord = ShmCoordHandle::create(&coord_name)?;

        let mut writer_child = Command::new(exe)
            .args(["--s5-writer", &svc_name_str, &coord_name, freq_str])
            .spawn()?;

        while coord.get().ready_count.value.load(Ordering::Acquire) == 0 {
            thread::sleep(Duration::from_micros(500));
        }

        let mut samples = pre_touch_samples(reads);
        let mut sink = 0u64;
        let mut t_start = 0u64;
        let mut ru_start = RusageSnap::default();
        for i in 0..(WARMUP + reads) {
            if i == WARMUP {
                ru_start = read_rusage();
                t_start = now_ns();
            }
            let t0 = now_ns();
            let v = entry_read.get();
            let t1 = now_ns();
            sink = sink.wrapping_add(v.seq);
            if i >= WARMUP {
                samples.push(t1 - t0);
            }
        }
        let elapsed = now_ns() - t_start;
        let ru = diff_rusage(ru_start, read_rusage());
        std::hint::black_box(sink);

        coord.get().hold_phase.value.store(1, Ordering::Release);
        let st = writer_child.wait()?;
        if !st.success() {
            return Err(format!("iceoryx2 S5 writer exited with {:?}", st).into());
        }
        let writes = coord.get().ack[0].value.load(Ordering::Acquire);
        let note = format!("writes={}", writes);
        emit_csv(CsvRow {
            scenario: "S5_Blackboard",
            transport: "iceoryx2_Blackboard",
            mode: label,
            payload_bytes: std::mem::size_of::<Pod64>(),
            subscribers: 1,
            samples: &mut samples,
            elapsed_ns: elapsed,
            tp_count_override: None,
            dropped: 0,
            missed: 0,
            missed_ticks: 0,
            pub_ru: RusageSnap::default(),
            sub_ru: ru,
            agg_pss_kb: 0,
            agg_rss_kb: 0,
            backend_note: &note,
        });
    }

    Ok(())
}

fn run_s5_writer(
    svc_name_str: &str,
    coord_name: &str,
    freq_hz: f64,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(1);
    const KEY: u64 = 1;
    let coord = ShmCoordHandle::open(coord_name)?;
    let config = build_iox2_config()?;
    let node = NodeBuilder::new().config(&config).create::<ipc::Service>()?;
    let svc_name = ServiceName::new(svc_name_str)?;
    let svc = node
        .service_builder(&svc_name)
        .blackboard_opener::<u64>()
        .open()?;
    let writer = svc.writer_builder().create()?;
    let entry_mut = writer.entry::<Pod64>(&KEY)?;

    let mut val = Pod64 {
        seq: 1,
        send_ns: 0,
        data: [0x5A; 48],
    };
    coord.get().ready_count.value.store(1, Ordering::Release);

    let mut writes = 0u64;
    if freq_hz <= 0.0 {
        while coord.get().hold_phase.value.load(Ordering::Acquire) == 0 {
            val.seq = writes + 1;
            val.send_ns = now_ns();
            entry_mut.update_with_copy(val);
            writes += 1;
        }
    } else {
        let mut timer = AbsPeriodicTimer::from_freq(freq_hz);
        while coord.get().hold_phase.value.load(Ordering::Acquire) == 0 {
            timer.wait();
            val.seq = writes + 1;
            val.send_ns = now_ns();
            entry_mut.update_with_copy(val);
            writes += 1;
        }
    }
    coord.get().ack[0].value.store(writes, Ordering::Release);
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    set_log_level(LogLevel::Error);
    let args: Vec<String> = env::args().collect();
    if args.len() >= 2 {
        match args[1].as_str() {
            "--s1-worker" => {
                return run_s1_worker(
                    args[2].parse()?,
                    &args[3],
                    args[4].parse()?,
                    args[5].parse()?,
                    args[6] == "1",
                    &args[7],
                );
            }
            "--s2-pub" => {
                return run_s2_publisher(
                    args[2].parse()?,
                    &args[3],
                    args[4].parse()?,
                    args[5].parse()?,
                    args[6].parse()?,
                );
            }
            "--s3-sub" => {
                return run_s3_subscriber(
                    args[2].parse()?,
                    args[3].parse()?,
                    args[4].parse()?,
                    &args[5],
                    args[6].parse()?,
                    args[7].parse()?,
                );
            }
            "--s4-pub" => {
                return run_s4_flatbuffer_publisher(&args[2], args[3].parse()?, args[4].parse()?);
            }
            "--s5-writer" => {
                return run_s5_writer(&args[2], &args[3], args[4].parse()?);
            }
            _ => {}
        }
    }

    let mode = if args.len() >= 3 && args[1] == "--mode" {
        args[2].as_str()
    } else {
        "all"
    };

    let exe = &args[0];
    let pid = std::process::id().to_string();

    if mode == "s1" || mode == "all" {
        let sizes: [usize; 7] = [16, 64, 256, 4096, 65536, 1_048_576, 4_194_304];
        for sz in sizes {
            let warmup = if sz >= 1_048_576 { 500 } else { 2_000 };
            let iters = if sz >= 1_048_576 { 5_000 } else { 50_000 };
            let tag = format!("{}_{}", pid, sz);
            run_s1_initiator(exe, sz, &tag, warmup, iters, false)?;
            if sz > 64 {
                let cp_warmup = if sz >= 1_048_576 { 200 } else { 2_000 };
                let cp_iters = if sz >= 1_048_576 { 1_000 } else { 20_000 };
                run_s1_initiator(exe, sz, &format!("{}_cp", tag), cp_warmup, cp_iters, true)?;
            }
        }
    }

    if mode == "s2" || mode == "all" {
        run_s2_subscriber(exe, 64, &format!("{}_64", pid), 1000.0, 1000, 10_000)?;
        run_s2_subscriber(exe, 1_048_576, &format!("{}_1m", pid), 100.0, 100, 1_000)?;
        run_s2_subscriber(exe, 4_194_304, &format!("{}_4m", pid), 30.0, 30, 300)?;
    }

    if mode == "s3" || mode == "all" {
        for n in fanout_counts_for_host() {
            run_s3_coordinator(exe, 64, n, &format!("{}_64_n{}", pid, n), 2_000, 50_000)?;
        }
        for n in fanout_counts_for_host() {
            run_s3_coordinator(exe, 1_048_576, n, &format!("{}_1m_n{}", pid, n), 200, 3_000)?;
        }
    }

    if mode == "s4" || mode == "all" {
        run_s4_flatbuffer_subscriber(exe, &format!("{}_n4k", pid), 2_000, 50_000)?;
    }

    if mode == "s5" || mode == "all" {
        run_s5_suite(exe, &pid)?;
    }

    Ok(())
}
