use horus_core::communication::Topic;
use horus_core::memory::Image;
use horus_core::types::ImageEncoding;
use serde::{Deserialize, Serialize};
use std::env;
use std::ffi::CString;
use std::fs;
use std::io::{Read, Write};
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::Duration;

mod mem_bench;

#[repr(C)]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct Pod16 {
    seq: u64,
    send_ns: u64,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct Pod64 {
    seq: u64,
    send_ns: u64,
    data: [u64; 6],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct Pod256 {
    seq: u64,
    send_ns: u64,
    data: [u64; 30],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct Pod4K {
    seq: u64,
    send_ns: u64,
    #[serde(with = "serde_arrays")]
    data: [u64; 510],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct Pod64K {
    seq: u64,
    send_ns: u64,
    #[serde(with = "serde_arrays")]
    data: [u64; 8190],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct Vec3Serde {
    x: f32,
    y: f32,
    z: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct SensorChunkSerde {
    sensor_id: u32,
    label: String,
    samples: Vec<Vec3Serde>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct NestedFrameSerde {
    seq: u64,
    send_ns: u64,
    frame_id: String,
    chunks: Vec<SensorChunkSerde>,
    blob: Vec<u8>,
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
pub(crate) struct RusageSnap {
    pub(crate) minflt: i64,
    pub(crate) majflt: i64,
    pub(crate) nvcsw: i64,
    pub(crate) nivcsw: i64,
}

pub(crate) fn scratch_dir() -> PathBuf {
    PathBuf::from(
        env::var("BENCH_SCRATCH_DIR").unwrap_or_else(|_| "/work/.tmp/benchmark".to_string()),
    )
}

#[inline(always)]
pub(crate) fn now_ns() -> u64 {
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

pub(crate) fn read_rusage() -> RusageSnap {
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

pub(crate) fn diff_rusage(start: RusageSnap, end: RusageSnap) -> RusageSnap {
    RusageSnap {
        minflt: end.minflt - start.minflt,
        majflt: end.majflt - start.majflt,
        nvcsw: end.nvcsw - start.nvcsw,
        nivcsw: end.nivcsw - start.nivcsw,
    }
}

fn write_rusage_file(path: &str, snap: RusageSnap) -> Result<(), Box<dyn std::error::Error>> {
    if let Some(parent) = std::path::Path::new(path).parent() {
        fs::create_dir_all(parent)?;
    }
    fs::write(
        path,
        format!("{} {} {} {}\n", snap.minflt, snap.majflt, snap.nvcsw, snap.nivcsw),
    )?;
    Ok(())
}

fn read_rusage_file(path: &str) -> Result<RusageSnap, Box<dyn std::error::Error>> {
    let content = fs::read_to_string(path)?;
    let _ = fs::remove_file(path);
    let parts: Vec<i64> = content
        .split_whitespace()
        .map(|s| s.parse::<i64>())
        .collect::<Result<Vec<_>, _>>()?;
    if parts.len() < 4 {
        return Err(format!("malformed rusage file {path}").into());
    }
    Ok(RusageSnap {
        minflt: parts[0],
        majflt: parts[1],
        nvcsw: parts[2],
        nivcsw: parts[3],
    })
}

fn read_process_mem(pid: u32) -> Result<(u64, u64), Box<dyn std::error::Error>> {
    let path = format!("/proc/{}/smaps_rollup", pid);
    let content = fs::read_to_string(&path)?;
    let mut pss_kb = 0u64;
    let mut rss_kb = 0u64;
    for line in content.lines() {
        if let Some(rest) = line.strip_prefix("Pss:") {
            if let Some(tok) = rest.split_whitespace().next() {
                pss_kb = tok.parse()?;
            }
        } else if let Some(rest) = line.strip_prefix("Rss:") {
            if let Some(tok) = rest.split_whitespace().next() {
                rss_kb = tok.parse()?;
            }
        }
    }
    Ok((pss_kb, rss_kb))
}

pub(crate) fn pre_touch_samples(n: usize) -> Vec<u64> {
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

pub(crate) fn percentile(sorted: &[u64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = p * ((sorted.len() - 1) as f64);
    let lo = idx.floor() as usize;
    let hi = (lo + 1).min(sorted.len() - 1);
    let frac = idx - (lo as f64);
    (sorted[lo] as f64) * (1.0 - frac) + (sorted[hi] as f64) * frac
}

struct ScopedChild(Option<std::process::Child>);

impl ScopedChild {
    fn new(child: std::process::Child) -> Self {
        Self(Some(child))
    }

    fn wait_success(mut self, label: &str) -> Result<(), Box<dyn std::error::Error>> {
        if let Some(mut child) = self.0.take() {
            let status = child.wait()?;
            if !status.success() {
                return Err(format!("{label} exited with {status:?}").into());
            }
        }
        Ok(())
    }
}

impl Drop for ScopedChild {
    fn drop(&mut self) {
        if let Some(mut child) = self.0.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

struct ScopedChildren(Vec<std::process::Child>);

impl ScopedChildren {
    fn with_capacity(cap: usize) -> Self {
        Self(Vec::with_capacity(cap))
    }

    fn push(&mut self, child: std::process::Child) {
        self.0.push(child);
    }

    fn ids(&self) -> impl Iterator<Item = u32> + '_ {
        self.0.iter().map(std::process::Child::id)
    }

    fn wait_all_success(mut self, label: &str) -> Result<(), Box<dyn std::error::Error>> {
        let mut first_err: Option<String> = None;
        for mut ch in self.0.drain(..) {
            let st = ch.wait()?;
            if !st.success() && first_err.is_none() {
                first_err = Some(format!("{label} exited with {st:?}"));
            }
        }
        if let Some(msg) = first_err {
            return Err(msg.into());
        }
        Ok(())
    }
}

impl Drop for ScopedChildren {
    fn drop(&mut self) {
        for ch in &mut self.0 {
            let _ = ch.kill();
            let _ = ch.wait();
        }
    }
}

pub(crate) fn touch_pages_write(bytes: &mut [u8], tag: u8) {
    for off in (0..bytes.len()).step_by(4096) {
        bytes[off] = tag;
    }
    if let Some(last) = bytes.last_mut() {
        *last = tag;
    }
}

fn touch_pages_read(bytes: &[u8]) {
    let mut acc = 0u8;
    for off in (0..bytes.len()).step_by(4096) {
        acc ^= bytes[off];
    }
    std::hint::black_box(acc);
}

fn store_pub_rusage(c: &ShmCoord, ru: RusageSnap) {
    c.pub_minflt.value.store(ru.minflt as u64, Ordering::Release);
    c.pub_majflt.value.store(ru.majflt as u64, Ordering::Release);
    c.pub_nvcsw.value.store(ru.nvcsw as u64, Ordering::Release);
    c.pub_nivcsw.value.store(ru.nivcsw as u64, Ordering::Release);
}

fn load_pub_rusage(c: &ShmCoord) -> RusageSnap {
    RusageSnap {
        minflt: c.pub_minflt.value.load(Ordering::Acquire) as i64,
        majflt: c.pub_majflt.value.load(Ordering::Acquire) as i64,
        nvcsw: c.pub_nvcsw.value.load(Ordering::Acquire) as i64,
        nivcsw: c.pub_nivcsw.value.load(Ordering::Acquire) as i64,
    }
}

fn store_s3_sub_rusage_and_hold(c: &ShmCoord, sub_idx: usize, ru: RusageSnap) {
    c.sub_minflt[sub_idx]
        .value
        .store(ru.minflt as u64, Ordering::Release);
    c.sub_majflt[sub_idx]
        .value
        .store(ru.majflt as u64, Ordering::Release);
    c.sub_nvcsw[sub_idx]
        .value
        .store(ru.nvcsw as u64, Ordering::Release);
    c.sub_nivcsw[sub_idx]
        .value
        .store(ru.nivcsw as u64, Ordering::Release);
    while c.hold_phase.value.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_micros(500));
    }
}

fn req_arg<'a>(args: &'a [String], idx: usize) -> Result<&'a str, Box<dyn std::error::Error>> {
    args.get(idx)
        .map(String::as_str)
        .ok_or_else(|| format!("missing argument at position {idx}").into())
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

trait PodMsg: Copy + Send + Sync + Serialize + for<'de> Deserialize<'de> + 'static {
    fn make(seq: u64, send_ns: u64) -> Self;
    fn seq(&self) -> u64;
    fn send_ns(&self) -> u64;
    fn tail(&self) -> u8;
}

impl PodMsg for Pod16 {
    fn make(seq: u64, send_ns: u64) -> Self {
        Self { seq, send_ns }
    }
    fn seq(&self) -> u64 {
        self.seq
    }
    fn send_ns(&self) -> u64 {
        self.send_ns
    }
    fn tail(&self) -> u8 {
        (self.seq & 0xFF) as u8
    }
}

impl PodMsg for Pod64 {
    fn make(seq: u64, send_ns: u64) -> Self {
        let mut d = [0u64; 6];
        d[5] = seq & 0xFF;
        Self {
            seq,
            send_ns,
            data: d,
        }
    }
    fn seq(&self) -> u64 {
        self.seq
    }
    fn send_ns(&self) -> u64 {
        self.send_ns
    }
    fn tail(&self) -> u8 {
        (self.data[5] & 0xFF) as u8
    }
}

impl PodMsg for Pod256 {
    fn make(seq: u64, send_ns: u64) -> Self {
        let mut d = [0u64; 30];
        d[29] = seq & 0xFF;
        Self {
            seq,
            send_ns,
            data: d,
        }
    }
    fn seq(&self) -> u64 {
        self.seq
    }
    fn send_ns(&self) -> u64 {
        self.send_ns
    }
    fn tail(&self) -> u8 {
        (self.data[29] & 0xFF) as u8
    }
}

impl PodMsg for Pod4K {
    fn make(seq: u64, send_ns: u64) -> Self {
        let mut d = [0u64; 510];
        let tag = seq & 0xFF;
        d[0] = tag;
        d[509] = tag;
        Self {
            seq,
            send_ns,
            data: d,
        }
    }
    fn seq(&self) -> u64 {
        self.seq
    }
    fn send_ns(&self) -> u64 {
        self.send_ns
    }
    fn tail(&self) -> u8 {
        (self.data[509] & 0xFF) as u8
    }
}

impl PodMsg for Pod64K {
    fn make(seq: u64, send_ns: u64) -> Self {
        let mut d = [0u64; 8190];
        let tag = seq & 0xFF;
        for idx in (0..d.len()).step_by(512) {
            d[idx] = tag;
        }
        d[8189] = tag;
        Self {
            seq,
            send_ns,
            data: d,
        }
    }
    fn seq(&self) -> u64 {
        self.seq
    }
    fn send_ns(&self) -> u64 {
        self.send_ns
    }
    fn tail(&self) -> u8 {
        (self.data[8189] & 0xFF) as u8
    }
}

// ============================================================================
// S1a: HORUS Cross-Process POD Ping-Pong Full RTT
// ============================================================================
fn run_s1_pod_initiator<T: PodMsg>(
    exe: &str,
    sz: usize,
    tag: &str,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    let coord_name = format!("/bench_horus_s1_{}", tag);
    let coord = ShmCoordHandle::create(&coord_name)?;
    let ab_topic = format!("bench.horus.s1.{}.ab", tag);
    let ba_topic = format!("bench.horus.s1.{}.ba", tag);

    let tx_ab: Topic<T> = Topic::with_capacity(&ab_topic, 64, None)?;
    let rx_ba: Topic<T> = Topic::with_capacity(&ba_topic, 64, None)?;
    let _ = rx_ba.recv();

    let mpath = scratch_dir()
        .join(format!("horus_s1_ru_{}.txt", tag))
        .to_string_lossy()
        .to_string();

    let child = ScopedChild::new(
        Command::new(exe)
            .args([
                "--s1-pod-worker",
                &sz.to_string(),
                tag,
                &warmup.to_string(),
                &iters.to_string(),
                &mpath,
            ])
            .spawn()?,
    );

    while coord.get().ready_count.value.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_micros(500));
    }

    let total = (warmup + iters) as u64;
    let mut samples = pre_touch_samples(iters);
    let mut ru_start = RusageSnap::default();
    let mut t_start_all = 0u64;

    for i in 1..=total {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
            t_start_all = now_ns();
        }
        let t0 = now_ns();
        let msg = T::make(i, t0);
        tx_ab.send(msg);
        let rx = loop {
            if let Some(m) = rx_ba.recv() {
                break m;
            }
            std::hint::spin_loop();
        };
        let t1 = now_ns();
        if rx.seq() != i || rx.tail() != (i & 0xFF) as u8 {
            return Err("HORUS S1 POD sequence/tail mismatch".into());
        }
        if i > warmup as u64 {
            samples.push(t1 - t0);
        }
    }

    let t_end_all = now_ns();
    let pub_ru = diff_rusage(ru_start, read_rusage());
    let backend = format!("horus_v0.4.1_tx={}_rx={}", tx_ab.backend_name(), rx_ba.backend_name());
    child.wait_success("HORUS S1 POD worker")?;
    let sub_ru = read_rusage_file(&mpath)?;

    emit_csv(CsvRow {
        scenario: "S1_PingPong_RTT",
        transport: if sz > 64 { "horus_ipc_copy" } else { "horus_ipc" },
        mode: if sz > 64 { "Topic_POD_ValueCopy" } else { "Topic_POD" },
        payload_bytes: sz,
        subscribers: 1,
        samples: &mut samples,
        elapsed_ns: t_end_all.saturating_sub(t_start_all),
        tp_count_override: None,
        dropped: 0,
        missed: 0,
        missed_ticks: 0,
        pub_ru,
        sub_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: &backend,
    });

    Ok(())
}

fn run_s1_pod_worker<T: PodMsg>(
    tag: &str,
    warmup: usize,
    iters: usize,
    mpath: &str,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(1);
    let coord_name = format!("/bench_horus_s1_{}", tag);
    let coord = ShmCoordHandle::open(&coord_name)?;
    let ab_topic = format!("bench.horus.s1.{}.ab", tag);
    let ba_topic = format!("bench.horus.s1.{}.ba", tag);

    let rx_ab: Topic<T> = Topic::with_capacity(&ab_topic, 64, None)?;
    let tx_ba: Topic<T> = Topic::with_capacity(&ba_topic, 64, None)?;
    let _ = rx_ab.recv();
    coord.get().ready_count.value.store(1, Ordering::Release);

    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();
    for i in 1..=total {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
        }
        let msg = loop {
            if let Some(m) = rx_ab.recv() {
                break m;
            }
            std::hint::spin_loop();
        };
        tx_ba.send(msg);
    }

    write_rusage_file(mpath, diff_rusage(ru_start, read_rusage()))?;
    Ok(())
}

// ============================================================================
// S1b: HORUS Cross-Process Pool-Backed Image Zero-Copy Ping-Pong Full RTT
// ============================================================================
fn image_dims_for_size(sz: usize) -> Result<(u32, u32), Box<dyn std::error::Error>> {
    match sz {
        4096 => Ok((64, 64)),
        65536 => Ok((256, 256)),
        1_048_576 => Ok((1024, 1024)),
        4_194_304 => Ok((2048, 2048)),
        _ => Err(format!("unsupported HORUS image size {sz}").into()),
    }
}

fn run_s1_image_initiator(
    exe: &str,
    sz: usize,
    tag: &str,
    warmup: usize,
    iters: usize,
    fresh_alloc: bool,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    let (w, h) = image_dims_for_size(sz)?;
    let coord_name = format!("/bench_horus_s1i_{}", tag);
    let coord = ShmCoordHandle::create(&coord_name)?;
    let ab_topic = format!("bench.horus.s1i.{}.ab", tag);
    let ba_topic = format!("bench.horus.s1i.{}.ba", tag);

    let tx_ab: Topic<Image> = Topic::with_capacity(&ab_topic, 32, None)?;
    let rx_ba: Topic<Image> = Topic::with_capacity(&ba_topic, 32, None)?;
    let _ = rx_ba.recv();

    let mpath = scratch_dir()
        .join(format!("horus_s1i_ru_{}.txt", tag))
        .to_string_lossy()
        .to_string();

    let child = ScopedChild::new(
        Command::new(exe)
            .args([
                "--s1-img-worker",
                &sz.to_string(),
                tag,
                &warmup.to_string(),
                &iters.to_string(),
                if fresh_alloc { "1" } else { "0" },
                &mpath,
            ])
            .spawn()?,
    );

    while coord.get().ready_count.value.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_micros(500));
    }

    let base_frame = Image::new(w, h, ImageEncoding::Mono8)?;
    assert_eq!(base_frame.nbytes() as usize, sz);
    touch_pages_write(base_frame.data_mut(), 1);

    let total = (warmup + iters) as u64;
    let mut samples = pre_touch_samples(iters);
    let mut ru_start = RusageSnap::default();
    let mut t_start_all = 0u64;

    for i in 1..=total {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
            t_start_all = now_ns();
        }
        let tail = (i & 0xFF) as u8;
        let t0 = now_ns();
        let mut img = if fresh_alloc {
            Image::new(w, h, ImageEncoding::Mono8)?
        } else {
            base_frame.clone()
        };
        if i <= warmup as u64 {
            touch_pages_write(img.data_mut(), tail);
        } else {
            img.data_mut()[sz - 1] = tail;
        }
        img.set_timestamp_ns(i);
        tx_ab.send(img);

        let rx = loop {
            if let Some(m) = rx_ba.recv() {
                break m;
            }
            std::hint::spin_loop();
        };
        let rx_seq = rx.timestamp_ns();
        if i <= warmup as u64 {
            touch_pages_read(rx.data());
        }
        let rx_tail = rx.data()[sz - 1];
        drop(rx);
        let t1 = now_ns();

        if rx_seq != i || rx_tail != tail {
            return Err("HORUS S1 Image sequence/tail mismatch".into());
        }
        if i > warmup as u64 {
            samples.push(t1 - t0);
        }
    }

    let t_end_all = now_ns();
    let pub_ru = diff_rusage(ru_start, read_rusage());
    let backend = format!("horus_v0.4.1_tx={}_rx={}", tx_ab.backend_name(), rx_ba.backend_name());
    child.wait_success("HORUS S1 Image worker")?;
    let sub_ru = read_rusage_file(&mpath)?;

    emit_csv(CsvRow {
        scenario: "S1_PingPong_RTT",
        transport: "horus_ipc",
        mode: if fresh_alloc {
            "Image_FreshAlloc_Zeroed"
        } else {
            "Image_Pool_ZeroCopy"
        },
        payload_bytes: sz,
        subscribers: 1,
        samples: &mut samples,
        elapsed_ns: t_end_all.saturating_sub(t_start_all),
        tp_count_override: None,
        dropped: 0,
        missed: 0,
        missed_ticks: 0,
        pub_ru,
        sub_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: &backend,
    });

    Ok(())
}

fn run_s1_image_worker(
    sz: usize,
    tag: &str,
    warmup: usize,
    iters: usize,
    fresh_alloc: bool,
    mpath: &str,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(1);
    let (w, h) = image_dims_for_size(sz)?;
    let coord_name = format!("/bench_horus_s1i_{}", tag);
    let coord = ShmCoordHandle::open(&coord_name)?;
    let ab_topic = format!("bench.horus.s1i.{}.ab", tag);
    let ba_topic = format!("bench.horus.s1i.{}.ba", tag);

    let rx_ab: Topic<Image> = Topic::with_capacity(&ab_topic, 32, None)?;
    let tx_ba: Topic<Image> = Topic::with_capacity(&ba_topic, 32, None)?;
    let _ = rx_ab.recv();
    let base_frame = Image::new(w, h, ImageEncoding::Mono8)?;
    touch_pages_write(base_frame.data_mut(), 1);
    coord.get().ready_count.value.store(1, Ordering::Release);

    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();
    for i in 1..=total {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
        }
        let rx = loop {
            if let Some(m) = rx_ab.recv() {
                break m;
            }
            std::hint::spin_loop();
        };
        let seq = rx.timestamp_ns();
        if i <= warmup as u64 {
            touch_pages_read(rx.data());
        }
        let tail = rx.data()[sz - 1];
        drop(rx);

        let mut reply = if fresh_alloc {
            Image::new(w, h, ImageEncoding::Mono8)?
        } else {
            base_frame.clone()
        };
        if i <= warmup as u64 {
            touch_pages_write(reply.data_mut(), tail);
        } else {
            reply.data_mut()[sz - 1] = tail;
        }
        reply.set_timestamp_ns(seq);
        tx_ba.send(reply);
    }

    write_rusage_file(mpath, diff_rusage(ru_start, read_rusage()))?;
    Ok(())
}

// ============================================================================
// S2: Fixed-Rate Paced One-Way Latency (1kHz 64B, 100Hz 1MiB, 30Hz 4MiB)
// ============================================================================
fn run_s2_pod64_subscriber(
    exe: &str,
    tag: &str,
    freq_hz: f64,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(1);
    let coord_name = format!("/bench_horus_s2_{}", tag);
    let coord = ShmCoordHandle::create(&coord_name)?;
    let topic_name = format!("bench.horus.s2.{}", tag);

    let rx: Topic<Pod64> = Topic::with_capacity(&topic_name, 64, None)?;
    let _ = rx.recv();
    let mut samples = pre_touch_samples(iters);

    let child = ScopedChild::new(
        Command::new(exe)
            .args([
                "--s2-pod64-pub",
                tag,
                &freq_hz.to_string(),
                &warmup.to_string(),
                &iters.to_string(),
            ])
            .spawn()?,
    );

    coord.get().ready_count.value.store(1, Ordering::Release);

    let total = (warmup + iters) as u64;
    let mut last_seq = 0u64;
    let mut missed = 0u64;
    let mut ru_start = RusageSnap::default();
    let mut ru_started = false;
    let mut drained_after_done = false;

    while last_seq < total {
        if let Some(m) = rx.recv() {
            drained_after_done = false;
            let recv_ns = now_ns();
            if m.seq > last_seq + 1 {
                missed += m.seq - last_seq - 1;
            }
            last_seq = m.seq;
            if m.seq > warmup as u64 {
                if !ru_started {
                    ru_start = read_rusage();
                    ru_started = true;
                }
                samples.push(recv_ns.saturating_sub(m.send_ns));
            }
        } else if drained_after_done {
            break;
        } else if coord.get().pub_done.value.load(Ordering::Acquire) != 0 {
            drained_after_done = true;
        } else {
            std::hint::spin_loop();
        }
    }

    let sub_ru = diff_rusage(ru_start, read_rusage());
    let backend = format!("horus_v0.4.1_rx={}", rx.backend_name());
    child.wait_success("HORUS S2 pod64 pub")?;
    let c = coord.get();
    let pub_ru = load_pub_rusage(c);

    emit_csv(CsvRow {
        scenario: "S2_Paced_OneWay",
        transport: "horus_ipc",
        mode: "1kHz_64B_Topic_POD",
        payload_bytes: 64,
        subscribers: 1,
        samples: &mut samples,
        elapsed_ns: c.pub_elapsed_ns.value.load(Ordering::Acquire),
        tp_count_override: None,
        dropped: 0,
        missed,
        missed_ticks: c.pub_missed_ticks.value.load(Ordering::Acquire),
        pub_ru,
        sub_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: &backend,
    });
    Ok(())
}

fn run_s2_pod64_publisher(
    tag: &str,
    freq_hz: f64,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    let coord_name = format!("/bench_horus_s2_{}", tag);
    let coord = ShmCoordHandle::open(&coord_name)?;
    let topic_name = format!("bench.horus.s2.{}", tag);
    let tx: Topic<Pod64> = Topic::with_capacity(&topic_name, 64, None)?;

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
        tx.send(Pod64::make(i, now_ns()));
    }

    let t_end = now_ns();
    let ru = diff_rusage(ru_start, read_rusage());
    let c = coord.get();
    c.pub_missed_ticks.value.store(timer.missed_ticks, Ordering::Release);
    store_pub_rusage(c, ru);
    c.pub_elapsed_ns
        .value
        .store(t_end.saturating_sub(t_start), Ordering::Release);
    thread::sleep(Duration::from_millis(20));
    c.pub_done.value.store(1, Ordering::Release);
    Ok(())
}

fn run_s2_image_subscriber(
    exe: &str,
    sz: usize,
    tag: &str,
    freq_hz: f64,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(1);
    let coord_name = format!("/bench_horus_s2i_{}", tag);
    let coord = ShmCoordHandle::create(&coord_name)?;
    let topic_name = format!("bench.horus.s2i.{}", tag);

    let rx: Topic<Image> = Topic::with_capacity(&topic_name, 32, None)?;
    let _ = rx.recv();
    let mut samples = pre_touch_samples(iters);

    let child = ScopedChild::new(
        Command::new(exe)
            .args([
                "--s2-img-pub",
                &sz.to_string(),
                tag,
                &freq_hz.to_string(),
                &warmup.to_string(),
                &iters.to_string(),
            ])
            .spawn()?,
    );

    coord.get().ready_count.value.store(1, Ordering::Release);

    let total = (warmup + iters) as u64;
    let mut seen = 0u64;
    let mut ru_start = RusageSnap::default();
    let mut ru_started = false;
    let mut drained_after_done = false;

    while seen < total {
        if let Some(img) = rx.recv() {
            drained_after_done = false;
            let recv_ns = now_ns();
            let send_ns = img.timestamp_ns();
            if seen < warmup as u64 {
                touch_pages_read(img.data());
            }
            std::hint::black_box(img.data()[sz - 1]);
            drop(img);
            seen += 1;
            if seen > warmup as u64 {
                if !ru_started {
                    ru_start = read_rusage();
                    ru_started = true;
                }
                samples.push(recv_ns.saturating_sub(send_ns));
            }
        } else if drained_after_done {
            break;
        } else if coord.get().pub_done.value.load(Ordering::Acquire) != 0 {
            drained_after_done = true;
        } else {
            std::hint::spin_loop();
        }
    }

    let sub_ru = diff_rusage(ru_start, read_rusage());
    let backend = format!("horus_v0.4.1_rx={}", rx.backend_name());
    child.wait_success("HORUS S2 image pub")?;
    let c = coord.get();
    let pub_ru = load_pub_rusage(c);
    let mode = if sz == 1_048_576 {
        "100Hz_1MB_Image_Pool"
    } else {
        "30Hz_4MB_Image_Pool"
    };
    let missed = total.saturating_sub(seen);

    emit_csv(CsvRow {
        scenario: "S2_Paced_OneWay",
        transport: "horus_ipc",
        mode,
        payload_bytes: sz,
        subscribers: 1,
        samples: &mut samples,
        elapsed_ns: c.pub_elapsed_ns.value.load(Ordering::Acquire),
        tp_count_override: None,
        dropped: 0,
        missed,
        missed_ticks: c.pub_missed_ticks.value.load(Ordering::Acquire),
        pub_ru,
        sub_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: &backend,
    });
    Ok(())
}

fn run_s2_image_publisher(
    sz: usize,
    tag: &str,
    freq_hz: f64,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    let (w, h) = image_dims_for_size(sz)?;
    let coord_name = format!("/bench_horus_s2i_{}", tag);
    let coord = ShmCoordHandle::open(&coord_name)?;
    let topic_name = format!("bench.horus.s2i.{}", tag);
    let tx: Topic<Image> = Topic::with_capacity(&topic_name, 32, None)?;
    let base_frame = Image::new(w, h, ImageEncoding::Mono8)?;
    touch_pages_write(base_frame.data_mut(), 1);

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
        let mut img = base_frame.clone();
        img.data_mut()[sz - 1] = (i & 0xFF) as u8;
        img.set_timestamp_ns(now_ns());
        tx.send(img);
    }

    let t_end = now_ns();
    let ru = diff_rusage(ru_start, read_rusage());
    let c = coord.get();
    c.pub_missed_ticks.value.store(timer.missed_ticks, Ordering::Release);
    store_pub_rusage(c, ru);
    c.pub_elapsed_ns
        .value
        .store(t_end.saturating_sub(t_start), Ordering::Release);
    thread::sleep(Duration::from_millis(20));
    c.pub_done.value.store(1, Ordering::Release);
    Ok(())
}

// ============================================================================
// S3: 1-to-N Fan-Out Scaling & Aggregate PSS/RSS
// ============================================================================
fn run_s3_coordinator(
    exe: &str,
    sz: usize,
    num_subs: usize,
    tag: &str,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    if num_subs == 0 || num_subs > 16 {
        return Err(format!("invalid S3 subscriber count: {num_subs}").into());
    }
    pin_to_core(0);
    let coord_name = format!("/bench_horus_s3_{}", tag);
    let coord = ShmCoordHandle::create(&coord_name)?;
    let topic_name = format!("bench.horus.s3.{}", tag);

    let mut children = ScopedChildren::with_capacity(num_subs);
    for k in 0..num_subs {
        let ch = Command::new(exe)
            .args([
                "--s3-sub",
                &sz.to_string(),
                &k.to_string(),
                tag,
                &warmup.to_string(),
                &iters.to_string(),
            ])
            .spawn()?;
        children.push(ch);
    }

    let backend_name: String;
    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();
    let mut t_start_all = 0u64;

    if sz == 64 {
        let tx: Topic<Pod64> = Topic::with_capacity(&topic_name, 64, None)?;
        while coord.get().ready_count.value.load(Ordering::Acquire) < num_subs as u64 {
            thread::sleep(Duration::from_micros(500));
        }
        for i in 1..=total {
            if i == (warmup as u64) + 1 {
                ru_start = read_rusage();
                t_start_all = now_ns();
            }
            tx.send(Pod64::make(i, now_ns()));
            for k in 0..num_subs {
                while coord.get().ack[k].value.load(Ordering::Acquire) < i {
                    std::hint::spin_loop();
                }
            }
        }
        backend_name = format!("horus_v0.4.1_tx={}", tx.backend_name());
        let t_end_all = now_ns();
        let pub_ru = diff_rusage(ru_start, read_rusage());
        finish_s3_report(
            sz,
            "Topic_POD",
            num_subs,
            tag,
            iters,
            &coord,
            children,
            t_end_all.saturating_sub(t_start_all),
            pub_ru,
            &backend_name,
        )?;
    } else {
        let (w, h) = image_dims_for_size(sz)?;
        let tx: Topic<Image> = Topic::with_capacity(&topic_name, 32, None)?;
        let base_frame = Image::new(w, h, ImageEncoding::Mono8)?;
        touch_pages_write(base_frame.data_mut(), 1);
        while coord.get().ready_count.value.load(Ordering::Acquire) < num_subs as u64 {
            thread::sleep(Duration::from_micros(500));
        }
        for i in 1..=total {
            if i == (warmup as u64) + 1 {
                ru_start = read_rusage();
                t_start_all = now_ns();
            }
            let mut img = base_frame.clone();
            img.data_mut()[sz - 1] = (i & 0xFF) as u8;
            img.set_timestamp_ns(now_ns());
            tx.send(img);
            for k in 0..num_subs {
                while coord.get().ack[k].value.load(Ordering::Acquire) < i {
                    std::hint::spin_loop();
                }
            }
        }
        backend_name = format!("horus_v0.4.1_tx={}", tx.backend_name());
        let t_end_all = now_ns();
        let pub_ru = diff_rusage(ru_start, read_rusage());
        finish_s3_report(
            sz,
            "Image_Pool_ZeroCopy",
            num_subs,
            tag,
            iters,
            &coord,
            children,
            t_end_all.saturating_sub(t_start_all),
            pub_ru,
            &backend_name,
        )?;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn finish_s3_report(
    sz: usize,
    mode: &str,
    num_subs: usize,
    tag: &str,
    iters: usize,
    coord: &ShmCoordHandle,
    children: ScopedChildren,
    elapsed_ns: u64,
    pub_ru: RusageSnap,
    backend_note: &str,
) -> Result<(), Box<dyn std::error::Error>> {
    let (mut agg_pss_kb, mut agg_rss_kb) = read_process_mem(std::process::id())?;
    for pid in children.ids() {
        let (p, r) = read_process_mem(pid)?;
        agg_pss_kb += p;
        agg_rss_kb += r;
    }

    coord.get().hold_phase.value.store(1, Ordering::Release);
    children.wait_all_success("HORUS S3 sub")?;

    let mut sub_ru = RusageSnap::default();
    let mut frame_max = vec![0u64; iters];
    let s3_dir = scratch_dir().join("s3");
    for k in 0..num_subs {
        sub_ru.minflt += coord.get().sub_minflt[k].value.load(Ordering::Acquire) as i64;
        sub_ru.majflt += coord.get().sub_majflt[k].value.load(Ordering::Acquire) as i64;
        sub_ru.nvcsw += coord.get().sub_nvcsw[k].value.load(Ordering::Acquire) as i64;
        sub_ru.nivcsw += coord.get().sub_nivcsw[k].value.load(Ordering::Acquire) as i64;

        let fpath = s3_dir.join(format!("horus_s3_{}_{}.bin", tag, k));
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
        transport: "horus_ipc",
        mode,
        payload_bytes: sz,
        subscribers: num_subs,
        samples: &mut frame_max,
        elapsed_ns,
        tp_count_override: Some(iters),
        dropped: 0,
        missed: 0,
        missed_ticks: 0,
        pub_ru,
        sub_ru,
        agg_pss_kb,
        agg_rss_kb,
        backend_note,
    });
    Ok(())
}

fn run_s3_subscriber(
    sz: usize,
    sub_idx: usize,
    tag: &str,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    if sub_idx >= 16 {
        return Err(format!("invalid S3 subscriber index {sub_idx}").into());
    }
    let ncpus = num_cpus();
    let core = if ncpus > 1 {
        1 + (sub_idx % (ncpus - 1))
    } else {
        0
    };
    pin_to_core(core);

    let coord_name = format!("/bench_horus_s3_{}", tag);
    let coord = ShmCoordHandle::open(&coord_name)?;
    let topic_name = format!("bench.horus.s3.{}", tag);

    let mut samples = pre_touch_samples(iters);
    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();

    if sz == 64 {
        let rx: Topic<Pod64> = Topic::with_capacity(&topic_name, 64, None)?;
        let _ = rx.recv();
        coord.get().ready_count.value.fetch_add(1, Ordering::AcqRel);
        for i in 1..=total {
            if i == (warmup as u64) + 1 {
                ru_start = read_rusage();
            }
            let m = loop {
                if let Some(v) = rx.recv() {
                    break v;
                }
                std::hint::spin_loop();
            };
            let recv_ns = now_ns();
            if i > warmup as u64 {
                samples.push(recv_ns.saturating_sub(m.send_ns));
            }
            coord.get().ack[sub_idx].value.store(i, Ordering::Release);
        }
        store_s3_sub_rusage_and_hold(coord.get(), sub_idx, diff_rusage(ru_start, read_rusage()));
    } else {
        let rx: Topic<Image> = Topic::with_capacity(&topic_name, 32, None)?;
        let _ = rx.recv();
        coord.get().ready_count.value.fetch_add(1, Ordering::AcqRel);
        for i in 1..=total {
            if i == (warmup as u64) + 1 {
                ru_start = read_rusage();
            }
            let img = loop {
                if let Some(v) = rx.recv() {
                    break v;
                }
                std::hint::spin_loop();
            };
            let recv_ns = now_ns();
            let send_ns = img.timestamp_ns();
            if i <= warmup as u64 {
                touch_pages_read(img.data());
            }
            std::hint::black_box(img.data()[sz - 1]);
            drop(img);
            if i > warmup as u64 {
                samples.push(recv_ns.saturating_sub(send_ns));
            }
            coord.get().ack[sub_idx].value.store(i, Ordering::Release);
        }
        store_s3_sub_rusage_and_hold(coord.get(), sub_idx, diff_rusage(ru_start, read_rusage()));
    }

    let s3_dir = scratch_dir().join("s3");
    fs::create_dir_all(&s3_dir)?;
    let fpath = s3_dir.join(format!("horus_s3_{}_{}.bin", tag, sub_idx));
    let mut f = fs::File::create(&fpath)?;
    for v in &samples {
        f.write_all(&v.to_ne_bytes())?;
    }
    Ok(())
}

// ============================================================================
// S4: Structured Serialization (HORUS Serde/Bincode Nested4K)
// ============================================================================
fn make_nested_4k() -> NestedFrameSerde {
    let mut chunks = Vec::with_capacity(4);
    for c in 0u32..4 {
        let mut samples = Vec::with_capacity(32);
        for s in 0u32..32 {
            samples.push(Vec3Serde {
                x: (c as f32) + 0.1,
                y: (s as f32) * 0.25,
                z: -1.5,
            });
        }
        chunks.push(SensorChunkSerde {
            sensor_id: c + 1,
            label: format!("imu_lidar_chunk_{}", c),
            samples,
        });
    }
    NestedFrameSerde {
        seq: 1,
        send_ns: 1735020000000000,
        frame_id: "sensor_fusion_frame_4kb".to_string(),
        chunks,
        blob: vec![0x5Au8; 2048],
    }
}

fn run_s4_serde_subscriber(
    exe: &str,
    tag: &str,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(1);
    let coord_name = format!("/bench_horus_s4_{}", tag);
    let coord = ShmCoordHandle::create(&coord_name)?;
    let topic_name = format!("bench.horus.s4.{}", tag);

    let rx: Topic<NestedFrameSerde> = Topic::with_capacity(&topic_name, 32, None)?;
    let _ = rx.recv();
    let mut samples = pre_touch_samples(iters);

    let child = ScopedChild::new(
        Command::new(exe)
            .args(["--s4-pub", tag, &warmup.to_string(), &iters.to_string()])
            .spawn()?,
    );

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
        let msg = loop {
            if let Some(m) = rx.recv() {
                break m;
            }
            std::hint::spin_loop();
        };
        let t_done = now_ns();
        sink = sink.wrapping_add(
            msg.seq + (msg.chunks.len() as u64) + (msg.blob.len() as u64),
        );
        if i > warmup as u64 {
            samples.push(t_done.saturating_sub(msg.send_ns));
        }
        coord.get().ack[0].value.store(i, Ordering::Release);
    }
    std::hint::black_box(sink);

    let t_end_all = now_ns();
    let sub_ru = diff_rusage(ru_start, read_rusage());
    let backend = format!("horus_v0.4.1_rx={}", rx.backend_name());
    child.wait_success("HORUS S4 pub")?;
    let c = coord.get();
    let wire_sz = c.wire_bytes.value.load(Ordering::Acquire) as usize;
    let pub_ru = load_pub_rusage(c);

    emit_csv(CsvRow {
        scenario: "S4_Serialized",
        transport: "horus_Serde",
        mode: "Nested4K_Topic_Serde_E2E",
        payload_bytes: wire_sz,
        subscribers: 1,
        samples: &mut samples,
        elapsed_ns: t_end_all.saturating_sub(t_start_all),
        tp_count_override: None,
        dropped: 0,
        missed: 0,
        missed_ticks: 0,
        pub_ru,
        sub_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: &backend,
    });

    // Symmetric SubReadOnly microbenchmark: bincode::deserialize
    let tmpl = make_nested_4k();
    let wire = bincode::serialize(&tmpl)?;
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
        let decoded: NestedFrameSerde = bincode::deserialize(&wire)?;
        rsink = rsink.wrapping_add(
            decoded.seq + (decoded.chunks.len() as u64) + (decoded.blob.len() as u64),
        );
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
        transport: "horus_Serde",
        mode: "Nested4K_bincode_SubReadOnly",
        payload_bytes: wire.len(),
        subscribers: 1,
        samples: &mut read_samples,
        elapsed_ns: r_end.saturating_sub(r_start),
        tp_count_override: None,
        dropped: 0,
        missed: 0,
        missed_ticks: 0,
        pub_ru: RusageSnap::default(),
        sub_ru: r_ru,
        agg_pss_kb: 0,
        agg_rss_kb: 0,
        backend_note: "bincode_1.3_serde_unpack",
    });

    Ok(())
}

fn run_s4_serde_publisher(
    tag: &str,
    warmup: usize,
    iters: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    pin_to_core(0);
    let coord_name = format!("/bench_horus_s4_{}", tag);
    let coord = ShmCoordHandle::open(&coord_name)?;
    let topic_name = format!("bench.horus.s4.{}", tag);

    let tx: Topic<NestedFrameSerde> = Topic::with_capacity(&topic_name, 32, None)?;
    let msg = make_nested_4k();
    let wire_sz = bincode::serialized_size(&msg)?;
    coord.get().wire_bytes.value.store(wire_sz, Ordering::Release);

    while coord.get().ready_count.value.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_micros(500));
    }

    let total = (warmup + iters) as u64;
    let mut ru_start = RusageSnap::default();
    for i in 1..=total {
        if i == (warmup as u64) + 1 {
            ru_start = read_rusage();
        }
        let mut out = msg.clone();
        out.seq = i;
        out.send_ns = now_ns();
        tx.send(out);
        while coord.get().ack[0].value.load(Ordering::Acquire) < i {
            std::hint::spin_loop();
        }
    }

    let ru = diff_rusage(ru_start, read_rusage());
    store_pub_rusage(coord.get(), ru);
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = env::args().collect();
    if args.len() >= 2 {
        match args[1].as_str() {
            "--s1-pod-worker" => {
                let sz: usize = req_arg(&args, 2)?.parse()?;
                let tag = req_arg(&args, 3)?;
                let warmup: usize = req_arg(&args, 4)?.parse()?;
                let iters: usize = req_arg(&args, 5)?.parse()?;
                let mpath = req_arg(&args, 6)?;
                return match sz {
                    16 => run_s1_pod_worker::<Pod16>(tag, warmup, iters, mpath),
                    64 => run_s1_pod_worker::<Pod64>(tag, warmup, iters, mpath),
                    256 => run_s1_pod_worker::<Pod256>(tag, warmup, iters, mpath),
                    4096 => run_s1_pod_worker::<Pod4K>(tag, warmup, iters, mpath),
                    65536 => run_s1_pod_worker::<Pod64K>(tag, warmup, iters, mpath),
                    _ => Err(format!("Unsupported POD size {}", sz).into()),
                };
            }
            "--s1-img-worker" => {
                return run_s1_image_worker(
                    req_arg(&args, 2)?.parse()?,
                    req_arg(&args, 3)?,
                    req_arg(&args, 4)?.parse()?,
                    req_arg(&args, 5)?.parse()?,
                    req_arg(&args, 6)? == "1",
                    req_arg(&args, 7)?,
                );
            }
            "--s2-pod64-pub" => {
                return run_s2_pod64_publisher(
                    req_arg(&args, 2)?,
                    req_arg(&args, 3)?.parse()?,
                    req_arg(&args, 4)?.parse()?,
                    req_arg(&args, 5)?.parse()?,
                );
            }
            "--s2-img-pub" => {
                return run_s2_image_publisher(
                    req_arg(&args, 2)?.parse()?,
                    req_arg(&args, 3)?,
                    req_arg(&args, 4)?.parse()?,
                    req_arg(&args, 5)?.parse()?,
                    req_arg(&args, 6)?.parse()?,
                );
            }
            "--s3-sub" => {
                return run_s3_subscriber(
                    req_arg(&args, 2)?.parse()?,
                    req_arg(&args, 3)?.parse()?,
                    req_arg(&args, 4)?,
                    req_arg(&args, 5)?.parse()?,
                    req_arg(&args, 6)?.parse()?,
                );
            }
            "--s4-pub" => {
                return run_s4_serde_publisher(
                    req_arg(&args, 2)?,
                    req_arg(&args, 3)?.parse()?,
                    req_arg(&args, 4)?.parse()?,
                );
            }
            "--mem-pubsub"
            | "--mem-ring"
            | "--mem-churn"
            | "--mem-worker"
            | "--mem-churn-worker" => return mem_bench::run(&args),
            _ => {}
        }
    }

    let mode = if args.len() >= 3 && args[1] == "--mode" {
        args[2].as_str()
    } else if args.len() == 1 {
        "all"
    } else {
        return Err(format!("unknown arguments: {:?}", &args[1..]).into());
    };
    if !matches!(mode, "all" | "s1" | "s2" | "s3" | "s4") {
        return Err(format!("unknown --mode value: {mode}").into());
    }
    let exe = &args[0];
    let pid = std::process::id().to_string();

    if mode == "s1" || mode == "all" {
        // POD by-value path (16 B .. 64 KiB)
        run_s1_pod_initiator::<Pod16>(exe, 16, &format!("{}_16", pid), 2_000, 50_000)?;
        run_s1_pod_initiator::<Pod64>(exe, 64, &format!("{}_64", pid), 2_000, 50_000)?;
        run_s1_pod_initiator::<Pod256>(exe, 256, &format!("{}_256", pid), 2_000, 50_000)?;
        run_s1_pod_initiator::<Pod4K>(exe, 4096, &format!("{}_4k", pid), 2_000, 20_000)?;
        run_s1_pod_initiator::<Pod64K>(exe, 65536, &format!("{}_64k", pid), 500, 5_000)?;

        // Pool-backed Image zero-copy path (4 KiB .. 4 MiB)
        run_s1_image_initiator(exe, 4096, &format!("{}_i4k", pid), 2_000, 50_000, false)?;
        run_s1_image_initiator(exe, 65536, &format!("{}_i64k", pid), 2_000, 50_000, false)?;
        run_s1_image_initiator(exe, 1_048_576, &format!("{}_i1m", pid), 500, 5_000, false)?;
        run_s1_image_initiator(exe, 4_194_304, &format!("{}_i4m", pid), 500, 5_000, false)?;

        // Transparent disclosure of fresh per-frame Image::new zero-scrubbing cost (1 MiB)
        run_s1_image_initiator(exe, 1_048_576, &format!("{}_i1m_new", pid), 100, 1_000, true)?;
    }

    if mode == "s2" || mode == "all" {
        run_s2_pod64_subscriber(exe, &format!("{}_64", pid), 1000.0, 1000, 10_000)?;
        run_s2_image_subscriber(exe, 1_048_576, &format!("{}_1m", pid), 100.0, 100, 1_000)?;
        run_s2_image_subscriber(exe, 4_194_304, &format!("{}_4m", pid), 30.0, 30, 300)?;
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
        run_s4_serde_subscriber(exe, &format!("{}_n4k", pid), 2_000, 20_000)?;
    }

    Ok(())
}
