use crate::{
    RusageSnap, build_iox2_config, diff_rusage, now_ns, percentile, pre_touch_samples,
    read_rusage, scratch_dir,
};
use iceoryx2::config::Config;
use iceoryx2::prelude::*;
use std::env;
use std::fs;
use std::io::{self, BufRead, Write};
use std::mem::MaybeUninit;
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};
use std::process::{Child, Command};
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant};

const SAMPLE_CAP: usize = 16384;
const DRIFT_WIN: usize = 3276;
const CHURN_CONFIRM_FRAMES: u64 = 10;

#[repr(C)]
struct Coord {
    ready: AtomicU64,
    start: AtomicU64,
    stop: AtomicU64,
    bb_done: AtomicU64,
    sent: AtomicU64,
    received: AtomicU64,
    pub_dropped: AtomicU64,
    missed: AtomicU64,
    missed_ticks: AtomicU64,
    nodes: AtomicU64,
    p50: AtomicU64,
    p99: AtomicU64,
    p999: AtomicU64,
    max: AtomicU64,
    p99_first: AtomicU64,
    p99_last: AtomicU64,
    pub_minflt: AtomicU64,
    sub_minflt: AtomicU64,
    pub_majflt: AtomicU64,
    sub_majflt: AtomicU64,
    starvation: AtomicU64,
    holding: AtomicU64,
    reclaim_req: AtomicU64,
    reclaim_ack: AtomicU64,
    reclaim_ok: AtomicU64,
    active_epoch: AtomicU64,
    epoch_received: AtomicU64,
}

impl Coord {
    fn new() -> Self {
        Self {
            ready: AtomicU64::new(0),
            start: AtomicU64::new(0),
            stop: AtomicU64::new(0),
            bb_done: AtomicU64::new(0),
            sent: AtomicU64::new(0),
            received: AtomicU64::new(0),
            pub_dropped: AtomicU64::new(0),
            missed: AtomicU64::new(0),
            missed_ticks: AtomicU64::new(0),
            nodes: AtomicU64::new(0),
            p50: AtomicU64::new(0),
            p99: AtomicU64::new(0),
            p999: AtomicU64::new(0),
            max: AtomicU64::new(0),
            p99_first: AtomicU64::new(0),
            p99_last: AtomicU64::new(0),
            pub_minflt: AtomicU64::new(0),
            sub_minflt: AtomicU64::new(0),
            pub_majflt: AtomicU64::new(0),
            sub_majflt: AtomicU64::new(0),
            starvation: AtomicU64::new(0),
            holding: AtomicU64::new(0),
            reclaim_req: AtomicU64::new(0),
            reclaim_ack: AtomicU64::new(0),
            reclaim_ok: AtomicU64::new(0),
            active_epoch: AtomicU64::new(0),
            epoch_received: AtomicU64::new(0),
        }
    }
}

struct Map {
    ptr: *mut Coord,
    owner: bool,
    path: PathBuf,
}

impl Map {
    fn create(path: &Path) -> io::Result<Self> {
        if let Some(p) = path.parent() {
            fs::create_dir_all(p)?;
        }
        let _ = fs::remove_file(path);
        let f = fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create_new(true)
            .open(path)?;
        let n = std::mem::size_of::<Coord>();
        if unsafe { libc::ftruncate(f.as_raw_fd(), n as _) } != 0 {
            let err = io::Error::last_os_error();
            drop(f);
            let _ = fs::remove_file(path);
            return Err(err);
        }
        let p = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                n,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                f.as_raw_fd(),
                0,
            )
        };
        drop(f);
        if p == libc::MAP_FAILED {
            let err = io::Error::last_os_error();
            let _ = fs::remove_file(path);
            return Err(err);
        }
        unsafe { std::ptr::write(p as *mut Coord, Coord::new()) };
        Ok(Self {
            ptr: p as *mut Coord,
            owner: true,
            path: path.to_path_buf(),
        })
    }

    fn open(path: &Path) -> io::Result<Self> {
        let f = fs::OpenOptions::new().read(true).write(true).open(path)?;
        let n = std::mem::size_of::<Coord>();
        let p = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                n,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                f.as_raw_fd(),
                0,
            )
        };
        drop(f);
        if p == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        Ok(Self {
            ptr: p as *mut Coord,
            owner: false,
            path: path.to_path_buf(),
        })
    }

    fn c(&self) -> &Coord {
        unsafe { &*self.ptr }
    }
}

impl Drop for Map {
    fn drop(&mut self) {
        unsafe {
            libc::munmap(self.ptr as _, std::mem::size_of::<Coord>());
        }
        if self.owner {
            let _ = fs::remove_file(&self.path);
        }
    }
}

struct ChildGuard<'a> {
    stop: &'a AtomicU64,
    children: Vec<Child>,
}

impl<'a> ChildGuard<'a> {
    fn new(stop: &'a AtomicU64) -> Self {
        Self {
            stop,
            children: Vec::new(),
        }
    }

    fn push(&mut self, child: Child) {
        self.children.push(child);
    }

    fn pids_csv(&self) -> String {
        self.children
            .iter()
            .map(|c| c.id().to_string())
            .collect::<Vec<_>>()
            .join(",")
    }

    fn live_count(&mut self) -> usize {
        let mut live = 0usize;
        for c in &mut self.children {
            if c.try_wait().ok().flatten().is_none() {
                live += 1;
            }
        }
        live
    }

    fn wait_all(&mut self, reverse: bool) -> Result<(), Box<dyn std::error::Error>> {
        self.stop.store(1, Ordering::Release);
        let mut first_err: Option<String> = None;
        if reverse {
            for c in self.children.iter_mut().rev() {
                let st = c.wait()?;
                if !st.success() && first_err.is_none() {
                    first_err = Some(format!("worker exited with {st:?}"));
                }
            }
        } else {
            for c in self.children.iter_mut() {
                let st = c.wait()?;
                if !st.success() && first_err.is_none() {
                    first_err = Some(format!("worker exited with {st:?}"));
                }
            }
        }
        self.children.clear();
        if let Some(msg) = first_err {
            return Err(msg.into());
        }
        Ok(())
    }
}

impl Drop for ChildGuard<'_> {
    fn drop(&mut self) {
        if self.children.is_empty() {
            return;
        }
        self.stop.store(1, Ordering::Release);
        for c in &mut self.children {
            let _ = c.kill();
            let _ = c.wait();
        }
        self.children.clear();
    }
}

struct LatencyRecorder {
    all: Vec<u64>,
    first: Vec<u64>,
    last: Vec<u64>,
    total: usize,
    max_ns: u64,
}

impl LatencyRecorder {
    fn new() -> Self {
        Self {
            all: pre_touch_samples(SAMPLE_CAP),
            first: pre_touch_samples(DRIFT_WIN),
            last: pre_touch_samples(DRIFT_WIN),
            total: 0,
            max_ns: 0,
        }
    }

    fn record(&mut self, lat: u64) {
        if lat > self.max_ns {
            self.max_ns = lat;
        }
        if self.all.len() < SAMPLE_CAP {
            self.all.push(lat);
        } else {
            self.all[self.total % SAMPLE_CAP] = lat;
        }
        if self.first.len() < DRIFT_WIN {
            self.first.push(lat);
        }
        if self.last.len() < DRIFT_WIN {
            self.last.push(lat);
        } else {
            self.last[self.total % DRIFT_WIN] = lat;
        }
        self.total += 1;
    }

    fn store_max_into(&mut self, c: &Coord) {
        if self.all.is_empty() {
            return;
        }
        self.all.sort_unstable();
        c.p50
            .fetch_max(percentile(&self.all, 0.50) as u64, Ordering::Release);
        c.p99
            .fetch_max(percentile(&self.all, 0.99) as u64, Ordering::Release);
        c.p999
            .fetch_max(percentile(&self.all, 0.999) as u64, Ordering::Release);
        c.max.fetch_max(self.max_ns, Ordering::Release);
        if !self.first.is_empty() {
            self.first.sort_unstable();
            c.p99_first
                .fetch_max(percentile(&self.first, 0.99) as u64, Ordering::Release);
        }
        if !self.last.is_empty() {
            self.last.sort_unstable();
            c.p99_last
                .fetch_max(percentile(&self.last, 0.99) as u64, Ordering::Release);
        }
    }
}

fn arg(a: &[String], k: &str, d: &str) -> String {
    a.windows(2)
        .find(|w| w[0] == k)
        .map(|w| w[1].clone())
        .unwrap_or_else(|| d.into())
}

fn read_handshake() -> Result<String, Box<dyn std::error::Error>> {
    let mut line = String::new();
    let n = io::stdin().lock().read_line(&mut line)?;
    if n == 0 {
        return Err("handshake stdin closed unexpectedly".into());
    }
    Ok(line.trim_end_matches(&['\r', '\n'][..]).to_string())
}

fn expect_handshake(expected: &str) -> Result<(), Box<dyn std::error::Error>> {
    let got = read_handshake()?;
    if got != expected {
        return Err(format!("expected handshake {expected}, got {got}").into());
    }
    Ok(())
}

fn scratch_coord_path(file_name: &str) -> PathBuf {
    scratch_dir().join("coord").join(file_name)
}

fn wait_start(c: &Coord) -> bool {
    while c.start.load(Ordering::Acquire) == 0 && c.stop.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_millis(1));
    }
    c.stop.load(Ordering::Acquire) == 0
}

fn wait_for(a: &AtomicU64, target: u64, timeout: Duration, stop: Option<&AtomicU64>) -> bool {
    let deadline = Instant::now() + timeout;
    while a.load(Ordering::Acquire) < target {
        if stop.is_some_and(|s| s.load(Ordering::Acquire) != 0) || Instant::now() >= deadline {
            return false;
        }
        thread::sleep(Duration::from_millis(1));
    }
    true
}

fn add_usage(c: &Coord, is_pub: bool, before: RusageSnap) {
    let delta = diff_rusage(before, read_rusage());
    let min = delta.minflt.max(0) as u64;
    let maj = delta.majflt.max(0) as u64;
    if is_pub {
        c.pub_minflt.fetch_add(min, Ordering::Relaxed);
        c.pub_majflt.fetch_add(maj, Ordering::Relaxed);
    } else {
        c.sub_minflt.fetch_add(min, Ordering::Relaxed);
        c.sub_majflt.fetch_add(maj, Ordering::Relaxed);
    }
}

#[repr(transparent)]
#[derive(Debug, Clone, Copy)]
struct RawByte(MaybeUninit<u8>);

unsafe impl ZeroCopySend for RawByte {}

fn read_u64_ne(bytes: &[RawByte], offset: usize) -> u64 {
    let mut buf = [0u8; 8];
    for (i, dst) in buf.iter_mut().enumerate() {
        *dst = unsafe { bytes[offset + i].0.assume_init() };
    }
    u64::from_ne_bytes(buf)
}

fn fill_and_send(
    p: &iceoryx2::port::publisher::Publisher<ipc::Service, [RawByte], ()>,
    payload: usize,
    seq: u64,
    epoch: u64,
) -> Result<bool, Box<dyn std::error::Error>> {
    if payload < 16 {
        return Err("payload must be at least 16 bytes".into());
    }
    let Ok(mut sample) = p.loan_slice_uninit(payload) else {
        return Ok(false);
    };
    let b = sample.payload_mut();
    let tag = (seq & 0xFF) as u8;
    for off in (0..payload).step_by(4096) {
        b[off].write(RawByte(MaybeUninit::new(tag)));
    }
    b[payload - 1].write(RawByte(MaybeUninit::new(tag)));
    for (i, x) in seq.to_ne_bytes().iter().enumerate() {
        b[i].write(RawByte(MaybeUninit::new(*x)));
    }
    if payload >= 24 {
        for (i, x) in epoch.to_ne_bytes().iter().enumerate() {
            b[i + 16].write(RawByte(MaybeUninit::new(*x)));
        }
    }
    let stamp = now_ns();
    for (i, x) in stamp.to_ne_bytes().iter().enumerate() {
        b[i + 8].write(RawByte(MaybeUninit::new(*x)));
    }
    let sample = unsafe { sample.assume_init() };
    Ok(sample.send().is_ok())
}

fn pace_sleep(next_ns: &mut u64, period_ns: u64, stop: &AtomicU64) -> u64 {
    *next_ns += period_ns;
    let now = now_ns();
    if now > *next_ns {
        let skipped = (now - *next_ns) / period_ns + 1;
        *next_ns += skipped * period_ns;
        return skipped;
    }
    while now_ns() < *next_ns && stop.load(Ordering::Acquire) == 0 {
        let left = next_ns.saturating_sub(now_ns());
        if left > 2_000_000 {
            thread::sleep(Duration::from_micros(((left - 1_000_000) / 1000).min(10_000)));
        } else {
            std::hint::spin_loop();
        }
    }
    0
}

fn retry_open<T, E, F>(
    timeout: Duration,
    stop: &AtomicU64,
    label: &str,
    mut op: F,
) -> Result<T, Box<dyn std::error::Error>>
where
    E: std::fmt::Debug,
    F: FnMut() -> Result<T, E>,
{
    let deadline = Instant::now() + timeout;
    loop {
        match op() {
            Ok(v) => return Ok(v),
            Err(e) => {
                if Instant::now() >= deadline || stop.load(Ordering::Acquire) != 0 {
                    return Err(format!("{label} timed out: {e:?}").into());
                }
                thread::sleep(Duration::from_millis(2));
            }
        }
    }
}

fn run_blackboard_worker(
    node: &Node<ipc::Service>,
    c: &Coord,
    id: &str,
    idx: usize,
    count: usize,
    keys: usize,
) -> Result<(), Box<dyn std::error::Error>> {
    let sn = ServiceName::new(&format!("bench/iox2_mem_bb_{id}"))?;
    if idx == 0 {
        let mut b = node
            .service_builder(&sn)
            .blackboard_creator::<u64>()
            .max_readers(count.max(16));
        for k in 0..keys as u64 {
            b = b.add::<[u8; 64]>(k, [k as u8; 64]);
        }
        let _svc = b.create()?;
        c.ready.fetch_add(1, Ordering::AcqRel);
        if wait_start(c) {
            while c.stop.load(Ordering::Acquire) == 0 {
                thread::sleep(Duration::from_millis(1));
            }
        }
        return Ok(());
    }

    let svc = retry_open(Duration::from_secs(5), &c.stop, "blackboard open", || {
        node.service_builder(&sn).blackboard_opener::<u64>().open()
    })?;
    let r = svc.reader_builder().create()?;
    let e = r.entry::<[u8; 64]>(&0)?;
    let mut recorder = (idx == 1).then(LatencyRecorder::new);
    c.ready.fetch_add(1, Ordering::AcqRel);
    if wait_start(c) {
        if let Some(rec) = recorder.as_mut() {
            for _ in 0..10_000 {
                let t = now_ns();
                std::hint::black_box(e.get());
                rec.record(now_ns().saturating_sub(t));
            }
            rec.store_max_into(c);
            c.received.store(10_000, Ordering::Release);
            c.bb_done.store(1, Ordering::Release);
        }
        while c.stop.load(Ordering::Acquire) == 0 {
            std::hint::black_box(e.get());
            thread::sleep(Duration::from_micros(500));
        }
    }
    Ok(())
}

fn run_pubsub_worker(
    node: &Node<ipc::Service>,
    c: &Coord,
    id: &str,
    idx: usize,
    count: usize,
    payload: usize,
    rate: f64,
    duration_ns: u64,
    sub_delay_ms: u64,
) -> Result<(), Box<dyn std::error::Error>> {
    if payload < 16 {
        return Err("pubsub payload must be >= 16".into());
    }
    let sn = ServiceName::new(&format!("bench/iox2_mem_pub_{id}"))?;
    let svc = node
        .service_builder(&sn)
        .publish_subscribe::<[RawByte]>()
        .max_publishers(1)
        .max_subscribers(count.max(2))
        .subscriber_max_buffer_size(8)
        .enable_safe_overflow(true)
        .open_or_create()?;
    if idx == 0 {
        let p = svc
            .publisher_builder()
            .initial_max_slice_len(payload)
            .create()?;
        c.ready.fetch_add(1, Ordering::AcqRel);
        if wait_start(c) {
            let ru_before = read_rusage();
            let end = now_ns() + duration_ns;
            let period = (1_000_000_000f64 / rate).max(1.0) as u64;
            let mut next = now_ns();
            let mut seq = 0u64;
            while now_ns() < end && c.stop.load(Ordering::Acquire) == 0 {
                seq += 1;
                if fill_and_send(&p, payload, seq, 1)? {
                    c.sent.fetch_add(1, Ordering::Relaxed);
                } else {
                    c.pub_dropped.fetch_add(1, Ordering::Relaxed);
                    c.starvation.fetch_add(1, Ordering::Relaxed);
                }
                let missed = pace_sleep(&mut next, period, &c.stop);
                if missed > 0 {
                    c.missed_ticks.fetch_add(missed, Ordering::Relaxed);
                }
            }
            add_usage(c, true, ru_before);
            while c.stop.load(Ordering::Acquire) == 0 {
                thread::sleep(Duration::from_millis(1));
            }
        }
        return Ok(());
    }

    let s = svc.subscriber_builder().create()?;
    let mut recorder = LatencyRecorder::new();
    c.ready.fetch_add(1, Ordering::AcqRel);
    if wait_start(c) {
        let ru_before = read_rusage();
        let end = now_ns() + duration_ns + 5_000_000_000;
        let mut last_seq = 0u64;
        while now_ns() < end && c.stop.load(Ordering::Acquire) == 0 {
            if let Some(x) = s.receive()? {
                let bytes = x.payload();
                if bytes.len() >= 16 {
                    let seq = read_u64_ne(bytes, 0);
                    let send_ns = read_u64_ne(bytes, 8);
                    std::hint::black_box(unsafe { bytes[bytes.len() - 1].0.assume_init() });
                    recorder.record(now_ns().saturating_sub(send_ns));
                    c.received.fetch_add(1, Ordering::Relaxed);
                    if last_seq > 0 && seq > last_seq + 1 {
                        c.missed.fetch_add(seq - last_seq - 1, Ordering::Relaxed);
                    }
                    last_seq = seq;
                }
                drop(x);
                if sub_delay_ms > 0 {
                    thread::sleep(Duration::from_millis(sub_delay_ms));
                }
            } else {
                std::hint::spin_loop();
            }
        }
        recorder.store_max_into(c);
        add_usage(c, false, ru_before);
        while c.stop.load(Ordering::Acquire) == 0 {
            thread::sleep(Duration::from_millis(1));
        }
    }
    Ok(())
}

fn run_ring_worker(
    node: &Node<ipc::Service>,
    c: &Coord,
    id: &str,
    idx: usize,
    count: usize,
    payload: usize,
    rate: f64,
    duration_ns: u64,
) -> Result<(), Box<dyn std::error::Error>> {
    if payload < 16 || count < 2 {
        return Err("invalid ring dimensions".into());
    }
    let pubn = ServiceName::new(&format!("bench/mem_ring_{id}_t{idx}"))?;
    let subn = ServiceName::new(&format!("bench/mem_ring_{id}_t{}", (idx + count - 1) % count))?;
    let ps = node
        .service_builder(&pubn)
        .publish_subscribe::<[RawByte]>()
        .max_publishers(1)
        .max_subscribers(2)
        .subscriber_max_buffer_size(8)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let ss = retry_open(Duration::from_secs(10), &c.stop, "ring neighbor open", || {
        node.service_builder(&subn)
            .publish_subscribe::<[RawByte]>()
            .max_publishers(1)
            .max_subscribers(2)
            .subscriber_max_buffer_size(8)
            .enable_safe_overflow(true)
            .open()
    })?;
    let p = ps
        .publisher_builder()
        .initial_max_slice_len(payload)
        .create()?;
    let s = ss.subscriber_builder().create()?;
    let mut recorder = LatencyRecorder::new();
    c.ready.fetch_add(1, Ordering::AcqRel);
    if wait_start(c) {
        let ru_before = read_rusage();
        let end = now_ns() + duration_ns;
        let period = (1e9 / rate).max(1.0) as u64;
        let mut next = now_ns();
        let mut seq = 0u64;
        let mut last_seq = 0u64;
        let mut got = 0u64;
        while now_ns() < end && c.stop.load(Ordering::Acquire) == 0 {
            let mut received_any = false;
            while let Some(r) = s.receive()? {
                received_any = true;
                let bytes = r.payload();
                if bytes.len() >= 16 {
                    let rseq = read_u64_ne(bytes, 0);
                    let send_ns = read_u64_ne(bytes, 8);
                    std::hint::black_box(unsafe { bytes[bytes.len() - 1].0.assume_init() });
                    recorder.record(now_ns().saturating_sub(send_ns));
                    if last_seq > 0 && rseq > last_seq + 1 {
                        c.missed.fetch_add(rseq - last_seq - 1, Ordering::Relaxed);
                    }
                    last_seq = rseq;
                    got += 1;
                }
                drop(r);
            }
            let now = now_ns();
            if now >= next {
                seq += 1;
                if fill_and_send(&p, payload, seq, 1)? {
                    c.sent.fetch_add(1, Ordering::Relaxed);
                } else {
                    c.pub_dropped.fetch_add(1, Ordering::Relaxed);
                    c.starvation.fetch_add(1, Ordering::Relaxed);
                }
                next += period;
                if now > next {
                    let skipped = (now - next) / period + 1;
                    c.missed_ticks.fetch_add(skipped, Ordering::Relaxed);
                    next += skipped * period;
                }
            } else if !received_any {
                thread::sleep(Duration::from_micros(50));
            }
        }
        if got > 0 {
            c.nodes.fetch_add(1, Ordering::Relaxed);
        }
        c.received.fetch_add(got, Ordering::Relaxed);
        recorder.store_max_into(c);
        add_usage(c, false, ru_before);
        while c.stop.load(Ordering::Acquire) == 0 {
            thread::sleep(Duration::from_millis(1));
        }
    }
    Ok(())
}

fn worker(a: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    if a.len() < 11 {
        return Err("insufficient worker arguments".into());
    }
    let mode = &a[2];
    let id = &a[3];
    let idx: usize = a[4].parse()?;
    let count: usize = a[5].parse()?;
    let payload: usize = a[6].parse()?;
    let rate: f64 = a[7].parse()?;
    let duration_s: f64 = a[8].parse()?;
    let keys: usize = a[9].parse()?;
    let sub_delay_ms: u64 = a[10].parse()?;
    if !rate.is_finite() || rate <= 0.0 || !duration_s.is_finite() || duration_s < 0.0 {
        return Err("invalid worker rate or duration".into());
    }
    let duration_ns = (duration_s * 1e9) as u64;
    let map = Map::open(&PathBuf::from(env::var("MEM_COORD")?))?;
    let c = map.c();
    let cfg = build_iox2_config()?;
    let node = NodeBuilder::new().config(&cfg).create::<ipc::Service>()?;

    match mode.as_str() {
        "blackboard" => run_blackboard_worker(&node, c, id, idx, count, keys),
        "pubsub" => run_pubsub_worker(&node, c, id, idx, count, payload, rate, duration_ns, sub_delay_ms),
        "ring" => run_ring_worker(&node, c, id, idx, count, payload, rate, duration_ns),
        other => Err(format!("unknown iceoryx2 worker mode: {other}").into()),
    }
}

fn run_churn_publisher(
    node: &Node<ipc::Service>,
    sn: &ServiceName,
    c: &Coord,
    payload: usize,
    kind: &str,
    epoch: u64,
) -> Result<(), Box<dyn std::error::Error>> {
    let svc = node
        .service_builder(sn)
        .publish_subscribe::<[RawByte]>()
        .max_publishers(1)
        .max_subscribers(4)
        .subscriber_max_buffer_size(8)
        .subscriber_max_borrowed_samples(2)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let p = svc
        .publisher_builder()
        .max_loaned_samples(4)
        .initial_max_slice_len(payload)
        .create()?;
    c.ready.fetch_add(1, Ordering::AcqRel);
    if !wait_start(c) {
        return Ok(());
    }
    let is_sub_kill = kind == "sub_kill";
    let mut seq = 0u64;
    let mut next = now_ns();
    while c.stop.load(Ordering::Acquire) == 0 {
        if is_sub_kill && c.holding.load(Ordering::Acquire) != 0 {
            let req = c.reclaim_req.load(Ordering::Acquire);
            if req > c.reclaim_ack.load(Ordering::Acquire) {
                let mut ok = true;
                for _ in 0..5 {
                    seq += 1;
                    if fill_and_send(&p, payload, seq, epoch)? {
                        c.sent.fetch_add(1, Ordering::Relaxed);
                    } else {
                        c.pub_dropped.fetch_add(1, Ordering::Relaxed);
                        c.starvation.fetch_add(1, Ordering::Relaxed);
                        ok = false;
                    }
                }
                c.reclaim_ok.store(if ok { 1 } else { 2 }, Ordering::Release);
                c.reclaim_ack.store(req, Ordering::Release);
            }
        } else {
            seq += 1;
            if fill_and_send(&p, payload, seq, epoch)? {
                c.sent.fetch_add(1, Ordering::Relaxed);
            } else {
                c.pub_dropped.fetch_add(1, Ordering::Relaxed);
                c.starvation.fetch_add(1, Ordering::Relaxed);
            }
        }
        let _ = pace_sleep(&mut next, 10_000_000, &c.stop);
    }
    Ok(())
}

fn churn_worker(a: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    if a.len() < 7 {
        return Err("insufficient churn worker arguments".into());
    }
    let role = &a[2];
    let service_id = &a[3];
    let payload: usize = a[4].parse()?;
    let kind = &a[5];
    let epoch: u64 = a[6].parse()?;
    let map = Map::open(&PathBuf::from(env::var("MEM_COORD")?))?;
    let c = map.c();
    let cfg = build_iox2_config()?;
    let node = NodeBuilder::new().config(&cfg).create::<ipc::Service>()?;
    let sn = ServiceName::new(&format!("bench/iox2_churn_{service_id}"))?;

    if role == "publisher" {
        return run_churn_publisher(&node, &sn, c, payload, kind, epoch);
    }

    let timeout = if role == "live_sub" {
        Duration::from_secs(20)
    } else {
        Duration::from_secs(10)
    };
    let svc = retry_open(timeout, &c.stop, "churn service open", || {
        node.service_builder(&sn)
            .publish_subscribe::<[RawByte]>()
            .max_publishers(1)
            .max_subscribers(4)
            .subscriber_max_buffer_size(8)
            .subscriber_max_borrowed_samples(2)
            .enable_safe_overflow(true)
            .open()
    })?;
    let sub = svc.subscriber_builder().create()?;
    match role.as_str() {
        "grace_sub" => {
            let deadline = Instant::now() + Duration::from_secs(10);
            let mut got = 0u64;
            while got < CHURN_CONFIRM_FRAMES && c.stop.load(Ordering::Acquire) == 0 {
                if let Some(x) = sub.receive()? {
                    got += 1;
                    c.received.fetch_add(1, Ordering::Relaxed);
                    drop(x);
                } else if Instant::now() >= deadline {
                    return Err("grace cycle receive timeout".into());
                } else {
                    std::hint::spin_loop();
                }
            }
        }
        "hold_sub" => {
            let deadline = Instant::now() + Duration::from_secs(5);
            let held = loop {
                if let Some(x) = sub.receive()? {
                    c.received.fetch_add(1, Ordering::Relaxed);
                    break x;
                }
                if Instant::now() >= deadline || c.stop.load(Ordering::Acquire) != 0 {
                    return Err("hold receive timeout".into());
                }
                std::hint::spin_loop();
            };
            c.holding.store(1, Ordering::Release);
            while c.stop.load(Ordering::Acquire) == 0 {
                std::hint::black_box(&held);
                thread::sleep(Duration::from_millis(50));
            }
        }
        "live_sub" => {
            c.ready.fetch_add(1, Ordering::AcqRel);
            if wait_start(c) {
                while c.stop.load(Ordering::Acquire) == 0 {
                    if let Some(x) = sub.receive()? {
                        let bytes = x.payload();
                        c.received.fetch_add(1, Ordering::Relaxed);
                        if bytes.len() >= 24
                            && read_u64_ne(bytes, 16) >= c.active_epoch.load(Ordering::Acquire)
                        {
                            c.epoch_received.fetch_add(1, Ordering::Release);
                        }
                        drop(x);
                    } else {
                        std::hint::spin_loop();
                    }
                }
            }
        }
        other => return Err(format!("unknown churn worker role: {other}").into()),
    }
    Ok(())
}

fn spawn_churn(
    exe: &Path,
    role: &str,
    kind: &str,
    id: &str,
    payload: usize,
    epoch: u64,
    path: &Path,
) -> Result<Child, Box<dyn std::error::Error>> {
    Ok(Command::new(exe)
        .args([
            "--mem-churn-worker",
            role,
            id,
            &payload.to_string(),
            kind,
            &epoch.to_string(),
        ])
        .env("MEM_COORD", path)
        .spawn()?)
}

fn cleanup_dead_nodes(cfg: &Config) {
    let _ = Node::<ipc::Service>::list(cfg, |state| {
        if let NodeState::Dead(view) = state {
            let _ = view.try_remove_stale_resources();
        }
        CallbackProgression::Continue
    });
}

fn run_churn(args: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    if args.get(1).is_some_and(|x| x == "--mem-churn-worker") {
        return churn_worker(args);
    }
    let kind = arg(args, "--kind", "graceful");
    let cycles: u64 = arg(args, "--cycles", "3").parse()?;
    let payload: usize = arg(args, "--payload", "1048576").parse()?;
    if cycles == 0 || payload < 24 {
        return Err("invalid churn cycles or payload".into());
    }
    let id = format!("{}_churn{}", arg(args, "--id", "mem"), std::process::id());
    let path = scratch_coord_path(&format!("iox2_{id}.bin"));
    let map = Map::create(&path)?;
    let c = map.c();
    let exe = env::current_exe()?;
    let cfg = build_iox2_config()?;
    let mut guard = ChildGuard::new(&c.stop);

    let discovery = now_ns();
    let mut epoch = 1u64;
    c.active_epoch.store(epoch, Ordering::Release);
    match kind.as_str() {
        "graceful" | "sub_kill" => {
            guard.push(spawn_churn(&exe, "publisher", &kind, &id, payload, epoch, &path)?);
        }
        "pub_kill" => {
            guard.push(spawn_churn(&exe, "publisher", "pub_kill", &id, payload, epoch, &path)?);
            guard.push(spawn_churn(&exe, "live_sub", "pub_kill", &id, payload, epoch, &path)?);
        }
        _ => return Err(format!("unknown churn kind {kind}").into()),
    }

    let expected_ready = if kind == "pub_kill" { 2 } else { 1 };
    if !wait_for(&c.ready, expected_ready, Duration::from_secs(20), Some(&c.stop)) {
        return Err("churn worker startup timeout".into());
    }
    println!(
        "CASE_READY pidlist={} discovery_ms={}",
        guard.pids_csv(),
        now_ns().saturating_sub(discovery) / 1_000_000
    );
    io::stdout().flush()?;
    let handshake = args.iter().any(|x| x == "--handshake");
    if handshake {
        expect_handshake("GO")?;
    }
    println!("CASE_ACTIVE");
    io::stdout().flush()?;
    c.start.store(1, Ordering::Release);

    let mut completed = 0u64;
    let mut reclaimed = 0u64;
    let mut reconnect_sum_us = 0u64;
    let mut reconnect_max_us = 0u64;

    match kind.as_str() {
        "graceful" => {
            for _ in 0..cycles {
                let mut child = spawn_churn(&exe, "grace_sub", "graceful", &id, payload, epoch, &path)?;
                let status = child.wait()?;
                if !status.success() {
                    return Err("grace subscriber failed".into());
                }
                completed += 1;
                reclaimed += 1;
            }
        }
        "sub_kill" => {
            for _ in 0..cycles {
                c.holding.store(0, Ordering::Release);
                let mut child = spawn_churn(&exe, "hold_sub", "sub_kill", &id, payload, epoch, &path)?;
                if !wait_for(&c.holding, 1, Duration::from_secs(5), Some(&c.stop)) {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err("subscriber did not hold sample".into());
                }
                unsafe { libc::kill(child.id() as i32, libc::SIGKILL) };
                let _ = child.wait()?;
                cleanup_dead_nodes(&cfg);
                c.reclaim_ok.store(0, Ordering::Release);
                let req = c.reclaim_req.fetch_add(1, Ordering::AcqRel) + 1;
                let acked = wait_for(&c.reclaim_ack, req, Duration::from_secs(5), Some(&c.stop));
                let ok = acked && c.reclaim_ok.load(Ordering::Acquire) == 1;
                c.holding.store(0, Ordering::Release);
                let mut repl = spawn_churn(&exe, "grace_sub", "sub_kill", &id, payload, epoch, &path)?;
                let repl_ok = repl.wait()?.success();
                if ok && repl_ok {
                    reclaimed += 1;
                } else {
                    c.starvation.fetch_add(1, Ordering::Relaxed);
                }
                completed += 1;
            }
        }
        "pub_kill" => {
            for _ in 0..cycles {
                let base = c.received.load(Ordering::Acquire);
                if !wait_for(&c.received, base + 5, Duration::from_secs(10), Some(&c.stop)) {
                    return Err("publisher initial receive timeout".into());
                }
                let mut old_pub = guard.children.remove(0);
                unsafe { libc::kill(old_pub.id() as i32, libc::SIGKILL) };
                let _ = old_pub.wait()?;
                let t0 = now_ns();
                cleanup_dead_nodes(&cfg);
                epoch += 1;
                c.epoch_received.store(0, Ordering::Release);
                c.active_epoch.store(epoch, Ordering::Release);
                let next_pub = spawn_churn(&exe, "publisher", "pub_kill", &id, payload, epoch, &path)?;
                guard.children.insert(0, next_pub);
                if !wait_for(
                    &c.epoch_received,
                    CHURN_CONFIRM_FRAMES,
                    Duration::from_secs(10),
                    Some(&c.stop),
                ) {
                    return Err("publisher reconnect timeout".into());
                }
                let elapsed_us = now_ns().saturating_sub(t0) / 1_000;
                reconnect_sum_us += elapsed_us;
                reconnect_max_us = reconnect_max_us.max(elapsed_us);
                completed += 1;
                reclaimed += 1;
            }
        }
        _ => unreachable!(),
    }

    let expected_live = guard.children.len();
    let live = guard.live_count();
    println!("CASE_STEADY_END pidlist={}", guard.pids_csv());
    println!("VERIFIED_LIVE {live}/{expected_live}");
    io::stdout().flush()?;
    if live != expected_live {
        return Err("persistent churn worker exited before steady end".into());
    }
    if handshake {
        expect_handshake("STOP")?;
    }
    guard.wait_all(false)?;

    let received = c.received.load(Ordering::Acquire);
    let sent = c.sent.load(Ordering::Acquire);
    let dropped = c.pub_dropped.load(Ordering::Acquire);
    let pct = 100.0 * reclaimed as f64 / cycles as f64;
    let avg_ms = if completed == 0 {
        0.0
    } else {
        reconnect_sum_us as f64 / (completed as f64 * 1000.0)
    };
    let max_ms = reconnect_max_us as f64 / 1000.0;
    println!(
        "CASE_DONE nodes_up={expected_live} sent={sent} received={received} dropped={dropped} missed=0 missed_ticks=0 \
         p50_ns=0 p99_ns=0 p999_ns=0 max_ns=0 p99_first_ns=0 p99_last_ns=0 \
         pub_minflt=0 sub_minflt=0 pub_majflt=0 sub_majflt=0 \
         pub_uordblks_kb=0 pub_arena_kb=0 sub_uordblks_kb=0 sub_arena_kb=0 \
         completed_cycles={completed} reclaim_success_pct={pct:.2} \
         avg_reconnect_ms={avg_ms:.3} max_reconnect_ms={max_ms:.3} pool_starvation_events={}",
        c.starvation.load(Ordering::Acquire)
    );
    io::stdout().flush()?;
    Ok(())
}

pub fn run(args: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    match args.get(1).map(String::as_str) {
        Some("--mem-churn") | Some("--mem-churn-worker") => return run_churn(args),
        Some("--mem-worker") => return worker(args),
        _ => {}
    }
    let mode = match args.get(1).map(String::as_str) {
        Some("--mem-pubsub") => "pubsub",
        Some("--mem-ring") => "ring",
        Some("--mem-blackboard") => "blackboard",
        _ => return Err("unknown memory case".into()),
    };
    let requested_id = arg(args, "--id", "mem");
    let id = format!("{requested_id}_launcher{}", std::process::id());
    let payload: usize = arg(
        args,
        "--payload",
        if mode == "blackboard" { "64" } else { "256" },
    )
    .parse()?;
    let count: usize = match mode {
        "pubsub" => arg(args, "--subs", "1").parse::<usize>()? + 1,
        "ring" => arg(args, "--nodes", "4").parse()?,
        "blackboard" => arg(args, "--procs", "2").parse()?,
        _ => unreachable!(),
    };
    let duration_s: f64 = arg(args, "--duration-s", "1").parse()?;
    let rate: f64 = arg(args, "--rate", "100").parse()?;
    let keys: usize = arg(args, "--keys", "16").parse()?;
    let sub_delay_ms = arg(args, "--sub-delay-ms", "0");
    if !rate.is_finite() || rate <= 0.0 || !duration_s.is_finite() || duration_s < 0.0 || count < 2 {
        return Err("invalid iceoryx2 launcher parameters".into());
    }

    let coord_path = scratch_coord_path(&format!("iox2_{id}.bin"));
    let map = Map::create(&coord_path)?;
    let c = map.c();
    let mut guard = ChildGuard::new(&c.stop);
    let exe = env::current_exe()?;
    let discovery = now_ns();
    for i in 0..count {
        guard.push(
            Command::new(&exe)
                .args([
                    "--mem-worker",
                    mode,
                    &id,
                    &i.to_string(),
                    &count.to_string(),
                    &payload.to_string(),
                    &rate.to_string(),
                    &duration_s.to_string(),
                    &keys.to_string(),
                    &sub_delay_ms,
                ])
                .env("MEM_COORD", &coord_path)
                .spawn()?,
        );
    }
    if !wait_for(&c.ready, count as u64, Duration::from_secs(20), Some(&c.stop)) {
        return Err("worker discovery timeout".into());
    }
    println!(
        "CASE_READY pidlist={} discovery_ms={}",
        guard.pids_csv(),
        now_ns().saturating_sub(discovery) / 1_000_000
    );
    io::stdout().flush()?;

    let handshake = args.iter().any(|x| x == "--handshake");
    let mut active = true;
    if handshake {
        match read_handshake()?.as_str() {
            "GO" => {}
            "STOP" => active = false,
            other => return Err(format!("expected GO or STOP, got {other}").into()),
        }
    }
    if active {
        println!("CASE_ACTIVE");
        io::stdout().flush()?;
        c.start.store(1, Ordering::Release);
        if mode == "blackboard" {
            if !wait_for(&c.bb_done, 1, Duration::from_secs(15), Some(&c.stop)) {
                return Err("iceoryx2 blackboard measurement timeout".into());
            }
        } else {
            thread::sleep(Duration::from_secs_f64(duration_s));
        }
        let live = guard.live_count();
        println!("CASE_STEADY_END pidlist={}", guard.pids_csv());
        println!("VERIFIED_LIVE {live}/{count}");
        io::stdout().flush()?;
        if handshake {
            expect_handshake("STOP")?;
        }
    }

    guard.wait_all(mode == "blackboard")?;
    let rec = c.received.load(Ordering::Acquire);
    let sent = c.sent.load(Ordering::Acquire);
    let expected_deliveries = match mode {
        "pubsub" => sent.saturating_mul((count - 1) as u64),
        _ => sent,
    };
    let undelivered = expected_deliveries.saturating_sub(rec);
    let dropped = c.pub_dropped.load(Ordering::Acquire).saturating_add(undelivered);
    let missed = c.missed.load(Ordering::Acquire).max(undelivered);
    let nodes = if mode == "ring" {
        c.nodes.load(Ordering::Acquire)
    } else {
        count as u64
    };
    println!(
        "CASE_DONE nodes_up={nodes} sent={sent} received={rec} dropped={dropped} missed={missed} \
         missed_ticks={} p50_ns={} p99_ns={} p999_ns={} max_ns={} p99_first_ns={} p99_last_ns={} \
         pub_minflt={} sub_minflt={} pub_majflt={} sub_majflt={} \
         pub_uordblks_kb=0 pub_arena_kb=0 sub_uordblks_kb=0 sub_arena_kb=0 \
         pool_starvation_events={}",
        c.missed_ticks.load(Ordering::Acquire),
        c.p50.load(Ordering::Acquire),
        c.p99.load(Ordering::Acquire),
        c.p999.load(Ordering::Acquire),
        c.max.load(Ordering::Acquire),
        c.p99_first.load(Ordering::Acquire),
        c.p99_last.load(Ordering::Acquire),
        c.pub_minflt.load(Ordering::Acquire),
        c.sub_minflt.load(Ordering::Acquire),
        c.pub_majflt.load(Ordering::Acquire),
        c.sub_majflt.load(Ordering::Acquire),
        c.starvation.load(Ordering::Acquire)
    );
    io::stdout().flush()?;
    Ok(())
}
