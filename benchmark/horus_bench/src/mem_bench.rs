use crate::{
    Image, ImageEncoding, Pod256, Pod64, Pod64K, PodMsg, RusageSnap, diff_rusage, now_ns,
    percentile, pre_touch_samples, read_rusage, scratch_dir, touch_pages_write,
};
use horus_core::communication::Topic;
use std::env;
use std::fs;
use std::io::{self, BufRead, Write};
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
    go: AtomicU64,
    stop: AtomicU64,
    sent: AtomicU64,
    received: AtomicU64,
    missed: AtomicU64,
    missed_ticks: AtomicU64,
    active_nodes: AtomicU64,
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
    reclaimed: AtomicU64,
    reconnect_sum: AtomicU64,
    reconnect_max: AtomicU64,
    holding: AtomicU64,
    active_epoch: AtomicU64,
    epoch_received: AtomicU64,
}

impl Coord {
    fn new() -> Self {
        Self {
            ready: AtomicU64::new(0),
            go: AtomicU64::new(0),
            stop: AtomicU64::new(0),
            sent: AtomicU64::new(0),
            received: AtomicU64::new(0),
            missed: AtomicU64::new(0),
            missed_ticks: AtomicU64::new(0),
            active_nodes: AtomicU64::new(0),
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
            reclaimed: AtomicU64::new(0),
            reconnect_sum: AtomicU64::new(0),
            reconnect_max: AtomicU64::new(0),
            holding: AtomicU64::new(0),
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
        let p = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                std::mem::size_of::<Coord>(),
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

    fn wait_all(&mut self) -> Result<(), Box<dyn std::error::Error>> {
        self.stop.store(1, Ordering::Release);
        let mut first_err: Option<String> = None;
        for c in &mut self.children {
            let st = c.wait()?;
            if !st.success() && first_err.is_none() {
                first_err = Some(format!("worker exited with {st:?}"));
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

fn wait_go(c: &Coord) -> bool {
    while c.go.load(Ordering::Acquire) == 0 && c.stop.load(Ordering::Acquire) == 0 {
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

fn map_path(id: &str) -> PathBuf {
    scratch_dir().join("coord").join(format!("horus_{id}.bin"))
}

fn usage_store(c: &Coord, before: RusageSnap, pubrole: bool) {
    let delta = diff_rusage(before, read_rusage());
    let min = delta.minflt.max(0) as u64;
    let maj = delta.majflt.max(0) as u64;
    if pubrole {
        c.pub_minflt.fetch_add(min, Ordering::Relaxed);
        c.pub_majflt.fetch_add(maj, Ordering::Relaxed);
    } else {
        c.sub_minflt.fetch_add(min, Ordering::Relaxed);
        c.sub_majflt.fetch_add(maj, Ordering::Relaxed);
    }
}

fn read_u64_ne(bytes: &[u8], offset: usize) -> u64 {
    let mut buf = [0u8; 8];
    buf.copy_from_slice(&bytes[offset..offset + 8]);
    u64::from_ne_bytes(buf)
}

fn topic<T: Clone + Send + Sync + serde::Serialize + for<'de> serde::Deserialize<'de> + 'static>(
    n: &str,
) -> Result<Topic<T>, Box<dyn std::error::Error>> {
    Ok(Topic::with_capacity(n, 8, None)?)
}

fn image_topic(n: &str) -> Result<Topic<Image>, Box<dyn std::error::Error>> {
    Ok(Topic::with_capacity(n, 8, None)?)
}

fn make_image(payload: usize, seq: u64, epoch: u64) -> Result<Image, Box<dyn std::error::Error>> {
    let side = match payload {
        1_048_576 => 1024,
        4_194_304 => 2048,
        other => return Err(format!("unsupported HORUS image payload size: {other}").into()),
    };
    let x = Image::new(side, side, ImageEncoding::Mono8)?;
    let data = x.data_mut();
    touch_pages_write(data, (seq & 0xFF) as u8);
    data[0..8].copy_from_slice(&seq.to_ne_bytes());
    data[16..24].copy_from_slice(&epoch.to_ne_bytes());
    data[8..16].copy_from_slice(&now_ns().to_ne_bytes());
    Ok(x)
}

fn pace_sleep(next_ns: &mut u64, period_ns: u64, stop: &AtomicU64) -> u64 {
    *next_ns += period_ns;
    let cur = now_ns();
    if cur > *next_ns {
        let skipped = (cur - *next_ns) / period_ns + 1;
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

fn run_pub_loop<F>(
    c: &Coord,
    rate: f64,
    dur: f64,
    mut send_seq: F,
) -> Result<(), Box<dyn std::error::Error>>
where
    F: FnMut(u64) -> Result<(), Box<dyn std::error::Error>>,
{
    c.ready.fetch_add(1, Ordering::Release);
    if !wait_go(c) {
        return Ok(());
    }
    let before = read_rusage();
    let end = now_ns() + (dur * 1e9) as u64;
    let period = (1e9 / rate).max(1.0) as u64;
    let mut next = now_ns();
    let mut seq = 0u64;
    while now_ns() < end && c.stop.load(Ordering::Acquire) == 0 {
        seq += 1;
        send_seq(seq)?;
        c.sent.fetch_add(1, Ordering::Relaxed);
        let missed = pace_sleep(&mut next, period, &c.stop);
        if missed > 0 {
            c.missed_ticks.fetch_add(missed, Ordering::Relaxed);
        }
    }
    usage_store(c, before, true);
    while c.stop.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_millis(2));
    }
    Ok(())
}

fn run_pub_pod<T: PodMsg>(
    name: &str,
    c: &Coord,
    rate: f64,
    dur: f64,
) -> Result<(), Box<dyn std::error::Error>> {
    let tx = topic::<T>(name)?;
    run_pub_loop(c, rate, dur, |seq| {
        tx.send(T::make(seq, now_ns()));
        Ok(())
    })
}

fn run_pub_image(
    payload: usize,
    name: &str,
    c: &Coord,
    rate: f64,
    dur: f64,
) -> Result<(), Box<dyn std::error::Error>> {
    let tx = image_topic(name)?;
    run_pub_loop(c, rate, dur, |seq| {
        tx.send(make_image(payload, seq, 1)?);
        Ok(())
    })
}

fn run_sub_loop<F>(c: &Coord, dur: f64, delay_ms: u64, mut recv_msg: F)
where
    F: FnMut() -> Option<(u64, u64)>,
{
    let mut recorder = LatencyRecorder::new();
    c.ready.fetch_add(1, Ordering::Release);
    if !wait_go(c) {
        return;
    }
    let before = read_rusage();
    let end = now_ns() + (dur * 1e9) as u64 + 5_000_000_000;
    let mut last_seq = 0u64;
    while now_ns() < end && c.stop.load(Ordering::Acquire) == 0 {
        if let Some((seq, sent)) = recv_msg() {
            recorder.record(now_ns().saturating_sub(sent));
            c.received.fetch_add(1, Ordering::Relaxed);
            if last_seq > 0 && seq > last_seq + 1 {
                c.missed.fetch_add(seq - last_seq - 1, Ordering::Relaxed);
            }
            last_seq = seq;
            if delay_ms > 0 {
                thread::sleep(Duration::from_millis(delay_ms));
            }
        } else {
            std::hint::spin_loop();
        }
    }
    recorder.store_max_into(c);
    usage_store(c, before, false);
    while c.stop.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_millis(2));
    }
}

fn run_sub_pod<T: PodMsg>(name: &str, c: &Coord, dur: f64, delay_ms: u64) -> Result<(), Box<dyn std::error::Error>> {
    let rx = topic::<T>(name)?;
    let _ = rx.recv();
    run_sub_loop(c, dur, delay_ms, || {
        rx.recv().map(|m| {
            std::hint::black_box(m.tail());
            (m.seq(), m.send_ns())
        })
    });
    Ok(())
}

fn run_ring<T: PodMsg>(
    id: &str,
    idx: usize,
    count: usize,
    c: &Coord,
    rate: f64,
    dur: f64,
) -> Result<(), Box<dyn std::error::Error>> {
    let tx = topic::<T>(&format!("mem_ring_{id}_{idx}"))?;
    let rx = topic::<T>(&format!("mem_ring_{id}_{}", (idx + count - 1) % count))?;
    let _ = rx.recv();
    let mut recorder = LatencyRecorder::new();
    c.ready.fetch_add(1, Ordering::Release);
    if !wait_go(c) {
        return Ok(());
    }
    let before = read_rusage();
    let end = now_ns() + (dur * 1e9) as u64;
    let period = (1e9 / rate).max(1.0) as u64;
    let mut next = now_ns();
    let mut seq = 0u64;
    let mut last_seq = 0u64;
    let mut got = 0u64;
    while now_ns() < end && c.stop.load(Ordering::Acquire) == 0 {
        let mut received_any = false;
        while let Some(m) = rx.recv() {
            received_any = true;
            std::hint::black_box(m.tail());
            recorder.record(now_ns().saturating_sub(m.send_ns()));
            if last_seq > 0 && m.seq() > last_seq + 1 {
                c.missed
                    .fetch_add(m.seq() - last_seq - 1, Ordering::Relaxed);
            }
            last_seq = m.seq();
            got += 1;
        }
        let cur = now_ns();
        if cur >= next {
            seq += 1;
            tx.send(T::make(seq, now_ns()));
            c.sent.fetch_add(1, Ordering::Relaxed);
            next += period;
            if cur > next {
                let skipped = (cur - next) / period + 1;
                c.missed_ticks.fetch_add(skipped, Ordering::Relaxed);
                next += skipped * period;
            }
        } else if !received_any {
            thread::sleep(Duration::from_micros(50));
        }
    }
    if got > 0 {
        c.active_nodes.fetch_add(1, Ordering::Relaxed);
    }
    c.received.fetch_add(got, Ordering::Relaxed);
    recorder.store_max_into(c);
    usage_store(c, before, false);
    while c.stop.load(Ordering::Acquire) == 0 {
        thread::sleep(Duration::from_millis(2));
    }
    Ok(())
}

fn worker(a: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    if a.len() < 10 {
        return Err("insufficient worker arguments".into());
    }
    let role = &a[2];
    let id = &a[3];
    let idx: usize = a[4].parse()?;
    let count: usize = a[5].parse()?;
    let payload: usize = a[6].parse()?;
    let rate: f64 = a[7].parse()?;
    let dur: f64 = a[8].parse()?;
    let delay_ms: u64 = a[9].parse()?;
    if !rate.is_finite() || rate <= 0.0 || !dur.is_finite() || dur < 0.0 {
        return Err("invalid worker rate or duration".into());
    }
    let map = Map::open(&map_path(id))?;
    let c = map.c();

    if role == "ring" {
        return match payload {
            64 => run_ring::<Pod64>(id, idx, count, c, rate, dur),
            256 => run_ring::<Pod256>(id, idx, count, c, rate, dur),
            65536 => run_ring::<Pod64K>(id, idx, count, c, rate, dur),
            other => Err(format!("unsupported HORUS ring payload: {other}").into()),
        };
    }

    let name = format!("mem_pubsub_{id}");
    if role == "pub" {
        match payload {
            64 => run_pub_pod::<Pod64>(&name, c, rate, dur),
            256 => run_pub_pod::<Pod256>(&name, c, rate, dur),
            65536 => run_pub_pod::<Pod64K>(&name, c, rate, dur),
            _ => run_pub_image(payload, &name, c, rate, dur),
        }
    } else if role == "sub" {
        match payload {
            64 => run_sub_pod::<Pod64>(&name, c, dur, delay_ms),
            256 => run_sub_pod::<Pod256>(&name, c, dur, delay_ms),
            65536 => run_sub_pod::<Pod64K>(&name, c, dur, delay_ms),
            1_048_576 | 4_194_304 => {
                let rx = image_topic(&name)?;
                let _ = rx.recv();
                run_sub_loop(c, dur, delay_ms, || {
                    rx.recv().and_then(|m| {
                        let bytes = m.data();
                        if bytes.len() < 16 {
                            return None;
                        }
                        std::hint::black_box(bytes[bytes.len() - 1]);
                        Some((read_u64_ne(bytes, 0), read_u64_ne(bytes, 8)))
                    })
                });
                Ok(())
            }
            other => Err(format!("unsupported HORUS subscriber payload: {other}").into()),
        }
    } else {
        Err(format!("unknown HORUS worker role: {role}").into())
    }
}

fn report(c: &Coord, nodes: u64, subs: u64, extra: &str) {
    let sent = c.sent.load(Ordering::Acquire);
    let rec = c.received.load(Ordering::Acquire);
    let expected = sent.saturating_mul(subs.max(1));
    let undelivered = expected.saturating_sub(rec);
    let missed = c.missed.load(Ordering::Acquire).max(undelivered);
    let suffix = if extra.is_empty() {
        String::new()
    } else {
        format!(" {extra}")
    };
    println!(
        "CASE_DONE nodes_up={nodes} sent={sent} received={rec} dropped={undelivered} missed={missed} \
         missed_ticks={} p50_ns={} p99_ns={} p999_ns={} max_ns={} p99_first_ns={} p99_last_ns={} \
         pub_minflt={} sub_minflt={} pub_majflt={} sub_majflt={}{suffix}",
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
    );
    let _ = io::stdout().flush();
}

fn launcher(a: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    let mode = &a[1];
    let id = format!("{}_{}", arg(a, "--id", "mem"), std::process::id());
    let map = Map::create(&map_path(&id))?;
    let c = map.c();
    let is_ring = mode == "--mem-ring";
    let n: usize = if is_ring {
        arg(a, "--nodes", "4").parse()?
    } else {
        arg(a, "--subs", "1").parse::<usize>()? + 1
    };
    let rate: f64 = arg(a, "--rate", "100").parse()?;
    let dur: f64 = arg(a, "--duration-s", "1").parse()?;
    let payload: usize = arg(a, "--payload", "256").parse()?;
    let delay_ms = arg(a, "--sub-delay-ms", "0");
    if !rate.is_finite() || rate <= 0.0 || !dur.is_finite() || dur < 0.0 || n < 2 {
        return Err("invalid HORUS launcher parameters".into());
    }

    let exe = env::current_exe()?;
    let mut guard = ChildGuard::new(&c.stop);
    let disc_start = now_ns();
    for i in 0..n {
        let role = if is_ring {
            "ring"
        } else if i == 0 {
            "pub"
        } else {
            "sub"
        };
        guard.push(
            Command::new(&exe)
                .args([
                    "--mem-worker",
                    role,
                    &id,
                    &i.to_string(),
                    &n.to_string(),
                    &payload.to_string(),
                    &rate.to_string(),
                    &dur.to_string(),
                    &delay_ms,
                ])
                .spawn()?,
        );
    }
    if !wait_for(&c.ready, n as u64, Duration::from_secs(30), Some(&c.stop)) {
        return Err("worker discovery timeout".into());
    }
    println!(
        "CASE_READY pidlist={} discovery_ms={}",
        guard.pids_csv(),
        now_ns().saturating_sub(disc_start) / 1_000_000
    );
    io::stdout().flush()?;

    let handshake = a.iter().any(|x| x == "--handshake");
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
        c.go.store(1, Ordering::Release);
        io::stdout().flush()?;
        thread::sleep(Duration::from_secs_f64(dur));
        let live = guard.live_count();
        println!("CASE_STEADY_END pidlist={}", guard.pids_csv());
        println!("VERIFIED_LIVE {live}/{n}");
        io::stdout().flush()?;
        if handshake {
            expect_handshake("STOP")?;
        }
    }
    guard.wait_all()?;
    let nodes_up = if is_ring {
        c.active_nodes.load(Ordering::Acquire)
    } else {
        n as u64
    };
    let subs = if is_ring { 1 } else { (n - 1) as u64 };
    report(c, nodes_up, subs, "");
    Ok(())
}

fn spawn_churn_worker(
    exe: &Path,
    role: &str,
    id: &str,
    topic_name: &str,
    payload: usize,
    rate: f64,
    epoch: u64,
) -> Result<Child, Box<dyn std::error::Error>> {
    Ok(Command::new(exe)
        .args([
            "--mem-churn-worker",
            role,
            id,
            topic_name,
            &payload.to_string(),
            &rate.to_string(),
            &epoch.to_string(),
        ])
        .spawn()?)
}

fn churn(a: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    let kind = arg(a, "--kind", "graceful");
    let cycles: usize = arg(a, "--cycles", "3").parse()?;
    let payload: usize = arg(a, "--payload", "1048576").parse()?;
    let rate: f64 = arg(a, "--rate", "100").parse()?;
    if cycles == 0 || !rate.is_finite() || rate <= 0.0 {
        return Err("invalid HORUS churn parameters".into());
    }
    let id = format!("{}_{}", arg(a, "--id", "churn"), std::process::id());
    let map = Map::create(&map_path(&id))?;
    let c = map.c();
    let exe = env::current_exe()?;
    let topic_name = format!("mem_churn_{id}");
    let mut guard = ChildGuard::new(&c.stop);

    let disc_start = now_ns();
    let mut epoch = 1u64;
    c.active_epoch.store(epoch, Ordering::Release);
    guard.push(spawn_churn_worker(
        &exe,
        "pub",
        &id,
        &topic_name,
        payload,
        rate,
        epoch,
    )?);
    if !wait_for(&c.ready, 1, Duration::from_secs(20), Some(&c.stop)) {
        return Err("publisher startup timeout".into());
    }
    if kind == "pub_kill" {
        guard.push(spawn_churn_worker(
            &exe,
            "live_sub",
            &id,
            &topic_name,
            payload,
            rate,
            epoch,
        )?);
        if !wait_for(&c.ready, 2, Duration::from_secs(20), Some(&c.stop)) {
            return Err("subscriber startup timeout".into());
        }
    }
    println!(
        "CASE_READY pidlist={} discovery_ms={}",
        guard.pids_csv(),
        now_ns().saturating_sub(disc_start) / 1_000_000
    );
    io::stdout().flush()?;
    let handshake = a.iter().any(|x| x == "--handshake");
    if handshake {
        expect_handshake("GO")?;
    }
    c.go.store(1, Ordering::Release);
    println!("CASE_ACTIVE");
    io::stdout().flush()?;

    let mut completed = 0usize;
    for _ in 0..cycles {
        match kind.as_str() {
            "graceful" => {
                let mut s = spawn_churn_worker(
                    &exe,
                    "grace_sub",
                    &id,
                    &topic_name,
                    payload,
                    rate,
                    epoch,
                )?;
                let status = s.wait()?;
                if !status.success() {
                    return Err("grace subscriber failed".into());
                }
                c.reclaimed.fetch_add(1, Ordering::Relaxed);
                completed += 1;
            }
            "sub_kill" => {
                c.holding.store(0, Ordering::Release);
                let mut victim = spawn_churn_worker(
                    &exe,
                    "hold_sub",
                    &id,
                    &topic_name,
                    payload,
                    rate,
                    epoch,
                )?;
                if !wait_for(&c.holding, 1, Duration::from_secs(10), Some(&c.stop)) {
                    let _ = victim.kill();
                    let _ = victim.wait();
                    return Err("subscriber did not hold frame".into());
                }
                unsafe { libc::kill(victim.id() as i32, libc::SIGKILL) };
                let _ = victim.wait()?;
                let mut repl = spawn_churn_worker(
                    &exe,
                    "grace_sub",
                    &id,
                    &topic_name,
                    payload,
                    rate,
                    epoch,
                )?;
                if repl.wait()?.success() {
                    c.reclaimed.fetch_add(1, Ordering::Relaxed);
                } else {
                    c.starvation.fetch_add(1, Ordering::Relaxed);
                }
                completed += 1;
            }
            "pub_kill" => {
                let recv_before = c.received.load(Ordering::Acquire);
                if !wait_for(&c.received, recv_before + 5, Duration::from_secs(10), Some(&c.stop)) {
                    return Err("live subscriber initial receive timeout".into());
                }
                let mut old_pub = guard.children.remove(0);
                unsafe { libc::kill(old_pub.id() as i32, libc::SIGKILL) };
                let _ = old_pub.wait()?;
                let t = Instant::now();
                epoch += 1;
                c.epoch_received.store(0, Ordering::Release);
                c.active_epoch.store(epoch, Ordering::Release);
                let next_pub = spawn_churn_worker(
                    &exe,
                    "pub",
                    &id,
                    &topic_name,
                    payload,
                    rate,
                    epoch,
                )?;
                guard.children.insert(0, next_pub);
                if !wait_for(
                    &c.epoch_received,
                    CHURN_CONFIRM_FRAMES,
                    Duration::from_secs(15),
                    Some(&c.stop),
                ) {
                    return Err("publisher reconnect timeout".into());
                }
                let us = t.elapsed().as_micros() as u64;
                c.reconnect_sum.fetch_add(us, Ordering::Relaxed);
                c.reconnect_max.fetch_max(us, Ordering::Relaxed);
                c.reclaimed.fetch_add(1, Ordering::Relaxed);
                completed += 1;
            }
            _ => return Err(format!("unknown churn kind {kind}").into()),
        }
    }

    let expected_live = guard.children.len();
    let live = guard.live_count();
    println!("CASE_STEADY_END pidlist={}", guard.pids_csv());
    println!("VERIFIED_LIVE {live}/{expected_live}");
    io::stdout().flush()?;
    if live != expected_live {
        return Err("persistent HORUS churn worker exited early".into());
    }
    if handshake {
        expect_handshake("STOP")?;
    }
    guard.wait_all()?;

    let reclaimed = c.reclaimed.load(Ordering::Acquire);
    let pct = 100.0 * reclaimed as f64 / cycles as f64;
    let avg = if completed == 0 {
        0.0
    } else {
        c.reconnect_sum.load(Ordering::Acquire) as f64 / (completed as f64 * 1000.0)
    };
    let extra = format!(
        "completed_cycles={completed} reclaim_success_pct={pct:.2} avg_reconnect_ms={avg:.3} \
         max_reconnect_ms={:.3} pool_starvation_events={}",
        c.reconnect_max.load(Ordering::Acquire) as f64 / 1000.0,
        c.starvation.load(Ordering::Acquire)
    );
    report(c, expected_live as u64, 1, &extra);
    Ok(())
}

fn churn_worker(a: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    if a.len() < 8 {
        return Err("insufficient churn worker arguments".into());
    }
    let role = &a[2];
    let id = &a[3];
    let name = &a[4];
    let payload: usize = a[5].parse()?;
    let rate: f64 = a[6].parse()?;
    let epoch: u64 = a[7].parse()?;
    if !rate.is_finite() || rate <= 0.0 {
        return Err("invalid churn worker rate".into());
    }
    let m = Map::open(&map_path(id))?;
    let c = m.c();
    let period = (1e9 / rate).max(1.0) as u64;

    match role.as_str() {
        "pub" => {
            let tx = image_topic(name)?;
            c.ready.fetch_add(1, Ordering::Release);
            if !wait_go(c) {
                return Ok(());
            }
            let mut next = now_ns();
            let mut seq = 0u64;
            while c.stop.load(Ordering::Acquire) == 0 {
                seq += 1;
                let frame = make_image(payload, seq, epoch)?;
                tx.send(frame);
                c.sent.fetch_add(1, Ordering::Relaxed);
                let _ = pace_sleep(&mut next, period, &c.stop);
            }
        }
        "live_sub" => {
            let rx = image_topic(name)?;
            let _ = rx.recv();
            c.ready.fetch_add(1, Ordering::Release);
            if wait_go(c) {
                while c.stop.load(Ordering::Acquire) == 0 {
                    if let Some(frame) = rx.recv() {
                        c.received.fetch_add(1, Ordering::Relaxed);
                        let bytes = frame.data();
                        if bytes.len() >= 24
                            && read_u64_ne(bytes, 16) >= c.active_epoch.load(Ordering::Acquire)
                        {
                            c.epoch_received.fetch_add(1, Ordering::Release);
                        }
                    } else {
                        std::hint::spin_loop();
                    }
                }
            }
        }
        "grace_sub" => {
            let rx = image_topic(name)?;
            let deadline = Instant::now() + Duration::from_secs(10);
            let mut got = 0u64;
            while got < CHURN_CONFIRM_FRAMES && c.stop.load(Ordering::Acquire) == 0 {
                if rx.recv().is_some() {
                    got += 1;
                    c.received.fetch_add(1, Ordering::Relaxed);
                } else if Instant::now() >= deadline {
                    return Err("HORUS grace subscriber receive timeout".into());
                } else {
                    std::hint::spin_loop();
                }
            }
        }
        "hold_sub" => {
            let rx = image_topic(name)?;
            let deadline = Instant::now() + Duration::from_secs(5);
            let held = loop {
                if let Some(frame) = rx.recv() {
                    break frame;
                }
                if Instant::now() >= deadline || c.stop.load(Ordering::Acquire) != 0 {
                    return Err("HORUS hold subscriber receive timeout".into());
                }
                std::hint::spin_loop();
            };
            c.holding.store(1, Ordering::Release);
            while c.stop.load(Ordering::Acquire) == 0 {
                std::hint::black_box(&held);
                thread::sleep(Duration::from_millis(50));
            }
        }
        other => return Err(format!("unknown HORUS churn worker role: {other}").into()),
    }
    Ok(())
}

pub fn run(a: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    match a.get(1).map(String::as_str) {
        Some("--mem-worker") => worker(a),
        Some("--mem-churn-worker") => churn_worker(a),
        Some("--mem-churn") => churn(a),
        Some("--mem-pubsub") | Some("--mem-ring") => launcher(a),
        _ => Err("unknown memory case".into()),
    }
}
