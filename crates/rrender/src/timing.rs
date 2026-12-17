use std::cell::Cell;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::{Mutex, MutexGuard};
use std::time::{Duration, Instant};

static STATE: AtomicU8 = AtomicU8::new(0);

pub fn enabled() -> bool {
    match STATE.load(Ordering::Relaxed) {
        0 => {
            let on = std::env::var_os("RRENDER_TIMING").is_some_and(|v| v != "0");
            STATE.store(if on { 2 } else { 1 }, Ordering::Relaxed);
            on
        }
        s => s == 2,
    }
}

#[derive(Default, Clone, Copy)]
struct Entry {
    wall: Duration,
    cpu: Duration,
    calls: u64,
    count: u64,
}

static TABLE: Mutex<Vec<(String, Entry)>> = Mutex::new(Vec::new());

thread_local! {
    static SCOPE: Cell<&'static str> = const { Cell::new("") };
}

fn locked<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

fn with_entry(name: &str, f: impl FnOnce(&mut Entry)) {
    let mut t = locked(&TABLE);
    match t.iter_mut().find(|(n, _)| n == name) {
        Some((_, e)) => f(e),
        None => {
            let mut e = Entry::default();
            f(&mut e);
            t.push((name.to_string(), e));
        }
    }
}

#[cfg(unix)]
fn process_cpu() -> Duration {
    let mut t = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: clock_gettime writes one timespec.
    if unsafe { libc::clock_gettime(libc::CLOCK_PROCESS_CPUTIME_ID, &mut t) } != 0 {
        return Duration::ZERO;
    }
    Duration::new(t.tv_sec as u64, t.tv_nsec as u32)
}

#[cfg(not(unix))]
fn process_cpu() -> Duration {
    Duration::ZERO
}

pub struct Span {
    name: String,
    start: Instant,
    cpu: Duration,
}

impl Drop for Span {
    fn drop(&mut self) {
        let (wall, cpu) = (self.start.elapsed(), process_cpu().saturating_sub(self.cpu));
        with_entry(&self.name, |e| {
            e.wall += wall;
            e.cpu += cpu;
            e.calls += 1;
        });
    }
}

impl Span {
    fn start(name: String) -> Self {
        Self { name, start: Instant::now(), cpu: process_cpu() }
    }
}

pub fn span(name: impl Into<String>) -> Option<Span> {
    enabled().then(|| Span::start(name.into()))
}

pub fn scoped(name: &str) -> Option<Span> {
    enabled().then(|| Span::start(format!("{}{name}", SCOPE.get())))
}

pub fn scope(scope: &'static str) -> Option<ScopeGuard> {
    enabled().then(|| ScopeGuard(SCOPE.replace(scope)))
}

pub struct ScopeGuard(&'static str);

impl Drop for ScopeGuard {
    fn drop(&mut self) {
        SCOPE.set(self.0);
    }
}

pub fn time<R>(name: impl Into<String>, f: impl FnOnce() -> R) -> R {
    let _s = span(name);
    f()
}

pub fn count(name: &str, n: u64) {
    if enabled() {
        with_entry(name, |e| e.count += n);
    }
}

pub fn add(name: &str, wall: Duration) {
    if enabled() {
        with_entry(name, |e| {
            e.wall += wall;
            e.calls += 1;
        });
    }
}

pub fn report(total: Duration) {
    if !enabled() {
        return;
    }
    let mut t = locked(&TABLE).clone();
    t.sort_by(|a, b| a.0.cmp(&b.0));
    println!("\ntiming (RRENDER_TIMING)                     wall s       %    calls   ms/call  cpu/wall      count");
    for (name, e) in t {
        let wall = e.wall.as_secs_f64();
        let per = if e.calls > 0 { 1000.0 * wall / e.calls as f64 } else { 0.0 };
        let busy = if wall > 0.0 && e.cpu > Duration::ZERO { format!("{:8.2}", e.cpu.as_secs_f64() / wall) } else { "       -".into() };
        let count = if e.count > 0 { format!("{:10}", e.count) } else { String::new() };
        println!("{name:42} {wall:9.2} {:7.1} {:8} {per:9.2} {busy}  {count}", 100.0 * wall / total.as_secs_f64(), e.calls);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_scope_prefixes_spans_on_its_own_thread_only() {
        STATE.store(2, Ordering::Relaxed);
        let outer = scope("outer.");
        drop(scoped("here"));
        std::thread::spawn(|| drop(scoped("elsewhere"))).join().unwrap();
        {
            let _inner = scope("inner.");
            drop(scoped("nested"));
        }
        drop(scoped("again"));
        drop(outer);
        drop(scoped("after"));
        let names: Vec<String> = locked(&TABLE).iter().map(|(name, _)| name.clone()).collect();
        for name in ["outer.here", "elsewhere", "inner.nested", "outer.again", "after"] {
            assert!(names.iter().any(|n| n == name), "{name} missing from {names:?}");
        }
    }
}
