//! What tells the time, for how long things took to work out. Nothing that's built goes by it.

use std::cell::Cell;

thread_local! {
    static CLOCK: Cell<Option<fn() -> f64>> = const { Cell::new(None) };
}

/// Sets what tells the time on this thread, in milliseconds from any start, for how long steps take. It's only needed in a
/// browser's WebAssembly, which has no clock of its own: there, without this, how long a step took is left out.
pub fn set_clock(now_ms: fn() -> f64) {
    CLOCK.with(|c| c.set(Some(now_ms)));
}

/// Whether this thread has something of its own to tell the time by, which may not do so on another.
pub fn is_given() -> bool {
    CLOCK.with(|c| c.get()).is_some()
}

#[cfg(not(all(target_arch = "wasm32", target_os = "unknown")))]
fn own_clock() -> Option<f64> {
    static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    Some(START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1e3)
}

#[cfg(all(target_arch = "wasm32", target_os = "unknown"))]
fn own_clock() -> Option<f64> {
    None
}

pub fn now() -> Option<f64> {
    CLOCK.with(|c| c.get()).map_or_else(own_clock, |f| Some(f()))
}

/// How long it's been, if both times are known and make sense.
pub fn since(start: Option<f64>) -> Option<f64> {
    Some(now()? - start?).filter(|ms| ms.is_finite() && *ms >= 0.0)
}
