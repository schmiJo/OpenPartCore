//! Breaking off long work that nobody wants any more, as when a dimension is changed again before the part is built.
//!
//! Work that's run in `watched` looks at a flag now and then, which any thread can set, and stops soon after it's set. It
//! doesn't stop with an error, as much of the kernel tries another way when one fails, and could come to another shape for
//! it. It unwinds, as a panic does but without a word, up to `watched`, and nothing in between can take it for an answer.
//!
//! That's only safe where nothing is left half done, so it can only happen inside `allowed`, which whoever keeps results
//! puts around the work that makes one, and not around keeping it.
//!
//! It takes a program whose panics unwind. In one built with `panic = "abort"`, as WebAssembly is, the flag isn't looked at.

use std::cell::{Cell, RefCell};
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;

/// The work was broken off, as was asked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BrokenOff;

pub type Flag = Arc<AtomicBool>;

/// How many threads have a flag to look at, so that looking costs next to nothing where there's none.
static WATCHING: AtomicUsize = AtomicUsize::new(0);

thread_local! {
    static FLAG: RefCell<Option<Flag>> = const { RefCell::new(None) };
    static ALLOWED: Cell<bool> = const { Cell::new(false) };
}

/// Puts a thread's flag, and whether it can be broken off, back as they were, even when it's broken off.
struct Back {
    flag: Option<Flag>,
    allowed: bool,
    counted: bool,
}

impl Back {
    fn new(flag: Option<Flag>, allowed: bool) -> Back {
        let counted = flag.is_some();
        if counted {
            WATCHING.fetch_add(1, Ordering::Relaxed);
        }
        Back { flag: FLAG.with(|f| f.replace(flag)), allowed: ALLOWED.with(|a| a.replace(allowed)), counted }
    }
}

impl Drop for Back {
    fn drop(&mut self) {
        FLAG.with(|f| f.replace(self.flag.take()));
        ALLOWED.with(|a| a.set(self.allowed));
        if self.counted {
            WATCHING.fetch_sub(1, Ordering::Relaxed);
        }
    }
}

/// Does `work`, which stops soon after `flag` is set, wherever it's `allowed` to. The flag is only read here, so it's for
/// whoever set it to clear it before the next piece of work. A panic of any other kind goes on as it was.
pub fn watched<T>(flag: Option<&Flag>, work: impl FnOnce() -> T) -> Result<T, BrokenOff> {
    let Some(flag) = flag.filter(|_| cfg!(panic = "unwind")) else { return Ok(work()) };
    let back = Back::new(Some(flag.clone()), false);
    let done = catch_unwind(AssertUnwindSafe(work));
    drop(back);
    done.map_err(|cause| {
        if !cause.is::<BrokenOff>() {
            resume_unwind(cause);
        }
        // What was kept for bodies that are gone now, by where they were in memory.
        crate::mass::forget_traced_nodes();
        crate::progress::feature(None);
        BrokenOff
    })
}

/// The flag this thread's work is watched with, for handing it on to work on other threads, in `watched` there.
pub fn flag_here() -> Option<Flag> {
    FLAG.with(|f| f.borrow().clone())
}

/// Does work that can be broken off at any point inside, as nothing outside it sees any of it until it's done.
pub fn allowed<T>(work: impl FnOnce() -> T) -> T {
    if WATCHING.load(Ordering::Relaxed) == 0 {
        return work();
    }
    let _back = Back { flag: FLAG.with(|f| f.borrow().clone()), allowed: ALLOWED.with(|a| a.replace(true)), counted: false };
    look();
    work()
}

/// Breaks off here if that's been asked for and is allowed. For loops that can take long, at least every few milliseconds.
#[inline]
pub fn look() {
    if WATCHING.load(Ordering::Relaxed) != 0 {
        look_closer();
    }
}

#[inline(never)]
fn look_closer() {
    if ALLOWED.with(|a| a.get()) && FLAG.with(|f| f.borrow().as_ref().is_some_and(|f| f.load(Ordering::Relaxed))) {
        resume_unwind(Box::new(BrokenOff));
    }
}

/// What a helper thread looks at, which is what the thread it helps does.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn passed_on() -> Option<Flag> {
    if WATCHING.load(Ordering::Relaxed) == 0 || !ALLOWED.with(|a| a.get()) {
        return None;
    }
    FLAG.with(|f| f.borrow().clone())
}

/// Does a helper's share of the work. If it's broken off, the thread it helps gets that when it joins it.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn helping<T>(flag: Option<Flag>, work: impl FnOnce() -> T) -> T {
    let allowed = flag.is_some();
    let _back = Back::new(flag, allowed);
    work()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flag(set: bool) -> Flag {
        Arc::new(AtomicBool::new(set))
    }

    #[test]
    fn work_stops_only_where_it_is_allowed_to() {
        let set = flag(true);
        assert_eq!(watched(Some(&set), look), Ok(()));
        assert_eq!(watched(Some(&set), || allowed(|| 5)), Err(BrokenOff));
        assert_eq!(watched(Some(&flag(false)), || allowed(|| { look(); 5 })), Ok(5));
        assert_eq!(watched(None, || allowed(|| { look(); 5 })), Ok(5));
        // Outside, and after, nothing is watched any more.
        allowed(look);
        let later = flag(false);
        let out = watched(Some(&later), || {
            allowed(|| later.store(true, Ordering::Relaxed));
            look();
            let kept = 7;
            allowed(look);
            kept
        });
        assert_eq!(out, Err(BrokenOff));
    }

    #[test]
    fn it_comes_through_work_shared_among_threads() {
        for by in [1, 20, 63] {
            let f = flag(false);
            let items: Vec<usize> = (0..64).collect();
            let out = watched(Some(&f), || {
                allowed(|| {
                    crate::par::map(&items, |i| {
                        if *i == by {
                            f.store(true, Ordering::Relaxed);
                        }
                        std::thread::sleep(std::time::Duration::from_micros(200));
                        look();
                        *i
                    }, |_| {})
                })
            });
            assert_eq!(out, Err(BrokenOff));
            assert_eq!(crate::par::map(&items, |i| *i, |_| {}), items);
        }
    }

    #[test]
    fn another_panic_stays_what_it_was() {
        let said = catch_unwind(|| watched(Some(&flag(false)), || allowed(|| panic!("on purpose")))).unwrap_err();
        assert_eq!(said.downcast_ref::<&str>(), Some(&"on purpose"));
    }
}
