//! Doing many independent pieces of work at once, on every core there is, with nothing but the standard library. In a
//! browser's WebAssembly there are no threads, and the work is done one piece after another.
//!
//! The calling thread works too, and is the one that hears how far it's all got, as the progress hook is its own.

/// `f` of each item, in the items' order, with the work shared among the cores. `told` hears how many are done, from
/// the calling thread, now and then and at the end. A panic in `f` comes back out of this as a panic.
pub fn map<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync, mut told: impl FnMut(usize)) -> Vec<R> {
    // Work shared out already has every core busy: a piece of it that shares its own work out does it itself.
    let threads = if inside() { 1 } else { threads().min(items.len()) };
    // Helpers as far as there are free ones.
    #[cfg(not(target_arch = "wasm32"))]
    let threads = if threads > 1 { 1 + take_helpers(threads - 1) } else { 1 };
    if threads <= 1 {
        let mut out = Vec::with_capacity(items.len());
        for (i, item) in items.iter().enumerate() {
            crate::breaking::look();
            out.push(f(item));
            told(i + 1);
        }
        return out;
    }
    run(items, &f, &mut told, threads)
}

/// Results worked out ahead of when they're wanted, for work that takes them one after another and stops at the first that
/// fails.
pub struct Ahead<R>(Vec<Option<R>>);

/// Works out `f` of each item ahead of time, shared among the cores, if there's more than one to share it with and `worth`
/// says it takes long enough. Otherwise nothing is done yet, and `take` does each piece as it's wanted. Once a piece has
/// failed, those after it are left, as nothing will ask for them.
pub fn ahead<T: Sync, R: Send, E: Send>(items: &[T], worth: bool, f: impl Fn(&T) -> Result<R, E> + Sync) -> Ahead<Result<R, E>> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    if !worth || items.len() < 2 || inside() || threads() < 2 {
        return Ahead(Vec::new());
    }
    let failed = AtomicUsize::new(usize::MAX);
    let numbered: Vec<(usize, &T)> = items.iter().enumerate().collect();
    let one = |&(i, item): &(usize, &T)| {
        if i > failed.load(Ordering::Relaxed) {
            return None;
        }
        let r = f(item);
        if r.is_err() {
            failed.fetch_min(i, Ordering::Relaxed);
        }
        Some(r)
    };
    Ahead(map(&numbered, one, |_| {}))
}

impl<R> Ahead<R> {
    /// The result for item `i`, from what was done ahead, or from `now`.
    pub fn take(&mut self, i: usize, now: impl FnOnce() -> R) -> R {
        self.0.get_mut(i).and_then(Option::take).unwrap_or_else(now)
    }
}

std::thread_local! {
    /// Whether this thread is doing a share of some work, or sharing some out.
    static INSIDE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Whether this thread is doing a share of work shared out, so that sharing more would only crowd the cores.
pub fn inside() -> bool {
    INSIDE.with(|i| i.get())
}

/// A cap set by `set_threads`, or 0 for none.
static CAP: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// Caps how many threads work is shared among, for a program that runs threads of its own and doesn't want more on top of
/// them: 1 shares nothing out. It takes the place of `COSHAPE_THREADS`.
pub fn set_threads(n: usize) {
    CAP.store(n.max(1), std::sync::atomic::Ordering::Relaxed);
}

/// How many threads to share work among: the cores there are, or one where there are no threads.
pub fn threads() -> usize {
    #[cfg(target_arch = "wasm32")]
    {
        1
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        // A cap from `set_threads`, or COSHAPE_THREADS, as for leaving cores to other work, or 1 for none shared at all.
        let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
        let cap = match CAP.load(std::sync::atomic::Ordering::Relaxed) {
            0 => std::env::var("COSHAPE_THREADS").ok().and_then(|v| v.trim().parse::<usize>().ok()).filter(|n| *n >= 1),
            n => Some(n),
        };
        cap.map_or(cores, |n| n.min(cores))
    }
}

/// Helper threads busy now, across everything sharing work out. All of it together has no more helpers than there are
/// other cores, so threads doing work of their own that each share some out don't crowd the cores many times over.
#[cfg(not(target_arch = "wasm32"))]
static HELPERS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// Counts a thread with work of its own among the helpers while it's held, so that there are fewer others beside it. What
/// that thread shares out still goes to those that are free.
#[cfg(not(target_arch = "wasm32"))]
pub struct OneMore(());

#[cfg(not(target_arch = "wasm32"))]
impl Drop for OneMore {
    fn drop(&mut self) {
        HELPERS.fetch_sub(1, std::sync::atomic::Ordering::AcqRel);
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub fn one_more() -> OneMore {
    HELPERS.fetch_add(1, std::sync::atomic::Ordering::AcqRel);
    OneMore(())
}

/// Takes up to `want` helpers from what's free, giving how many it got.
#[cfg(not(target_arch = "wasm32"))]
fn take_helpers(want: usize) -> usize {
    use std::sync::atomic::Ordering;
    let most = threads().saturating_sub(1);
    let mut busy = HELPERS.load(Ordering::Relaxed);
    loop {
        let got = want.min(most.saturating_sub(busy));
        if got == 0 {
            return 0;
        }
        match HELPERS.compare_exchange_weak(busy, busy + got, Ordering::AcqRel, Ordering::Relaxed) {
            Ok(_) => return got,
            Err(now) => busy = now,
        }
    }
}

#[cfg(target_arch = "wasm32")]
fn run<T: Sync, R: Send>(items: &[T], f: &(impl Fn(&T) -> R + Sync), told: &mut impl FnMut(usize), _threads: usize) -> Vec<R> {
    items
        .iter()
        .enumerate()
        .map(|(i, item)| {
            let r = f(item);
            told(i + 1);
            r
        })
        .collect()
}

#[cfg(not(target_arch = "wasm32"))]
fn run<T: Sync, R: Send>(items: &[T], f: &(impl Fn(&T) -> R + Sync), told: &mut impl FnMut(usize), threads: usize) -> Vec<R> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Mutex;
    // Each thread takes the next item not yet taken, so a slow one doesn't hold up the rest.
    let next = AtomicUsize::new(0);
    let done = AtomicUsize::new(0);
    let results: Mutex<Vec<Option<R>>> = Mutex::new((0..items.len()).map(|_| None).collect());
    // How things are measured is the calling thread's to say.
    let way = crate::measuring::now();
    let flag = crate::breaking::passed_on();
    let shared = || {
        crate::measuring::measured(way, || loop {
            INSIDE.with(|x| x.set(true));
            crate::breaking::look();
            let i = next.fetch_add(1, Ordering::Relaxed);
            if i >= items.len() {
                break;
            }
            let r = f(&items[i]);
            results.lock().unwrap_or_else(|e| e.into_inner())[i] = Some(r);
            done.fetch_add(1, Ordering::Relaxed);
        })
    };
    let work = || crate::breaking::helping(flag.clone(), shared);
    // Put back as it was when done, even by a panic, and the helpers given back.
    struct Back(bool, usize);
    impl Drop for Back {
        fn drop(&mut self) {
            INSIDE.with(|x| x.set(self.0));
            HELPERS.fetch_sub(self.1, Ordering::AcqRel);
        }
    }
    let _back = Back(INSIDE.with(|x| x.replace(true)), threads - 1);
    std::thread::scope(|scope| {
        let helpers: Vec<_> = (1..threads).map(|_| scope.spawn(work)).collect();
        // This thread works too, telling how far it's all got after each of its own.
        loop {
            crate::breaking::look();
            let i = next.fetch_add(1, Ordering::Relaxed);
            if i >= items.len() {
                break;
            }
            let r = f(&items[i]);
            results.lock().unwrap_or_else(|e| e.into_inner())[i] = Some(r);
            told(done.fetch_add(1, Ordering::Relaxed) + 1);
        }
        for h in helpers {
            if let Err(why) = h.join() {
                std::panic::resume_unwind(why);
            }
        }
    });
    told(items.len());
    results.into_inner().unwrap_or_else(|e| e.into_inner()).into_iter().map(|r| r.expect("every item was done")).collect()
}

#[cfg(test)]
mod tests {
    #[test]
    fn keeps_order_and_counts_to_the_end() {
        let items: Vec<u64> = (0..1000).collect();
        let mut last = 0;
        let out = super::map(&items, |x| x * x, |n| last = n);
        assert_eq!(out, items.iter().map(|x| x * x).collect::<Vec<_>>());
        assert_eq!(last, 1000);
        assert!(super::map(&Vec::<u8>::new(), |x| *x, |_| {}).is_empty());
    }

    /// Taking results in order gives the same first failure whether they were worked out ahead or not.
    #[test]
    fn work_done_ahead_stops_at_the_same_failure() {
        let items: Vec<u64> = (0..200).collect();
        let f = |x: &u64| if x % 70 == 69 { Err(*x) } else { Ok(x * x) };
        for worth in [false, true] {
            let mut ahead = super::ahead(&items, worth, f);
            let taken: Result<Vec<u64>, u64> = items.iter().enumerate().map(|(i, x)| ahead.take(i, || f(x))).collect();
            assert_eq!(taken, Err(69));
            let mut ahead = super::ahead(&items[..60], worth, f);
            let taken: Result<Vec<u64>, u64> = items[..60].iter().enumerate().map(|(i, x)| ahead.take(i, || f(x))).collect();
            assert_eq!(taken, Ok(items[..60].iter().map(|x| x * x).collect()));
        }
    }
}
