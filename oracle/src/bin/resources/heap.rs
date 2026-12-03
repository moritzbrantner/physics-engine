//! Single-threaded requested-byte accounting for the standalone native oracle binary.

use std::{
    alloc::{GlobalAlloc, Layout, System},
    cell::Cell,
};

#[derive(Clone, Copy, Default)]
pub(super) struct Heap {
    requests: u64,
    requested_bytes: usize,
    net_bytes: i64,
    peak_bytes_above_start: i64,
}

impl Heap {
    fn record(&mut self, old: usize, new: Option<usize>) {
        if let Some(new) = new {
            self.requests += 1;
            self.requested_bytes += new;
        }
        self.net_bytes += new.unwrap_or(0) as i64 - old as i64;
        self.peak_bytes_above_start = self.peak_bytes_above_start.max(self.net_bytes);
    }

    pub(super) fn json(self) -> serde_json::Value {
        serde_json::json!({
            "requests": self.requests,
            "requested_bytes": self.requested_bytes,
            "net_live_bytes": self.net_bytes,
            "peak_live_bytes_above_start": self.peak_bytes_above_start,
            "peak_bytes_above_end": self.peak_bytes_above_start - self.net_bytes,
        })
    }
}

thread_local! {
    static HEAP: Cell<Option<Heap>> = const { Cell::new(None) };
}

fn record(old: usize, new: Option<usize>) {
    HEAP.with(|h| {
        if let Some(mut stats) = h.get() {
            stats.record(old, new);
            h.set(Some(stats));
        }
    });
}

pub(super) fn sample<T>(run: impl FnOnce() -> T) -> (T, Heap) {
    HEAP.set(Some(Heap::default()));
    let output = run();
    (output, HEAP.take().expect("heap sampling was enabled"))
}

struct Counting;

// SAFETY: all pointers and layouts are forwarded to System; successful requests alone change
// the diagnostic counters. The recorder uses only non-allocating thread-local Cells.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let ptr = unsafe { System.alloc(layout) };
        if !ptr.is_null() {
            record(0, Some(layout.size()));
        }
        ptr
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let ptr = unsafe { System.alloc_zeroed(layout) };
        if !ptr.is_null() {
            record(0, Some(layout.size()));
        }
        ptr
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) };
        record(layout.size(), None);
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        let ptr = unsafe { System.realloc(ptr, layout, size) };
        if !ptr.is_null() {
            record(layout.size(), Some(size));
        }
        ptr
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;
